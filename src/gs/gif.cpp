// GIF (lane G): GIFtag parser (PACKED / REGLIST / IMAGE), per-path packet
// state and arbitration, and the 0x10003000 register block. Sources:
// ps2tek "GIF" (registers, GIFtags, PACKED descriptor layouts, REGLIST
// padding, PATH priority, PATH3 masking, Q reset per tag).
//
// Everything a guest supplies (NLOOP, NREG, descriptors, A+D register ids,
// transfer sizes) is untrusted: every loop is bounded by the quadwords
// actually pushed, and every register id goes through Gs::write_reg's range
// / hole checks.
//
// path_[0] is not a path: it mirrors the parser state of the path that
// consumed data last, and is what TAG0-3 / CNT read back.
#include "gs/gif.h"

#include <algorithm>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_regs.h"
#include "gs/gs.h"

namespace ps2::gs {

namespace GI = ::ps2::ee::gif;
namespace GT = ::ps2::ee::giftag;
namespace GR = ::ps2::ee::gs::reg;

namespace {

constexpr u32 kOne = 0x3F800000u;  // 1.0f

constexpr u32 tag_flg(u64 lo) { return static_cast<u32>((lo & GT::FLG_MASK) >> GT::FLG_SHIFT); }
constexpr u32 tag_nreg(u64 lo) {
    const u32 n = static_cast<u32>((lo & GT::NREG_MASK) >> GT::NREG_SHIFT);
    return n == 0 ? 16u : n;
}

}  // namespace

Gif::Gif(Gs& gs) : gs_(gs), path3_(*this) {}

void Gif::reset() {
    for (PathState& p : path_) p = PathState{};
    owner_ = 0;
    ctrl_ = mode_ = 0;
    vif_m3p_ = false;
    notify_mask_ = 0;
    for (u128& q : fifo_) q = u128{};
    fifo_n_ = 0;
}

size_t Gif::push_counted(unsigned path, std::span<const u128> qw) {
    const u64 before = gs_.prims_drawn();
    ++push_depth_;
    const size_t n = push_packets(path, qw);
    --push_depth_;
    if (path < 4) prims_path_[path] += gs_.prims_drawn() - before;
    return n;
}

size_t Gif::push(unsigned path, std::span<const u128> qw) {
    const size_t n = push_counted(path, qw);
    // M12 S6: with nothing queued flush_notify does nothing (PATH1 pushes
    // one quadword a call mid-packet: most of them).
    if (notify_mask_ != 0) flush_notify();
    return n;
}

// --- M8: the PATH3 FIFO (gif.h) ------------------------------------------------

void Gif::drain_fifo() {
    if (fifo_n_ == 0) return;
    const size_t k = push_counted(3, std::span<const u128>(fifo_, fifo_n_));
    for (u32 j = static_cast<u32>(k); j < fifo_n_; ++j) fifo_[j - k] = fifo_[j];
    fifo_n_ -= static_cast<u32>(k);
    if (fifo_n_ != 0) path_[3].waiting = true;  // still refused: P3Q, notified at the next release
    if (fifo_n_ == 0) notify_mask_ = static_cast<u8>(notify_mask_ | 1u);  // M12 S4: VIF1's FLUSHA
}

size_t Gif::path3_in(std::span<const u128> qw) {
    ++push_depth_;  // notifications wait for the end of this call
    drain_fifo();
    size_t n = 0;
    if (fifo_n_ == 0) n = push_counted(3, qw);
    const size_t take = std::min<size_t>(qw.size() - n, kFifoQw - fifo_n_);
    for (size_t k = 0; k < take; ++k) fifo_[fifo_n_++] = qw[n + k];
    if (fifo_n_ != 0) path_[3].waiting = true;
    --push_depth_;
    flush_notify();
    return n + take;
}

// --- M8: local->host (gif.h) ----------------------------------------------------

size_t Gif::read_fifo(std::span<u128> out) {
    if (!gs_.bus_to_host()) return 0;
    size_t n = 0;
    while (n < out.size()) {
        u128 q{};
        const size_t k = gs_.image_read(std::span<u8>(q.b, 16));
        if (k == 0) break;  // q.b beyond k stays zero (TODO(verify) padding)
        out[n++] = q;
    }
    return n;
}

u64 Gif::read_fifo_left() const { return gs_.bus_to_host() ? (gs_.download_left() + 15) / 16 : 0; }

// --- M5: deferred "path free" notifications -----------------------------------
//
// A notification only says "you may retry now": the hook's push() can still
// be refused (another path took the GIF first), which sets `waiting` again
// and the path is notified at the next release. Delivery loops until no
// notification is queued; every further round needs a release, i.e. a
// consumed GIFtag or a register write, so it is bounded by the data pushed.

void Gif::notify_free(unsigned path) {
    if (free_fn_) free_fn_(free_self_, path);
}

bool Gif::path3_masked() const { return (mode_ & GI::mode::M3R) != 0 || vif_m3p_; }

void Gif::queue_waiters(unsigned except) {
    for (unsigned q = 1; q <= 3; ++q) {
        if (q == except || !path_[q].waiting) continue;
        if (q == 3 && !path_[3].in_packet && path3_masked()) continue;  // would be refused again
        notify_mask_ = static_cast<u8>(notify_mask_ | (1u << q));
    }
}

void Gif::flush_notify() {
    if (push_depth_ != 0 || flushing_) return;
    flushing_ = true;
    while (notify_mask_ & 0xFu) {
        if (!(notify_mask_ & 0xEu)) {  // M12 S4: the state hook, after the paths
            notify_mask_ = static_cast<u8>(notify_mask_ & ~1u);
            if (state_fn_) state_fn_(state_self_);
            continue;
        }
        unsigned q = 1;
        while (!(notify_mask_ & (1u << q))) ++q;  // PATH1 > PATH2 > PATH3
        notify_mask_ = static_cast<u8>(notify_mask_ & ~(1u << q));
        if (q == 3) drain_fifo();  // M8: the FIFO goes first; the hook then refills it
        notify_free(q);
    }
    notify_mask_ = 0;
    flushing_ = false;
}

bool Gif::path_busy(unsigned path) const {
    return path >= 1 && path <= 3 && (owner_ == path || path_[path].in_packet || (path == 3 && fifo_n_ != 0));
}

bool Gif::path3_image_active() const {
    const PathState& p = path_[3];
    const u32 flg = tag_flg(p.tag_lo);
    return p.in_packet && !p.tag_pending && p.nloop != 0 && (flg == GT::FLG_IMAGE || flg == GT::FLG_IMAGE2);
}

size_t Gif::push_packets(unsigned path, std::span<const u128> qw) {
    if (path < 1 || path > 3) {
        g_counters.bump(Cat::unmapped, path, "gif: push on an invalid path");
        return 0;
    }
    if (qw.empty()) return 0;
    PathState& p = path_[path];

    // A path that may not start a new packet right now (masking, or a
    // higher-priority path waiting at a packet boundary).
    auto may_start = [&](bool mid_push) {
        if (path == 3 && path3_masked()) return false;
        // TODO(verify): priority is honoured only when a path would chain a
        // second packet inside one push; an idle GIF serves the first
        // caller (a stale `waiting` flag must never lock a path out).
        if (mid_push)
            for (unsigned q = 1; q < path; ++q)
                if (path_[q].waiting) return false;
        return true;
    };

    if ((ctrl_ & GI::ctrl::PSE) || (owner_ != 0 && owner_ != path) || (!p.in_packet && !may_start(false))) {
        p.waiting = true;
        return 0;
    }

    size_t i = 0;
    bool held = false;  // stopped at a packet boundary with data left
    while (i < qw.size()) {
        const u128& q = qw[i];
        if (p.tag_pending) {
            if (!p.in_packet) {
                if (!may_start(i != 0)) {
                    held = true;
                    break;
                }
                p.in_packet = true;
                owner_ = path;
            }
            p.tag_lo = q.d[0];
            p.tag_hi = q.d[1];
            p.nloop = static_cast<u32>(p.tag_lo & GT::NLOOP_MASK);
            p.reg = 0;
            p.reglist_half = false;
            p.tag_pending = false;
            gs_.set_q(kOne);
            const u32 flg = tag_flg(p.tag_lo);
            LOG(gif, "path %u tag %016llx %016llx (flg %u nloop %u eop %u)", path,
                static_cast<unsigned long long>(p.tag_lo), static_cast<unsigned long long>(p.tag_hi), flg, p.nloop,
                (p.tag_lo & GT::EOP) ? 1u : 0u);
            // TODO(verify): PRE is honoured for PACKED and REGLIST, not IMAGE.
            if ((p.tag_lo & GT::PRE) && flg != GT::FLG_IMAGE && flg != GT::FLG_IMAGE2)
                gs_.write_reg(GR::PRIM, (p.tag_lo & GT::PRIM_MASK) >> GT::PRIM_SHIFT);
            ++i;
        } else {
            const u32 flg = tag_flg(p.tag_lo);
            const u32 nreg = tag_nreg(p.tag_lo);
            if (flg == GT::FLG_PACKED) {
                const u32 desc = GT::reg_descriptor(p.tag_hi, p.reg);
                switch (desc) {
                    // M12 S6: the registers these descriptors name exist, so
                    // write_reg_known skips the address check.
                    case GT::reg::PRIM: gs_.write_reg_known(GR::PRIM, q.d[0] & 0x7FFu); break;
                    case GT::reg::RGBAQ: {
                        const u64 v = u64{q.w[0] & 0xFFu} | u64{q.w[1] & 0xFFu} << 8 | u64{q.w[2] & 0xFFu} << 16 |
                                      u64{q.w[3] & 0xFFu} << 24 | u64{gs_.regs().q} << 32;
                        gs_.write_reg_known(GR::RGBAQ, v);
                        break;
                    }
                    case GT::reg::ST:
                        gs_.write_reg_known(GR::ST, q.d[0]);
                        gs_.set_q(q.w[2]);
                        break;
                    case GT::reg::UV:
                        gs_.write_reg_known(GR::UV, u64{q.w[0] & 0x3FFFu} | u64{q.w[1] & 0x3FFFu} << 16);
                        break;
                    case GT::reg::XYZF2:
                    case GT::reg::XYZF3: {
                        const u64 v = u64{q.w[0] & 0xFFFFu} | u64{q.w[1] & 0xFFFFu} << 16 |
                                      u64{(q.w[2] >> 4) & 0xFFFFFFu} << 32 | u64{(q.w[3] >> 4) & 0xFFu} << 56;
                        const bool adc = desc == GT::reg::XYZF3 || (q.w[3] & 0x8000u) != 0;
                        gs_.write_reg_known(adc ? GR::XYZF3 : GR::XYZF2, v);
                        break;
                    }
                    case GT::reg::XYZ2:
                    case GT::reg::XYZ3: {
                        const u64 v = u64{q.w[0] & 0xFFFFu} | u64{q.w[1] & 0xFFFFu} << 16 | u64{q.w[2]} << 32;
                        const bool adc = desc == GT::reg::XYZ3 || (q.w[3] & 0x8000u) != 0;
                        gs_.write_reg_known(adc ? GR::XYZ3 : GR::XYZ2, v);
                        break;
                    }
                    case GT::reg::FOG: gs_.write_reg_known(GR::FOG, u64{(q.w[3] >> 4) & 0xFFu} << 56); break;
                    case GT::reg::AD: gs_.write_reg(static_cast<u32>(q.d[1] & 0xFFu), q.d[0]); break;
                    case GT::reg::NOP: break;
                    default:  // TEX0_1/2, CLAMP_1/2 and 0xB: the low 64 bits
                        gs_.write_reg(desc, q.d[0]);
                        break;
                }
                if (++p.reg >= nreg) {
                    p.reg = 0;
                    --p.nloop;
                }
            } else if (flg == GT::FLG_REGLIST) {
                for (unsigned h = 0; h < 2 && p.nloop != 0; ++h) {
                    const u32 desc = GT::reg_descriptor(p.tag_hi, p.reg);
                    if (desc != GT::reg::AD && desc != GT::reg::NOP) gs_.write_reg(desc, q.d[h]);
                    if (++p.reg >= nreg) {
                        p.reg = 0;
                        --p.nloop;
                    }
                }
                // An odd count leaves the upper doubleword as padding.
            } else {  // IMAGE (FLG 2 and 3)
                // M12 S6: the tag's quadwords in this push go to the transfer
                // in one call (the backends coalesce chunks of one transfer
                // anyway); the loop's tail below consumes the last of them.
                const size_t run = std::min<size_t>(p.nloop, qw.size() - i);
                size_t used = 0;
                if (gs_.trx_active()) used = gs_.image_write(std::span<const u8>(q.b, 16 * run));
                for (size_t k = used / 16; k < run; ++k) {
                    // M5: Fantavision's texture uploads send an IMAGE NLOOP
                    // larger than TRXREG covers (32 KB for a 512x32 T8, 16 KB
                    // for a 128x32 T4); the transfer is complete, the tail is
                    // discarded (TODO(verify): assumed to be what the GS does
                    // with data past the end of a transfer). Counted, not an
                    // unimplemented feature.
                    LOG_ONCE(gif, "GIF IMAGE data outside an active host->local transfer dropped (path %u)", path);
                    STUB("gif", "IMAGE data past the end of the transfer discarded");
                }
                p.nloop -= static_cast<u32>(run);
                i += run - 1;
            }
            ++i;
        }
        if (!p.tag_pending && p.nloop == 0) {
            // The tag's data is consumed.
            p.tag_pending = true;
            // M12 S4: a packet's end (FLUSH / FLUSHA) or a PATH3 IMAGE tag's
            // (DIRECTHL) is what VIF1's waits read.
            const u32 flg = tag_flg(p.tag_lo);
            if ((p.tag_lo & GT::EOP) || (path == 3 && (flg == GT::FLG_IMAGE || flg == GT::FLG_IMAGE2)))
                notify_mask_ = static_cast<u8>(notify_mask_ | 1u);
            if (p.tag_lo & GT::EOP) {
                p.in_packet = false;
                owner_ = 0;
                queue_waiters(path);  // the GIF is free: refused paths may retry
            }
        }
    }
    path_[0] = p;
    p.waiting = held;
    // Held at a boundary for a higher-priority waiter: retry once it is done
    // (or at once, if it does not take the GIF after all).
    // A PATH3 held by its mask waits for the lift instead.
    if (held && !(path == 3 && path3_masked())) notify_mask_ = static_cast<u8>(notify_mask_ | (1u << path));
    return i;
}

void Gif::set_path3_vif_mask(bool masked) {
    const bool was = path3_masked();
    vif_m3p_ = masked;
    if (was != path3_masked()) notify_mask_ = static_cast<u8>(notify_mask_ | 1u);  // M12 S4
    if (was && !path3_masked()) {
        queue_waiters();
        flush_notify();
    }
}

bool Gif::idle() const {
    // M8: a masked PATH3 between packets is no pending transfer request even
    // with data queued in its FIFO (ps2tek VIF FLUSHA: "no pending transfer
    // request for PATH3"; Persona 3/4, Max Payne 2 and Tales of the Abyss fill
    // the FIFO under MSKPATH3 and then send a VIF1 FLUSHA before the unmask).
    const bool p3_held = path3_masked() && !path_[3].in_packet;
    const bool p3_pending = !p3_held && (fifo_n_ != 0 || path_[3].waiting);
    return owner_ == 0 && !path_[1].waiting && !path_[2].waiting && !p3_pending;
}

u32 Gif::read32(u32 addr) {
    const PathState& last = path_[0];
    switch (addr & ~0xFu) {
        case GI::STAT: {
            u32 v = 0;
            if (mode_ & GI::mode::M3R) v |= GI::stat::M3R;
            if (vif_m3p_) v |= GI::stat::M3P;
            if (mode_ & GI::mode::IMT) v |= GI::stat::IMT;
            if (ctrl_ & GI::ctrl::PSE) v |= GI::stat::PSE;
            if (path_[3].waiting) v |= GI::stat::P3Q;
            if (path_[2].waiting) v |= GI::stat::P2Q;
            if (path_[1].waiting) v |= GI::stat::P1Q;
            if (owner_ != 0) v |= GI::stat::OPH | (owner_ << GI::stat::APATH_SHIFT);
            v |= (fifo_n_ << GI::stat::FQC_SHIFT) & GI::stat::FQC_MASK;  // M8: PATH3 FIFO occupancy
            if (gs_.bus_to_host()) v |= GI::stat::DIR;                       // M8: GS BUSDIR.DIR
            return v;
        }
        // TODO(verify): ps2tek documents TAG0-3/CNT as readable only while
        // paused (and P3CNT/P3TAG while PATH3 is interrupted); they always
        // read the parser state here.
        case GI::TAG0: return static_cast<u32>(last.tag_lo);
        case GI::TAG1: return static_cast<u32>(last.tag_lo >> 32);
        case GI::TAG2: return static_cast<u32>(last.tag_hi);
        case GI::TAG3: return static_cast<u32>(last.tag_hi >> 32);
        case GI::CNT: return (last.nloop & 0x7FFFu) | ((last.reg & 0xFu) << 16);
        case GI::P3CNT: return path_[3].nloop & 0x7FFFu;
        case GI::P3TAG: return static_cast<u32>(path_[3].tag_lo);
        case GI::CTRL:
        case GI::MODE:
            return 0;  // write-only
        default: return 0;
    }
}

void Gif::write32(u32 addr, u32 value) {
    switch (addr & ~0xFu) {
        case GI::CTRL: {
            const bool was_paused = (ctrl_ & GI::ctrl::PSE) != 0;
            u8 wake = 0;
            if (value & GI::ctrl::RST) {
                // Every refused path is told the GIF is fresh (its waiting
                // flag goes with the reset state).
                for (unsigned q = 1; q <= 3; ++q)
                    if (path_[q].waiting) wake = static_cast<u8>(wake | (1u << q));
                for (PathState& p : path_) p = PathState{};
                owner_ = 0;
                fifo_n_ = 0;  // TODO(verify): RST empties the PATH3 FIFO
            }
            ctrl_ = value & GI::ctrl::PSE;
            if (was_paused && !(ctrl_ & GI::ctrl::PSE)) queue_waiters();
            wake = static_cast<u8>(wake | 1u);  // M12 S4: the state hook
            // TODO(verify): RST with PSE set still wakes the refused paths
            // (their retry is refused again by the pause).
            notify_mask_ = static_cast<u8>(notify_mask_ | wake);
            flush_notify();
            return;
        }
        case GI::MODE: {
            const bool was = path3_masked();
            mode_ = value & (GI::mode::M3R | GI::mode::IMT);
            if (was && !path3_masked()) queue_waiters();
            notify_mask_ = static_cast<u8>(notify_mask_ | 1u);  // M12 S4: the state hook
            flush_notify();
            return;
        }
        case GI::STAT:
        case GI::TAG0:
        case GI::TAG1:
        case GI::TAG2:
        case GI::TAG3:
        case GI::CNT:
        case GI::P3CNT:
        case GI::P3TAG:
            return;  // read-only
        default: IoDevice::unimpl_write(addr, value); return;
    }
}

void Gif::write128(u32 addr, const u128& v) {
    if ((addr & ~0xFu) == GI::FIFO) {
        if (path3_in(std::span<const u128>(&v, 1)) == 0) {
            LOG_ONCE(gif, "GIF FIFO write with the PATH3 FIFO full: quadword dropped");
            g_counters.bump(Cat::gs_reg, 0x2001u, "gif: FIFO write dropped");
        }
        return;
    }
    IoDevice::write128(addr, v);
}

void Gif::serialize(Stream& s) {
    if (!s.section_begin("GIF ", 3)) return;
    for (PathState& p : path_) {
        u8 f = static_cast<u8>((p.in_packet ? 1 : 0) | (p.tag_pending ? 2 : 0) | (p.reglist_half ? 4 : 0) |
                               (p.waiting ? 8 : 0));
        s.value(f);
        s.value(p.tag_lo);
        s.value(p.tag_hi);
        s.value(p.nloop);
        s.value(p.reg);
        if (s.loading()) {
            p.in_packet = (f & 1) != 0;
            p.tag_pending = (f & 2) != 0;
            p.reglist_half = (f & 4) != 0;
            p.waiting = (f & 8) != 0;
            p.nloop &= 0x7FFFu;
            p.reg &= 0xFu;
        }
    }
    s.value(owner_);
    s.value(ctrl_);
    s.value(mode_);
    u8 m = vif_m3p_ ? 1 : 0;
    s.value(m);
    s.value(notify_mask_);  // empty between pushes; saved so a load can never lose a wakeup
    // v3 (M8): the PATH3 FIFO.
    s.value(fifo_n_);
    for (u128& q : fifo_) s.quad(q);
    if (s.loading() && fifo_n_ > kFifoQw) {
        s.fail("gif: bad FIFO count");
        fifo_n_ = 0;
    }
    if (s.loading()) {
        notify_mask_ &= 0xFu;
        vif_m3p_ = m != 0;
        if (owner_ > 3) owner_ = 0;
    }
    s.section_end();
}

}  // namespace ps2::gs
