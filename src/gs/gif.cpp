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
}

size_t Gif::push(unsigned path, std::span<const u128> qw) {
    const u64 before = gs_.prims_drawn();
    const size_t n = push_packets(path, qw);
    if (path < 4) prims_path_[path] += gs_.prims_drawn() - before;
    return n;
}

// M5 step 0: interface only (lane D calls notify_free where a waiting path
// becomes servable, and implements path_busy / path3_image_active).
void Gif::notify_free(unsigned path) {
    if (free_fn_) free_fn_(free_self_, path);
}

bool Gif::path_busy(unsigned path) const { return owner_ == path; }

bool Gif::path3_image_active() const { return false; }

size_t Gif::push_packets(unsigned path, std::span<const u128> qw) {
    if (path < 1 || path > 3) {
        g_counters.bump(Cat::unmapped, path, "gif: push on an invalid path");
        return 0;
    }
    if (qw.empty()) return 0;
    PathState& p = path_[path];

    auto path3_masked = [&] { return (mode_ & GI::mode::M3R) != 0 || vif_m3p_; };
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
                    case GT::reg::PRIM: gs_.write_reg(GR::PRIM, q.d[0] & 0x7FFu); break;
                    case GT::reg::RGBAQ: {
                        const u64 v = u64{q.w[0] & 0xFFu} | u64{q.w[1] & 0xFFu} << 8 | u64{q.w[2] & 0xFFu} << 16 |
                                      u64{q.w[3] & 0xFFu} << 24 | u64{gs_.regs().q} << 32;
                        gs_.write_reg(GR::RGBAQ, v);
                        break;
                    }
                    case GT::reg::ST:
                        gs_.write_reg(GR::ST, q.d[0]);
                        gs_.set_q(q.w[2]);
                        break;
                    case GT::reg::UV:
                        gs_.write_reg(GR::UV, u64{q.w[0] & 0x3FFFu} | u64{q.w[1] & 0x3FFFu} << 16);
                        break;
                    case GT::reg::XYZF2:
                    case GT::reg::XYZF3: {
                        const u64 v = u64{q.w[0] & 0xFFFFu} | u64{q.w[1] & 0xFFFFu} << 16 |
                                      u64{(q.w[2] >> 4) & 0xFFFFFFu} << 32 | u64{(q.w[3] >> 4) & 0xFFu} << 56;
                        const bool adc = desc == GT::reg::XYZF3 || (q.w[3] & 0x8000u) != 0;
                        gs_.write_reg(adc ? GR::XYZF3 : GR::XYZF2, v);
                        break;
                    }
                    case GT::reg::XYZ2:
                    case GT::reg::XYZ3: {
                        const u64 v = u64{q.w[0] & 0xFFFFu} | u64{q.w[1] & 0xFFFFu} << 16 | u64{q.w[2]} << 32;
                        const bool adc = desc == GT::reg::XYZ3 || (q.w[3] & 0x8000u) != 0;
                        gs_.write_reg(adc ? GR::XYZ3 : GR::XYZ2, v);
                        break;
                    }
                    case GT::reg::FOG: gs_.write_reg(GR::FOG, u64{(q.w[3] >> 4) & 0xFFu} << 56); break;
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
                size_t used = 0;
                if (gs_.trx_active()) used = gs_.image_write(std::span<const u8>(q.b, 16));
                if (used < 16) {
                    LOG_ONCE(gif, "GIF IMAGE data outside an active host->local transfer dropped");
                    g_counters.bump(Cat::gs_reg, 0x2000u, "gif: IMAGE data dropped");
                }
                --p.nloop;
            }
            ++i;
        }
        if (!p.tag_pending && p.nloop == 0) {
            // The tag's data is consumed.
            p.tag_pending = true;
            if (p.tag_lo & GT::EOP) {
                p.in_packet = false;
                owner_ = 0;
            }
        }
    }
    path_[0] = p;
    p.waiting = held;
    return i;
}

void Gif::set_path3_vif_mask(bool masked) { vif_m3p_ = masked; }

bool Gif::idle() const { return owner_ == 0 && !path_[1].waiting && !path_[2].waiting && !path_[3].waiting; }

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
            return v;  // FQC 0: transfers are consumed synchronously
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
        case GI::CTRL:
            if (value & GI::ctrl::RST) {
                for (PathState& p : path_) p = PathState{};
                owner_ = 0;
            }
            ctrl_ = value & GI::ctrl::PSE;
            return;
        case GI::MODE: mode_ = value & (GI::mode::M3R | GI::mode::IMT); return;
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
        if (push(3, std::span<const u128>(&v, 1)) == 0) {
            LOG_ONCE(gif, "GIF FIFO write refused (GIF busy / paused / PATH3 masked): quadword dropped");
            g_counters.bump(Cat::gs_reg, 0x2001u, "gif: FIFO write dropped");
        }
        return;
    }
    IoDevice::write128(addr, v);
}

void Gif::serialize(Stream& s) {
    if (!s.section_begin("GIF ", 1)) return;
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
    if (s.loading()) {
        vif_m3p_ = m != 0;
        if (owner_ > 3) owner_ = 0;
    }
    s.section_end();
}

}  // namespace ps2::gs
