// EE DMAC (lane S): the register file for all 10 channels + control regs +
// D_ENABLER/W (M3 scope: every register stores and reads back), D_STAT
// CIS/CIM semantics and the INT1 level, and the ch5 (SIF0, IOP -> EE)
// dest-chain engine fed by sif::Sif. M4 (lane D): the source engine
// (normal + source chain) for channels with an attached DmaSink (VIF0,
// VIF1, GIF); every other channel's STR write still completes at once.
#include "ee/ee_dmac.h"

#include <algorithm>
#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "common/memory.h"
#include "common/savestate.h"
#include "ee/ee_regs.h"
#include "sif/sif.h"

namespace ps2::ee {

namespace {

constexpr u32 kCtrlBlockBase = dmac::D_CTRL & ~0xFFu;      // 0x1000E000
constexpr u32 kEnableBlockBase = dmac::D_ENABLER & ~0xFFu; // 0x1000F500 (also covers D_ENABLEW)

/// EE physical/kseg-folded RAM offset, mirroring sif.cpp's helper of the
/// same name (ch5 is the other half of the same EE <-> IOP RAM copy).
bool ee_ram_offset(u32 addr, u32 bytes, u32& off) {
    const u32 masked = addr & 0x1FFFFFFFu;
    if (masked < EeMemory::kRamSize && bytes <= EeMemory::kRamSize - masked) {
        off = masked;
        return true;
    }
    constexpr u32 kAltMirror = 0x30000000u;
    if (addr >= kAltMirror) {
        const u32 rel = addr - kAltMirror;
        if (rel < EeMemory::kRamSize && bytes <= EeMemory::kRamSize - rel) {
            off = rel;
            return true;
        }
    }
    return false;
}

bool iop_ram_offset(u32 addr, u32 bytes, u32& off) {
    constexpr u32 kMask = IopMemory::kRamSize - 1u;
    const u32 masked = addr & kMask;
    if (bytes > IopMemory::kRamSize - masked) return false;
    off = masked;
    return true;
}

}  // namespace

EeDmac::EeDmac(Scheduler& sched, IrqLine int1, EeMemory& ee, IopMemory& iop, ::ps2::sif::Sif& sif)
    : sched_(&sched), int1_(int1), ee_(ee), iop_(iop), sif_(sif) {}

void EeDmac::bind(Scheduler& sched) {
    sched_ = &sched;
    sched.bind(EventKind::DmaStep, this, &EeDmac::on_step);
}

void EeDmac::reset() {
    if (sched_) sched_->cancel(step_ev_);
    for (auto& c : ch_) c = Channel{};
    for (Engine& e : eng_) {
        if (sched_ && e.pending) sched_->cancel(e.ev);
        e = Engine{};
    }
    ctrl_ = stat_ = pcr_ = sqwc_ = rbsr_ = rbor_ = stadr_ = 0;
    enable_ = 0x1201u;
    level_ = false;
    step_pending_ = false;
    step_ev_ = EventId{};
    int1_.set(false);
    cpcond_level_ = cpcond0();
    cpcond_.set(cpcond_level_);
}

u32 EeDmac::chcr(unsigned ch) const { return ch < kChannels ? ch_[ch].chcr : 0; }

void EeDmac::set_irq_enabled(unsigned ch, bool on) {
    if (ch >= kChannels) return;
    const u32 bit = 1u << (16 + ch);
    stat_ = on ? (stat_ | bit) : (stat_ & ~bit);
    recompute();
}

void EeDmac::ack(unsigned ch) {
    if (ch >= kChannels) return;
    stat_ &= ~(1u << ch);
    recompute();
}

void EeDmac::set_cis(unsigned ch) {
    if (ch >= kChannels) return;
    stat_ |= (1u << ch);
    recompute();
}

void EeDmac::sif0_set_dchain() {
    Channel& c = ch_[kChSif0];
    c.chcr = dmac::chcr::STR | dmac::chcr::TIE | dmac::chcr::MOD_CHAIN;
    LOG(dma, "SifSetDChain: ch5 CHCR = %08x", c.chcr);
    sif0_kick();
}

void EeDmac::sif0_stop() {
    ch_[kChSif0].chcr &= ~dmac::chcr::STR;
    if (sched_) sched_->cancel(step_ev_);
    step_ev_ = EventId{};
    step_pending_ = false;
    LOG(dma, "SifStopDma: ch5 STR cleared");
}

void EeDmac::sif0_kick() {
    if (step_pending_) return;  // already consuming one
    const Channel& c = ch_[kChSif0];
    if (!dmac::chcr_str(c.chcr) || (c.chcr & dmac::chcr::MOD_MASK) != dmac::chcr::MOD_CHAIN) return;
    ::ps2::sif::Transfer t;
    if (!sif_.sif0_front(t)) return;  // nothing queued yet: wait for the next kick
    step_pending_ = true;
    step_ev_ =
        sched_->schedule_in(EventKind::DmaStep, static_cast<Cycles>(t.bytes) * ::ps2::sif::kEeCyclesPerByte, kChSif0);
}

bool EeDmac::int1_level() const { return ((stat_ & 0x3FFu) & ((stat_ >> 16) & 0x3FFu)) != 0; }

void EeDmac::sync() {
    level_ = int1_level();
    int1_.set(level_);
    cpcond_level_ = cpcond0();
    cpcond_.set(cpcond_level_);
}

void EeDmac::recompute() {
    push_cpcond();
    const bool l = int1_level();
    if (l == level_) return;
    level_ = l;
    int1_.set(l);
}

// M5 step 0: interface only (lane D implements the stalled-step retry).
void EeDmac::kick(unsigned ch) { (void)ch; }

bool EeDmac::cpcond0() const {
    return ((~pcr_ | stat_) & dmac::pcr::CPC_MASK) == dmac::pcr::CPC_MASK;
}

void EeDmac::push_cpcond() {
    const bool c = cpcond0();
    if (c == cpcond_level_) return;
    cpcond_level_ = c;
    cpcond_.set(c);
}

void EeDmac::attach_sink(unsigned ch, DmaSink* sink) {
    if (ch < kChannels && ch != kChSif0 && ch != kChSif1) sink_[ch] = sink;
}

// --- M4: source engine (channels with an attached DmaSink) --------------------
//
// ps2tek "EE DMAC" (normal / source chain mode, "Source Chain Tag ID").
// Timing (TODO(verify) rates, chosen for determinism and QWC-proportional
// durations):
//   * STR 0->1 schedules the first DmaStep at now + kEeCyclesPerQw (the
//     MMIO write itself never pushes into the sink).
//   * A step moves up to kDmaChunkQw quadwords (a TTE tag quadword counts as
//     one) and reads up to kDmaChunkQw tags; the next step is due
//     (quadwords pushed + tags read) * kEeCyclesPerQw later, or
//     kDmaStallPoll later if the sink accepted fewer than offered (the rest
//     is retried from the unchanged MADR/QWC).
//   * The step after the last data finishes the transfer (STR clears, CIS
//     sets), so a normal transfer of N quadwords started at t completes at
//     t + kEeCyclesPerQw + N * kEeCyclesPerQw (N <= kDmaChunkQw).
//   * A normal-mode start with QWC = 0 completes at once (TODO(verify)).
//   * Chain mode started with QWC > 0 first sends QWC quadwords from MADR,
//     treating CHCR bits 31..16 as the last tag read (ps2tek): its ID
//     (REFE/END) or IRQ+TIE decides whether the transfer ends after it.
//   * D_CTRL.DMAE is not gated on (no code path sets it yet; TODO(verify)).
//   * Guest addresses: MADR/TADR/tag ADDR bit 31 selects the 16 KB
//     scratchpad (offset = bits 13..4, TODO(verify) wrap), as does a
//     0x70000000-0x70003FFF address; otherwise EE RAM (kseg/0x3.. mirrors
//     via ee_ram_offset). Anything else is counted (Cat::unmapped) and ends
//     the transfer (STR clears, CIS sets so the guest does not hang).

namespace {

constexpr u32 kSprDmaBase = 0x70000000u;

/// Resolves the quadword at a DMAC address (MADR/TADR/tag ADDR semantics).
u8* dma_qw_ptr(EeMemory& m, u32 addr) {
    if (addr & dmac::ADDR_SPR) return m.spr + (addr & (EeMemory::kSprSize - 16u));
    if ((addr & ~(EeMemory::kSprSize - 1u)) == kSprDmaBase) return m.spr + (addr & (EeMemory::kSprSize - 16u));
    u32 off = 0;
    if (!ee_ram_offset(addr & ~0xFu, 16, off)) return nullptr;
    return m.ram + off;
}

bool mfifo_drain(u32 ctrl, unsigned ch) {
    const u32 mfd = (ctrl & dmac::ctrl::MFD_MASK) >> dmac::ctrl::MFD_SHIFT;
    return (mfd == dmac::ctrl::MFD_VIF1 && ch == dmac::CH_VIF1) || (mfd == dmac::ctrl::MFD_GIF && ch == dmac::CH_GIF);
}

bool stall_drain(u32 ctrl, unsigned ch) {
    const u32 std_ = (ctrl & dmac::ctrl::STD_MASK) >> dmac::ctrl::STD_SHIFT;
    return (std_ == dmac::ctrl::STD_VIF1 && ch == dmac::CH_VIF1) || (std_ == dmac::ctrl::STD_GIF && ch == dmac::CH_GIF);
}

}  // namespace

void EeDmac::src_start(unsigned ch) {
    Channel& c = ch_[ch];
    Engine& e = eng_[ch];
    if (sched_ && e.pending) sched_->cancel(e.ev);
    e = Engine{};
    if (!sink_[ch]) {
        STUB("ee.dmac", "channel transfer with no device attached");
        src_finish(ch);
        return;
    }
    const u32 mod = c.chcr & dmac::chcr::MOD_MASK;
    if (mfifo_drain(ctrl_, ch)) {
        STUB("ee.dmac", "MFIFO drain transfer (D_CTRL.MFD)");
        src_finish(ch);
        return;
    }
    if (mod != dmac::chcr::MOD_NORMAL && mod != dmac::chcr::MOD_CHAIN) {
        STUB("ee.dmac", "interleave-mode transfer");
        src_finish(ch);
        return;
    }
    if (ch == dmac::CH_VIF1 && (c.chcr & dmac::chcr::DIR) == 0) {
        STUB("ee.dmac", "VIF1 to-memory transfer (CHCR.DIR = 0)");
        src_finish(ch);
        return;
    }
    if (stall_drain(ctrl_, ch)) STUB("ee.dmac", "stall control (D_CTRL.STD) ignored: drain never waits");
    const u32 qwc = c.qwc & dmac::QWC_MASK;
    if (mod == dmac::chcr::MOD_NORMAL) {
        if (qwc == 0) {  // TODO(verify): hardware behaviour of a QWC=0 normal transfer
            src_finish(ch);
            return;
        }
        e.in_tag = true;
        e.end_after = true;
    } else if (qwc > 0) {
        // ps2tek: CHCR.TAG is taken as the last DMAtag read; its data is
        // MADR/QWC and the chain continues from TADR afterwards.
        const u32 id = (c.chcr >> 28) & 7u;
        const bool irq = (c.chcr & 0x80000000u) != 0;
        e.in_tag = true;
        e.end_after = id == dmatag::id::REFE || id == dmatag::id::END || (irq && (c.chcr & dmac::chcr::TIE));
    }
    e.pending = true;
    e.ev = sched_->schedule_in(EventKind::DmaStep, kEeCyclesPerQw, ch);
    LOG(dma, "ch%u start: CHCR %08x MADR %08x QWC %04x TADR %08x", ch, c.chcr, c.madr, qwc, c.tadr);
}

void EeDmac::src_step(unsigned ch, Cycles now) {
    Channel& c = ch_[ch];
    Engine& e = eng_[ch];
    e.pending = false;
    e.ev = EventId{};
    DmaSink* sink = sink_[ch];
    if (!dmac::chcr_str(c.chcr) || !sink) return;
    if (!e.in_tag && e.end_after) {
        src_finish(ch);
        return;
    }
    const bool chain = (c.chcr & dmac::chcr::MOD_MASK) == dmac::chcr::MOD_CHAIN;
    size_t moved = 0, tags = 0;
    bool stalled = false;
    u128 buf[kDmaChunkQw];

    auto fail = [&](u32 addr, const char* what) {
        LOG_ONCE(dma, "ch%u: %s address %08x out of range: transfer ended", ch, what, addr);
        g_counters.bump(Cat::unmapped, addr, "ee dmac source address out of range");
        src_finish(ch);
    };

    while (true) {
        if (e.in_tag) {
            u32 qwc = c.qwc & dmac::QWC_MASK;
            while (qwc > 0 && moved < kDmaChunkQw) {
                const size_t want = std::min<size_t>(qwc, kDmaChunkQw - moved);
                size_t n = 0;
                bool bad = false;
                for (; n < want; ++n) {
                    const u8* p = dma_qw_ptr(ee_, c.madr + static_cast<u32>(n) * 16u);
                    if (!p) {
                        bad = true;
                        break;
                    }
                    std::memcpy(&buf[n], p, 16);
                }
                if (n == 0) {
                    fail(c.madr, "MADR");
                    return;
                }
                const size_t acc = std::min(sink->push(std::span<const u128>(buf, n)), n);
                c.madr += static_cast<u32>(acc) * 16u;
                qwc -= static_cast<u32>(acc);
                c.qwc = qwc;
                moved += acc;
                if (acc < n) {
                    stalled = true;
                    break;
                }
                if (bad) {
                    fail(c.madr, "MADR");
                    return;
                }
            }
            if (stalled || qwc > 0) break;  // stalled, or this step's chunk is used up
            e.in_tag = false;
            if (e.end_after || !chain) {
                e.end_after = true;
                break;  // the next step finishes the transfer
            }
            continue;
        }
        if (!chain) {  // cannot happen (normal mode always has in_tag/end_after); be safe
            e.end_after = true;
            break;
        }
        if (tags >= kDmaChunkQw || moved >= kDmaChunkQw) break;
        // Source chain: read the tag at TADR.
        const u8* tp = dma_qw_ptr(ee_, c.tadr);
        if (!tp) {
            fail(c.tadr, "TADR");
            return;
        }
        u128 tag;
        std::memcpy(&tag, tp, 16);
        if ((c.chcr & dmac::chcr::TTE) && !e.tte_sent) {
            u128 t{};
            t.d[1] = tag.d[1];  // {0, tag bits 127..64} (DECISIONS #46)
            if (sink->push(std::span<const u128>(&t, 1)) == 0) {
                stalled = true;
                break;
            }
            e.tte_sent = true;
            ++moved;
        }
        ++tags;
        e.tte_sent = false;
        const u64 lo = tag.d[0];
        const u32 id = dmatag::tag_id(lo);
        const u32 qwc = dmatag::qwc(lo);
        const u32 addr = dmatag::addr(lo) | (dmatag::spr(lo) ? dmac::ADDR_SPR : 0u);
        u32 asp = dmac::chcr_asp(c.chcr);
        bool end = false;
        switch (id) {
            case dmatag::id::REFE:
                c.madr = addr;
                c.tadr += 16u;
                end = true;
                break;
            case dmatag::id::CNT:
                c.madr = c.tadr + 16u;
                c.tadr = c.madr + qwc * 16u;
                break;
            case dmatag::id::NEXT:
                c.madr = c.tadr + 16u;
                c.tadr = addr;
                break;
            case dmatag::id::REF:
            case dmatag::id::REFS:  // stall control not modelled: same as REF
                c.madr = addr;
                c.tadr += 16u;
                break;
            case dmatag::id::CALL:
                c.madr = c.tadr + 16u;
                if (asp == 0)
                    c.asr0 = c.madr + qwc * 16u;
                else if (asp == 1)
                    c.asr1 = c.madr + qwc * 16u;
                else {
                    // ASP already 2: a third nested CALL. TODO(verify) hardware.
                    fail(c.tadr, "CALL with ASP=2 at TADR");
                    return;
                }
                ++asp;
                c.tadr = addr;
                break;
            case dmatag::id::RET:
                c.madr = c.tadr + 16u;
                if (asp == 2) {
                    c.tadr = c.asr1;
                    asp = 1;
                } else if (asp == 1) {
                    c.tadr = c.asr0;
                    asp = 0;
                } else {
                    end = true;
                }
                break;
            default:  // END
                c.madr = c.tadr + 16u;
                end = true;
                break;
        }
        c.chcr = (c.chcr & 0x0000FFFFu & ~dmac::chcr::ASP_MASK) | (static_cast<u32>(lo) & dmac::chcr::TAG_MASK) |
                 (asp << dmac::chcr::ASP_SHIFT);
        c.qwc = qwc;
        if (dmatag::irq(lo) && (c.chcr & dmac::chcr::TIE)) end = true;
        e.in_tag = true;
        e.end_after = end;
    }

    const Cycles delay =
        stalled ? kDmaStallPoll : static_cast<Cycles>(std::max<size_t>(moved + tags, 1)) * kEeCyclesPerQw;
    e.pending = true;
    e.ev = sched_->schedule(EventKind::DmaStep, now + delay, ch);
}

void EeDmac::src_finish(unsigned ch) {
    Engine& e = eng_[ch];
    if (sched_ && e.pending) sched_->cancel(e.ev);
    e = Engine{};
    ch_[ch].chcr &= ~dmac::chcr::STR;
    LOG(dma, "ch%u done: MADR %08x TADR %08x", ch, ch_[ch].madr, ch_[ch].tadr);
    set_cis(ch);
}

// --- MMIO ------------------------------------------------------------------------

u32 EeDmac::read_channel(unsigned ch, u32 off) const {
    if (off & 0xCu) return 0;  // padding within a 32-bit register's 16-byte slot
    const Channel& c = ch_[ch];
    switch (off & ~0xFu) {
        case dmac::CHCR: return c.chcr;
        case dmac::MADR: return c.madr;
        case dmac::QWC: return c.qwc;
        case dmac::TADR: return c.tadr;
        case dmac::ASR0: return c.asr0;
        case dmac::ASR1: return c.asr1;
        case dmac::SADR: return c.sadr;
        default: return IoDevice::unimpl_read(dmac::channel_base(ch) + off);
    }
}

void EeDmac::write_channel(unsigned ch, u32 off, u32 v) {
    if (off & 0xCu) return;  // padding: ignored, not counted
    Channel& c = ch_[ch];
    switch (off & ~0xFu) {
        case dmac::CHCR: {
            const bool was_str = dmac::chcr_str(c.chcr);
            c.chcr = v;
            const bool str = dmac::chcr_str(v);
            if (ch == kChSif0) {
                if (str)
                    sif0_kick();
                else if (was_str)
                    sif0_stop();  // guest cleared STR directly: equivalent to SifStopDma
            } else if (str && !was_str) {
                src_start(ch);
            } else if (!str && was_str) {
                // Guest stopped a running channel: cancel the pending step,
                // keep MADR/QWC/TADR (a later STR=1 resumes from them).
                Engine& e = eng_[ch];
                if (sched_ && e.pending) sched_->cancel(e.ev);
                e = Engine{};
            }
            return;
        }
        case dmac::MADR: c.madr = v; return;
        case dmac::QWC: c.qwc = v; return;
        case dmac::TADR: c.tadr = v; return;
        case dmac::ASR0: c.asr0 = v; return;
        case dmac::ASR1: c.asr1 = v; return;
        case dmac::SADR: c.sadr = v; return;
        default: IoDevice::unimpl_write(dmac::channel_base(ch) + off, v); return;
    }
}

u32 EeDmac::read_ctrl(u32 off) const {
    if (off & 0xCu) return 0;
    switch (off & ~0xFu) {
        case dmac::D_CTRL & 0xFFu: return ctrl_;
        case dmac::D_STAT & 0xFFu: return stat_;
        case dmac::D_PCR & 0xFFu: return pcr_;
        case dmac::D_SQWC & 0xFFu: return sqwc_;
        case dmac::D_RBSR & 0xFFu: return rbsr_;
        case dmac::D_RBOR & 0xFFu: return rbor_;
        case dmac::D_STADR & 0xFFu: return stadr_;
        default: return IoDevice::unimpl_read(kCtrlBlockBase + off);
    }
}

void EeDmac::write_ctrl(u32 off, u32 v) {
    if (off & 0xCu) return;
    switch (off & ~0xFu) {
        case dmac::D_CTRL & 0xFFu: ctrl_ = v; return;
        case dmac::D_STAT & 0xFFu: {
            using namespace dmac::stat;
            const u32 clear = v & W1C_MASK;      // CIS + SIS/MEIS/BEIS: write 1 clears
            const u32 toggle = v & TOGGLE_MASK;  // CIM + SIM/MEIM: write 1 toggles
            stat_ = (stat_ & ~clear) ^ toggle;
            recompute();
            return;
        }
        case dmac::D_PCR & 0xFFu:
            pcr_ = v;
            push_cpcond();
            return;
        case dmac::D_SQWC & 0xFFu: sqwc_ = v; return;
        case dmac::D_RBSR & 0xFFu: rbsr_ = v; return;
        case dmac::D_RBOR & 0xFFu: rbor_ = v; return;
        case dmac::D_STADR & 0xFFu: stadr_ = v; return;
        default: IoDevice::unimpl_write(kCtrlBlockBase + off, v); return;
    }
}

u32 EeDmac::read32(u32 addr) {
    for (unsigned ch = 0; ch < kChannels; ++ch)
        if ((addr & ~0xFFu) == dmac::channel_base(ch)) return read_channel(ch, addr & 0xFFu);
    if ((addr & ~0xFFu) == kCtrlBlockBase) return read_ctrl(addr & 0xFFu);
    if ((addr & ~0xFFu) == kEnableBlockBase) {
        // D_ENABLER (read) and D_ENABLEW (write) share one stored value at
        // M3 scope ("every register stores and reads back"); TODO(verify)
        // whether D_ENABLEW should read back at all on real hardware.
        if ((addr & ~0xFu) == dmac::D_ENABLER || (addr & ~0xFu) == dmac::D_ENABLEW) return enable_;
        return IoDevice::unimpl_read(addr);
    }
    return IoDevice::unimpl_read(addr);
}

void EeDmac::write32(u32 addr, u32 value) {
    for (unsigned ch = 0; ch < kChannels; ++ch)
        if ((addr & ~0xFFu) == dmac::channel_base(ch)) {
            write_channel(ch, addr & 0xFFu, value);
            return;
        }
    if ((addr & ~0xFFu) == kCtrlBlockBase) {
        write_ctrl(addr & 0xFFu, value);
        return;
    }
    if ((addr & ~0xFFu) == kEnableBlockBase) {
        if ((addr & ~0xFu) == dmac::D_ENABLER || (addr & ~0xFu) == dmac::D_ENABLEW) {
            enable_ = value;
            return;
        }
        IoDevice::unimpl_write(addr, value);
        return;
    }
    IoDevice::unimpl_write(addr, value);
}

// --- ch5: SIF0 dest-chain engine ---------------------------------------------

void EeDmac::on_step(void* self, u64 param, Cycles now) {
    EeDmac* d = static_cast<EeDmac*>(self);
    if (param == kChSif0)
        d->step_sif0(now);
    else if (param < kChannels)
        d->src_step(static_cast<unsigned>(param), now);
}

void EeDmac::step_sif0(Cycles) {
    step_pending_ = false;
    step_ev_ = EventId{};
    ::ps2::sif::Transfer t;
    if (!sif_.sif0_front(t)) return;  // raced away (stopped/popped since the kick)
    Channel& c = ch_[kChSif0];
    u32 src_off = 0, dst_off = 0;
    if (iop_ram_offset(t.src, t.bytes, src_off) && ee_ram_offset(t.dest, t.bytes, dst_off)) {
        std::memcpy(ee_.ram + dst_off, iop_.ram + src_off, t.bytes);
    } else {
        LOG_ONCE(dma, "SIF0 (ch5) transfer out of range (src %08x dest %08x bytes %u): dropped", t.src, t.dest,
                  t.bytes);
        g_counters.bump(Cat::unmapped, t.dest, "sif0 dma dest out of range");
    }
    c.madr = (t.dest + t.bytes) & dmac::ADDR_MASK;  // TODO(verify): exact post-transfer MADR/SPR bit
    c.qwc = 0;
    sif_.sif0_pop();
    const bool irq_tag = (t.attr & ::ps2::sif::kAttrIntO) != 0;
    const bool tie = (c.chcr & dmac::chcr::TIE) != 0;
    if (irq_tag && tie) {
        // The EE tag's IRQ bit with CHCR.TIE set: stop ch5 and raise CIS5.
        // The kernel's DMAC dispatcher (hle_calls.cpp on_interrupt) acks it
        // and runs the channel's handler chain, which re-arms with
        // isceSifSetDChain to continue.
        c.chcr &= ~dmac::chcr::STR;
        set_cis(kChSif0);
        LOG(dma, "ch5: IRQ tag consumed, STR cleared, CIS5 set");
    } else {
        sif0_kick();  // keep draining the queue
    }
}

// --- save state ----------------------------------------------------------------

void EeDmac::serialize(Stream& s) {
    if (!s.section_begin("DMAC", 3)) return;
    for (Engine& e : eng_) {
        u8 f = static_cast<u8>((e.pending ? 1 : 0) | (e.in_tag ? 2 : 0) | (e.end_after ? 4 : 0) | (e.tte_sent ? 8 : 0));
        s.value(f);
        s.value(e.ev.slot);
        s.value(e.ev.gen);
        if (s.loading()) {
            e.pending = (f & 1) != 0;
            e.in_tag = (f & 2) != 0;
            e.end_after = (f & 4) != 0;
            e.tte_sent = (f & 8) != 0;
        }
    }
    for (auto& c : ch_) {
        s.value(c.chcr);
        s.value(c.madr);
        s.value(c.qwc);
        s.value(c.tadr);
        s.value(c.asr0);
        s.value(c.asr1);
        s.value(c.sadr);
    }
    s.value(ctrl_);
    s.value(stat_);
    s.value(pcr_);
    s.value(sqwc_);
    s.value(rbsr_);
    s.value(rbor_);
    s.value(stadr_);
    s.value(enable_);
    u8 pending = step_pending_ ? 1 : 0;
    s.value(pending);
    s.value(step_ev_.slot);
    s.value(step_ev_.gen);
    if (s.loading()) step_pending_ = pending != 0;
    s.section_end();
}

}  // namespace ps2::ee
