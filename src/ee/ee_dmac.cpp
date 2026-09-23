// EE DMAC (lane S): the register file for all 10 channels + control regs +
// D_ENABLER/W (M3 scope: every register stores and reads back), D_STAT
// CIS/CIM semantics and the INT1 level, and the ch5 (SIF0, IOP -> EE)
// dest-chain engine fed by sif::Sif. Every other channel's STR write
// completes at once (M4 owns real GIF/VIF/SPR transfers).
#include "ee/ee_dmac.h"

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

// Step 0 placeholders: lane D replaces these with the source engine.
void EeDmac::src_start(unsigned ch) {
    STUB("ee.dmac", "channel transfer (M4 owns real transfers)");
    ch_[ch].chcr &= ~dmac::chcr::STR;
    set_cis(ch);
}
void EeDmac::src_step(unsigned, Cycles) {}
void EeDmac::src_finish(unsigned) {}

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
