#include "ee/ee_timers.h"

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_intc.h"
#include "ee/ee_regs.h"

namespace ps2::ee {

namespace {

using namespace timer::mode;

constexpr EventKind timer_kind(unsigned n) {
    return static_cast<EventKind>(static_cast<u16>(EventKind::EeTimer0) + static_cast<u16>(n & 3u));
}

/// EE cycles per tick for CLKS 0..2 (BUSCLK = EE/2, BUSCLK/16, BUSCLK/256).
constexpr Cycles kBusTick[3] = {2, 32, 512};

constexpr u32 gatm(u32 mode) { return (mode & GATM_MASK) >> GATM_SHIFT; }

}  // namespace

EeTimers::EeTimers(Scheduler& sched, Intc& intc, const Cycles* now, const VideoTiming& vt)
    : sched_(&sched), intc_(intc), now_(now), vt_(vt) {}

void EeTimers::bind(Scheduler& sched) {
    sched_ = &sched;
    for (unsigned n = 0; n < 4; ++n) sched.bind(timer_kind(n), this, &EeTimers::on_event);
}

void EeTimers::reset() {
    for (unsigned n = 0; n < 4; ++n) {
        sched_->cancel_all(timer_kind(n));
        t_[n] = Timer{};
    }
    vblank_active_ = false;
}

// ---------------------------------------------------------------- tick grid

s64 EeTimers::ticks_at(u32 clks, Cycles t) const {
    if (t < 0) return 0;
    if (clks < 3) return t / kBusTick[clks];
    // HBLANK: tick n (n >= 1) happens at line.nth(n) = floor(n*num/den).
    // The number of ticks at or before t is the largest n with
    // floor(n*num/den) <= t  <=>  n*num < (t+1)*den  <=>  n <= ((t+1)*den - 1) / num,
    // computed with the same split as Rational::nth so (t+1)*den never
    // overflows: T = q*num + r  ->  q*den + floor((r*den - 1) / num).
    const s64 num = vt_.line.num;
    const s64 den = vt_.line.den;
    const s64 T = t + 1;
    const s64 q = T / num;
    const s64 r = T % num;
    if (r == 0) return q * den - 1;
    return q * den + (r * den - 1) / num;
}

Cycles EeTimers::tick_time(u32 clks, s64 n) const {
    if (clks < 3) return n * kBusTick[clks];
    return vt_.line.nth(n);
}

// ------------------------------------------------------------- counter math

u32 EeTimers::count_at_tick(unsigned n, s64 k) const {
    const Timer& t = t_[n];
    if (t.paused) return t.base;
    if (k < t.epoch_ticks) k = t.epoch_ticks;  // slice skew: an event older than the last anchor
    const u64 elapsed = static_cast<u64>(k - t.epoch_ticks);
    return static_cast<u32>((static_cast<u64>(t.base) + elapsed) & 0xFFFFu);
}

u32 EeTimers::count_now(unsigned n) const {
    n &= 3u;
    return count_at_tick(n, now_ticks(n));
}

void EeTimers::anchor(unsigned n, s64 k, u32 count) {
    Timer& t = t_[n];
    t.base = count & 0xFFFFu;
    t.epoch_ticks = k;
}

void EeTimers::cancel_events(unsigned n) {
    Timer& t = t_[n];
    sched_->cancel(t.cmp_id);
    sched_->cancel(t.ovf_id);
    t.cmp_id = EventId{};
    t.ovf_id = EventId{};
}

void EeTimers::reschedule(unsigned n, s64 k) {
    Timer& t = t_[n];
    cancel_events(n);
    if (t.paused) return;
    if (k < t.epoch_ticks) k = t.epoch_ticks;
    const u32 c = count_at_tick(n, k);
    // Ticks until COUNT == COMP. Equal right now: waits a full wrap
    // (TODO(verify): whether hardware fires immediately on a COUNT write
    // that lands on COMP).
    u32 d_cmp = (t.comp - c) & 0xFFFFu;
    if (d_cmp == 0) d_cmp = 0x10000u;
    // Ticks until FFFF -> 0000.
    const u32 d_ovf = 0x10000u - c;
    t.next_cmp_tick = k + static_cast<s64>(d_cmp);
    t.next_ovf_tick = k + static_cast<s64>(d_ovf);
    const u32 ck = clks(n);
    t.cmp_id = sched_->schedule(timer_kind(n), tick_time(ck, t.next_cmp_tick), n | (kEvCompare << 8));
    t.ovf_id = sched_->schedule(timer_kind(n), tick_time(ck, t.next_ovf_tick), n | (kEvOverflow << 8));
}

// ------------------------------------------------------------------- events

void EeTimers::on_event(void* self, u64 param, Cycles now) {
    (void)now;  // never used: the stored tick index is the event's time
    EeTimers* self_t = static_cast<EeTimers*>(self);
    self_t->handle_event(static_cast<unsigned>(param & 3u), static_cast<u32>((param >> 8) & 0xFFu));
}

void EeTimers::handle_event(unsigned n, u32 kind) {
    Timer& t = t_[n];
    if (t.paused) return;  // cannot happen (pausing cancels), defensive
    const s64 k = kind == kEvOverflow ? t.next_ovf_tick : t.next_cmp_tick;
    // Both events are cancelled and re-derived below, so when the compare
    // and the overflow land on the same tick (COMP == 0) they are handled
    // together here and the second event never fires.
    const bool ovf = kind == kEvOverflow || t.next_ovf_tick == k;
    const bool cmp = kind == kEvCompare || t.next_cmp_tick == k;
    if (ovf) {
        const bool edge = !(t.mode & OVFF);
        t.mode |= OVFF;
        anchor(n, k, 0);  // FFFF -> 0000
        LOG(timer, "T%u overflow at tick %lld (edge %d, irq %d)", n, static_cast<long long>(k), edge ? 1 : 0,
            (edge && (t.mode & OVFE)) ? 1 : 0);
        if (edge && (t.mode & OVFE)) intc_.raise(intc::TIMER0 + n);
    }
    if (cmp) {
        const bool edge = !(t.mode & EQUF);
        t.mode |= EQUF;
        LOG(timer, "T%u compare %04x at tick %lld (edge %d, irq %d, zret %d)", n, t.comp, static_cast<long long>(k),
            edge ? 1 : 0, (edge && (t.mode & CMPE)) ? 1 : 0, (t.mode & ZRET) ? 1 : 0);
        if (edge && (t.mode & CMPE)) intc_.raise(intc::TIMER0 + n);
        if (t.mode & ZRET) anchor(n, k, 0);
    }
    reschedule(n, k);
}

// --------------------------------------------------------------------- gate

void EeTimers::refresh_gate_hold(unsigned n) {
    Timer& t = t_[n];
    t.gate_hold = false;
    if (!(t.mode & GATE)) return;
    if (!(t.mode & GATS)) {
        // HBLANK gating would need a 15.7 kHz event stream; counts ungated.
        STUB("ee.timer", "HBLANK gate");
        return;
    }
    if (gatm(t.mode) == 0 && vblank_active_) t.gate_hold = true;
}

void EeTimers::on_vblank(bool rising, Cycles at) {
    vblank_active_ = rising;
    for (unsigned n = 0; n < 4; ++n) {
        Timer& t = t_[n];
        if (!(t.mode & GATE) || !(t.mode & GATS)) continue;
        const s64 k = ticks_at(clks(n), at);
        switch (gatm(t.mode)) {
            case 0:
                // Count only while the gate is inactive: freeze on the rising
                // edge, resume from the frozen value on the falling edge.
                if (rising) {
                    const u32 c = count_at_tick(n, k);
                    anchor(n, k, c);
                    t.gate_hold = true;
                    t.paused = true;
                    cancel_events(n);
                } else {
                    t.gate_hold = false;
                    t.paused = !(t.mode & CUE);
                    anchor(n, k, t.base);
                    reschedule(n, k);
                }
                break;
            case 1:
                if (rising) {
                    anchor(n, k, 0);
                    reschedule(n, k);
                }
                break;
            case 2:
                if (!rising) {
                    anchor(n, k, 0);
                    reschedule(n, k);
                }
                break;
            default:  // 3: both edges
                anchor(n, k, 0);
                reschedule(n, k);
                break;
        }
    }
}

// ---------------------------------------------------------------- registers

void EeTimers::write_mode(unsigned n, u32 v) {
    Timer& t = t_[n];
    const u32 c = count_now(n);  // on the old clock, before anything changes
    const u32 old_flags = t.mode & W1C_FLAGS;
    // Bits 9..0 are plain; EQUF/OVFF are write-1-to-clear. A MODE write does
    // not reset COUNT (TODO(verify)).
    t.mode = (v & 0x3FFu) | (old_flags & ~(v & W1C_FLAGS));
    refresh_gate_hold(n);
    t.paused = !(t.mode & CUE) || t.gate_hold;
    const s64 k = now_ticks(n);  // on the new clock
    anchor(n, k, c);
    reschedule(n, k);
    LOG(timer, "T%u MODE <- %04x (clks %u cue %d gate %d gats %d gatm %u zret %d cmpe %d ovfe %d) count %04x", n,
        t.mode, t.mode & CLKS_MASK, (t.mode & CUE) ? 1 : 0, (t.mode & GATE) ? 1 : 0, (t.mode & GATS) ? 1 : 0,
        gatm(t.mode), (t.mode & ZRET) ? 1 : 0, (t.mode & CMPE) ? 1 : 0, (t.mode & OVFE) ? 1 : 0, c);
}

u32 EeTimers::read32(u32 addr) {
    const u32 off = (addr - timer::BASE) & 0x1FFFu;
    const unsigned n = (off / timer::STRIDE) & 3u;
    const u32 reg = off % timer::STRIDE;
    if (reg & 0xCu) return 0;  // the +4/+8/+C words of a 32-bit register
    switch (reg & ~0xFu) {
        case timer::COUNT: return count_now(n);
        case timer::MODE: return t_[n].mode;
        case timer::COMP: return t_[n].comp;
        case timer::HOLD:
            if (n < 2) {
                STUB("ee.timer", "HOLD (SBUS latch)");
                return t_[n].hold;
            }
            return unimpl_read(addr);
        default: return unimpl_read(addr);
    }
}

void EeTimers::write32(u32 addr, u32 v) {
    const u32 off = (addr - timer::BASE) & 0x1FFFu;
    const unsigned n = (off / timer::STRIDE) & 3u;
    const u32 reg = off % timer::STRIDE;
    if (reg & 0xCu) return;
    Timer& t = t_[n];
    switch (reg & ~0xFu) {
        case timer::COUNT: {
            const s64 k = now_ticks(n);
            anchor(n, k, v & 0xFFFFu);
            reschedule(n, k);
            LOG(timer, "T%u COUNT <- %04x", n, v & 0xFFFFu);
            return;
        }
        case timer::MODE:
            write_mode(n, v);
            return;
        case timer::COMP:
            t.comp = v & 0xFFFFu;
            reschedule(n, now_ticks(n));
            LOG(timer, "T%u COMP <- %04x", n, t.comp);
            return;
        case timer::HOLD:
            if (n < 2) {
                t.hold = v & 0xFFFFu;
                STUB("ee.timer", "HOLD (SBUS latch)");
                return;
            }
            unimpl_write(addr, v);
            return;
        default:
            unimpl_write(addr, v);
            return;
    }
}

// ---------------------------------------------------------------- savestate

void EeTimers::serialize(Stream& s) {
    if (!s.section_begin("ETMR", 1)) return;
    for (Timer& t : t_) {
        s.value(t.mode);
        s.value(t.comp);
        s.value(t.hold);
        s.value(t.base);
        s.value(t.epoch_ticks);
        u8 paused = t.paused ? 1 : 0;
        u8 gate_hold = t.gate_hold ? 1 : 0;
        s.value(paused);
        s.value(gate_hold);
        s.value(t.next_cmp_tick);
        s.value(t.next_ovf_tick);
        s.value(t.cmp_id.slot);
        s.value(t.cmp_id.gen);
        s.value(t.ovf_id.slot);
        s.value(t.ovf_id.gen);
        if (s.loading()) {
            t.paused = paused != 0;
            t.gate_hold = gate_hold != 0;
        }
    }
    u8 vblank_active = vblank_active_ ? 1 : 0;
    s.value(vblank_active);
    if (s.loading()) vblank_active_ = vblank_active != 0;
    s.section_end();
}

}  // namespace ps2::ee
