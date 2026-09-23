// EE timers T0..T3 (0x10000000 + n*0x800): lazy 16-bit counters on integer
// tick grids with origin 0, so a COUNT read never steps a counter - it is
// computed from (base, epoch tick, ticks elapsed) and the scheduler carries
// exactly two events per running timer (next compare, next overflow).
//
// Tick grids: CLKS 0/1/2 = 2 / 32 / 512 EE cycles (BUSCLK = EE/2, /16,
// /256); CLKS 3 = HBLANK, tick n at line.nth(n) of the region's VideoTiming.
// count_now(t) = (base + ticks_at(t) - epoch_ticks) & 0xFFFF unless paused.
//
// Sources: ps2tek "EE Timers"; ps2sdk ee/kernel/include/timer.h.
// Stubs (STUB-counted, protocol-honest): HBLANK gating (GATS = 0) counts
// ungated; HOLD (T0/T1) is stored but never latched (needs the SBUS
// interrupt, M3).
#pragma once
#include "common/scheduler.h"
#include "common/types.h"
#include "ee/io_device.h"
#include "ee/video_timing.h"

namespace ps2 {
class Stream;
}

namespace ps2::ee {

class Intc;

class EeTimers final : public IoDevice {
public:
    EeTimers(Scheduler& sched, Intc& intc, const Cycles* now, const VideoTiming& vt);

    /// Binds EventKind::EeTimer0..3 to this (call after the scheduler is
    /// (re)created; also repoints the scheduler used for scheduling).
    void bind(Scheduler& sched);
    void reset();

    u32 count_now(unsigned n) const;
    u32 mode(unsigned n) const { return t_[n & 3].mode; }
    u32 comp(unsigned n) const { return t_[n & 3].comp; }
    u32 hold(unsigned n) const { return t_[n & 3].hold; }
    bool paused(unsigned n) const { return t_[n & 3].paused; }

    /// Gate input from VblankSource: `rising` = vblank start, `at` = the
    /// event's own time (never the dispatch `now`).
    void on_vblank(bool rising, Cycles at);

    u32 read32(u32 addr) override;
    void write32(u32 addr, u32 v) override;
    const char* name() const override { return "ee.timer"; }

    void serialize(Stream& s);  ///< "ETMR" v1 (includes the EventIds of scheduled events)

    // Tick-grid helpers, public so tests can check the grid invariants.
    /// Number of ticks of clock `clks` (0..3) that occurred at or before t (t >= 0).
    s64 ticks_at(u32 clks, Cycles t) const;
    /// Time of tick n (n >= 0) of clock `clks`.
    Cycles tick_time(u32 clks, s64 n) const;

private:
    enum : u32 { kEvCompare = 0, kEvOverflow = 1 };

    struct Timer {
        u32 mode = 0;
        u32 comp = 0;
        u32 hold = 0;
        u32 base = 0;          ///< count at epoch_ticks (or the frozen value while paused)
        s64 epoch_ticks = 0;   ///< tick index of the last re-anchor
        bool paused = true;    ///< !CUE || gate_hold
        bool gate_hold = false;
        s64 next_cmp_tick = 0;
        s64 next_ovf_tick = 0;
        EventId cmp_id{};
        EventId ovf_id{};
    };

    static void on_event(void* self, u64 param, Cycles now);
    void handle_event(unsigned n, u32 kind);

    u32 clks(unsigned n) const { return t_[n].mode & 3u; }
    u32 count_at_tick(unsigned n, s64 k) const;
    /// Re-anchors timer n at tick k with count value `count`.
    void anchor(unsigned n, s64 k, u32 count);
    void cancel_events(unsigned n);
    /// Cancels and, if running, reschedules both events of timer n from tick k.
    void reschedule(unsigned n, s64 k);
    s64 now_ticks(unsigned n) const { return ticks_at(clks(n), *now_); }
    void write_mode(unsigned n, u32 v);
    void refresh_gate_hold(unsigned n);

    Scheduler* sched_;
    Intc& intc_;
    const Cycles* now_;
    VideoTiming vt_;
    Timer t_[4];
    bool vblank_active_ = false;
};

}  // namespace ps2::ee
