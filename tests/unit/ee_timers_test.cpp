#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <vector>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "common/scheduler.h"
#include "ee/ee_intc.h"
#include "ee/ee_regs.h"
#include "ee/ee_timers.h"
#include "ee/video_timing.h"

using namespace ps2;
using namespace ps2::ee;
using namespace ps2::ee::timer::mode;

namespace {

struct IrqRec {
    bool level = false;
    int rises = 0;
    std::vector<Cycles> rise_at;
    const Cycles* clock = nullptr;
};

void irq_fn(void* self, bool level) {
    IrqRec* r = static_cast<IrqRec*>(self);
    if (level && !r->level) {
        ++r->rises;
        r->rise_at.push_back(r->clock ? *r->clock : -1);
    }
    r->level = level;
}

/// Scheduler + a clock variable + INTC (with every timer line unmasked so
/// INT0 rises follow TIMERn) + the timers, bound and reset.
struct Fix {
    Scheduler sched;
    Cycles clock = 0;
    IrqRec rec;
    Intc intc;
    VideoTiming vt;
    EeTimers timers;

    explicit Fix(Region r = Region::Ntsc)
        : intc(IrqLine{&rec, &irq_fn}), vt(VideoTiming::of(r)), timers(sched, intc, &clock, vt) {
        rec.clock = &clock;
        intc.reset();
        for (unsigned n = 0; n < 4; ++n) intc.enable(intc::TIMER0 + n);
        timers.bind(sched);
        timers.reset();
    }

    /// Time only moves through here so the clock variable equals sched.now()
    /// at every point a device could look at it.
    void advance(Cycles t) {
        clock = t;
        sched.advance_to(t);
    }
    void run(Cycles delta) { advance(clock + delta); }

    u32 count(unsigned n = 0) { return timers.read32(timer::base(n) + timer::COUNT); }
    u32 mode(unsigned n = 0) { return timers.read32(timer::base(n) + timer::MODE); }
    void set_mode(u32 v, unsigned n = 0) { timers.write32(timer::base(n) + timer::MODE, v); }
    void set_count(u32 v, unsigned n = 0) { timers.write32(timer::base(n) + timer::COUNT, v); }
    void set_comp(u32 v, unsigned n = 0) { timers.write32(timer::base(n) + timer::COMP, v); }
    bool irq_pending(unsigned n = 0) { return intc.pending(intc::TIMER0 + n); }
    void ack(unsigned n = 0) { intc.ack(intc::TIMER0 + n); }
};

}  // namespace

TEST_CASE("EE timers: BUSCLK ticks every 2 EE cycles") {
    Fix f;
    CHECK(f.count() == 0);
    f.set_mode(CUE);
    f.run(200);
    CHECK(f.count() == 100);
    f.run(1);
    CHECK(f.count() == 100);
    f.run(1);
    CHECK(f.count() == 101);
    CHECK(f.timers.count_now(0) == 101);
    CHECK(f.timers.mode(0) == CUE);
}

TEST_CASE("EE timers: BUSCLK/16 and BUSCLK/256") {
    Fix f;
    f.set_mode(CUE | CLKS_BUSCLK_DIV16, 1);
    f.set_mode(CUE | CLKS_BUSCLK_DIV256, 2);
    f.run(32 * 50);
    CHECK(f.count(1) == 50);
    CHECK(f.count(2) == 3);  // 1600 / 512
    f.run(512 * 10 - 1600);
    CHECK(f.count(2) == 10);
    CHECK(f.count(1) == 160);
    CHECK(f.count(0) == 0);  // T0 never enabled
    CHECK(f.count(3) == 0);
}

TEST_CASE("EE timers: HBLANK follows kNtscLine (count after N lines == N)") {
    Fix f;
    f.set_mode(CUE | CLKS_HBLANK);
    const s64 lines[] = {1, 2, 3, 100, 240, 262, 263, 1000, 15750, 15751};
    for (s64 n : lines) {
        f.advance(kNtscLine.nth(n) - 1);
        CHECK(f.count() == static_cast<u32>((n - 1) & 0xFFFF));
        f.advance(kNtscLine.nth(n));
        CHECK(f.count() == static_cast<u32>(n & 0xFFFF));
    }
}

TEST_CASE("EE timers: HBLANK follows kPalLine") {
    Fix f(Region::Pal);
    f.set_mode(CUE | CLKS_HBLANK);
    const s64 lines[] = {1, 2, 286, 312, 625, 626, 5000};
    for (s64 n : lines) {
        f.advance(kPalLine.nth(n) - 1);
        CHECK(f.count() == static_cast<u32>(n - 1));
        f.advance(kPalLine.nth(n));
        CHECK(f.count() == static_cast<u32>(n));
    }
}

TEST_CASE("EE timers: tick grid invariants hold for every clock, including far future") {
    Fix ntsc(Region::Ntsc);
    Fix pal(Region::Pal);
    const Cycles samples[] = {0, 1, 2, 3, 31, 32, 511, 512, 513, 18742, 18743, 18744, 4498391, 4920115,
                              (Cycles(1) << 40) + 12345, (Cycles(1) << 55) + 7};
    for (const Fix* f : {&ntsc, &pal}) {
        for (u32 clks = 0; clks < 4; ++clks) {
            for (Cycles t : samples) {
                const s64 k = f->timers.ticks_at(clks, t);
                CHECK(k >= 0);
                CHECK(f->timers.tick_time(clks, k) <= t);
                CHECK(f->timers.tick_time(clks, k + 1) > t);
            }
        }
    }
    // Exact spot checks on the NTSC line grid.
    CHECK(ntsc.timers.tick_time(3, 1) == 18743);
    CHECK(ntsc.timers.ticks_at(3, 18742) == 0);
    CHECK(ntsc.timers.ticks_at(3, 18743) == 1);
    CHECK(ntsc.timers.ticks_at(3, kNtscLine.num) == kNtscLine.den);
    CHECK(ntsc.timers.ticks_at(3, kNtscLine.num - 1) == kNtscLine.den - 1);
}

TEST_CASE("EE timers: compare sets EQUF and raises TIMERn exactly once at the exact cycle") {
    Fix f;
    f.set_comp(100);
    f.set_mode(CUE | CMPE);
    f.run(199);
    CHECK((f.mode() & EQUF) == 0);
    CHECK_FALSE(f.irq_pending());
    f.run(1);  // cycle 200 = tick 100
    CHECK((f.mode() & EQUF) != 0);
    CHECK(f.irq_pending());
    CHECK(f.count() == 100);
    REQUIRE(f.rec.rises == 1);
    CHECK(f.rec.rise_at[0] == 200);

    // Without ZRET the counter keeps going; the next compare is a full wrap
    // later and, with EQUF still set, raises nothing (edge-triggered).
    f.ack();
    f.run(2 * 0x10000);
    CHECK(f.count() == 100);
    CHECK_FALSE(f.irq_pending());
    CHECK(f.rec.rises == 1);

    // Clearing EQUF re-arms the edge.
    f.set_mode(f.mode() | EQUF);
    CHECK((f.mode() & EQUF) == 0);
    f.run(2 * 0x10000);
    CHECK((f.mode() & EQUF) != 0);
    CHECK(f.irq_pending());
    CHECK(f.rec.rises == 2);
    CHECK(f.rec.rise_at[1] == 200 + 4 * 0x10000);
}

TEST_CASE("EE timers: compare without CMPE sets the flag but raises nothing") {
    Fix f;
    f.set_comp(10);
    f.set_mode(CUE);
    f.run(20);
    CHECK((f.mode() & EQUF) != 0);
    CHECK_FALSE(f.irq_pending());
    CHECK(f.rec.rises == 0);
}

TEST_CASE("EE timers: ZRET clears the counter at COMP and re-fires every COMP ticks") {
    Fix f;
    f.set_comp(50);
    f.set_mode(CUE | CMPE | ZRET);
    f.run(99);
    CHECK(f.count() == 49);
    f.run(1);  // cycle 100 = tick 50
    CHECK(f.count() == 0);
    CHECK((f.mode() & EQUF) != 0);
    CHECK(f.irq_pending());
    f.run(50);
    CHECK(f.count() == 25);
    // Acknowledge + clear the flag: the next period raises again.
    f.ack();
    f.set_mode(f.mode() | EQUF);
    CHECK(f.count() == 25);  // a MODE write keeps the count
    f.run(50);               // cycle 200 = tick 100
    CHECK(f.count() == 0);
    CHECK(f.irq_pending());
    CHECK(f.rec.rises == 2);
    CHECK(f.rec.rise_at[1] == 200);
    // Never overflows while ZRET keeps it below COMP.
    f.run(100 * 0x10000);
    CHECK((f.mode() & OVFF) == 0);
    CHECK(f.count() == 0);
}

TEST_CASE("EE timers: overflow sets OVFF, wraps and raises with OVFE") {
    Fix f;
    f.set_count(0xFFF0);
    f.set_mode(CUE | OVFE);
    f.run(30);
    CHECK(f.count() == 0xFFFF);
    CHECK((f.mode() & OVFF) == 0);
    f.run(2);  // tick 16: FFFF -> 0000
    CHECK(f.count() == 0);
    CHECK((f.mode() & OVFF) != 0);
    CHECK(f.irq_pending());
    REQUIRE(f.rec.rises == 1);
    CHECK(f.rec.rise_at[0] == 32);
    f.run(2);
    CHECK(f.count() == 1);
    // Second wrap: flag still set, no new edge.
    f.ack();
    f.run(2 * 0x10000);
    CHECK(f.count() == 1);
    CHECK_FALSE(f.irq_pending());
    CHECK(f.rec.rises == 1);
}

TEST_CASE("EE timers: overflow without OVFE sets the flag only") {
    Fix f;
    f.set_count(0xFFFF);
    f.set_mode(CUE);
    f.run(2);
    CHECK((f.mode() & OVFF) != 0);
    CHECK(f.count() == 0);
    CHECK_FALSE(f.irq_pending());
}

TEST_CASE("EE timers: COMP == 0 fires compare and overflow on the same tick") {
    Fix f;
    f.set_count(0xFFFE);
    f.set_comp(0);
    f.set_mode(CUE | CMPE | OVFE);
    f.run(4);
    CHECK(f.count() == 0);
    CHECK((f.mode() & (EQUF | OVFF)) == (EQUF | OVFF));
    CHECK(f.irq_pending());
    // Exactly the two live events remain (next compare and next overflow).
    f.run(2);
    CHECK(f.count() == 1);
    CHECK(f.sched.live_count() == 2);
}

TEST_CASE("EE timers: EQUF/OVFF are write-1-to-clear, other MODE bits are plain") {
    Fix f;
    f.set_count(0xFFFF);
    f.set_comp(5);
    f.set_mode(CUE);
    f.run(20);  // overflow at tick 1, compare at tick 6
    REQUIRE((f.mode() & (EQUF | OVFF)) == (EQUF | OVFF));
    // Writing MODE without the flag bits keeps them.
    f.set_mode(CUE | CLKS_BUSCLK_DIV16);
    CHECK((f.mode() & (EQUF | OVFF)) == (EQUF | OVFF));
    CHECK((f.mode() & 0x3FF) == (CUE | CLKS_BUSCLK_DIV16));
    // Writing 1 to EQUF clears only EQUF.
    f.set_mode(CUE | EQUF);
    CHECK((f.mode() & EQUF) == 0);
    CHECK((f.mode() & OVFF) != 0);
    // Writing 1 to OVFF clears it too.
    f.set_mode(CUE | OVFF);
    CHECK((f.mode() & (EQUF | OVFF)) == 0);
    // Bits above 11 never stick.
    f.set_mode(0xFFFF0000u | CUE);
    CHECK(f.mode() == CUE);
}

TEST_CASE("EE timers: CUE = 0 freezes the count and cancels the events") {
    Fix f;
    f.set_comp(1000);
    f.set_mode(CUE | CMPE);
    f.run(200);
    CHECK(f.count() == 100);
    CHECK(f.sched.pending(EventKind::EeTimer0));
    f.set_mode(CMPE);
    CHECK(f.timers.paused(0));
    CHECK_FALSE(f.sched.pending(EventKind::EeTimer0));
    f.run(10000);
    CHECK(f.count() == 100);
    CHECK_FALSE(f.irq_pending());
    // Re-enabling continues from the frozen value and re-arms the compare.
    f.set_mode(CUE | CMPE);
    CHECK(f.count() == 100);
    f.run(1800);
    CHECK(f.count() == 1000);
    CHECK(f.irq_pending());
    CHECK(f.rec.rise_at[0] == 200 + 10000 + 1800);
}

TEST_CASE("EE timers: COUNT write re-anchors on the tick grid") {
    Fix f;
    f.set_mode(CUE);
    f.advance(1001);  // between ticks 500 and 501
    f.set_count(0x1234);
    CHECK(f.count() == 0x1234);
    f.advance(1002);  // tick 501
    CHECK(f.count() == 0x1235);
    f.set_count(0xABCDE);  // 16-bit
    CHECK(f.count() == 0xBCDE);
    // COUNT write while paused sets the frozen value.
    f.set_mode(0);
    f.set_count(7);
    f.run(100);
    CHECK(f.count() == 7);
    f.set_mode(CUE);
    f.run(2);
    CHECK(f.count() == 8);
}

TEST_CASE("EE timers: a COUNT write equal to COMP waits a full wrap") {
    Fix f;
    f.set_comp(100);
    f.set_mode(CUE | CMPE);
    f.set_count(100);
    f.run(2);
    CHECK_FALSE(f.irq_pending());
    f.run(2 * 0x10000 - 2);
    CHECK(f.irq_pending());
    CHECK(f.rec.rise_at[0] == 2 * 0x10000);
}

TEST_CASE("EE timers: COMP write reschedules the compare") {
    Fix f;
    f.set_comp(1000);
    f.set_mode(CUE | CMPE);
    f.run(100);
    f.set_comp(60);
    f.run(18);
    CHECK_FALSE(f.irq_pending());
    f.run(2);  // tick 60 at cycle 120
    CHECK(f.irq_pending());
    CHECK(f.rec.rise_at[0] == 120);
}

TEST_CASE("EE timers: MODE CLKS change keeps the count") {
    Fix f;
    f.set_mode(CUE);
    f.run(200);
    CHECK(f.count() == 100);
    f.set_mode(CUE | CLKS_BUSCLK_DIV256);
    CHECK(f.count() == 100);
    // Grids have origin 0: the next /256 tick is at cycle 512, not 200 + 512.
    f.run(311);
    CHECK(f.count() == 100);
    f.run(1);
    CHECK(f.count() == 101);
    f.set_mode(CUE | CLKS_HBLANK);
    CHECK(f.count() == 101);
    f.advance(kNtscLine.nth(100));  // 100 line ticks since origin, none before the switch at 512
    CHECK(f.count() == 201);
}

TEST_CASE("EE timers: VBLANK gate GATM 0 counts only outside vblank") {
    Fix f;
    f.set_comp(500);
    f.set_mode(CUE | CMPE | GATE | GATS);  // GATM 0
    f.run(200);
    CHECK(f.count() == 100);
    f.timers.on_vblank(true, 200);  // gate active: freeze
    CHECK(f.timers.paused(0));
    CHECK_FALSE(f.sched.pending(EventKind::EeTimer0));
    f.run(5000);
    CHECK(f.count() == 100);
    f.timers.on_vblank(false, 5200);  // resume from the frozen value
    CHECK_FALSE(f.timers.paused(0));
    CHECK(f.sched.pending(EventKind::EeTimer0));
    f.run(10);
    CHECK(f.count() == 105);
    f.run(790);  // count 500 at 5200 + 800
    CHECK(f.count() == 500);
    CHECK(f.irq_pending());
    CHECK(f.rec.rise_at[0] == 6000);
}

TEST_CASE("EE timers: VBLANK gate GATM 0 written while already in vblank holds") {
    Fix f;
    f.timers.on_vblank(true, 0);
    f.set_mode(CUE | GATE | GATS);
    CHECK(f.timers.paused(0));
    f.run(100);
    CHECK(f.count() == 0);
    f.timers.on_vblank(false, 100);
    f.run(100);
    CHECK(f.count() == 50);
    // Clearing GATE while held releases the counter.
    f.timers.on_vblank(true, 200);
    f.set_mode(CUE);
    CHECK_FALSE(f.timers.paused(0));
    f.run(100);
    CHECK(f.count() == 100);
}

TEST_CASE("EE timers: VBLANK gate GATM 1 resets on the rising edge only") {
    Fix f;
    f.set_mode(CUE | GATE | GATS | (1u << GATM_SHIFT));
    f.run(200);
    CHECK(f.count() == 100);
    f.timers.on_vblank(false, 200);  // falling: nothing
    CHECK(f.count() == 100);
    f.run(200);
    f.timers.on_vblank(true, 400);  // rising: reset to 0, keeps counting
    CHECK(f.count() == 0);
    CHECK_FALSE(f.timers.paused(0));
    f.run(20);
    CHECK(f.count() == 10);
}

TEST_CASE("EE timers: VBLANK gate GATM 2 resets on the falling edge only") {
    Fix f;
    f.set_mode(CUE | GATE | GATS | (2u << GATM_SHIFT));
    f.run(200);
    f.timers.on_vblank(true, 200);
    CHECK(f.count() == 100);
    f.run(200);
    CHECK(f.count() == 200);
    f.timers.on_vblank(false, 400);
    CHECK(f.count() == 0);
    f.run(20);
    CHECK(f.count() == 10);
}

TEST_CASE("EE timers: VBLANK gate GATM 3 resets on both edges") {
    Fix f;
    f.set_mode(CUE | GATE | GATS | (3u << GATM_SHIFT));
    f.run(200);
    f.timers.on_vblank(true, 200);
    CHECK(f.count() == 0);
    f.run(200);
    CHECK(f.count() == 100);
    f.timers.on_vblank(false, 400);
    CHECK(f.count() == 0);
    f.run(200);
    CHECK(f.count() == 100);
}

TEST_CASE("EE timers: gate reset from an event time earlier than now is exact") {
    Fix f;
    f.set_mode(CUE | GATE | GATS | (1u << GATM_SHIFT));
    f.advance(1000);
    f.timers.on_vblank(true, 900);  // dispatched late by 100 cycles
    CHECK(f.count() == 50);
}

TEST_CASE("EE timers: HBLANK gate is a counted STUB and counts ungated") {
    Fix f;
    g_counters.clear();
    FILE* old = g_log.sink();
    g_log.set_sink(nullptr);
    f.set_mode(CUE | GATE);  // GATS = 0: HBLANK gate
    g_log.set_sink(old);
    CHECK(g_counters.get(Cat::stub, fnv1a32("ee.timer: HBLANK gate")) == 1);
    CHECK_FALSE(f.timers.paused(0));
    f.run(200);
    CHECK(f.count() == 100);
    f.timers.on_vblank(true, 200);  // not the selected gate source
    f.run(200);
    CHECK(f.count() == 200);
    g_counters.clear();
}

TEST_CASE("EE timers: HOLD is stored on T0/T1 (STUB) and unimplemented on T2/T3") {
    Fix f;
    g_counters.clear();
    FILE* old = g_log.sink();
    g_log.set_sink(nullptr);
    f.timers.write32(timer::T0_HOLD, 0x12345);
    CHECK(f.timers.read32(timer::T0_HOLD) == 0x2345);
    CHECK(f.timers.hold(0) == 0x2345);
    CHECK(f.timers.read32(timer::T1_HOLD) == 0);
    CHECK(g_counters.get(Cat::stub, fnv1a32("ee.timer: HOLD (SBUS latch)")) == 3);
    CHECK(g_counters.total(Cat::unmapped) == 0);
    CHECK(f.timers.read32(timer::base(2) + timer::HOLD) == 0);
    f.timers.write32(timer::base(3) + timer::HOLD, 1);
    CHECK(g_counters.get(Cat::unmapped, timer::base(2) + timer::HOLD) == 1);
    CHECK(g_counters.get(Cat::unmapped, timer::base(3) + timer::HOLD) == 1);
    // Reserved words in a register slot: 0, uncounted.
    CHECK(f.timers.read32(timer::T0_COUNT + 4) == 0);
    f.timers.write32(timer::T0_MODE + 8, 0xFFFF);
    CHECK(f.mode() == 0);
    // Anything past HOLD in a timer block is unimplemented.
    CHECK(f.timers.read32(timer::base(0) + 0x40) == 0);
    CHECK(g_counters.get(Cat::unmapped, timer::base(0) + 0x40) == 1);
    g_log.set_sink(old);
    g_counters.clear();
}

TEST_CASE("EE timers: late dispatch gives the exact count and a single edge") {
    Fix f;
    f.set_comp(100);
    f.set_mode(CUE | CMPE | ZRET);
    f.advance(100006);  // ticks 50003: 500 compares, the last at tick 50000
    CHECK(f.count() == 3);
    CHECK((f.mode() & EQUF) != 0);
    CHECK(f.rec.rises == 1);
    CHECK(f.irq_pending());
    // The next compare is still on the grid: tick 50100 = cycle 100200.
    f.ack();
    f.set_mode(f.mode() | EQUF);
    f.advance(100199);
    CHECK_FALSE(f.irq_pending());
    f.advance(100200);
    CHECK(f.irq_pending());
    CHECK(f.count() == 0);
}

TEST_CASE("EE timers: four timers are independent") {
    Fix f;
    for (unsigned n = 0; n < 4; ++n) {
        f.set_comp(10 * (n + 1), n);
        f.set_mode(CUE | CMPE, n);
    }
    f.run(20);
    CHECK(f.irq_pending(0));
    CHECK_FALSE(f.irq_pending(1));
    f.run(20);
    CHECK(f.irq_pending(1));
    CHECK_FALSE(f.irq_pending(2));
    f.run(40);
    CHECK(f.irq_pending(2));
    CHECK(f.irq_pending(3));
    CHECK(f.count(0) == 40);
    CHECK(f.count(3) == 40);
    CHECK(f.rec.rises == 1);  // INT0 rose once (all lines share it)
}

TEST_CASE("EE timers: serialize round trip continues to fire") {
    Fix a;
    a.set_comp(1000);
    a.set_mode(CUE | CMPE | ZRET);
    a.set_mode(CUE | CLKS_HBLANK, 1);
    a.set_mode(CUE | OVFE, 2);
    a.set_count(0xFFF0, 2);
    a.timers.on_vblank(true, 0);
    a.set_mode(CUE | GATE | GATS, 3);  // held by the (fake) vblank
    a.run(1000);
    REQUIRE(a.count(0) == 500);

    MemoryStream save;
    a.sched.serialize(save);
    a.timers.serialize(save);
    a.intc.serialize(save);
    REQUIRE(save.ok());

    Fix b;
    MemoryStream load(save.data());
    b.sched.serialize(load);
    b.timers.serialize(load);
    b.intc.serialize(load);
    REQUIRE(load.ok());
    b.clock = b.sched.now();
    b.intc.sync();
    CHECK(b.sched.now() == 1000);
    CHECK(b.sched.live_count() == a.sched.live_count());
    CHECK(b.count(0) == 500);
    CHECK(b.count(1) == a.count(1));
    CHECK(b.count(2) == a.count(2));
    CHECK(b.timers.paused(3));
    CHECK(b.timers.mode(3) == a.timers.mode(3));

    // Both continue identically: T2 overflowed already, T0 compares at 2000.
    a.run(1000);
    b.run(1000);
    CHECK(a.count(0) == 0);
    CHECK(b.count(0) == 0);
    CHECK(b.irq_pending(0));
    CHECK(b.irq_pending(2));
    CHECK(b.rec.rises == 1);  // the loaded level was already high (sync), one rise
    CHECK(a.count(2) == b.count(2));
    // The restored EventIds are live: a COMP write cancels them cleanly.
    b.set_comp(10);
    CHECK(b.sched.live_count() == a.sched.live_count());
    b.run(20);
    CHECK(b.count(0) == 0);  // ZRET at tick 1010
    // A late gate release works after load, too.
    b.timers.on_vblank(false, 2020);
    CHECK_FALSE(b.timers.paused(3));
    b.run(20);
    CHECK(b.count(3) == 10);
}

TEST_CASE("EE timers: reset clears everything and cancels events") {
    Fix f;
    f.set_comp(10);
    f.set_mode(CUE | CMPE);
    f.run(4);
    f.timers.reset();
    CHECK(f.sched.live_count() == 0);
    CHECK(f.count() == 0);
    CHECK(f.mode() == 0);
    CHECK(f.timers.comp(0) == 0);
    f.run(100);
    CHECK(f.count() == 0);
    CHECK_FALSE(f.irq_pending());
}
