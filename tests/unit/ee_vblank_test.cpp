#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include "common/counters.h"
#include "common/savestate.h"
#include "common/scheduler.h"
#include "ee/ee_intc.h"
#include "ee/ee_regs.h"
#include "ee/ee_timers.h"
#include "ee/ee_vblank.h"
#include "ee/video_timing.h"

using namespace ps2;
using namespace ps2::ee;

namespace {

struct Fix {
    Scheduler sched;
    Cycles clock = 0;
    Intc intc;
    VideoTiming vt;
    EeTimers timers;
    VblankSource vblank;

    explicit Fix(Region r = Region::Ntsc)
        : intc(IrqLine{}), vt(VideoTiming::of(r)), timers(sched, intc, &clock, vt), vblank(sched, intc, timers, vt) {
        intc.reset();
        timers.bind(sched);
        timers.reset();
        vblank.bind(sched);
        vblank.reset();
    }
    void advance(Cycles t) {
        clock = t;
        sched.advance_to(t);
    }
    bool start_pending() { return intc.pending(intc::VBLANK_START); }
    bool end_pending() { return intc.pending(intc::VBLANK_END); }
    void ack_both() {
        intc.ack(intc::VBLANK_START);
        intc.ack(intc::VBLANK_END);
    }
};

}  // namespace

TEST_CASE("EE vblank: VideoTiming per region") {
    const VideoTiming n = VideoTiming::of(Region::Ntsc);
    CHECK(n.field.num == kNtscField.num);
    CHECK(n.field.den == kNtscField.den);
    CHECK(n.line.num == kNtscLine.num);
    CHECK(n.line.den == kNtscLine.den);
    CHECK(n.lines_per_field == 262);
    CHECK(n.vblank_off_lines == 240);
    const VideoTiming p = VideoTiming::of(Region::Pal);
    CHECK(p.field.num == kPalField.num);
    CHECK(p.field.den == kPalField.den);
    CHECK(p.line.num == kPalLine.num);
    CHECK(p.line.den == kPalLine.den);
    CHECK(p.lines_per_field == 312);
    CHECK(p.vblank_off_lines == 286);
}

TEST_CASE("EE vblank: NTSC start/end cycles for fields 0..3 equal the formulas") {
    Fix f;
    CHECK(f.vblank.start_time(0) == 4498391);
    CHECK(f.vblank.end_time(0) == 4920115);
    for (u64 fld = 0; fld < 4; ++fld) {
        CHECK(f.vblank.start_time(fld) == kNtscField.nth(static_cast<s64>(fld)) + kNtscLine.nth(240));
        CHECK(f.vblank.end_time(fld) == kNtscField.nth(static_cast<s64>(fld) + 1));
        CHECK(f.vblank.start_time(fld) < f.vblank.end_time(fld));
        CHECK(f.vblank.end_time(fld) < f.vblank.start_time(fld + 1));
    }
    // Field-rate accounting never drifts: 60 fields = 1.001 s of EE cycles.
    CHECK(f.vblank.end_time(59) == 295'206'912);
}

TEST_CASE("EE vblank: raises lines 2/3 at the exact cycles and bumps frames") {
    Fix f;
    g_counters.clear();
    CHECK(f.vblank.frames() == 0);
    CHECK_FALSE(f.vblank.in_vblank());
    CHECK(f.sched.pending(EventKind::VblankStart));

    f.advance(f.vblank.start_time(0) - 1);
    CHECK_FALSE(f.start_pending());
    CHECK(f.vblank.frames() == 0);
    f.advance(f.vblank.start_time(0));
    CHECK(f.start_pending());
    CHECK_FALSE(f.end_pending());
    CHECK(f.vblank.in_vblank());
    CHECK(f.vblank.frames() == 1);
    CHECK(f.vblank.field() == 0);
    CHECK(g_counters.get(Cat::progress, fnv1a32("frame")) == 1);
    CHECK(f.sched.pending(EventKind::VblankEnd));

    f.ack_both();
    f.advance(f.vblank.end_time(0) - 1);
    CHECK_FALSE(f.end_pending());
    f.advance(f.vblank.end_time(0));
    CHECK(f.end_pending());
    CHECK_FALSE(f.start_pending());
    CHECK_FALSE(f.vblank.in_vblank());
    CHECK(f.vblank.frames() == 1);
    CHECK(f.vblank.field() == 1);

    f.ack_both();
    for (u64 fld = 1; fld < 4; ++fld) {
        f.advance(f.vblank.start_time(fld));
        CHECK(f.start_pending());
        CHECK(f.vblank.frames() == fld + 1);
        f.ack_both();
        f.advance(f.vblank.end_time(fld));
        CHECK(f.end_pending());
        f.ack_both();
    }
    CHECK(g_counters.get(Cat::progress, fnv1a32("frame")) == 4);
    g_counters.clear();
}

TEST_CASE("EE vblank: a late advance_to dispatches every field in order") {
    Fix f;
    f.advance(f.vblank.end_time(9) + 5);
    CHECK(f.vblank.frames() == 10);
    CHECK(f.vblank.field() == 10);
    CHECK_FALSE(f.vblank.in_vblank());
    f.advance(f.vblank.start_time(10) + 5);
    CHECK(f.vblank.frames() == 11);
    CHECK(f.vblank.in_vblank());
}

TEST_CASE("EE vblank: PAL timing") {
    Fix f(Region::Pal);
    CHECK(f.vblank.start_time(0) == kPalLine.nth(286));
    CHECK(f.vblank.start_time(0) == 5398069);  // 286 * 11796480 / 625 = 5398069.248
    CHECK(f.vblank.end_time(0) == 5898240);
    CHECK(f.vblank.end_time(49) == 294'912'000);  // 50 fields = 1 s exactly
    f.advance(f.vblank.start_time(0));
    CHECK(f.start_pending());
    CHECK(f.vblank.frames() == 1);
    f.advance(f.vblank.end_time(0));
    CHECK(f.end_pending());
    f.advance(f.vblank.start_time(1));
    CHECK(f.vblank.frames() == 2);
}

TEST_CASE("EE vblank: feeds the timers' VBLANK gate") {
    using namespace ps2::ee::timer::mode;
    Fix f;
    // T0: GATM 0 (hold during vblank); T1: GATM 1 (reset at vblank start).
    f.timers.write32(timer::T0_MODE, CUE | GATE | GATS);
    f.timers.write32(timer::T1_MODE, CUE | GATE | GATS | (1u << GATM_SHIFT));
    f.advance(f.vblank.start_time(0));
    const u32 frozen = f.timers.count_now(0);
    CHECK(frozen == static_cast<u32>((f.vblank.start_time(0) / 2) & 0xFFFF));
    CHECK(f.timers.count_now(1) == 0);
    CHECK(f.timers.paused(0));
    f.advance(f.vblank.end_time(0) - 100);
    CHECK(f.timers.count_now(0) == frozen);
    CHECK(f.timers.count_now(1) == static_cast<u32>(((f.vblank.end_time(0) - 100) / 2 - f.vblank.start_time(0) / 2) & 0xFFFF));
    f.advance(f.vblank.end_time(0) + 200);
    CHECK_FALSE(f.timers.paused(0));
    CHECK(f.timers.count_now(0) == ((frozen + 100) & 0xFFFF));
}

TEST_CASE("EE vblank: serialize round trip keeps the field grid") {
    Fix a;
    a.advance(a.vblank.start_time(2) + 10);
    REQUIRE(a.vblank.frames() == 3);
    REQUIRE(a.vblank.in_vblank());

    MemoryStream save;
    a.sched.serialize(save);
    a.vblank.serialize(save);
    REQUIRE(save.ok());

    Fix b;
    MemoryStream load(save.data());
    b.sched.serialize(load);
    b.vblank.serialize(load);
    REQUIRE(load.ok());
    b.clock = b.sched.now();
    CHECK(b.vblank.frames() == 3);
    CHECK(b.vblank.field() == 2);
    CHECK(b.vblank.in_vblank());
    CHECK(b.sched.live_count() == 1);  // the VblankEnd(2) event, no duplicate VblankStart

    b.advance(b.vblank.end_time(2));
    CHECK(b.end_pending());
    CHECK_FALSE(b.vblank.in_vblank());
    b.advance(b.vblank.start_time(3));
    CHECK(b.vblank.frames() == 4);
    a.advance(a.vblank.start_time(3));
    CHECK(a.vblank.frames() == 4);
    CHECK(a.sched.live_count() == b.sched.live_count());
}

TEST_CASE("EE vblank: reset restarts at field 0 without duplicate events") {
    Fix f;
    f.advance(f.vblank.start_time(1));
    CHECK(f.vblank.frames() == 2);
    f.vblank.reset();
    CHECK(f.vblank.frames() == 0);
    CHECK(f.vblank.field() == 0);
    CHECK_FALSE(f.vblank.in_vblank());
    CHECK(f.sched.live_count() == 1);
    CHECK(f.sched.pending(EventKind::VblankStart));
    CHECK_FALSE(f.sched.pending(EventKind::VblankEnd));
}
