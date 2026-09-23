#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <vector>

#include "common/savestate.h"
#include "common/scheduler.h"

using namespace ps2;

namespace {

struct Trace {
    std::vector<u64> params;
    std::vector<Cycles> nows;
};

void record_fn(void* self, u64 param, Cycles now) {
    Trace* t = static_cast<Trace*>(self);
    t->params.push_back(param);
    t->nows.push_back(now);
}

struct ChainCtx {
    Trace* trace;
    Scheduler* sched;
};

/// Records itself, and when its param is 1, schedules a second Test event
/// due immediately (at == now) - exercising "a callback's own event fires
/// within the same advance_to()".
void chain_fn(void* self, u64 param, Cycles now) {
    ChainCtx* ctx = static_cast<ChainCtx*>(self);
    ctx->trace->params.push_back(param);
    ctx->trace->nows.push_back(now);
    if (param == 1) ctx->sched->schedule(EventKind::Test, now, 2);
}

}  // namespace

TEST_CASE("Scheduler: same-`at` events dispatch in scheduling order") {
    Trace trace;
    Scheduler s;
    s.bind(EventKind::Test, &trace, &record_fn);
    s.schedule(EventKind::Test, 100, 1);
    s.schedule(EventKind::Test, 100, 2);
    s.schedule(EventKind::Test, 100, 3);
    s.advance_to(100);
    REQUIRE(trace.params.size() == 3);
    CHECK(trace.params[0] == 1);
    CHECK(trace.params[1] == 2);
    CHECK(trace.params[2] == 3);
}

TEST_CASE("Scheduler: cancel, then a reused slot's stale EventId is a no-op") {
    Trace trace;
    Scheduler s;
    s.bind(EventKind::Test, &trace, &record_fn);

    EventId a = s.schedule(EventKind::Test, 50, 111);
    CHECK(s.cancel(a));
    CHECK_FALSE(s.cancel(a));  // already cancelled: no-op

    EventId b = s.schedule(EventKind::Test, 60, 222);  // likely reuses a's slot
    CHECK_FALSE(s.cancel(a));                           // stale generation: no-op, must not touch b

    s.advance_to(1000);
    REQUIRE(trace.params.size() == 1);
    CHECK(trace.params[0] == 222);
    CHECK(b.slot != 0xFFFFu);
}

TEST_CASE("Scheduler: next_deadline clamps to now + kMaxSlice") {
    Scheduler s;
    CHECK(s.next_deadline() == s.now() + Scheduler::kMaxSlice);

    s.schedule(EventKind::Test, s.now() + 5000, 0);
    CHECK(s.next_deadline() == s.now() + Scheduler::kMaxSlice);

    s.schedule(EventKind::Test, s.now() + 100, 0);
    CHECK(s.next_deadline() == s.now() + 100);
}

TEST_CASE("Scheduler: a callback's own near-term event fires in the same advance_to") {
    Trace trace;
    Scheduler s;
    ChainCtx ctx{&trace, &s};
    s.bind(EventKind::Test, &ctx, &chain_fn);
    s.schedule(EventKind::Test, 10, 1);
    s.advance_to(10);
    REQUIRE(trace.params.size() == 2);
    CHECK(trace.params[0] == 1);
    CHECK(trace.params[1] == 2);
}

TEST_CASE("Scheduler: save/load reproduces an identical dispatch trace") {
    Trace trace_a, trace_b;
    Scheduler a;
    a.bind(EventKind::Test, &trace_a, &record_fn);
    a.schedule(EventKind::Test, 200, 1);
    a.schedule(EventKind::Test, 200, 2);
    a.schedule(EventKind::Test, 150, 3);
    EventId cancel_me = a.schedule(EventKind::Test, 500, 999);
    a.cancel(cancel_me);
    a.schedule(EventKind::Test, 300, 4);

    MemoryStream save_stream;
    a.serialize(save_stream);
    REQUIRE(save_stream.ok());

    Scheduler b;
    b.bind(EventKind::Test, &trace_b, &record_fn);
    MemoryStream load_stream(save_stream.data());
    b.serialize(load_stream);
    REQUIRE(load_stream.ok());
    CHECK(b.now() == a.now());
    CHECK(b.live_count() == a.live_count());

    a.advance_to(1000);
    b.advance_to(1000);
    REQUIRE(trace_a.params.size() == 4);
    CHECK(trace_a.params == trace_b.params);
    CHECK(trace_a.nows == trace_b.nows);
}

TEST_CASE("Scheduler: 256 live events fit") {
    Scheduler s;
    for (int i = 0; i < 256; ++i) {
        EventId id = s.schedule(EventKind::Test, 1000 + i, static_cast<u64>(i));
        CHECK(id.slot != 0xFFFFu);
    }
    CHECK(s.live_count() == 256);
}

TEST_CASE("Scheduler: Rational::nth is exact and overflow-free at large n") {
    using namespace ps2;
    // Small n: identical to the naive n*num/den.
    for (s64 n = 0; n < 5000; ++n) {
        CHECK(kNtscLine.nth(n) == n * kNtscLine.num / kNtscLine.den);
        CHECK(kPalLine.nth(n) == n * kPalLine.num / kPalLine.den);
    }
    // n = 2^40 lines: the naive product (2^40 * 295206912 ~ 2^78) overflows
    // s64; the split form must still give floor(n * num / den).
    const s64 n = s64(1) << 40;
    // floor(2^40 * 295206912 / 15750) computed with 128-bit arithmetic.
    const unsigned __int128 wide = static_cast<unsigned __int128>(n) * 295206912u / 15750u;
    CHECK(kNtscLine.nth(n) == static_cast<s64>(wide));
    // Monotonic and drift-free: consecutive lines differ by 18743 or 18744.
    for (s64 k = n; k < n + 2000; ++k) {
        const s64 d = kNtscLine.nth(k + 1) - kNtscLine.nth(k);
        CHECK((d == 18743 || d == 18744));
    }
}
