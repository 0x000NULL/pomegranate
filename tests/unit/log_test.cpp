#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include "common/counters.h"
#include "common/log.h"

using namespace ps2;

TEST_CASE("trace list parsing") {
    Log l;
    CHECK(l.parse_trace_list("ee.syscall,dma", nullptr));
    CHECK(l.enabled(LogCh::ee_syscall));
    CHECK(l.enabled(LogCh::dma));
    CHECK_FALSE(l.enabled(LogCh::gif));
    CHECK_FALSE(l.parse_trace_list("nope", nullptr));
    Log all;
    CHECK(all.parse_trace_list("all", nullptr));
    for (unsigned i = 0; i < static_cast<unsigned>(LogCh::Count); ++i) CHECK(all.enabled(static_cast<LogCh>(i)));
    CHECK(log_channel_name(LogCh::iop_stdout) == std::string_view("iop.stdout"));
}

TEST_CASE("counters rank by count then id") {
    Counters c;
    c.bump(Cat::ee_op, 5, "five");
    c.bump(Cat::ee_op, 3, "three", 10);
    c.bump(Cat::ee_op, 7, "seven", 10);
    c.bump(Cat::ee_op, 5, nullptr);
    auto v = c.ranked(Cat::ee_op);
    REQUIRE(v.size() == 3);
    CHECK(v[0].id == 3);
    CHECK(v[1].id == 7);
    CHECK(v[2].id == 5);
    CHECK(v[2].count == 2);
    CHECK(v[2].name == "five");
    CHECK(c.total(Cat::ee_op) == 22);
    CHECK(c.any_unimpl());
    Counters s;
    s.bump(Cat::stub, 1, "x");
    CHECK_FALSE(s.any_unimpl());
    c.clear();
    CHECK_FALSE(c.any_unimpl());
}

TEST_CASE("STUB counts every hit and keys by name") {
    g_counters.clear();
    g_log.set_sink(nullptr);
    for (int i = 0; i < 3; ++i) STUB("spu2", "voice key-on");
    STUB("spu2", "reverb");
    CHECK(g_counters.get(Cat::stub, fnv1a32("spu2: voice key-on")) == 3);
    CHECK(g_counters.get(Cat::stub, fnv1a32("spu2: reverb")) == 1);
    CHECK(g_counters.ranked(Cat::stub).size() == 2);
    g_log.set_sink(stdout);
    g_counters.clear();
}
