#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <vector>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_debug_exit.h"
#include "ee/ee_regs.h"

using namespace ps2;
using namespace ps2::ee;

namespace {

struct StopRec {
    std::vector<int> codes;
};

void stop_fn(void* self, int code) { static_cast<StopRec*>(self)->codes.push_back(code); }

}  // namespace

TEST_CASE("EE debug exit: a store to EXIT_PORT invokes the sink with the code") {
    StopRec rec;
    DebugExit dx(StopSink{&rec, &stop_fn});
    dx.reset();
    CHECK_FALSE(dx.exited());
    CHECK(dx.code() == 0);
    CHECK(dx.read32(debug::EXIT_PORT) == 0);

    dx.write32(debug::EXIT_PORT, 7);
    REQUIRE(rec.codes.size() == 1);
    CHECK(rec.codes[0] == 7);
    CHECK(dx.exited());
    CHECK(dx.code() == 7);
    CHECK(dx.read32(debug::EXIT_PORT) == 7);

    // Negative codes round-trip as two's complement.
    dx.write32(debug::EXIT_PORT, 0xFFFFFFFFu);
    REQUIRE(rec.codes.size() == 2);
    CHECK(rec.codes[1] == -1);
    CHECK(dx.code() == -1);
    CHECK(dx.read32(debug::EXIT_PORT) == 0xFFFFFFFFu);

    dx.reset();
    CHECK_FALSE(dx.exited());
    CHECK(dx.code() == 0);
}

TEST_CASE("EE debug exit: a null sink is fine") {
    DebugExit dx(StopSink{});
    dx.write32(debug::EXIT_PORT, 3);
    CHECK(dx.exited());
    CHECK(dx.code() == 3);
}

TEST_CASE("EE debug exit: only EXIT_PORT is real inside block 0xFF") {
    StopRec rec;
    DebugExit dx(StopSink{&rec, &stop_fn});
    g_counters.clear();
    FILE* old = g_log.sink();
    g_log.set_sink(nullptr);
    // The +4/+8/+C words of the port read 0 silently.
    CHECK(dx.read32(debug::EXIT_PORT + 4) == 0);
    dx.write32(debug::EXIT_PORT + 8, 1);
    CHECK(g_counters.total(Cat::unmapped) == 0);
    CHECK_FALSE(dx.exited());
    // Other offsets are unimplemented registers.
    CHECK(dx.read32(0x1000FF00u) == 0);
    dx.write32(0x1000FF40u, 5);
    g_log.set_sink(old);
    CHECK(g_counters.get(Cat::unmapped, 0x1000FF00u) == 1);
    CHECK(g_counters.get(Cat::unmapped, 0x1000FF40u) == 1);
    CHECK(rec.codes.empty());
    CHECK_FALSE(dx.exited());
    g_counters.clear();
}

TEST_CASE("EE debug exit: serialize round trip") {
    StopRec rec;
    DebugExit a(StopSink{&rec, &stop_fn});
    a.write32(debug::EXIT_PORT, 0x80000000u);
    MemoryStream save;
    a.serialize(save);
    REQUIRE(save.ok());

    DebugExit b(StopSink{});
    MemoryStream load(save.data());
    b.serialize(load);
    REQUIRE(load.ok());
    CHECK(b.exited());
    CHECK(b.code() == a.code());
    CHECK(b.code() < 0);
    CHECK(b.name() != nullptr);
}
