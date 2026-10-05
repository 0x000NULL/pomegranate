// The null GS backend (M12 G0, gs/gs_null.h): it keeps the backend
// contract's capture order and indices while dropping every GS memory
// command, so `bench --gs null` measures the emulation thread alone.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include "gs/gs_null.h"

using namespace ps2;

TEST_CASE("GS null: captures come back at once, in issue order, empty, with their indices") {
    gs::GsNull n;
    gs::GsBackend& b = n;
    gs::GsPriv priv{};
    b.capture(priv, false, 7);
    b.capture(priv, true, 8);
    CHECK(b.captures_in_flight() == 2);
    gs::Frame f;
    f.width = 1;
    u64 index = 0;
    REQUIRE(b.take_capture(f, index));
    CHECK(index == 7);
    CHECK(f.width == 0);
    REQUIRE(b.take_capture(f, index));
    CHECK(index == 8);
    CHECK(!b.take_capture(f, index));
    CHECK(b.captures_in_flight() == 0);
}

TEST_CASE("GS null: draws, copies and images are dropped and counted") {
    gs::GsNull n;
    gs::GsBackend& b = n;
    gs::GsRegs regs{};
    b.draw(gs::Prim{}, regs, true);
    b.copy_local(0, 0, 0);
    b.image(gs::GsMemory::Trx{}, gs::GsMemory::Trx{}, {});
    b.clut_load(0, 0);
    b.sync();
    CHECK(n.drops() == 3);
}
