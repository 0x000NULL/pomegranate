// Pad input scripts (common/input.h, M6 step 0).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <string>

#include "common/input.h"
#include "iop/iop_regs.h"

using namespace ps2;
using namespace ps2::input;
namespace btn = ps2::iop::sio2::pad::button;

TEST_CASE("input: script holds each state until the next event per port") {
    InputScript s;
    std::string err;
    REQUIRE(s.parse("# boot\n100 0 start\n110 0 none\n120 1 cross+up  # p2\n130 0 lx=0+ly=255\n", &err));
    CHECK(s.events().size() == 4);
    CHECK(s.at(99, 0).buttons == 0xFFFF);
    CHECK(s.at(100, 0).pressed(btn::START));
    CHECK(s.at(109, 0).pressed(btn::START));
    CHECK(!s.at(110, 0).pressed(btn::START));
    CHECK(s.at(125, 1).pressed(btn::CROSS));
    CHECK(s.at(125, 1).pressed(btn::UP));
    CHECK(s.at(125, 1).buttons == static_cast<u16>(0xFFFF & ~btn::CROSS & ~btn::UP));
    CHECK(s.at(200, 0).lx == 0);
    CHECK(s.at(200, 0).ly == 255);
    CHECK(s.at(200, 0).rx == 0x80);
    // Pressure derives from the buttons: cross is index 6 in the DS2 order.
    CHECK(s.at(125, 1).pressure[6] == 0xFF);
    CHECK(s.at(125, 1).pressure[7] == 0x00);
}

TEST_CASE("input: parse errors name the line") {
    InputScript s;
    std::string err;
    CHECK(!s.parse("10 0 start\n5 0 none\n", &err));
    CHECK(err.find("line 2") == 0);
    CHECK(!s.parse("10 2 start\n", &err));
    CHECK(err.find("line 1") == 0);
    CHECK(!s.parse("10 0 jump\n", &err));
    CHECK(err.find("unknown button") != std::string::npos);
    CHECK(!s.parse("10 0 lx=300\n", &err));
    CHECK(s.events().empty());
}

TEST_CASE("input: format round-trips through parse, and LiveInput records changes") {
    PadState st;
    st.buttons = static_cast<u16>(0xFFFF & ~btn::CIRCLE & ~btn::L1);
    st.lx = 10;
    st.derive_pressure();
    const std::string line = InputScript::format(42, 1, st);
    InputScript s;
    std::string err;
    REQUIRE(s.parse(line + "\n", &err));
    CHECK(s.at(42, 1) == st);

    LiveInput live;
    live.set(0, st, 5);
    live.set(0, st, 6);  // unchanged: not recorded
    live.set(0, PadState{}, 9);
    InputScript r;
    REQUIRE(r.parse(live.recording(), &err));
    CHECK(r.events().size() == 2);
    CHECK(r.at(7, 0) == st);
    CHECK(r.at(9, 0).buttons == 0xFFFF);
}
