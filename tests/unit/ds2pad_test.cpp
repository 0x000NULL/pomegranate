// DualShock 2 protocol (M6 lane P): the byte sequences ps2sdk padman sends
// (sio2Cmds.c packet builders, padCmds.c reply checks), answered byte for
// byte, directly and through the SIO2 queue.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <vector>

#include "common/input.h"
#include "common/savestate.h"
#include "iop/ds2pad.h"
#include "iop/iop_regs.h"

using namespace ps2;
using namespace ps2::iop;
namespace pad = ps2::iop::sio2::pad;

namespace {

using Bytes = std::vector<u8>;

Bytes xfer(Ds2Pad& p, const Bytes& in, bool* answered = nullptr) {
    Bytes out(in.size(), 0);
    const bool ok = p.exchange(in, out);
    if (answered) *answered = ok;
    return out;
}

/// ps2sdk padman "Config" packet: 01 cmd 00 + 6 argument bytes.
Bytes cfg(u8 cmd, u8 a3 = 0, u8 a4 = 0, u8 a5 = 0, u8 a6 = 0, u8 a7 = 0, u8 a8 = 0) {
    return {0x01, cmd, 0x00, a3, a4, a5, a6, a7, a8};
}

Bytes poll(unsigned len) {
    Bytes b(len, 0);
    b[0] = 0x01;
    b[1] = 0x42;
    return b;
}

}  // namespace

TEST_CASE("DS2 pad: reset state is a digital pad answering 42h with FF 41 5A + buttons") {
    Ds2Pad p;
    CHECK(p.mode() == pad::MODE_DIGITAL);
    CHECK(xfer(p, poll(5)) == Bytes{0xFF, 0x41, 0x5A, 0xFF, 0xFF});
    CHECK(p.polls() == 1);
}

TEST_CASE("DS2 pad: padman-style init sequence, byte for byte, then polls reflect set_state") {
    Ds2Pad p;
    // PadIsSupported (FindPads read data, 5 bytes).
    CHECK(xfer(p, {0x01, 0x42, 0x00, 0x00, 0x00}) == Bytes{0xFF, 0x41, 0x5A, 0xFF, 0xFF});
    // EnterConfigMode in the current (digital) mode: a 5-byte 43h 01.
    CHECK(xfer(p, {0x01, 0x43, 0x00, 0x01, 0x00}) == Bytes{0xFF, 0x41, 0x5A, 0xFF, 0xFF});
    CHECK(p.config_mode());
    // QueryModel: DS2, 2 modes, current mode index 0 (digital), 2 actuators, 1 comb.
    CHECK(xfer(p, cfg(0x45, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A)) ==
          Bytes{0xFF, 0xF3, 0x5A, 0x03, 0x02, 0x00, 0x02, 0x01, 0x00});
    // QueryAct x2.
    CHECK(xfer(p, cfg(0x46, 0x00, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A)) ==
          Bytes{0xFF, 0xF3, 0x5A, 0x00, 0x00, 0x01, 0x02, 0x00, 0x0A});
    CHECK(xfer(p, cfg(0x46, 0x01, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A)) ==
          Bytes{0xFF, 0xF3, 0x5A, 0x00, 0x00, 0x01, 0x01, 0x01, 0x14});
    // QueryComb.
    CHECK(xfer(p, cfg(0x47, 0x00, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A)) ==
          Bytes{0xFF, 0xF3, 0x5A, 0x00, 0x00, 0x02, 0x00, 0x01, 0x00});
    // QueryMode x2: mode table entries 4 (digital) and 7 (analog) in byte 6.
    CHECK(xfer(p, cfg(0x4C, 0x00, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A)) ==
          Bytes{0xFF, 0xF3, 0x5A, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00});
    CHECK(xfer(p, cfg(0x4C, 0x01, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A)) ==
          Bytes{0xFF, 0xF3, 0x5A, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00});
    // SetMainMode analog + lock.
    CHECK(xfer(p, cfg(0x44, 0x01, 0x03)) == Bytes{0xFF, 0xF3, 0x5A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
    CHECK(p.locked());
    CHECK(p.mode() == pad::MODE_ANALOG);
    // SetActAlign: replies with the previous map (FF after reset).
    CHECK(xfer(p, cfg(0x4D, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF)) ==
          Bytes{0xFF, 0xF3, 0x5A, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF});
    CHECK(xfer(p, cfg(0x4D, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF)) ==
          Bytes{0xFF, 0xF3, 0x5A, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF});
    // SetButtonInfo with a full pressure mask -> DS2 pressure mode.
    CHECK(xfer(p, cfg(0x4F, 0xFF, 0xFF, 0x03)) == Bytes{0xFF, 0xF3, 0x5A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x5A});
    // QueryButtonMask reports the mask, then 00 00 5A.
    CHECK(xfer(p, cfg(0x41, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A)) ==
          Bytes{0xFF, 0xF3, 0x5A, 0xFF, 0xFF, 0x03, 0x00, 0x00, 0x5A});
    // ExitConfigMode (config packet 43h 00): answered like a poll, header F3.
    CHECK(xfer(p, cfg(0x43, 0x00, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A)) ==
          Bytes{0xFF, 0xF3, 0x5A, 0xFF, 0xFF, 0x80, 0x80, 0x80, 0x80});
    CHECK_FALSE(p.config_mode());
    CHECK(p.mode() == pad::MODE_DUALSHOCK2);

    // Polls now carry buttons, sticks and 12 pressure bytes (21 bytes).
    input::PadState st;
    st.buttons = static_cast<u16>(0xFFFF & ~pad::button::CROSS & ~pad::button::START);
    st.lx = 0x10;
    st.ly = 0xF0;
    st.rx = 0x00;
    st.ry = 0xFF;
    st.derive_pressure();
    p.set_state(st);
    Bytes r = xfer(p, poll(21));
    Bytes want{0xFF, 0x79, 0x5A, 0xF7, 0xBF, 0x00, 0xFF, 0x10, 0xF0};
    for (unsigned i = 0; i < 12; ++i) want.push_back(i == 6 ? 0xFF : 0x00);  // cross is pressure byte 6
    CHECK(r == want);
    // A later state change shows on the next poll.
    st.buttons = 0xFFFF;
    st.derive_pressure();
    p.set_state(st);
    r = xfer(p, poll(21));
    CHECK(r[3] == 0xFF);
    CHECK(r[4] == 0xFF);
    CHECK(r[15] == 0x00);
}

TEST_CASE("DS2 pad: Sony ds2o 2.02 configuration (Kingdom Hearts), every reply it tests") {
    // The sequence `--trace sio2` shows ds2o sending (B2). ds2o accepts 40h
    // and 4Fh only when byte 8 is 5Ah and takes 41h's mask only then.
    Ds2Pad p;
    CHECK(xfer(p, poll(5)) == Bytes{0xFF, 0x41, 0x5A, 0xFF, 0xFF});
    CHECK(xfer(p, {0x01, 0x43, 0x00, 0x01, 0x00}) == Bytes{0xFF, 0x41, 0x5A, 0xFF, 0xFF});
    CHECK(xfer(p, cfg(0x45))[3] == pad::MODEL_DUALSHOCK2);
    xfer(p, cfg(0x46, 0x00));
    xfer(p, cfg(0x46, 0x01));
    xfer(p, cfg(0x47, 0x00));
    xfer(p, cfg(0x4C, 0x00));
    xfer(p, cfg(0x4C, 0x01));
    CHECK(xfer(p, cfg(0x44, 0x01, 0x03)) == Bytes{0xFF, 0xF3, 0x5A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
    xfer(p, cfg(0x4D, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF));
    // 41h: the DS2 capability mask, 5Ah at byte 8 (ds2o keeps the mask).
    CHECK(xfer(p, cfg(0x41)) == Bytes{0xFF, 0xF3, 0x5A, 0xFF, 0xFF, 0x03, 0x00, 0x00, 0x5A});
    CHECK(xfer(p, cfg(0x4F, 0xFF, 0xFF, 0x03, 0x00)) == Bytes{0xFF, 0xF3, 0x5A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x5A});
    // 40h x12 (index 0..11, value 02): byte 8 = 5Ah each (ds2o's check).
    for (u8 i = 0; i < 12; ++i)
        CHECK(xfer(p, cfg(0x40, i, 0x02)) == Bytes{0xFF, 0xF3, 0x5A, 0x00, 0x00, 0x02, 0x00, 0x00, 0x5A});
    CHECK(xfer(p, cfg(0x41))[8] == 0x5A);
    xfer(p, cfg(0x43, 0x00));
    CHECK_FALSE(p.config_mode());
    CHECK(p.mode() == pad::MODE_DUALSHOCK2);
    CHECK(xfer(p, poll(21))[1] == 0x79);
}

TEST_CASE("DS2 pad: analog without a pressure mask reports 73h and 9-byte polls") {
    Ds2Pad p;
    xfer(p, {0x01, 0x43, 0x00, 0x01, 0x00});
    xfer(p, cfg(0x44, 0x01, 0x00));
    CHECK_FALSE(p.locked());
    xfer(p, cfg(0x43, 0x00));
    CHECK(p.mode() == pad::MODE_ANALOG);
    input::PadState st;
    st.buttons = static_cast<u16>(0xFFFF & ~pad::button::UP);
    st.rx = 1;
    st.ry = 2;
    st.lx = 3;
    st.ly = 4;
    p.set_state(st);
    CHECK(xfer(p, poll(9)) == Bytes{0xFF, 0x73, 0x5A, 0xEF, 0xFF, 0x01, 0x02, 0x03, 0x04});
    // QueryModel from config now says "analog" (mode index 1).
    xfer(p, {0x01, 0x43, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00});
    CHECK(xfer(p, cfg(0x45))[5] == 0x01);
    // Back to digital.
    xfer(p, cfg(0x44, 0x00, 0x00));
    xfer(p, cfg(0x43, 0x00));
    CHECK(p.mode() == pad::MODE_DIGITAL);
}

TEST_CASE("DS2 pad: 43h 01 while in config is a poll with the F3 header and stays in config") {
    Ds2Pad p;
    xfer(p, {0x01, 0x43, 0x00, 0x01, 0x00});
    CHECK(xfer(p, cfg(0x43, 0x01)) == Bytes{0xFF, 0xF3, 0x5A, 0xFF, 0xFF, 0x80, 0x80, 0x80, 0x80});
    CHECK(p.config_mode());
}

TEST_CASE("DS2 pad: short packets are truncated, long ones FF-padded") {
    Ds2Pad p;
    CHECK(xfer(p, {0x01, 0x42, 0x00}) == Bytes{0xFF, 0x41, 0x5A});
    CHECK(xfer(p, poll(9)) == Bytes{0xFF, 0x41, 0x5A, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF});
}

TEST_CASE("DS2 pad: unplugged or wrongly addressed pads do not answer") {
    Ds2Pad p;
    bool ok = true;
    Bytes r = xfer(p, {0x21, 0x42, 0x00, 0x00, 0x00}, &ok);  // multitap probe
    CHECK_FALSE(ok);
    CHECK(r == Bytes{0xFF, 0xFF, 0xFF, 0xFF, 0xFF});
    input::PadState st;
    st.connected = false;
    p.set_state(st);
    r = xfer(p, poll(5), &ok);
    CHECK_FALSE(ok);
    CHECK(r == Bytes{0xFF, 0xFF, 0xFF, 0xFF, 0xFF});
    st.connected = true;
    p.set_state(st);
    xfer(p, poll(5), &ok);
    CHECK(ok);
}

TEST_CASE("DS2 pad: config commands outside config mode and unknown commands still answer") {
    Ds2Pad p;
    bool ok = false;
    CHECK(xfer(p, {0x01, 0x45, 0x00, 0x00, 0x00}, &ok) == Bytes{0xFF, 0x41, 0x5A, 0xFF, 0xFF});
    CHECK(ok);
    CHECK(p.mode() == pad::MODE_DIGITAL);
    CHECK(xfer(p, {0x01, 0x55, 0x00, 0x00, 0x00}, &ok) == Bytes{0xFF, 0x41, 0x5A, 0x00, 0x00});
    CHECK(ok);
}

TEST_CASE("DS2 pad: serialize round trip keeps mode, config, lock, maps and state") {
    Ds2Pad a;
    xfer(a, {0x01, 0x43, 0x00, 0x01, 0x00});
    xfer(a, cfg(0x44, 0x01, 0x03));
    xfer(a, cfg(0x4D, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF));
    input::PadState st;
    st.buttons = 0x1234;
    st.lx = 7;
    a.set_state(st);
    MemoryStream save;
    a.serialize(save);
    REQUIRE(save.ok());
    Ds2Pad b;
    MemoryStream load(save.data());
    b.serialize(load);
    REQUIRE(load.ok());
    CHECK(b.mode() == a.mode());
    CHECK(b.config_mode());
    CHECK(b.locked());
    CHECK(b.state() == a.state());
    CHECK(xfer(b, cfg(0x4D)) == xfer(a, cfg(0x4D)));
    CHECK(xfer(b, cfg(0x43, 0x00)) == xfer(a, cfg(0x43, 0x00)));
    CHECK(xfer(b, poll(9)) == xfer(a, poll(9)));
}
