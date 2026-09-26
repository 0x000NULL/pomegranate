// SIO2 register rules (moved from iop_devices_test.cpp at M6; lane P owns
// this file and extends it with the pad / memory-card protocol).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <vector>

#include "common/counters.h"
#include "common/input.h"
#include "common/savestate.h"
#include "common/scheduler.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"
#include "iop/sio2.h"

using namespace ps2;
using namespace ps2::iop;

namespace {

struct IrqRec {
    bool level = false;
    int rises = 0;
};
void irq_fn(void* self, bool level) {
    auto* r = static_cast<IrqRec*>(self);
    if (level && !r->level) ++r->rises;
    r->level = level;
}

struct Fix {
    Scheduler sched;
    Cycles clock = 0;
    IrqRec rec;
    IopIntc intc;
    Sio2 sio2;

    Fix() : intc(CoreLine{&rec, &irq_fn}), sio2(intc) {
        intc.reset();
        intc.set_mask(0xFFFFFFFFu);
        sio2.reset();
        g_counters.clear();
    }
};

}  // namespace

// --- Sio2 -------------------------------------------------------------------------------

TEST_CASE("IOP devices: SIO2 RECV1 reports 'no device' and FIFO_OUT always yields 0xFF") {
    Fix f;
    CHECK(f.sio2.read(sio2::RECV1, 4) == sio2::recv1::VALUE_DISCONNECTED);
    for (int i = 0; i < 8; ++i) CHECK(f.sio2.read(sio2::FIFO_OUT, 1) == 0xFFu);
}

TEST_CASE("IOP devices: SIO2 CTRL.START completes at once and raises INTC SIO2 (17)") {
    Fix f;
    f.sio2.write(sio2::SEND3 + 0, 4, 5u << sio2::send3::RX_SIZE_SHIFT);
    f.sio2.write(sio2::CTRL, 4, sio2::CTRL_RESET_VALUE | sio2::ctrl::START);
    CHECK((f.sio2.read(sio2::CTRL, 4) & sio2::ctrl::START) == 0);  // momentary trigger, self-clears
    CHECK((f.sio2.read(sio2::ISTAT, 4) & sio2::istat::TR_COMP) != 0);
    CHECK(f.rec.rises == 1);
    CHECK((f.intc.stat() & (1u << intc::SIO2)) != 0);
}

TEST_CASE("IOP devices: SIO2 ISTAT write acknowledges (write value back to clear)") {
    Fix f;
    f.sio2.write(sio2::CTRL, 4, sio2::CTRL_RESET_VALUE | sio2::ctrl::START);
    REQUIRE((f.sio2.read(sio2::ISTAT, 4) & sio2::istat::TR_COMP) != 0);
    f.sio2.write(sio2::ISTAT, 4, sio2::istat::TR_COMP);
    CHECK((f.sio2.read(sio2::ISTAT, 4) & sio2::istat::TR_COMP) == 0);
}

TEST_CASE("IOP devices: SIO2 DMA ports (ch11 in / ch12 out)") {
    Fix f;
    IopDmaPort& in = f.sio2.in_port();
    IopDmaPort& out = f.sio2.out_port();
    const u8 src[4] = {1, 2, 3, 4};
    CHECK(in.dma_to_device(src, 4) == 4u);
    u8 dst[4] = {};
    CHECK(out.dma_from_device(dst, 4) == 4u);
    for (u8 b : dst) CHECK(b == 0xFFu);
}

TEST_CASE("IOP devices: SIO2 serialize round trip") {
    Fix f;
    f.sio2.write(sio2::send1(2), 4, 0xABCDu);
    MemoryStream save;
    f.sio2.serialize(save);
    REQUIRE(save.ok());
    Fix g;
    MemoryStream load(save.data());
    g.sio2.serialize(load);
    REQUIRE(load.ok());
    CHECK(g.sio2.read(sio2::send1(2), 4) == 0xABCDu);
}

// --- transfer model (M6 lane P) -----------------------------------------------------------

namespace {

constexpr u32 desc(unsigned port, u32 tx, u32 rx, u32 flags = sio2::send3::NORMAL_TR) {
    return port | flags | (tx << sio2::send3::TX_SIZE_SHIFT) | (rx << sio2::send3::RX_SIZE_SHIFT);
}

/// What ps2sdk sio2man's sio2_transfer does for a FIFO transfer.
std::vector<u8> fifo_transfer(Fix& f, const std::vector<u32>& descs, const std::vector<u8>& in, u32 out_size) {
    f.sio2.write(sio2::CTRL, 4, f.sio2.read(sio2::CTRL, 4) | sio2::ctrl::RESET);
    for (unsigned i = 0; i < 16; ++i) f.sio2.write(sio2::SEND3 + 4u * i, 4, i < descs.size() ? descs[i] : 0u);
    for (u8 b : in) f.sio2.write(sio2::FIFO_IN, 1, b);
    f.sio2.write(sio2::CTRL, 4, f.sio2.read(sio2::CTRL, 4) | sio2::ctrl::START);
    std::vector<u8> out;
    for (u32 i = 0; i < out_size; ++i) out.push_back(static_cast<u8>(f.sio2.read(sio2::FIFO_OUT, 1)));
    return out;
}

}  // namespace

TEST_CASE("IOP devices: SIO2 CTRL RESET bits are strobes; the START write keeps queued bytes") {
    Fix f;
    f.sio2.write(sio2::CTRL, 4, sio2::CTRL_RESET_VALUE);
    CHECK(f.sio2.read(sio2::CTRL, 4) == (sio2::CTRL_RESET_VALUE & ~sio2::ctrl::RESET));
    // sio2man: CTRL | 0x0C, queue, CTRL | 0x01 -> a pad answers the poll.
    const auto out = fifo_transfer(f, {desc(0, 5, 5)}, {0x01, 0x42, 0x00, 0x00, 0x00}, 5);
    CHECK(out == std::vector<u8>{0xFF, 0x41, 0x5A, 0xFF, 0xFF});
    CHECK(f.sio2.read(sio2::RECV1, 4) == sio2::recv1::VALUE_CONNECTED);
    CHECK(f.sio2.pad_commands() == 1);
    CHECK(f.sio2.pad(0).polls() == 1);
}

TEST_CASE("IOP devices: SIO2 splits one queue across several descriptors and ports") {
    Fix f;
    // Pad 1, card slot 1 (empty), pad 2 - one transfer, FIFO in and out.
    const std::vector<u8> in = {0x01, 0x42, 0x00, 0x00, 0x00,  // port 0
                                0x81, 0x11, 0x00, 0x00,        // port 2
                                0x01, 0x42, 0x00, 0x00, 0x00};  // port 1
    input::PadState st;
    st.buttons = static_cast<u16>(0xFFFF & ~sio2::pad::button::CIRCLE);
    f.sio2.pad(1).set_state(st);
    const auto out = fifo_transfer(f, {desc(0, 5, 5), desc(2, 4, 4), desc(1, 5, 5)}, in, 14);
    CHECK(out == std::vector<u8>{0xFF, 0x41, 0x5A, 0xFF, 0xFF,  //
                                 0xFF, 0xFF, 0xFF, 0xFF,        //
                                 0xFF, 0x41, 0x5A, 0xFF, 0xDF});
    const u32 r1 = f.sio2.read(sio2::RECV1, 4);
    CHECK(r1 == (sio2::recv1::VALUE_CONNECTED | sio2::recv1::ERROR_BITS | sio2::recv1::slot_error(1)));
    // padman's per-slot checks: bit 13 clear, slot 0 and 2 answered.
    CHECK((r1 & 0x2000u) == 0);
    CHECK((r1 & sio2::recv1::slot_error(0)) == 0);
    CHECK((r1 & sio2::recv1::slot_error(2)) == 0);
    CHECK(f.sio2.pad_commands() == 2);
    CHECK(f.sio2.card_commands() == 1);
    CHECK(f.sio2.card(0).probes() == 1);
    CHECK(f.rec.rises == 1);
    // FIFO_OUT past the replies reads FF.
    CHECK(f.sio2.read(sio2::FIFO_OUT, 1) == 0xFFu);
}

TEST_CASE("IOP devices: SIO2 unplugged pad reports no device in RECV1") {
    Fix f;
    input::PadState st;
    st.connected = false;
    f.sio2.pad(0).set_state(st);
    const auto out = fifo_transfer(f, {desc(0, 5, 5)}, {0x01, 0x42, 0x00, 0x00, 0x00}, 5);
    CHECK(out == std::vector<u8>{0xFF, 0xFF, 0xFF, 0xFF, 0xFF});
    CHECK(f.sio2.read(sio2::RECV1, 4) == sio2::recv1::VALUE_DISCONNECTED);
}

TEST_CASE("IOP devices: SIO2 RECV1 passes Sony ds2o's transfer check only for an answered pad") {
    // ds2o 2.02 (.text+0x12E8): a transfer failed iff (RECV1 >> 14) & 3.
    Fix f;
    fifo_transfer(f, {desc(0, 5, 5)}, {0x01, 0x42, 0x00, 0x00, 0x00}, 5);
    CHECK(((f.sio2.read(sio2::RECV1, 4) >> 14) & 3u) == 0);
    input::PadState st;
    st.connected = false;
    f.sio2.pad(0).set_state(st);
    fifo_transfer(f, {desc(0, 5, 5)}, {0x01, 0x42, 0x00, 0x00, 0x00}, 5);
    CHECK(((f.sio2.read(sio2::RECV1, 4) >> 14) & 3u) != 0);
}

TEST_CASE("IOP devices: SIO2 DMA transfer - ch11 blocks in, completion waits for ch12, one reply per block") {
    Fix f;
    const u32 flags = sio2::send3::TX_DMA | sio2::send3::RX_DMA | sio2::send3::NORMAL_TR;
    f.sio2.write(sio2::CTRL, 4, sio2::CTRL_RESET_VALUE | sio2::ctrl::TR_COMP_INTR_EN);
    f.sio2.write(sio2::SEND3 + 0, 4, desc(0, 5, 5, flags));
    f.sio2.write(sio2::SEND3 + 4, 4, desc(3, 4, 4, flags));  // empty card slot 2
    f.sio2.write(sio2::SEND3 + 8, 4, 0);
    f.sio2.write(sio2::CTRL, 4, f.sio2.read(sio2::CTRL, 4) | sio2::ctrl::START);
    CHECK((f.sio2.read(sio2::ISTAT, 4) & sio2::istat::TR_COMP) == 0);  // waiting for ch11

    constexpr u32 kBlock = 0x90;  // mcman's in_dma.size 0x24 words
    std::vector<u8> in(2 * kBlock, 0xEE);
    const u8 poll[5] = {0x01, 0x42, 0x00, 0x00, 0x00};
    const u8 probe[4] = {0x81, 0x11, 0x00, 0x00};
    std::memcpy(in.data(), poll, 5);
    std::memcpy(in.data() + kBlock, probe, 4);
    CHECK(f.sio2.in_port().dma_to_device(in.data(), static_cast<u32>(in.size())) == in.size());
    CHECK((f.sio2.read(sio2::ISTAT, 4) & sio2::istat::TR_COMP) == 0);  // waiting for ch12
    CHECK(f.sio2.pad_commands() == 1);
    CHECK(f.sio2.card_commands() == 1);

    std::vector<u8> out(2 * kBlock, 0x11);
    CHECK(f.sio2.out_port().dma_from_device(out.data(), static_cast<u32>(out.size())) == out.size());
    CHECK((f.sio2.read(sio2::ISTAT, 4) & sio2::istat::TR_COMP) != 0);
    CHECK(f.rec.rises == 1);
    CHECK(std::vector<u8>(out.begin(), out.begin() + 5) == std::vector<u8>{0xFF, 0x41, 0x5A, 0xFF, 0xFF});
    CHECK(std::vector<u8>(out.begin() + kBlock, out.begin() + kBlock + 4) ==
          std::vector<u8>{0xFF, 0xFF, 0xFF, 0xFF});
    // mcman's "card present" test fails for the empty slot.
    const u32 r1 = f.sio2.read(sio2::RECV1, 4);
    CHECK((r1 & sio2::recv1::MEMCARD_PRESENT_MASK) != sio2::recv1::MEMCARD_PRESENT_VALUE);
    CHECK((r1 & sio2::recv1::slot_error(1)) != 0);
    CHECK((r1 & sio2::recv1::slot_error(0)) == 0);
}

TEST_CASE("IOP devices: SIO2 serialize round trip mid-transfer (DMA replies pending)") {
    Fix f;
    const u32 flags = sio2::send3::TX_DMA | sio2::send3::RX_DMA | sio2::send3::NORMAL_TR;
    f.sio2.write(sio2::SEND3 + 0, 4, desc(0, 5, 5, flags));
    f.sio2.write(sio2::CTRL, 4, f.sio2.read(sio2::CTRL, 4) | sio2::ctrl::START);
    const u8 poll[8] = {0x01, 0x42, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    f.sio2.in_port().dma_to_device(poll, 8);
    MemoryStream save;
    f.sio2.serialize(save);
    REQUIRE(save.ok());
    Fix g;
    MemoryStream load(save.data());
    g.sio2.serialize(load);
    REQUIRE(load.ok());
    u8 a[8]{}, b[8]{};
    f.sio2.out_port().dma_from_device(a, 8);
    g.sio2.out_port().dma_from_device(b, 8);
    CHECK(std::memcmp(a, b, 8) == 0);
    CHECK(a[1] == 0x41);
    CHECK((g.sio2.read(sio2::ISTAT, 4) & sio2::istat::TR_COMP) != 0);
    CHECK(g.sio2.pad_commands() == 1);
}

TEST_CASE("IOP devices: SIO2 ch11 and ch12 both run before CTRL.START (delayed driver thread)") {
    Fix f;
    const u32 flags = sio2::send3::TX_DMA | sio2::send3::RX_DMA | sio2::send3::NORMAL_TR;
    f.sio2.write(sio2::CTRL, 4, f.sio2.read(sio2::CTRL, 4) | sio2::ctrl::RESET);
    f.sio2.write(sio2::SEND3 + 0, 4, desc(2, 5, 5, flags));
    f.sio2.write(sio2::SEND3 + 4, 4, 0);
    const u8 cmd[8] = {0x81, 0xF3, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    f.sio2.in_port().dma_to_device(cmd, 8);
    u8 out[8];
    std::memset(out, 0x11, sizeof out);
    f.sio2.out_port().dma_from_device(out, 8);
    CHECK(out[0] == 0xFF);
    CHECK(out[4] == 0xFF);
    CHECK((f.sio2.read(sio2::ISTAT, 4) & sio2::istat::TR_COMP) == 0);  // not before START
    CHECK(f.rec.rises == 0);
    f.sio2.write(sio2::CTRL, 4, f.sio2.read(sio2::CTRL, 4) | sio2::ctrl::START);
    CHECK((f.sio2.read(sio2::ISTAT, 4) & sio2::istat::TR_COMP) != 0);
    CHECK(f.rec.rises == 1);
    CHECK(f.sio2.card_commands() == 1);  // the queue ran once
    CHECK((f.sio2.read(sio2::RECV1, 4) & sio2::recv1::MEMCARD_PRESENT_MASK) != sio2::recv1::MEMCARD_PRESENT_VALUE);
}
