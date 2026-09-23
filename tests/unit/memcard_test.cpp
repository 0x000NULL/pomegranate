// Empty memory card slots (M6 lane P): every probe ps2sdk mcman sends
// (mcsio2.c) must see its "no card" condition - (RECV1 & 0xF000) != 0x1000
// and FF reply bytes - so McDetectCard resolves to a no-card error.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <vector>

#include "common/savestate.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"
#include "iop/memcard_port.h"
#include "iop/sio2.h"

using namespace ps2;
using namespace ps2::iop;

namespace {

void irq_nop(void*, bool) {}

struct McFix {
    IopIntc intc{CoreLine{nullptr, &irq_nop}};
    Sio2 sio2{intc};
    McFix() {
        intc.reset();
        sio2.reset();
    }
    /// Starts a queue the way sio2man does (CTRL | 0x0C, regs, FIFO, CTRL | 1).
    void start(const std::vector<u32>& descs, const std::vector<u8>& fifo) {
        sio2.write(sio2::CTRL, 4, sio2.read(sio2::CTRL, 4) | sio2::ctrl::RESET);
        for (unsigned i = 0; i < 16; ++i) sio2.write(sio2::SEND3 + 4u * i, 4, i < descs.size() ? descs[i] : 0u);
        for (u8 b : fifo) sio2.write(sio2::FIFO_IN, 1, b);
        sio2.write(sio2::CTRL, 4, sio2.read(sio2::CTRL, 4) | sio2::ctrl::START);
    }
    bool card_present() {
        return (sio2.read(sio2::RECV1, 4) & sio2::recv1::MEMCARD_PRESENT_MASK) ==
               sio2::recv1::MEMCARD_PRESENT_VALUE;
    }
};

/// mcman sio2packet_add regdata: ((port & 1) + 2) | 0x70 | size << 18 | size << 8.
constexpr u32 mc_regdata(unsigned port, u32 size) { return (((port & 1u) + 2u) & 3u) | 0x70u | (size << 18) | (size << 8); }

}  // namespace

TEST_CASE("Memory card: an empty slot never answers and counts every command") {
    MemCardPort c;
    const u8 in[4] = {0x81, 0x11, 0x00, 0x00};
    u8 out[4] = {1, 2, 3, 4};
    CHECK_FALSE(c.exchange(in, out));
    for (u8 b : out) CHECK(b == 0xFF);
    CHECK(c.probes() == 1);
    c.reset();
    CHECK(c.probes() == 0);
}

TEST_CASE("Memory card: mcman's PS2 probe (DMA 81 11, 0x90-byte blocks) sees no card in both slots") {
    for (unsigned port = 0; port < 2; ++port) {
        McFix f;
        f.start({mc_regdata(port, 4)}, {});
        std::vector<u8> in(0x90, 0);
        in[0] = 0x81;
        in[1] = 0x11;
        f.sio2.in_port().dma_to_device(in.data(), 0x90);
        std::vector<u8> out(0x90, 0);
        f.sio2.out_port().dma_from_device(out.data(), 0x90);
        CHECK((f.sio2.read(sio2::ISTAT, 4) & sio2::istat::TR_COMP) != 0);
        CHECK_FALSE(f.card_present());
        CHECK(out[3] == 0xFF);  // mcman_cardchanged also wants p[3] != 0x66
        CHECK(f.sio2.card(port).probes() == 1);
        CHECK(f.sio2.card(port ^ 1u).probes() == 0);
        CHECK(f.sio2.card_commands() == 1);
    }
}

TEST_CASE("Memory card: mcman's PS1 and PDA probes (FIFO 81 52 / 81 58) see no card") {
    McFix f;
    // mcman_probePS1Card: regdata ((port & 1) + 2) | 0x000c0340, 3 bytes.
    f.start({2u | 0x000c0340u}, {0x81, 0x52, 0x00});
    u8 r[3];
    for (u8& b : r) b = static_cast<u8>(f.sio2.read(sio2::FIFO_OUT, 1));
    CHECK_FALSE(f.card_present());
    CHECK(r[2] != 0x5A);
    // mcman_probePDACard: (port & 3) | 0x00140540, 5 bytes.
    f.start({3u | 0x00140540u}, {0x81, 0x58, 0x00, 0x00, 0x00});
    CHECK_FALSE(f.card_present());
    CHECK(f.sio2.card(0).probes() == 1);
    CHECK(f.sio2.card(1).probes() == 1);
}

TEST_CASE("Memory card: serialize round trip") {
    MemCardPort a;
    const u8 in[2] = {0x81, 0x11};
    u8 out[2];
    a.exchange(in, out);
    a.exchange(in, out);
    MemoryStream save;
    a.serialize(save);
    REQUIRE(save.ok());
    MemCardPort b;
    MemoryStream load(save.data());
    b.serialize(load);
    REQUIRE(load.ok());
    CHECK(b.probes() == 2);
}
