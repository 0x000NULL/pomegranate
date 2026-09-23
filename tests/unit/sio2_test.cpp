// SIO2 register rules (moved from iop_devices_test.cpp at M6; lane P owns
// this file and extends it with the pad / memory-card protocol).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <vector>

#include "common/counters.h"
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
