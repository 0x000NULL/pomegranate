// SPU2 register rules (moved from iop_devices_test.cpp at M6; lane S owns
// this file and extends it with voices, AutoDMA and reverb).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <vector>

#include "common/counters.h"
#include "common/savestate.h"
#include "common/scheduler.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"
#include "iop/spu2/spu2.h"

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
    Spu2 spu2;

    Fix() : intc(CoreLine{&rec, &irq_fn}), spu2(intc, &clock) {
        intc.reset();
        intc.set_mask(0xFFFFFFFFu);
        spu2.bind(sched);
        spu2.reset();
        g_counters.clear();
    }
};

}  // namespace

// --- Spu2 -------------------------------------------------------------------------------

TEST_CASE("IOP devices: SPU2 generic register store/readback (per core)") {
    Fix f;
    f.spu2.write(spu2::core::reg(0, spu2::core::ATTR), 2, 0x1234u);
    f.spu2.write(spu2::core::reg(1, spu2::core::ATTR), 2, 0x5678u);
    CHECK(f.spu2.read(spu2::core::reg(0, spu2::core::ATTR), 2) == 0x1234u);
    CHECK(f.spu2.read(spu2::core::reg(1, spu2::core::ATTR), 2) == 0x5678u);
}

TEST_CASE("IOP devices: SPU2 TSA/DATA stores to SPU RAM and auto-increments") {
    Fix f;
    f.spu2.write(spu2::core::reg(0, spu2::core::TSA_HI), 2, 0);
    f.spu2.write(spu2::core::reg(0, spu2::core::TSA_LO), 2, 0x100);
    f.spu2.write(spu2::core::reg(0, spu2::core::DATA), 2, 0x1234u);
    f.spu2.write(spu2::core::reg(0, spu2::core::DATA), 2, 0x5678u);
    // Re-point TSA at 0x100 and read back through DATA.
    f.spu2.write(spu2::core::reg(0, spu2::core::TSA_LO), 2, 0x100);
    CHECK(f.spu2.read(spu2::core::reg(0, spu2::core::DATA), 2) == 0x1234u);
    CHECK(f.spu2.read(spu2::core::reg(0, spu2::core::DATA), 2) == 0x5678u);
}

TEST_CASE("IOP devices: SPU2 DMA port (ch4/ch7) stores into SPU RAM at TSA") {
    Fix f;
    f.spu2.write(spu2::core::reg(1, spu2::core::TSA_LO), 2, 0x200);
    IopDmaPort& p = f.spu2.port(1);
    const u8 src[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
    CHECK(p.dma_to_device(src, 6) == 6u);
    f.spu2.write(spu2::core::reg(1, spu2::core::TSA_LO), 2, 0x200);
    CHECK(f.spu2.read(spu2::core::reg(1, spu2::core::DATA), 2) == 0x2211u);
    CHECK(f.spu2.read(spu2::core::reg(1, spu2::core::DATA), 2) == 0x4433u);
    CHECK(f.spu2.read(spu2::core::reg(1, spu2::core::DATA), 2) == 0x6655u);
}

TEST_CASE("IOP devices: SPU2 IRQA hit raises INTC line SPU (9) only with ATTR IRQ enable") {
    Fix f;
    f.spu2.write(spu2::core::reg(0, spu2::core::IRQA_HI), 2, 0);
    f.spu2.write(spu2::core::reg(0, spu2::core::IRQA_LO), 2, 0x300);
    // ATTR bit 6 clear: a hit is ignored.
    f.spu2.write(spu2::core::reg(0, spu2::core::TSA_LO), 2, 0x300);
    f.spu2.write(spu2::core::reg(0, spu2::core::DATA), 2, 0x1111u);
    CHECK((f.intc.stat() & (1u << intc::SPU)) == 0);
    CHECK(f.rec.rises == 0);
    // SD_ENABLE_IRQ (bit 6): the same hit raises line 9.
    f.spu2.write(spu2::core::reg(0, spu2::core::ATTR), 2, 0x40);
    f.spu2.write(spu2::core::reg(0, spu2::core::TSA_LO), 2, 0x300);
    f.spu2.write(spu2::core::reg(0, spu2::core::DATA), 2, 0x1111u);
    CHECK((f.intc.stat() & (1u << intc::SPU)) != 0);
    CHECK(f.rec.rises == 1);
}

TEST_CASE("IOP devices: SPU2 serialize round trip (registers and RAM)") {
    Fix f;
    f.spu2.write(spu2::core::reg(0, spu2::core::TSA_LO), 2, 0x400);
    f.spu2.write(spu2::core::reg(0, spu2::core::DATA), 2, 0xBEEFu);
    MemoryStream save;
    f.spu2.serialize(save);
    REQUIRE(save.ok());
    Fix g;
    MemoryStream load(save.data());
    g.spu2.serialize(load);
    REQUIRE(load.ok());
    g.spu2.write(spu2::core::reg(0, spu2::core::TSA_LO), 2, 0x400);
    CHECK(g.spu2.read(spu2::core::reg(0, spu2::core::DATA), 2) == 0xBEEFu);
}
