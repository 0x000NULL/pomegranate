// EE DMAC (lane S): the register file (store/readback, padding vs. genuinely
// unmapped offsets), D_STAT CIS/CIM semantics and the INT1 level, starting a
// non-SIF0 channel (completes at once, M4 owns real transfers), D_ENABLER/W,
// and the ch5 SIF0 dest-chain engine (fed directly through ::ps2::sif::Sif, no
// HleKernel/Machine involved - hle_calls_test.cpp covers the guest-visible,
// end-to-end path through the syscalls and interrupt delivery).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "common/memory.h"
#include "common/savestate.h"
#include "common/scheduler.h"
#include "ee/ee_dmac.h"
#include "ee/ee_regs.h"
#include "sif/sif.h"

using namespace ps2;
using namespace ps2::ee;

namespace {

struct Fix {
    Scheduler sched;
    EeMemory ee;
    IopMemory iop;
    ::ps2::sif::Sif sif;
    EeDmac dmac;
    bool int1 = false;
    int int1_changes = 0;

    Fix() : sif(sched, ee, iop), dmac(sched, IrqLine{this, &Fix::on_int1}, ee, iop, sif) {
        sif.bind(sched);
        sif.reset();
        dmac.bind(sched);
        dmac.reset();
        sif.set_ee_dmac(&dmac);
    }
    static void on_int1(void* self, bool level) {
        auto* f = static_cast<Fix*>(self);
        f->int1 = level;
        ++f->int1_changes;
    }
};

}  // namespace

TEST_CASE("EE DMAC: channel registers store and read back; padding is silent, unmapped offsets are counted") {
    Fix f;
    f.dmac.write32(dmac::SIF0_BASE + dmac::MADR, 0x12345670u);
    CHECK(f.dmac.read32(dmac::SIF0_BASE + dmac::MADR) == 0x12345670u);
    f.dmac.write32(dmac::VIF0_BASE + dmac::QWC, 42u);
    CHECK(f.dmac.read32(dmac::VIF0_BASE + dmac::QWC) == 42u);
    f.dmac.write32(dmac::GIF_BASE + dmac::SADR, 0x3F0u);
    CHECK(f.dmac.read32(dmac::GIF_BASE + dmac::SADR) == 0x3F0u);
    f.dmac.write32(dmac::TO_SPR_BASE + dmac::TADR, 0x7Fu);
    CHECK(f.dmac.read32(dmac::TO_SPR_BASE + dmac::TADR) == 0x7Fu);
    f.dmac.write32(dmac::FROM_IPU_BASE + dmac::ASR0, 1u);
    f.dmac.write32(dmac::FROM_IPU_BASE + dmac::ASR1, 2u);
    CHECK(f.dmac.read32(dmac::FROM_IPU_BASE + dmac::ASR0) == 1u);
    CHECK(f.dmac.read32(dmac::FROM_IPU_BASE + dmac::ASR1) == 2u);

    // Padding within a register's 16-byte slot: silent, reads 0, ignores
    // writes, never counted.
    g_counters.clear();
    CHECK(f.dmac.read32(dmac::SIF0_BASE + dmac::MADR + 4u) == 0);
    f.dmac.write32(dmac::SIF0_BASE + dmac::MADR + 8u, 0xDEADu);
    CHECK(f.dmac.read32(dmac::SIF0_BASE + dmac::MADR) == 0x12345670u);  // untouched
    CHECK(!g_counters.any_unimpl());

    // A genuinely unmapped offset inside the block is counted like an
    // unrouted hub block.
    FILE* old = g_log.sink();
    g_log.set_sink(nullptr);
    CHECK(f.dmac.read32(dmac::SIF0_BASE + 0x60u) == 0);
    f.dmac.write32(dmac::SIF0_BASE + 0x70u, 1u);
    g_log.set_sink(old);
    CHECK(g_counters.get(Cat::unmapped, dmac::SIF0_BASE + 0x60u) == 1);
    CHECK(g_counters.get(Cat::unmapped, dmac::SIF0_BASE + 0x70u) == 1);
    g_counters.clear();
}

TEST_CASE("EE DMAC: the control block and D_ENABLER/D_ENABLEW store and read back") {
    Fix f;
    CHECK(f.dmac.read32(dmac::D_ENABLER) == dmac::D_ENABLER_BOOT_VALUE);  // reset value
    f.dmac.write32(dmac::D_CTRL, 0x1u);
    CHECK(f.dmac.read32(dmac::D_CTRL) == 0x1u);
    f.dmac.write32(dmac::D_PCR, 0x80000001u);
    CHECK(f.dmac.read32(dmac::D_PCR) == 0x80000001u);
    f.dmac.write32(dmac::D_SQWC, 0x00100002u);
    CHECK(f.dmac.read32(dmac::D_SQWC) == 0x00100002u);
    f.dmac.write32(dmac::D_RBSR, 0xFF0u);
    CHECK(f.dmac.read32(dmac::D_RBSR) == 0xFF0u);
    f.dmac.write32(dmac::D_RBOR, 0x01000000u);
    CHECK(f.dmac.read32(dmac::D_RBOR) == 0x01000000u);
    f.dmac.write32(dmac::D_STADR, 0x2000u);
    CHECK(f.dmac.read32(dmac::D_STADR) == 0x2000u);
    f.dmac.write32(dmac::D_ENABLEW, 0u);
    CHECK(f.dmac.read32(dmac::D_ENABLER) == 0u);
}

TEST_CASE("EE DMAC: D_STAT CIS write-1-clears, CIM write-1-toggles; INT1 = CIS & CIM") {
    Fix f;
    f.int1_changes = 0;  // Fix's own reset() unconditionally pushes level=false once
    // Starting VIF0 (a non-SIF0, non-real channel at M3) completes at once
    // and sets CIS0 (STUB-counted; ee_io_hub_test.cpp / hle_calls_test.cpp
    // cover the STUB and the interrupt-delivery paths respectively).
    f.dmac.write32(dmac::VIF0_BASE + dmac::CHCR, dmac::chcr::STR);
    CHECK((f.dmac.chcr(dmac::CH_VIF0) & dmac::chcr::STR) == 0);  // completed: STR cleared again
    CHECK((f.dmac.stat() & dmac::stat::cis(dmac::CH_VIF0)) != 0);
    CHECK(!f.int1);  // CIS0 alone, no CIM0 yet: not asserted

    f.dmac.write32(dmac::D_STAT, dmac::stat::cim(dmac::CH_VIF0));  // toggle CIM0 on
    CHECK(f.int1);
    CHECK(f.int1_changes == 1);
    f.dmac.write32(dmac::D_STAT, dmac::stat::cim(dmac::CH_VIF0));  // toggle CIM0 off again
    CHECK(!f.int1);
    CHECK(f.int1_changes == 2);

    f.dmac.write32(dmac::D_STAT, dmac::stat::cim(dmac::CH_VIF0));  // back on: level rises again
    CHECK(f.int1_changes == 3);
    f.dmac.write32(dmac::D_STAT, dmac::stat::cis(dmac::CH_VIF0));  // W1C clears CIS0
    CHECK(!f.int1);
    CHECK(f.int1_changes == 4);
    CHECK((f.dmac.stat() & dmac::stat::cim(dmac::CH_VIF0)) != 0);  // CIM survives a CIS write
}

TEST_CASE("EE DMAC: ack() and set_irq_enabled() (the kernel's DMAC dispatcher / _EnableDmac-DisableDmac)") {
    Fix f;
    f.dmac.set_irq_enabled(3, true);
    CHECK((f.dmac.stat() & dmac::stat::cim(3)) != 0);
    // Drive CIS3 the same way a completed non-SIF0 channel does: starting
    // FROM_IPU (channel 3) sets CIS3.
    f.dmac.write32(dmac::FROM_IPU_BASE + dmac::CHCR, dmac::chcr::STR);
    CHECK((f.dmac.stat() & dmac::stat::cis(3)) != 0);
    CHECK(f.int1);
    f.dmac.ack(3);
    CHECK((f.dmac.stat() & dmac::stat::cis(3)) == 0);
    CHECK(!f.int1);
    f.dmac.set_irq_enabled(3, false);
    CHECK((f.dmac.stat() & dmac::stat::cim(3)) == 0);
}

TEST_CASE("EE DMAC: ch5 dest-chain engine drains the SIF0 queue, stopping only on an IRQ tag with TIE") {
    Fix f;
    u8 a[16], b[16];
    for (unsigned i = 0; i < 16; ++i) a[i] = static_cast<u8>(i), b[i] = static_cast<u8>(0x80 + i);
    std::memcpy(f.iop.ram + 0x100, a, 16);
    std::memcpy(f.iop.ram + 0x200, b, 16);

    ::ps2::sif::Transfer list[2]{};
    list[0].src = 0x100;
    list[0].dest = 0x1000;
    list[0].bytes = 16;
    list[0].attr = 0;  // no IRQ tag: ch5 keeps draining
    list[1].src = 0x200;
    list[1].dest = 0x2000;
    list[1].bytes = 16;
    list[1].attr = ::ps2::sif::kAttrIntO;
    CHECK(f.sif.iop_set_dma(list, 2) == 1);

    // Nothing moves until ch5 is armed with SifSetDChain.
    f.sched.advance_to(1000);
    CHECK(std::memcmp(f.ee.ram + 0x1000, a, 16) != 0);

    f.dmac.sif0_set_dchain();
    CHECK(f.dmac.chcr(EeDmac::kChSif0) == (dmac::chcr::STR | dmac::chcr::TIE | dmac::chcr::MOD_CHAIN));
    f.sched.advance_to(1000 + 16);  // list[0] lands (no IRQ tag): drains straight into list[1]
    CHECK(std::memcmp(f.ee.ram + 0x1000, a, 16) == 0);
    CHECK((f.dmac.chcr(EeDmac::kChSif0) & dmac::chcr::STR) != 0);  // still running
    CHECK((f.dmac.stat() & dmac::stat::cis(EeDmac::kChSif0)) == 0);

    f.sched.advance_to(1000 + 16 + 16);  // list[1] lands (IRQ tag + TIE): ch5 stops
    CHECK(std::memcmp(f.ee.ram + 0x2000, b, 16) == 0);
    CHECK((f.dmac.chcr(EeDmac::kChSif0) & dmac::chcr::STR) == 0);
    CHECK((f.dmac.stat() & dmac::stat::cis(EeDmac::kChSif0)) != 0);
    CHECK(f.sif.iop_dma_stat(1) == -1);
}

TEST_CASE("EE DMAC: SifStopDma clears ch5 STR and cancels the pending step") {
    Fix f;
    u8 payload[16];
    for (unsigned i = 0; i < 16; ++i) payload[i] = static_cast<u8>(0xE0 + i);
    std::memcpy(f.iop.ram + 0x100, payload, 16);
    ::ps2::sif::Transfer t{};
    t.src = 0x100;
    t.dest = 0x1000;
    t.bytes = 16;
    t.attr = ::ps2::sif::kAttrIntO;
    CHECK(f.sif.iop_set_dma(&t, 1) == 1);
    f.dmac.sif0_set_dchain();
    f.dmac.sif0_stop();
    CHECK((f.dmac.chcr(EeDmac::kChSif0) & dmac::chcr::STR) == 0);
    f.sched.advance_to(1000);  // the step never fires: SifStopDma cancelled it
    CHECK(f.sif.iop_dma_stat(1) == 0);  // still queued/moving from Sif's point of view
    CHECK(std::memcmp(f.ee.ram + 0x1000, payload, 16) != 0);  // nothing landed
    // Re-arming resumes where the queue left off.
    f.dmac.sif0_set_dchain();
    f.sched.advance_to(1016);
    CHECK(std::memcmp(f.ee.ram + 0x1000, payload, 16) == 0);
    CHECK(f.sif.iop_dma_stat(1) == -1);
}

TEST_CASE("EE DMAC: a guest CHCR write with STR cleared on ch5 stops it exactly like SifStopDma") {
    Fix f;
    ::ps2::sif::Transfer t{};
    t.bytes = 16;
    t.attr = ::ps2::sif::kAttrIntO;
    CHECK(f.sif.iop_set_dma(&t, 1) == 1);
    f.dmac.sif0_set_dchain();
    f.dmac.write32(dmac::SIF0_BASE + dmac::CHCR, 0);  // guest clears STR directly
    CHECK((f.dmac.chcr(EeDmac::kChSif0) & dmac::chcr::STR) == 0);
    f.sched.advance_to(1000);
    CHECK(f.sif.iop_dma_stat(1) == 0);  // never consumed
}

TEST_CASE("EE DMAC: save/load round-trips the register file and a pending ch5 step") {
    Fix f;
    u8 payload[16];
    for (unsigned i = 0; i < 16; ++i) payload[i] = static_cast<u8>(0x50 + i);
    // A real save state also carries EE/IOP RAM (Machine serializes
    // EeMemory/IopMemory); this test seeds both machines' RAM identically
    // to isolate the Sif/EeDmac state round trip.
    std::memcpy(f.iop.ram + 0x100, payload, 16);
    f.dmac.write32(dmac::VIF1_BASE + dmac::MADR, 0x00123450u);
    f.dmac.set_irq_enabled(EeDmac::kChSif0, true);
    ::ps2::sif::Transfer t{};
    t.src = 0x100;
    t.dest = 0x1000;
    t.bytes = 16;
    t.attr = ::ps2::sif::kAttrIntO;
    CHECK(f.sif.iop_set_dma(&t, 1) == 1);
    f.dmac.sif0_set_dchain();

    MemoryStream save;
    f.sched.serialize(save);
    f.sif.serialize(save);
    f.dmac.serialize(save);
    REQUIRE(save.ok());

    Scheduler sched2;
    EeMemory ee2;
    IopMemory iop2;
    std::memcpy(iop2.ram + 0x100, payload, 16);
    ::ps2::sif::Sif sif2(sched2, ee2, iop2);
    sif2.bind(sched2);
    EeDmac dmac2(sched2, IrqLine{}, ee2, iop2, sif2);
    dmac2.bind(sched2);
    sif2.set_ee_dmac(&dmac2);
    MemoryStream load(save.data());
    sched2.serialize(load);
    sif2.serialize(load);
    dmac2.serialize(load);
    REQUIRE_MESSAGE(load.ok(), load.error());
    dmac2.sync();

    CHECK(dmac2.read32(dmac::VIF1_BASE + dmac::MADR) == 0x00123450u);
    CHECK(dmac2.chcr(EeDmac::kChSif0) == f.dmac.chcr(EeDmac::kChSif0));
    sched2.advance_to(16);
    CHECK(std::memcmp(ee2.ram + 0x1000, payload, 16) == 0);
    CHECK(sif2.iop_dma_stat(1) == -1);
}
