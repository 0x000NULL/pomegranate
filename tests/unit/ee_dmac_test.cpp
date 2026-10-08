// EE DMAC (lane S): the register file (store/readback, padding vs. genuinely
// unmapped offsets), D_STAT CIS/CIM semantics and the INT1 level, starting a
// non-SIF0 channel (completes at once, M4 owns real transfers), D_ENABLER/W,
// and the ch5 SIF0 dest-chain engine (fed directly through ::ps2::sif::Sif, no
// HleKernel/Machine involved - hle_calls_test.cpp covers the guest-visible,
// end-to-end path through the syscalls and interrupt delivery).
// M4/M5 (lane D): the source engine, kick(), the scratchpad channels 8/9
// (normal, chain, destination chain, interleave) and CPCOND0.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <algorithm>
#include <cstring>
#include <span>
#include <vector>

#include "common/counters.h"
#include "common/log.h"
#include "common/memory.h"
#include "common/savestate.h"
#include "common/scheduler.h"
#include "common/sync_probe.h"
#include "ee/ee_dmac.h"
#include "ee/ee_regs.h"
#include "sif/sif.h"
#include "support/ee_fixture.h"
#include "support/mips_asm.h"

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

// --- M4: the source engine (lane D) -------------------------------------------------

namespace {

/// Records every quadword it accepts; `limit` caps how many it takes per
/// push (a stall when fewer than offered), `pushes` counts calls.
struct RecSink final : DmaSink {
    std::vector<u128> got;
    size_t limit = static_cast<size_t>(-1);
    int pushes = 0;
    size_t push(std::span<const u128> qw) override {
        ++pushes;
        const size_t n = std::min(qw.size(), limit);
        for (size_t i = 0; i < n; ++i) got.push_back(qw[i]);
        return n;
    }
    const char* name() const override { return "rec"; }
};

u128 qw4(u32 a, u32 b, u32 c, u32 d) {
    u128 q{};
    q.w[0] = a;
    q.w[1] = b;
    q.w[2] = c;
    q.w[3] = d;
    return q;
}

void put(u8* base, u32 off, const u128& q) { std::memcpy(base + off, &q, 16); }

/// A source-chain DMAtag quadword.
u128 tag(u32 id, u32 qwc, u32 addr = 0, bool irq = false, u32 hi0 = 0, u32 hi1 = 0) {
    const u32 lo = (qwc & 0xFFFFu) | (id << 28) | (irq ? 0x80000000u : 0u);
    return qw4(lo, addr, hi0, hi1);
}

/// Data quadword n (easy to recognise in the sink).
u128 dq(u32 n) { return qw4(0xD0000000u | n, n, n, n); }

bool same(const u128& a, const u128& b) { return std::memcmp(&a, &b, 16) == 0; }

/// Advances like the Machine does: one event deadline at a time, so every
/// callback sees now == its own scheduled time.
void run_to(Scheduler& s, Cycles t) {
    while (s.now() < t) s.advance_to(std::min(s.next_deadline(), t));
}

struct SrcFix : Fix {
    RecSink sink;
    SrcFix() {
        dmac.attach_sink(dmac::CH_VIF0, &sink);
        dmac.attach_sink(dmac::CH_VIF1, &sink);
        dmac.attach_sink(dmac::CH_GIF, &sink);
    }
    u32 reg(unsigned ch, u32 r) { return dmac.read32(dmac::channel_base(ch) + r); }
    void set(unsigned ch, u32 r, u32 v) { dmac.write32(dmac::channel_base(ch) + r, v); }
    bool running(unsigned ch) { return (dmac.chcr(ch) & dmac::chcr::STR) != 0; }
    bool cis(unsigned ch) { return (dmac.stat() & dmac::stat::cis(ch)) != 0; }
};

constexpr u32 kNormal = dmac::chcr::STR | dmac::chcr::DIR;                          // 0x101
constexpr u32 kChain = dmac::chcr::STR | dmac::chcr::DIR | dmac::chcr::MOD_CHAIN;  // 0x105

}  // namespace

TEST_CASE("EE DMAC: normal mode moves QWC quadwords from RAM at kEeCyclesPerQw per quadword") {
    SrcFix f;
    for (u32 i = 0; i < 3; ++i) put(f.ee.ram, 0x1000 + i * 16, dq(i));
    f.set(dmac::CH_GIF, dmac::MADR, 0x1000);
    f.set(dmac::CH_GIF, dmac::QWC, 3);
    f.set(dmac::CH_GIF, dmac::CHCR, kNormal);
    // M8 (lane X): the first step runs at the STR write itself: all three quadwords.
    REQUIRE(f.sink.got.size() == 3);
    for (u32 i = 0; i < 3; ++i) CHECK(same(f.sink.got[i], dq(i)));
    CHECK(f.reg(dmac::CH_GIF, dmac::MADR) == 0x1030u);
    CHECK(f.reg(dmac::CH_GIF, dmac::QWC) == 0u);
    CHECK(f.running(dmac::CH_GIF));  // completion is one step later: 3 qw of bus time
    const Cycles done = 3 * EeDmac::kEeCyclesPerQw;
    run_to(f.sched, done - 1);
    CHECK(f.running(dmac::CH_GIF));
    CHECK(!f.cis(dmac::CH_GIF));
    run_to(f.sched, done);
    CHECK(!f.running(dmac::CH_GIF));
    CHECK(f.cis(dmac::CH_GIF));
    CHECK(f.dmac.chcr(dmac::CH_GIF) == (kNormal & ~dmac::chcr::STR));
}

TEST_CASE("EE DMAC: the first step runs at the STR write, so a store after the kick does not reach the device") {
    // M8 (lane X), Final Fantasy X: a 9-quadword GIF packet on the stack is
    // kicked, then the next call's locals overwrite it. The DMAC has read it.
    SrcFix f;
    for (u32 i = 0; i < 9; ++i) put(f.ee.ram, 0x1000 + i * 16, dq(i));
    f.set(dmac::CH_GIF, dmac::MADR, 0x1000);
    f.set(dmac::CH_GIF, dmac::QWC, 9);
    f.set(dmac::CH_GIF, dmac::CHCR, kNormal);
    put(f.ee.ram, 0x1000, dq(1234));
    CHECK(f.running(dmac::CH_GIF));  // STR stays set for the transfer's bus time
    CHECK(!f.cis(dmac::CH_GIF));
    run_to(f.sched, 1000);
    REQUIRE(f.sink.got.size() == 9);
    CHECK(same(f.sink.got[0], dq(0)));
    CHECK(!f.running(dmac::CH_GIF));
}

TEST_CASE("EE DMAC: a CHCR write after the data has moved completes the transfer; STR starts the new one") {
    // M8 (lane X2), Beyond Good & Evil: two VIF0 chains kicked back to back
    // (QWC, TADR, CHCR twice, no wait between). Both reach the device.
    SrcFix f;
    u8* r = f.ee.ram;
    put(r, 0x2000, tag(dmatag::id::END, 2));
    put(r, 0x2010, dq(1));
    put(r, 0x2020, dq(2));
    put(r, 0x3000, tag(dmatag::id::END, 1));
    put(r, 0x3010, dq(3));
    f.set(dmac::CH_VIF0, dmac::QWC, 0);
    f.set(dmac::CH_VIF0, dmac::TADR, 0x2000);
    f.set(dmac::CH_VIF0, dmac::CHCR, kChain);
    REQUIRE(f.sink.got.size() == 2);
    CHECK(f.running(dmac::CH_VIF0));  // only the completion step is pending
    f.set(dmac::CH_VIF0, dmac::QWC, 0);
    f.set(dmac::CH_VIF0, dmac::TADR, 0x3000);
    f.set(dmac::CH_VIF0, dmac::CHCR, kChain);
    CHECK(f.cis(dmac::CH_VIF0));  // the first transfer completed at the CHCR write
    REQUIRE(f.sink.got.size() == 3);
    CHECK(same(f.sink.got[2], dq(3)));
    CHECK(f.running(dmac::CH_VIF0));
    run_to(f.sched, 1000);
    CHECK(!f.running(dmac::CH_VIF0));
    CHECK(f.reg(dmac::CH_VIF0, dmac::TADR) == 0x3000u);

    // A CHCR write while data is still to move changes nothing.
    for (u32 i = 0; i < 100; ++i) put(r, 0x10000 + i * 16, dq(i));
    f.set(dmac::CH_GIF, dmac::MADR, 0x10000);
    f.set(dmac::CH_GIF, dmac::QWC, 100);
    f.set(dmac::CH_GIF, dmac::CHCR, kNormal);
    REQUIRE(f.sink.got.size() == 3 + kDmaChunkQw);
    f.set(dmac::CH_GIF, dmac::CHCR, kNormal);
    CHECK(f.sink.got.size() == 3 + kDmaChunkQw);
    CHECK(!f.cis(dmac::CH_GIF));
    run_to(f.sched, 10000);
    CHECK(f.sink.got.size() == 3 + 100);
    CHECK(f.cis(dmac::CH_GIF));
}

TEST_CASE("EE DMAC: D_ENABLER.CPND holds every channel; clearing it resumes them at once") {
    // M8 (lane X2): an STR write while the DMAC is suspended moves nothing.
    SrcFix f;
    for (u32 i = 0; i < 3; ++i) put(f.ee.ram, 0x1000 + i * 16, dq(i));
    f.dmac.write32(dmac::D_ENABLEW, dmac::D_ENABLE_CPND);
    f.set(dmac::CH_GIF, dmac::MADR, 0x1000);
    f.set(dmac::CH_GIF, dmac::QWC, 3);
    f.set(dmac::CH_GIF, dmac::CHCR, kNormal);
    CHECK(f.sink.got.empty());
    run_to(f.sched, 1000);  // held across its polls
    CHECK(f.sink.got.empty());
    CHECK(f.running(dmac::CH_GIF));
    CHECK(f.reg(dmac::CH_GIF, dmac::QWC) == 3u);
    const Cycles t = f.sched.now();
    f.dmac.write32(dmac::D_ENABLEW, 0u);
    run_to(f.sched, t + 1);  // the kick: the first step at now + 1
    CHECK(f.sink.got.size() == 3);
    CHECK(f.running(dmac::CH_GIF));
    run_to(f.sched, t + 1 + 3 * EeDmac::kEeCyclesPerQw);
    CHECK(!f.running(dmac::CH_GIF));
    CHECK(f.cis(dmac::CH_GIF));

    // We Love Katamari's IPU library: a short normal transfer moves its data,
    // then (STR still set, completion pending) the DMAC is suspended and the
    // channel restarted in chain mode. The restart is a new chain transfer,
    // held until CPND clears; the old one completed at the CHCR write.
    f.dmac.write32(dmac::D_STAT, dmac::stat::cis(dmac::CH_GIF));
    put(f.ee.ram, 0x2000, tag(dmatag::id::END, 1));
    put(f.ee.ram, 0x2010, dq(7));
    f.set(dmac::CH_GIF, dmac::MADR, 0x1000);
    f.set(dmac::CH_GIF, dmac::QWC, 2);
    f.set(dmac::CH_GIF, dmac::CHCR, kNormal);
    REQUIRE(f.sink.got.size() == 5);
    CHECK(f.running(dmac::CH_GIF));
    f.dmac.write32(dmac::D_ENABLEW, dmac::D_ENABLE_CPND);
    f.set(dmac::CH_GIF, dmac::QWC, 0);
    f.set(dmac::CH_GIF, dmac::TADR, 0x2000);
    f.set(dmac::CH_GIF, dmac::CHCR, kChain);
    CHECK(f.cis(dmac::CH_GIF));
    CHECK((f.dmac.chcr(dmac::CH_GIF) & dmac::chcr::MOD_MASK) == dmac::chcr::MOD_CHAIN);
    CHECK(f.sink.got.size() == 5);  // held
    f.dmac.write32(dmac::D_ENABLEW, 0u);
    run_to(f.sched, f.sched.now() + 100);
    REQUIRE(f.sink.got.size() == 6);
    CHECK(same(f.sink.got[5], dq(7)));
    CHECK(!f.running(dmac::CH_GIF));
}

TEST_CASE("EE DMAC: a long normal transfer is chunked (kDmaChunkQw per step) with QWC-proportional timing") {
    SrcFix f;
    for (u32 i = 0; i < 100; ++i) put(f.ee.ram, 0x10000 + i * 16, dq(i));
    f.set(dmac::CH_VIF1, dmac::MADR, 0x10000);
    f.set(dmac::CH_VIF1, dmac::QWC, 100);
    f.set(dmac::CH_VIF1, dmac::CHCR, kNormal);
    const Cycles q = EeDmac::kEeCyclesPerQw;
    CHECK(f.sink.got.size() == kDmaChunkQw);  // M8: the first chunk moves at the STR write
    CHECK(f.reg(dmac::CH_VIF1, dmac::QWC) == 100u - kDmaChunkQw);
    const Cycles t2 = static_cast<Cycles>(kDmaChunkQw) * q;
    run_to(f.sched, t2 - 1);
    CHECK(f.sink.got.size() == kDmaChunkQw);
    run_to(f.sched, t2);
    REQUIRE(f.sink.got.size() == 100);
    CHECK(same(f.sink.got[99], dq(99)));
    const Cycles t3 = t2 + static_cast<Cycles>(100 - kDmaChunkQw) * q;
    run_to(f.sched, t3 - 1);
    CHECK(f.running(dmac::CH_VIF1));
    run_to(f.sched, t3);
    CHECK(!f.running(dmac::CH_VIF1));
    CHECK(f.cis(dmac::CH_VIF1));
}

TEST_CASE("EE DMAC: normal mode from the scratchpad (MADR bit 31 or a 0x70000000 address)") {
    SrcFix f;
    put(f.ee.spr, 0x100, dq(7));
    put(f.ee.spr, 0x3FF0, dq(8));
    f.set(dmac::CH_GIF, dmac::MADR, dmac::ADDR_SPR | 0x100u);
    f.set(dmac::CH_GIF, dmac::QWC, 1);
    f.set(dmac::CH_GIF, dmac::CHCR, kNormal);
    run_to(f.sched, 100);
    REQUIRE(f.sink.got.size() == 1);
    CHECK(same(f.sink.got[0], dq(7)));
    CHECK(f.reg(dmac::CH_GIF, dmac::MADR) == (dmac::ADDR_SPR | 0x110u));
    f.set(dmac::CH_GIF, dmac::MADR, 0x70003FF0u);
    f.set(dmac::CH_GIF, dmac::QWC, 1);
    f.set(dmac::CH_GIF, dmac::CHCR, kNormal);
    run_to(f.sched, 200);
    REQUIRE(f.sink.got.size() == 2);
    CHECK(same(f.sink.got[1], dq(8)));
    CHECK(!f.running(dmac::CH_GIF));
}

TEST_CASE("EE DMAC: kseg addresses reach EE RAM; an out-of-range MADR/TADR is counted and ends the transfer") {
    SrcFix f;
    put(f.ee.ram, 0x2000, dq(1));
    f.set(dmac::CH_GIF, dmac::MADR, 0x20002000u);  // uncached mirror of RAM
    f.set(dmac::CH_GIF, dmac::QWC, 1);
    f.set(dmac::CH_GIF, dmac::CHCR, kNormal);
    run_to(f.sched, 100);
    REQUIRE(f.sink.got.size() == 1);
    CHECK(same(f.sink.got[0], dq(1)));

    g_counters.clear();
    FILE* old = g_log.sink();
    g_log.set_sink(nullptr);
    f.set(dmac::CH_GIF, dmac::MADR, 0x02000000u);  // just past 32 MB
    f.set(dmac::CH_GIF, dmac::QWC, 4);
    f.set(dmac::CH_GIF, dmac::CHCR, kNormal);
    run_to(f.sched, 200);
    CHECK(f.sink.got.size() == 1);
    CHECK(!f.running(dmac::CH_GIF));
    CHECK(f.cis(dmac::CH_GIF));
    CHECK(g_counters.get(Cat::unmapped, 0x02000000u) == 1);

    // A chain whose TADR is unmapped.
    f.set(dmac::CH_GIF, dmac::QWC, 0);
    f.set(dmac::CH_GIF, dmac::TADR, 0x0FFF0000u);
    f.set(dmac::CH_GIF, dmac::CHCR, kChain);
    run_to(f.sched, 300);
    g_log.set_sink(old);
    CHECK(!f.running(dmac::CH_GIF));
    CHECK(g_counters.get(Cat::unmapped, 0x0FFF0000u) == 1);
    g_counters.clear();
}

TEST_CASE("EE DMAC: normal mode with QWC = 0 completes at once; interleave mode is a counted STUB") {
    SrcFix f;
    f.set(dmac::CH_GIF, dmac::QWC, 0);
    f.set(dmac::CH_GIF, dmac::CHCR, kNormal);
    CHECK(!f.running(dmac::CH_GIF));
    CHECK(f.cis(dmac::CH_GIF));
    f.dmac.ack(dmac::CH_GIF);

    g_counters.clear();
    f.set(dmac::CH_GIF, dmac::QWC, 4);
    f.set(dmac::CH_GIF, dmac::CHCR, dmac::chcr::STR | dmac::chcr::DIR | dmac::chcr::MOD_INTERLEAVE);
    CHECK(!f.running(dmac::CH_GIF));
    CHECK(f.cis(dmac::CH_GIF));
    CHECK(g_counters.total(Cat::stub) >= 1);
    run_to(f.sched, 1000);
    CHECK(f.sink.got.empty());
    g_counters.clear();
}

TEST_CASE("EE DMAC: source chain CNT/NEXT/REF/CALL/RET/END walk, registers and CHCR tag bits") {
    SrcFix f;
    u8* r = f.ee.ram;
    put(r, 0x2000, tag(dmatag::id::CNT, 1));
    put(r, 0x2010, dq(1));
    put(r, 0x2020, tag(dmatag::id::NEXT, 1, 0x3000));
    put(r, 0x2030, dq(2));
    put(r, 0x3000, tag(dmatag::id::REF, 2, 0x4000));
    put(r, 0x4000, dq(3));
    put(r, 0x4010, dq(4));
    put(r, 0x3010, tag(dmatag::id::CALL, 1, 0x5000));
    put(r, 0x3020, dq(5));
    put(r, 0x5000, tag(dmatag::id::RET, 1));
    put(r, 0x5010, dq(6));
    put(r, 0x3030, tag(dmatag::id::END, 1));
    put(r, 0x3040, dq(7));
    f.set(dmac::CH_GIF, dmac::QWC, 0);
    f.set(dmac::CH_GIF, dmac::TADR, 0x2000);
    f.set(dmac::CH_GIF, dmac::CHCR, kChain);
    // 6 tags + 7 data quadwords in the first step (at the STR write), then
    // one completion step.
    const Cycles q = EeDmac::kEeCyclesPerQw;
    const Cycles done = 13 * q;
    run_to(f.sched, done - 1);
    REQUIRE(f.sink.got.size() == 7);
    for (u32 i = 0; i < 7; ++i) CHECK(same(f.sink.got[i], dq(i + 1)));
    CHECK(f.running(dmac::CH_GIF));
    run_to(f.sched, done);
    CHECK(!f.running(dmac::CH_GIF));
    CHECK(f.cis(dmac::CH_GIF));
    CHECK(f.reg(dmac::CH_GIF, dmac::TADR) == 0x3030u);  // END leaves TADR on itself
    CHECK(f.reg(dmac::CH_GIF, dmac::MADR) == 0x3050u);
    CHECK(f.reg(dmac::CH_GIF, dmac::QWC) == 0u);
    CHECK(f.reg(dmac::CH_GIF, dmac::ASR0) == 0x3030u);  // CALL's return address
    CHECK(dmac::chcr_asp(f.dmac.chcr(dmac::CH_GIF)) == 0);
    CHECK((f.dmac.chcr(dmac::CH_GIF) >> 16) == 0x7000u);  // END tag bits 31..16
}

TEST_CASE("EE DMAC: nested CALLs use ASR0/ASR1 and RET unwinds; REFE ends; RET at ASP 0 ends") {
    SrcFix f;
    u8* r = f.ee.ram;
    put(r, 0x1000, tag(dmatag::id::CALL, 0, 0x2000));  // ASR0 = 0x1010
    put(r, 0x2000, tag(dmatag::id::CALL, 1, 0x3000));  // data 0x2010, ASR1 = 0x2020
    put(r, 0x2010, dq(1));
    put(r, 0x3000, tag(dmatag::id::RET, 1));  // data 0x3010, back to 0x2020
    put(r, 0x3010, dq(2));
    put(r, 0x2020, tag(dmatag::id::RET, 0));  // back to 0x1010
    put(r, 0x1010, tag(dmatag::id::REFE, 1, 0x6000));
    put(r, 0x6000, dq(3));
    f.set(dmac::CH_VIF0, dmac::TADR, 0x1000);
    f.set(dmac::CH_VIF0, dmac::CHCR, kChain);
    run_to(f.sched, 1000);
    REQUIRE(f.sink.got.size() == 3);
    CHECK(same(f.sink.got[2], dq(3)));
    CHECK(!f.running(dmac::CH_VIF0));
    CHECK(f.reg(dmac::CH_VIF0, dmac::ASR0) == 0x1010u);
    CHECK(f.reg(dmac::CH_VIF0, dmac::ASR1) == 0x2020u);
    CHECK(f.reg(dmac::CH_VIF0, dmac::TADR) == 0x1020u);  // REFE: TADR += 16
    CHECK(f.reg(dmac::CH_VIF0, dmac::MADR) == 0x6010u);

    // RET with ASP = 0 ends the transfer after its data.
    put(r, 0x7000, tag(dmatag::id::RET, 1));
    put(r, 0x7010, dq(4));
    put(r, 0x7020, tag(dmatag::id::END, 1));
    f.set(dmac::CH_VIF0, dmac::QWC, 0);
    f.set(dmac::CH_VIF0, dmac::TADR, 0x7000);
    f.set(dmac::CH_VIF0, dmac::CHCR, kChain);
    run_to(f.sched, 2000);
    REQUIRE(f.sink.got.size() == 4);
    CHECK(same(f.sink.got[3], dq(4)));
    CHECK(!f.running(dmac::CH_VIF0));
}

TEST_CASE("EE DMAC: CHCR.TTE sends {0, tag bits 127..64} before each tag's data") {
    SrcFix f;
    put(f.ee.ram, 0x2000, tag(dmatag::id::CNT, 1, 0, false, 0x11111111u, 0x22222222u));
    put(f.ee.ram, 0x2010, dq(1));
    put(f.ee.ram, 0x2020, tag(dmatag::id::END, 0, 0, false, 0x33333333u, 0x44444444u));
    f.set(dmac::CH_VIF1, dmac::TADR, 0x2000);
    f.set(dmac::CH_VIF1, dmac::CHCR, kChain | dmac::chcr::TTE);
    run_to(f.sched, 1000);
    REQUIRE(f.sink.got.size() == 3);
    CHECK(same(f.sink.got[0], qw4(0, 0, 0x11111111u, 0x22222222u)));
    CHECK(same(f.sink.got[1], dq(1)));
    CHECK(same(f.sink.got[2], qw4(0, 0, 0x33333333u, 0x44444444u)));
    CHECK(!f.running(dmac::CH_VIF1));
}

TEST_CASE("EE DMAC: an IRQ tag ends the chain after its data only when CHCR.TIE is set") {
    SrcFix f;
    put(f.ee.ram, 0x2000, tag(dmatag::id::CNT, 1, 0, true));
    put(f.ee.ram, 0x2010, dq(1));
    put(f.ee.ram, 0x2020, tag(dmatag::id::END, 1));
    put(f.ee.ram, 0x2030, dq(2));
    f.set(dmac::CH_GIF, dmac::TADR, 0x2000);
    f.set(dmac::CH_GIF, dmac::CHCR, kChain | dmac::chcr::TIE);
    run_to(f.sched, 1000);
    REQUIRE(f.sink.got.size() == 1);
    CHECK(!f.running(dmac::CH_GIF));
    CHECK(f.cis(dmac::CH_GIF));
    CHECK(f.reg(dmac::CH_GIF, dmac::TADR) == 0x2020u);  // ready to continue with the next tag
    CHECK((f.dmac.chcr(dmac::CH_GIF) & 0x80000000u) != 0);  // IRQ bit in CHCR.TAG

    // Without TIE the IRQ bit is ignored.
    f.sink.got.clear();
    f.set(dmac::CH_GIF, dmac::TADR, 0x2000);
    f.set(dmac::CH_GIF, dmac::CHCR, kChain);
    run_to(f.sched, 2000);
    CHECK(f.sink.got.size() == 2);
    CHECK(!f.running(dmac::CH_GIF));
}

TEST_CASE("EE DMAC: chain started with QWC > 0 sends MADR data first, CHCR.TAG deciding the end") {
    SrcFix f;
    put(f.ee.ram, 0x1000, dq(1));
    put(f.ee.ram, 0x2000, tag(dmatag::id::END, 1));
    put(f.ee.ram, 0x2010, dq(2));
    // CHCR.TAG = a CNT tag: continue with TADR after the data.
    f.set(dmac::CH_GIF, dmac::MADR, 0x1000);
    f.set(dmac::CH_GIF, dmac::QWC, 1);
    f.set(dmac::CH_GIF, dmac::TADR, 0x2000);
    f.set(dmac::CH_GIF, dmac::CHCR, kChain | (dmatag::id::CNT << 28));
    run_to(f.sched, 1000);
    REQUIRE(f.sink.got.size() == 2);
    CHECK(same(f.sink.got[0], dq(1)));
    CHECK(same(f.sink.got[1], dq(2)));
    // CHCR.TAG = END: only the MADR data.
    f.sink.got.clear();
    f.set(dmac::CH_GIF, dmac::MADR, 0x1000);
    f.set(dmac::CH_GIF, dmac::QWC, 1);
    f.set(dmac::CH_GIF, dmac::TADR, 0x2000);
    f.set(dmac::CH_GIF, dmac::CHCR, kChain | (dmatag::id::END << 28));
    run_to(f.sched, 2000);
    CHECK(f.sink.got.size() == 1);
    CHECK(!f.running(dmac::CH_GIF));
    CHECK(f.reg(dmac::CH_GIF, dmac::TADR) == 0x2000u);
}

TEST_CASE("EE DMAC: a sink accepting fewer quadwords stalls; the rest is retried kDmaStallPoll later") {
    // toIPU's sink does not promise a kick (M12 S4): it is polled.
    SrcFix f;
    f.dmac.attach_sink(dmac::CH_TO_IPU, &f.sink);
    for (u32 i = 0; i < 3; ++i) put(f.ee.ram, 0x1000 + i * 16, dq(i));
    f.sink.limit = 1;
    f.set(dmac::CH_TO_IPU, dmac::MADR, 0x1000);
    f.set(dmac::CH_TO_IPU, dmac::QWC, 3);
    f.set(dmac::CH_TO_IPU, dmac::CHCR, kNormal);
    const Cycles q = EeDmac::kEeCyclesPerQw;
    CHECK(f.sink.got.size() == 1);  // the first step, at the STR write
    CHECK(f.reg(dmac::CH_TO_IPU, dmac::MADR) == 0x1010u);
    CHECK(f.reg(dmac::CH_TO_IPU, dmac::QWC) == 2u);
    run_to(f.sched, kDmaStallPoll - 1);
    CHECK(f.sink.got.size() == 1);
    run_to(f.sched, kDmaStallPoll);
    CHECK(f.sink.got.size() == 2);
    run_to(f.sched, 2 * kDmaStallPoll);
    REQUIRE(f.sink.got.size() == 3);
    for (u32 i = 0; i < 3; ++i) CHECK(same(f.sink.got[i], dq(i)));
    // The last retry accepted everything offered: normal pacing again.
    run_to(f.sched, 2 * kDmaStallPoll + q - 1);
    CHECK(f.running(dmac::CH_TO_IPU));
    run_to(f.sched, 2 * kDmaStallPoll + q);
    CHECK(!f.running(dmac::CH_TO_IPU));
}

TEST_CASE("EE DMAC: a VIF / GIF sink that refuses waits for kick(), the backstop only catches a lost one") {
    // M12 S4 (DECISIONS #125): VIF0/VIF1/GIF always kick a stalled channel
    // when they can take data again, so it is not polled.
    SrcFix f;
    for (u32 i = 0; i < 3; ++i) put(f.ee.ram, 0x1000 + i * 16, dq(i));
    f.sink.limit = 1;
    f.set(dmac::CH_GIF, dmac::MADR, 0x1000);
    f.set(dmac::CH_GIF, dmac::QWC, 3);
    f.set(dmac::CH_GIF, dmac::CHCR, kNormal);
    CHECK(f.sink.got.size() == 1);
    run_to(f.sched, 100 * kDmaStallPoll);
    CHECK(f.sink.got.size() == 1);  // no poll
    f.dmac.kick(dmac::CH_GIF);      // at now + 1
    run_to(f.sched, f.sched.now() + 1);
    CHECK(f.sink.got.size() == 2);
    // No kick this time: the backstop retries (a lost wake, counted).
    const u64 lost = probe::g_sync.dma_lost_wake;
    const Cycles at = f.sched.now();
    run_to(f.sched, at + kDmaStallBackstop - 1);
    CHECK(f.sink.got.size() == 2);
    run_to(f.sched, at + kDmaStallBackstop);
    REQUIRE(f.sink.got.size() == 3);
    CHECK(probe::g_sync.dma_lost_wake == lost + 1);
    for (u32 i = 0; i < 3; ++i) CHECK(same(f.sink.got[i], dq(i)));
    run_to(f.sched, f.sched.now() + EeDmac::kEeCyclesPerQw);
    CHECK(!f.running(dmac::CH_GIF));

    // A TTE tag quadword refused: the tag is re-read and resent at the kick.
    f.sink.got.clear();
    f.sink.limit = 0;
    put(f.ee.ram, 0x2000, tag(dmatag::id::END, 1, 0, false, 5, 6));
    put(f.ee.ram, 0x2010, dq(9));
    f.set(dmac::CH_VIF1, dmac::TADR, 0x2000);
    f.set(dmac::CH_VIF1, dmac::CHCR, kChain | dmac::chcr::TTE);
    run_to(f.sched, f.sched.now() + 1000);
    CHECK(f.sink.got.empty());
    CHECK(f.running(dmac::CH_VIF1));
    CHECK(f.reg(dmac::CH_VIF1, dmac::TADR) == 0x2000u);
    f.sink.limit = static_cast<size_t>(-1);
    f.dmac.kick(dmac::CH_VIF1);
    run_to(f.sched, f.sched.now() + 1000);
    REQUIRE(f.sink.got.size() == 2);
    CHECK(same(f.sink.got[0], qw4(0, 0, 5, 6)));
    CHECK(same(f.sink.got[1], dq(9)));
    CHECK(!f.running(dmac::CH_VIF1));
}

TEST_CASE("EE DMAC: clearing STR mid-transfer stops the channel, keeps MADR/QWC, and STR resumes it") {
    SrcFix f;
    for (u32 i = 0; i < 100; ++i) put(f.ee.ram, 0x10000 + i * 16, dq(i));
    f.set(dmac::CH_GIF, dmac::MADR, 0x10000);
    f.set(dmac::CH_GIF, dmac::QWC, 100);
    f.set(dmac::CH_GIF, dmac::CHCR, kNormal);
    run_to(f.sched, EeDmac::kEeCyclesPerQw);
    REQUIRE(f.sink.got.size() == kDmaChunkQw);
    f.set(dmac::CH_GIF, dmac::CHCR, kNormal & ~dmac::chcr::STR);
    run_to(f.sched, 10000);
    CHECK(f.sink.got.size() == kDmaChunkQw);
    CHECK(!f.cis(dmac::CH_GIF));
    CHECK(f.reg(dmac::CH_GIF, dmac::QWC) == 100u - kDmaChunkQw);
    CHECK(f.reg(dmac::CH_GIF, dmac::MADR) == 0x10000u + kDmaChunkQw * 16u);
    f.set(dmac::CH_GIF, dmac::CHCR, kNormal);
    run_to(f.sched, 20000);
    REQUIRE(f.sink.got.size() == 100);
    CHECK(same(f.sink.got[99], dq(99)));
    CHECK(f.cis(dmac::CH_GIF));
}

TEST_CASE("EE DMAC: CPCOND0 = ((~D_PCR.CPC | D_STAT.CIS) & 0x3FF) == 0x3FF, pushed on change") {
    SrcFix f;
    struct Rec {
        bool level = true;
        int changes = 0;
    } rec;
    f.dmac.set_cpcond_line(IrqLine{&rec, [](void* s, bool l) {
                                       auto* r = static_cast<Rec*>(s);
                                       r->level = l;
                                       ++r->changes;
                                   }});
    f.dmac.sync();
    CHECK(rec.level);  // D_PCR = 0: no channel watched
    CHECK(f.dmac.cpcond0());
    f.dmac.write32(dmac::D_PCR, 1u << dmac::CH_GIF);  // watch GIF, CIS2 clear
    CHECK(!f.dmac.cpcond0());
    CHECK(!rec.level);
    const int n = rec.changes;
    f.dmac.write32(dmac::D_PCR, (1u << dmac::CH_GIF) | dmac::pcr::PCE);  // CDE/PCE bits do not matter
    CHECK(rec.changes == n);  // unchanged level: nothing pushed
    // Complete a GIF transfer: CIS2 -> CPCOND0 true.
    put(f.ee.ram, 0x1000, dq(0));
    f.set(dmac::CH_GIF, dmac::MADR, 0x1000);
    f.set(dmac::CH_GIF, dmac::QWC, 1);
    f.set(dmac::CH_GIF, dmac::CHCR, kNormal);
    CHECK(!rec.level);
    run_to(f.sched, 100);
    CHECK(rec.level);
    // Watching two channels needs both.
    f.dmac.write32(dmac::D_PCR, (1u << dmac::CH_GIF) | (1u << dmac::CH_VIF1));
    CHECK(!rec.level);
    f.dmac.write32(dmac::D_STAT, dmac::stat::cis(dmac::CH_GIF));  // W1C: CIS2 off
    CHECK(!f.dmac.cpcond0());
    f.dmac.write32(dmac::D_PCR, 0x3FFu);
    CHECK(!f.dmac.cpcond0());
    f.dmac.write32(dmac::D_PCR, 0);
    CHECK(rec.level);
}

TEST_CASE("EE DMAC: a BC0F wait loop exits when the watched channel completes (CPCOND0 -> core)") {
    ps2::test::EeFixture cpu;
    Scheduler sched;
    IopMemory iop;
    ::ps2::sif::Sif sif(sched, cpu.mem, iop);
    sif.bind(sched);
    sif.reset();
    EeDmac dmac(sched, IrqLine{}, cpu.mem, iop, sif);
    dmac.bind(sched);
    RecSink sink;
    dmac.attach_sink(dmac::CH_GIF, &sink);
    dmac.set_cpcond_line(
        IrqLine{&cpu.core, [](void* s, bool l) { static_cast<ps2::ee::EeCore*>(s)->s.cpcond0 = l; }});
    dmac.reset();
    CHECK(cpu.core.s.cpcond0);
    namespace as = ps2::test::mips_asm;
    // loop: bc0f loop; nop; addiu r1, r0, 1
    cpu.load({as::bc0(opc::cop0::BC0F, -1), as::nop(), as::addiu(1, 0, 1)});
    dmac.write32(dmac::D_PCR, 1u << dmac::CH_GIF);
    CHECK(!cpu.core.s.cpcond0);
    dmac.write32(dmac::GIF_BASE + dmac::MADR, 0x1000);
    dmac.write32(dmac::GIF_BASE + dmac::QWC, 2);
    dmac.write32(dmac::GIF_BASE + dmac::CHCR, kNormal);
    cpu.run(20);
    CHECK(cpu.r64(1) == 0);  // still spinning
    CHECK(cpu.pc() < ps2::test::EeFixture::kBase + 8);
    run_to(sched, 1000);  // the transfer completes: CIS2
    CHECK(cpu.core.s.cpcond0);
    cpu.run(4);
    CHECK(cpu.r64(1) == 1);
    CHECK(sink.got.size() == 2);
}

TEST_CASE("EE DMAC: save/load mid-chain resumes the source engine identically") {
    SrcFix f;
    for (u32 i = 0; i < 80; ++i) put(f.ee.ram, 0x10010 + i * 16, dq(i));
    put(f.ee.ram, 0x10000, tag(dmatag::id::CNT, 80));
    put(f.ee.ram, 0x10510, tag(dmatag::id::END, 0));
    f.set(dmac::CH_GIF, dmac::TADR, 0x10000);
    f.set(dmac::CH_GIF, dmac::CHCR, kChain);
    run_to(f.sched, EeDmac::kEeCyclesPerQw);  // first chunk moved
    REQUIRE(f.sink.got.size() == kDmaChunkQw);  // the tag read + a full data chunk

    MemoryStream save;
    f.sched.serialize(save);
    f.sif.serialize(save);
    f.dmac.serialize(save);
    REQUIRE(save.ok());

    Scheduler sched2;
    EeMemory ee2;
    IopMemory iop2;
    std::memcpy(ee2.ram + 0x10000, f.ee.ram + 0x10000, 0x600);
    ::ps2::sif::Sif sif2(sched2, ee2, iop2);
    sif2.bind(sched2);
    EeDmac dmac2(sched2, IrqLine{}, ee2, iop2, sif2);
    dmac2.bind(sched2);
    RecSink sink2;
    dmac2.attach_sink(dmac::CH_GIF, &sink2);
    MemoryStream load(save.data());
    sched2.serialize(load);
    sif2.serialize(load);
    dmac2.serialize(load);
    REQUIRE_MESSAGE(load.ok(), load.error());
    dmac2.sync();

    run_to(f.sched, 10000);
    run_to(sched2, 10000);
    REQUIRE(sink2.got.size() == 80 - kDmaChunkQw);
    for (size_t i = 0; i < sink2.got.size(); ++i) CHECK(same(sink2.got[i], f.sink.got[kDmaChunkQw + i]));
    CHECK((dmac2.chcr(dmac::CH_GIF) & dmac::chcr::STR) == 0);
    CHECK((dmac2.stat() & dmac::stat::cis(dmac::CH_GIF)) != 0);
    CHECK(dmac2.read32(dmac::GIF_BASE + dmac::TADR) == f.reg(dmac::CH_GIF, dmac::TADR));
}

TEST_CASE("EE DMAC: INTC_STAT latches VBLANK_START while masked (Disgaea's SyncV spin)") {
    // SyncV writes 4 to INTC_STAT (ack VBLANK_START) and spins until bit 2
    // reads back set; the line is masked the whole time.
    Intc intc(IrqLine{});
    intc.reset();
    CHECK(!intc.enabled(intc::VBLANK_START));
    intc.raise(intc::VBLANK_START);
    intc.write32(intc::I_STAT, 4u);
    CHECK((intc.read32(intc::I_STAT) & 4u) == 0);
    intc.raise(intc::VBLANK_START);  // the next vblank
    CHECK((intc.read32(intc::I_STAT) & 4u) != 0);
    CHECK(!intc.int0_level());  // masked: no INT0
}

// --- M5 (lane D): kick(), scratchpad channels 8/9, interleave -------------------------

TEST_CASE("EE DMAC: kick() retries a stalled channel at now + 1; a non-stalled channel is untouched") {
    SrcFix f;
    for (u32 i = 0; i < 3; ++i) put(f.ee.ram, 0x1000 + i * 16, dq(i));
    f.sink.limit = 0;  // refuses everything
    f.set(dmac::CH_GIF, dmac::MADR, 0x1000);
    f.set(dmac::CH_GIF, dmac::QWC, 3);
    f.set(dmac::CH_GIF, dmac::CHCR, kNormal);
    const Cycles q = EeDmac::kEeCyclesPerQw;
    run_to(f.sched, q);  // first step: stalled, next poll at q + kDmaStallPoll
    CHECK(f.sink.got.empty());
    CHECK(f.sink.pushes == 1);
    run_to(f.sched, q + 10);
    f.sink.limit = static_cast<size_t>(-1);  // the device can take data again
    f.dmac.kick(dmac::CH_GIF);
    CHECK(f.sink.got.empty());  // nothing synchronous inside kick()
    run_to(f.sched, q + 11);    // retried at now + 1
    REQUIRE(f.sink.got.size() == 3);
    CHECK(f.sink.pushes == 2);
    // A second kick while running at bus pace changes nothing: completion
    // stays 3 quadwords after the retry.
    f.dmac.kick(dmac::CH_GIF);
    run_to(f.sched, q + 11 + 3 * q - 1);
    CHECK(f.running(dmac::CH_GIF));
    run_to(f.sched, q + 11 + 3 * q);
    CHECK(!f.running(dmac::CH_GIF));
    CHECK(f.sink.pushes == 2);
    // Kicking an idle channel, ch5 or an out-of-range channel is harmless.
    f.dmac.kick(dmac::CH_GIF);
    f.dmac.kick(EeDmac::kChSif0);
    f.dmac.kick(99);
    run_to(f.sched, 10000);
    CHECK(f.sink.pushes == 2);
}

TEST_CASE("EE DMAC: the stalled flag survives save/load and a kick after load still retries at once") {
    SrcFix f;
    put(f.ee.ram, 0x1000, dq(1));
    f.sink.limit = 0;
    f.set(dmac::CH_GIF, dmac::MADR, 0x1000);
    f.set(dmac::CH_GIF, dmac::QWC, 1);
    f.set(dmac::CH_GIF, dmac::CHCR, kNormal);
    run_to(f.sched, EeDmac::kEeCyclesPerQw);  // stalled
    MemoryStream save;
    f.sched.serialize(save);
    f.sif.serialize(save);
    f.dmac.serialize(save);
    REQUIRE(save.ok());

    Scheduler sched2;
    EeMemory ee2;
    IopMemory iop2;
    std::memcpy(ee2.ram + 0x1000, f.ee.ram + 0x1000, 16);
    ::ps2::sif::Sif sif2(sched2, ee2, iop2);
    sif2.bind(sched2);
    EeDmac dmac2(sched2, IrqLine{}, ee2, iop2, sif2);
    dmac2.bind(sched2);
    RecSink sink2;
    dmac2.attach_sink(dmac::CH_GIF, &sink2);
    MemoryStream load(save.data());
    sched2.serialize(load);
    sif2.serialize(load);
    dmac2.serialize(load);
    REQUIRE_MESSAGE(load.ok(), load.error());
    dmac2.sync();
    dmac2.kick(dmac::CH_GIF);
    run_to(sched2, sched2.now() + 1);
    REQUIRE(sink2.got.size() == 1);
    CHECK(same(sink2.got[0], dq(1)));
}

namespace {

constexpr u32 kFromSpr = dmac::CH_FROM_SPR;
constexpr u32 kToSpr = dmac::CH_TO_SPR;
constexpr u32 kGo = dmac::chcr::STR;
constexpr u32 kGoChain = dmac::chcr::STR | dmac::chcr::MOD_CHAIN;
constexpr u32 kGoIlv = dmac::chcr::STR | dmac::chcr::MOD_INTERLEAVE;

u128 spr_at(const EeMemory& m, u32 off) {
    u128 q;
    std::memcpy(&q, m.spr + off, 16);
    return q;
}
u128 ram_at(const EeMemory& m, u32 off) {
    u128 q;
    std::memcpy(&q, m.ram + off, 16);
    return q;
}

/// A destination-chain tag (fromSPR): ID, QWC, ADDR, IRQ.
u128 dtag(u32 id, u32 qwc, u32 addr, bool irq = false) {
    return qw4((qwc & 0xFFFFu) | (id << 28) | (irq ? 0x80000000u : 0u), addr, 0, 0);
}

/// Fills RAM [base, base + n qw) with dq(i).
void fill_ram(EeMemory& m, u32 base, u32 n) {
    for (u32 i = 0; i < n; ++i) put(m.ram, base + i * 16, dq(i));
}

}  // namespace

TEST_CASE("EE DMAC: SPR channels mask SADR to 0x3FF0 and drop the MADR SPR bit on write") {
    SrcFix f;
    f.set(kToSpr, dmac::SADR, 0x14u);
    CHECK(f.reg(kToSpr, dmac::SADR) == 0x10u);
    f.set(kToSpr, dmac::SADR, 0x81234028u);
    CHECK(f.reg(kToSpr, dmac::SADR) == 0x20u);
    f.set(kFromSpr, dmac::SADR, 0x6703802Cu);
    CHECK(f.reg(kFromSpr, dmac::SADR) == 0x20u);
    f.set(kToSpr, dmac::MADR, 0x80101230u);
    CHECK(f.reg(kToSpr, dmac::MADR) == 0x00101230u);
    f.set(kFromSpr, dmac::MADR, 0x80101230u);
    CHECK(f.reg(kFromSpr, dmac::MADR) == 0x00101230u);
    // Other channels keep both (M3/M4 behaviour).
    f.set(dmac::CH_GIF, dmac::MADR, 0x80000100u);
    CHECK(f.reg(dmac::CH_GIF, dmac::MADR) == 0x80000100u);
    // D_SQWC stores its two 8-bit fields only.
    f.dmac.write32(dmac::D_SQWC, 0xFFFFFFFFu);
    CHECK(f.dmac.read32(dmac::D_SQWC) == 0x00FF00FFu);
}

TEST_CASE("EE DMAC: toSPR / fromSPR normal mode move RAM <-> SPR at SADR with QWC-proportional timing") {
    SrcFix f;
    for (u32 i = 0; i < 3; ++i) put(f.ee.ram, 0x1000 + i * 16, dq(i));
    f.set(kToSpr, dmac::SADR, 0x20);
    f.set(kToSpr, dmac::MADR, 0x1000);
    f.set(kToSpr, dmac::QWC, 3);
    f.set(kToSpr, dmac::CHCR, kGo | dmac::chcr::DIR);  // DIR is ignored on SPR channels
    const Cycles q = EeDmac::kEeCyclesPerQw;
    run_to(f.sched, 3 * q - 1);  // M8: the first step ran at the STR write
    CHECK(f.running(kToSpr));
    for (u32 i = 0; i < 3; ++i) CHECK(same(spr_at(f.ee, 0x20 + i * 16), dq(i)));
    CHECK(f.reg(kToSpr, dmac::SADR) == 0x50u);
    CHECK(f.reg(kToSpr, dmac::MADR) == 0x1030u);
    CHECK(f.reg(kToSpr, dmac::QWC) == 0u);
    run_to(f.sched, 3 * q);
    CHECK(!f.running(kToSpr));
    CHECK(f.cis(kToSpr));
    CHECK(f.sink.got.empty());  // nothing went to a device

    // Read two back from SADR 0x30 into RAM 0x2000 (a kseg0 address).
    f.set(kFromSpr, dmac::SADR, 0x30);
    f.set(kFromSpr, dmac::MADR, 0x80002000u);
    f.set(kFromSpr, dmac::QWC, 2);
    f.set(kFromSpr, dmac::CHCR, kGo);
    run_to(f.sched, f.sched.now() + 100);
    CHECK(!f.running(kFromSpr));
    CHECK(f.cis(kFromSpr));
    CHECK(same(ram_at(f.ee, 0x2000), dq(1)));
    CHECK(same(ram_at(f.ee, 0x2010), dq(2)));
    CHECK(f.reg(kFromSpr, dmac::SADR) == 0x50u);
    CHECK(f.reg(kFromSpr, dmac::MADR) == 0x2020u);
}

TEST_CASE("EE DMAC: SADR wraps inside the 16 KB scratchpad; a MADR written with the SPR bit reads RAM") {
    SrcFix f;
    put(f.ee.ram, 0x1000, dq(1));
    put(f.ee.ram, 0x1010, dq(2));
    f.set(kToSpr, dmac::SADR, 0x3FF0);
    f.set(kToSpr, dmac::MADR, dmac::ADDR_SPR | 0x1000u);  // bit dropped: RAM 0x1000
    f.set(kToSpr, dmac::QWC, 2);
    f.set(kToSpr, dmac::CHCR, kGo);
    run_to(f.sched, 100);
    CHECK(same(spr_at(f.ee, 0x3FF0), dq(1)));
    CHECK(same(spr_at(f.ee, 0x0000), dq(2)));
    CHECK(f.reg(kToSpr, dmac::SADR) == 0x10u);
    // A 16 KB read starting at 0x3FF0 ends back at 0x3FF0.
    f.set(kFromSpr, dmac::SADR, 0x3FF0);
    f.set(kFromSpr, dmac::MADR, 0x10000);
    f.set(kFromSpr, dmac::QWC, 0x400);
    f.set(kFromSpr, dmac::CHCR, kGo);
    run_to(f.sched, 10000);
    CHECK(!f.running(kFromSpr));
    CHECK(f.reg(kFromSpr, dmac::SADR) == 0x3FF0u);
    CHECK(same(ram_at(f.ee, 0x10000), dq(1)));
    CHECK(same(ram_at(f.ee, 0x10010), dq(2)));
    CHECK(f.reg(kFromSpr, dmac::MADR) == 0x14000u);
}

TEST_CASE("EE DMAC: SPR channels: QWC 0 completes at once; a RAM side out of range is counted and ends") {
    SrcFix f;
    f.set(kToSpr, dmac::QWC, 0);
    f.set(kToSpr, dmac::CHCR, kGo);
    CHECK(!f.running(kToSpr));
    CHECK(f.cis(kToSpr));

    g_counters.clear();
    FILE* old = g_log.sink();
    g_log.set_sink(nullptr);
    f.set(kFromSpr, dmac::MADR, 0x01FFFFF0u);  // last RAM quadword, then past 32 MB
    f.set(kFromSpr, dmac::QWC, 2);
    f.set(kFromSpr, dmac::CHCR, kGo);
    run_to(f.sched, 100);
    CHECK(!f.running(kFromSpr));
    CHECK(f.cis(kFromSpr));
    CHECK(f.reg(kFromSpr, dmac::MADR) == 0x02000000u);
    CHECK(g_counters.get(Cat::unmapped, 0x02000000u) == 1);
    // The scratchpad itself is not a valid memory side for D8/D9.
    f.set(kToSpr, dmac::MADR, 0x70000000u);
    f.set(kToSpr, dmac::QWC, 1);
    f.set(kToSpr, dmac::CHCR, kGo);
    run_to(f.sched, 200);
    g_log.set_sink(old);
    CHECK(!f.running(kToSpr));
    CHECK(g_counters.get(Cat::unmapped, 0x70000000u) == 1);
    g_counters.clear();
}

TEST_CASE("EE DMAC: toSPR chain REFE/REF/END: SADR, MADR, TADR, CHCR tag, IRQ+TIE (dma/dmac/tagintr)") {
    SrcFix f;
    put(f.ee.ram, 0x1000, dq(5));
    put(f.ee.ram, 0x2000, tag(dmatag::id::REFE, 1, 0x1000));
    f.set(kToSpr, dmac::SADR, 0x14);
    f.set(kToSpr, dmac::TADR, 0x2000);
    f.set(kToSpr, dmac::QWC, 0);
    f.set(kToSpr, dmac::CHCR, kGoChain);
    run_to(f.sched, 100);
    CHECK(!f.running(kToSpr));
    CHECK(same(spr_at(f.ee, 0x10), dq(5)));
    CHECK(f.reg(kToSpr, dmac::SADR) == 0x20u);
    CHECK(f.reg(kToSpr, dmac::MADR) == 0x1010u);
    CHECK(f.reg(kToSpr, dmac::TADR) == 0x2010u);

    // REF(irq) / REF / END(0), TIE on: ends after the first REF.
    put(f.ee.ram, 0x3000, tag(dmatag::id::REF, 1, 0x1000, true));
    put(f.ee.ram, 0x3010, tag(dmatag::id::REF, 1, 0x1000));
    put(f.ee.ram, 0x3020, tag(dmatag::id::END, 0));
    f.dmac.write32(dmac::D_STAT, dmac::stat::cis(kToSpr));
    f.set(kToSpr, dmac::TADR, 0x3000);
    f.set(kToSpr, dmac::CHCR, kGoChain | dmac::chcr::TIE);
    run_to(f.sched, 200);
    CHECK(!f.running(kToSpr));
    CHECK(f.cis(kToSpr));
    CHECK((f.dmac.chcr(kToSpr) & dmac::chcr::TAG_MASK) == 0xB0000000u);
    CHECK(f.reg(kToSpr, dmac::TADR) == 0x3010u);
    // TIE off: the whole chain, TADR left on the END tag.
    f.dmac.write32(dmac::D_STAT, dmac::stat::cis(kToSpr));
    f.set(kToSpr, dmac::TADR, 0x3000);
    f.set(kToSpr, dmac::CHCR, kGoChain);
    run_to(f.sched, 300);
    CHECK(f.cis(kToSpr));
    CHECK((f.dmac.chcr(kToSpr) & dmac::chcr::TAG_MASK) == 0x70000000u);
    CHECK(f.reg(kToSpr, dmac::TADR) == 0x3020u);

    // REFE with QWC 0 moves nothing.
    put(f.ee.spr, 0x100, dq(0));
    put(f.ee.ram, 0x4000, tag(dmatag::id::REFE, 0, 0x1000));
    f.set(kToSpr, dmac::SADR, 0x100);
    f.set(kToSpr, dmac::TADR, 0x4000);
    f.set(kToSpr, dmac::CHCR, kGoChain);
    run_to(f.sched, 400);
    CHECK(same(spr_at(f.ee, 0x100), dq(0)));
    CHECK(f.reg(kToSpr, dmac::SADR) == 0x100u);
}

TEST_CASE("EE DMAC: toSPR chain with TTE writes the whole tag quadword into the SPR before the data") {
    // M8 (lane X2): the whole tag (GTA III rewrites its ID byte in the SPR).
    SrcFix f;
    put(f.ee.ram, 0x1000, dq(5));
    put(f.ee.ram, 0x2000, tag(dmatag::id::REFE, 1, 0x1000, false, 0xAAu, 0xBBu));
    f.set(kToSpr, dmac::SADR, 0);
    f.set(kToSpr, dmac::TADR, 0x2000);
    f.set(kToSpr, dmac::CHCR, kGoChain | dmac::chcr::TTE);
    run_to(f.sched, 100);
    CHECK(same(spr_at(f.ee, 0x00), tag(dmatag::id::REFE, 1, 0x1000, false, 0xAAu, 0xBBu)));
    CHECK(same(spr_at(f.ee, 0x10), dq(5)));
    CHECK(f.reg(kToSpr, dmac::SADR) == 0x20u);
}

TEST_CASE("EE DMAC: fromSPR destination chain reads CNT/END tags from the SPR stream") {
    SrcFix f;
    put(f.ee.spr, 0x100, dtag(dmatag::dest_id::CNT, 2, 0x5000));
    put(f.ee.spr, 0x110, dq(1));
    put(f.ee.spr, 0x120, dq(2));
    put(f.ee.spr, 0x130, dtag(dmatag::dest_id::END, 1, 0x6000));
    put(f.ee.spr, 0x140, dq(3));
    put(f.ee.spr, 0x150, dtag(dmatag::dest_id::CNT, 1, 0x7000));
    f.set(kFromSpr, dmac::SADR, 0x100);
    f.set(kFromSpr, dmac::QWC, 0);
    f.set(kFromSpr, dmac::CHCR, kGoChain);
    const Cycles q = EeDmac::kEeCyclesPerQw;
    run_to(f.sched, 5 * q - 1);  // 2 tags + 3 data quadwords at the STR write, then completion
    CHECK(f.running(kFromSpr));
    run_to(f.sched, 5 * q);
    CHECK(!f.running(kFromSpr));
    CHECK(f.cis(kFromSpr));
    CHECK(same(ram_at(f.ee, 0x5000), dq(1)));
    CHECK(same(ram_at(f.ee, 0x5010), dq(2)));
    CHECK(same(ram_at(f.ee, 0x6000), dq(3)));
    CHECK(f.reg(kFromSpr, dmac::SADR) == 0x150u);
    CHECK(f.reg(kFromSpr, dmac::MADR) == 0x6010u);
    CHECK((f.dmac.chcr(kFromSpr) & dmac::chcr::TAG_MASK) == 0x70000000u);

    // CNTS continues like CNT; an IRQ tag with TIE ends after its data.
    put(f.ee.spr, 0x200, dtag(dmatag::dest_id::CNTS, 1, 0x8000, true));
    put(f.ee.spr, 0x210, dq(4));
    put(f.ee.spr, 0x220, dtag(dmatag::dest_id::END, 1, 0x9000));
    put(f.ee.spr, 0x230, dq(5));
    f.set(kFromSpr, dmac::SADR, 0x200);
    f.set(kFromSpr, dmac::CHCR, kGoChain | dmac::chcr::TIE);
    run_to(f.sched, 500);
    CHECK(!f.running(kFromSpr));
    CHECK(same(ram_at(f.ee, 0x8000), dq(4)));
    CHECK(f.reg(kFromSpr, dmac::SADR) == 0x220u);
    CHECK((f.dmac.chcr(kFromSpr) & 0x80000000u) != 0);
    // Without TIE the IRQ bit is ignored.
    f.set(kFromSpr, dmac::SADR, 0x200);
    f.set(kFromSpr, dmac::CHCR, kGoChain);
    run_to(f.sched, 1000);
    CHECK(same(ram_at(f.ee, 0x9000), dq(5)));
    CHECK(f.reg(kFromSpr, dmac::SADR) == 0x240u);
}

TEST_CASE("EE DMAC: fromSPR chain with an undefined tag ID treats it as CNT (counted)") {
    SrcFix f;
    g_counters.clear();
    FILE* old = g_log.sink();
    g_log.set_sink(nullptr);
    put(f.ee.spr, 0x000, dtag(3, 1, 0x5000));
    put(f.ee.spr, 0x010, dq(1));
    put(f.ee.spr, 0x020, dtag(dmatag::dest_id::END, 0, 0x6000));
    f.set(kFromSpr, dmac::SADR, 0);
    f.set(kFromSpr, dmac::CHCR, kGoChain);
    run_to(f.sched, 100);
    g_log.set_sink(old);
    CHECK(!f.running(kFromSpr));
    CHECK(same(ram_at(f.ee, 0x5000), dq(1)));
    CHECK(g_counters.total(Cat::stub) >= 1);
    g_counters.clear();
}

TEST_CASE("EE DMAC: toSPR interleave: TQWC read, SQWC skipped in RAM after every block; SADR contiguous") {
    SrcFix f;
    fill_ram(f.ee, 0x10000, 64);
    // TQWC 1, SQWC 1, QWC 3: RAM qwords 0, 2, 4 -> SPR 0, 1, 2; MADR += 0x60.
    f.dmac.write32(dmac::D_SQWC, (1u << 16) | 1u);
    f.set(kToSpr, dmac::SADR, 0);
    f.set(kToSpr, dmac::MADR, 0x10000);
    f.set(kToSpr, dmac::QWC, 3);
    f.set(kToSpr, dmac::CHCR, kGoIlv);
    run_to(f.sched, 100);
    CHECK(!f.running(kToSpr));
    CHECK(f.cis(kToSpr));
    CHECK(same(spr_at(f.ee, 0x00), dq(0)));
    CHECK(same(spr_at(f.ee, 0x10), dq(2)));
    CHECK(same(spr_at(f.ee, 0x20), dq(4)));
    CHECK(f.reg(kToSpr, dmac::MADR) == 0x10060u);
    CHECK(f.reg(kToSpr, dmac::SADR) == 0x30u);

    // TQWC 3, SQWC 3, QWC 9: blocks {0,1,2} {6,7,8} {12,13,14}; MADR += 0x120.
    f.dmac.write32(dmac::D_SQWC, (3u << 16) | 3u);
    f.set(kToSpr, dmac::SADR, 0);
    f.set(kToSpr, dmac::MADR, 0x10000);
    f.set(kToSpr, dmac::QWC, 9);
    f.set(kToSpr, dmac::CHCR, kGoIlv);
    run_to(f.sched, 200);
    const u32 want[9] = {0, 1, 2, 6, 7, 8, 12, 13, 14};
    for (u32 i = 0; i < 9; ++i) CHECK(same(spr_at(f.ee, i * 16), dq(want[i])));
    CHECK(f.reg(kToSpr, dmac::MADR) == 0x10120u);
    CHECK(f.reg(kToSpr, dmac::SADR) == 0x90u);

    // The 8-bit fields: SQWC 257 acts as 1 and TQWC 257 as 1 (the guest
    // writes the whole word; interleave.expected), SQWC 256 as 0.
    f.dmac.write32(dmac::D_SQWC, (257u << 16) | 257u);
    f.set(kToSpr, dmac::SADR, 0);
    f.set(kToSpr, dmac::MADR, 0x10000);
    f.set(kToSpr, dmac::QWC, 2);
    f.set(kToSpr, dmac::CHCR, kGoIlv);
    run_to(f.sched, 300);
    CHECK(same(spr_at(f.ee, 0x10), dq(2)));
    CHECK(f.reg(kToSpr, dmac::MADR) == 0x10040u);
    f.dmac.write32(dmac::D_SQWC, (1u << 16) | 256u);
    f.set(kToSpr, dmac::MADR, 0x10000);
    f.set(kToSpr, dmac::QWC, 2);
    f.set(kToSpr, dmac::CHCR, kGoIlv);
    run_to(f.sched, 400);
    CHECK(f.reg(kToSpr, dmac::MADR) == 0x10020u);

    // Normal mode ignores D_SQWC.
    f.dmac.write32(dmac::D_SQWC, (1u << 16) | 1u);
    f.set(kToSpr, dmac::MADR, 0x10000);
    f.set(kToSpr, dmac::QWC, 3);
    f.set(kToSpr, dmac::CHCR, kGo);
    run_to(f.sched, 500);
    CHECK(f.reg(kToSpr, dmac::MADR) == 0x10030u);
}

TEST_CASE("EE DMAC: fromSPR interleave skips in RAM; TQWC 0 = 256; a QWC that ends mid-block completes (counted)") {
    SrcFix f;
    for (u32 i = 0; i < 4; ++i) put(f.ee.spr, i * 16, dq(i + 1));
    f.dmac.write32(dmac::D_SQWC, (1u << 16) | 1u);
    f.set(kFromSpr, dmac::SADR, 0);
    f.set(kFromSpr, dmac::MADR, 0x20000);
    f.set(kFromSpr, dmac::QWC, 3);
    f.set(kFromSpr, dmac::CHCR, kGoIlv);
    run_to(f.sched, 100);
    CHECK(!f.running(kFromSpr));
    CHECK(same(ram_at(f.ee, 0x20000), dq(1)));
    CHECK(same(ram_at(f.ee, 0x20010), u128{}));
    CHECK(same(ram_at(f.ee, 0x20020), dq(2)));
    CHECK(same(ram_at(f.ee, 0x20040), dq(3)));
    CHECK(f.reg(kFromSpr, dmac::MADR) == 0x20060u);
    CHECK(f.reg(kFromSpr, dmac::SADR) == 0x30u);

    // TQWC 0 with SQWC 0 over 1024 quadwords is one contiguous transfer.
    f.dmac.write32(dmac::D_SQWC, 0);
    f.set(kFromSpr, dmac::SADR, 0);
    f.set(kFromSpr, dmac::MADR, 0x40000);
    f.set(kFromSpr, dmac::QWC, 0x400);
    f.set(kFromSpr, dmac::CHCR, kGoIlv);
    run_to(f.sched, 10000);
    CHECK(!f.running(kFromSpr));
    CHECK(f.reg(kFromSpr, dmac::MADR) == 0x44000u);
    // TQWC 0 with SQWC 1 over 512 quadwords: blocks of 256, each followed by a skip.
    f.dmac.write32(dmac::D_SQWC, 1u);
    f.set(kFromSpr, dmac::MADR, 0x40000);
    f.set(kFromSpr, dmac::QWC, 0x200);
    f.set(kFromSpr, dmac::CHCR, kGoIlv);
    run_to(f.sched, 20000);
    CHECK(f.reg(kFromSpr, dmac::MADR) == 0x40000u + 0x2000u + 2 * 16u);

    // TQWC 4, QWC 2: ends mid-block (hardware hangs): completes, counted.
    g_counters.clear();
    FILE* old = g_log.sink();
    g_log.set_sink(nullptr);
    f.dmac.write32(dmac::D_SQWC, (4u << 16) | 1u);
    f.set(kFromSpr, dmac::MADR, 0x50000);
    f.set(kFromSpr, dmac::QWC, 2);
    f.set(kFromSpr, dmac::CHCR, kGoIlv);
    run_to(f.sched, 30000);
    g_log.set_sink(old);
    CHECK(!f.running(kFromSpr));
    CHECK(f.reg(kFromSpr, dmac::MADR) == 0x50020u);
    CHECK(g_counters.total(Cat::stub) >= 1);
    g_counters.clear();
}

TEST_CASE("EE DMAC: save/load mid-interleave keeps the block position") {
    SrcFix f;
    fill_ram(f.ee, 0x10000, 400);
    // TQWC 3, SQWC 1: the first step (64 qw) stops at position 1 of a block.
    f.dmac.write32(dmac::D_SQWC, (3u << 16) | 1u);
    f.set(kToSpr, dmac::SADR, 0);
    f.set(kToSpr, dmac::MADR, 0x10000);
    f.set(kToSpr, dmac::QWC, 96);
    f.set(kToSpr, dmac::CHCR, kGoIlv);
    run_to(f.sched, EeDmac::kEeCyclesPerQw);
    CHECK(f.reg(kToSpr, dmac::QWC) == 96u - kDmaChunkQw);

    MemoryStream save;
    f.sched.serialize(save);
    f.sif.serialize(save);
    f.dmac.serialize(save);
    REQUIRE(save.ok());
    Scheduler sched2;
    EeMemory ee2;
    IopMemory iop2;
    std::memcpy(ee2.ram + 0x10000, f.ee.ram + 0x10000, 400 * 16);
    std::memcpy(ee2.spr, f.ee.spr, EeMemory::kSprSize);
    ::ps2::sif::Sif sif2(sched2, ee2, iop2);
    sif2.bind(sched2);
    EeDmac dmac2(sched2, IrqLine{}, ee2, iop2, sif2);
    dmac2.bind(sched2);
    MemoryStream load(save.data());
    sched2.serialize(load);
    sif2.serialize(load);
    dmac2.serialize(load);
    REQUIRE_MESSAGE(load.ok(), load.error());

    run_to(f.sched, 10000);
    run_to(sched2, 10000);
    CHECK(std::memcmp(ee2.spr, f.ee.spr, 96 * 16) == 0);
    CHECK(dmac2.read32(dmac::TO_SPR_BASE + dmac::MADR) == f.reg(kToSpr, dmac::MADR));
    CHECK(f.reg(kToSpr, dmac::MADR) == 0x10000u + 96 * 16 + 32 * 16);  // 32 blocks, 32 skips
    // Block 21 (qwords 63..65) straddles the save: RAM 84, 85, 86.
    CHECK(same(spr_at(ee2, 63 * 16), dq(84)));
    CHECK(same(spr_at(ee2, 65 * 16), dq(86)));
}

TEST_CASE("EE DMAC: D_CTRL.STS = fromSPR makes D_STADR follow ch8's MADR") {
    SrcFix f;
    f.dmac.write32(dmac::D_CTRL, dmac::ctrl::STS_FROM_SPR << dmac::ctrl::STS_SHIFT);
    f.set(kFromSpr, dmac::SADR, 0);
    f.set(kFromSpr, dmac::MADR, 0x3000);
    f.set(kFromSpr, dmac::QWC, 4);
    f.set(kFromSpr, dmac::CHCR, kGo);
    run_to(f.sched, 100);
    CHECK(f.dmac.read32(dmac::D_STADR) == 0x3040u);
    // toSPR never moves it.
    f.set(kToSpr, dmac::MADR, 0x9000);
    f.set(kToSpr, dmac::QWC, 1);
    f.set(kToSpr, dmac::CHCR, kGo);
    run_to(f.sched, 200);
    CHECK(f.dmac.read32(dmac::D_STADR) == 0x3040u);
}

TEST_CASE("EE DMAC: CPCOND0 follows a 16 KB toSPR transfer (dma/dmac/cpcond)") {
    SrcFix f;
    CHECK(f.dmac.cpcond0());
    f.dmac.write32(dmac::D_PCR, 1u << kToSpr);
    CHECK(!f.dmac.cpcond0());
    f.set(kToSpr, dmac::SADR, 0);
    f.set(kToSpr, dmac::MADR, 0x100000);
    f.set(kToSpr, dmac::QWC, 0x400);
    f.set(kToSpr, dmac::CHCR, kGo | dmac::chcr::DIR);
    run_to(f.sched, 1000);
    CHECK(f.running(kToSpr));
    CHECK(!f.dmac.cpcond0());
    run_to(f.sched, 5000);
    CHECK(!f.running(kToSpr));
    CHECK(f.dmac.cpcond0());
    f.dmac.write32(dmac::D_PCR, 0);
    CHECK(f.dmac.cpcond0());
    f.dmac.write32(dmac::D_PCR, 1u << kToSpr);
    CHECK(f.dmac.cpcond0());
    f.dmac.write32(dmac::D_STAT, dmac::stat::cis(kToSpr));
    CHECK(!f.dmac.cpcond0());
}

TEST_CASE("EE DMAC: a kick from inside the channel's own step makes its stall retry at now + 1") {
    struct KickSink final : DmaSink {
        EeDmac* dmac = nullptr;
        int pushes = 0;
        std::vector<u128> got;
        size_t push(std::span<const u128> qw) override {
            if (++pushes == 1) {
                dmac->kick(dmac::CH_GIF);  // e.g. the GIF freed another path during this push
                return 0;
            }
            got.insert(got.end(), qw.begin(), qw.end());
            return qw.size();
        }
        const char* name() const override { return "kick"; }
    };
    Fix f;
    KickSink sink;
    sink.dmac = &f.dmac;
    f.dmac.attach_sink(dmac::CH_GIF, &sink);
    put(f.ee.ram, 0x1000, dq(1));
    f.dmac.write32(dmac::GIF_BASE + dmac::MADR, 0x1000);
    f.dmac.write32(dmac::GIF_BASE + dmac::QWC, 1);
    f.dmac.write32(dmac::GIF_BASE + dmac::CHCR, kNormal);
    CHECK(sink.pushes == 1);  // the first step, at the STR write
    run_to(f.sched, 1);
    CHECK(sink.pushes == 2);
    REQUIRE(sink.got.size() == 1);
}
