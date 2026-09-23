// SIF (lane S): the per-side register set/clear rules, the SIF1 (EE -> IOP)
// queue's pacing and "copies when it starts moving" contract, the SIF0
// (IOP -> EE) queue as seen by a fake IOP endpoint (no EeDmac attached:
// ee_dmac_test.cpp covers the real ch5 consumer), and the save-state round
// trip. Sif is exercised directly (no Machine): its constructor only needs
// a Scheduler and the two raw memory buffers.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <vector>

#include "common/counters.h"
#include "common/log.h"
#include "common/memory.h"
#include "common/savestate.h"
#include "common/scheduler.h"
#include "sif/sif.h"

using namespace ps2;

namespace {

struct Fix {
    Scheduler sched;
    EeMemory ee;
    IopMemory iop;
    sif::Sif s;
    Fix() : s(sched, ee, iop) {
        s.bind(sched);
        s.reset();
    }
};

/// Runs `fn` with logging silenced (out-of-range SIF transfers log once).
template <class Fn>
void muted(Fn&& fn) {
    FILE* saved = g_log.sink();
    FILE* devnull = std::tmpfile();
    if (devnull) g_log.set_sink(devnull);
    fn();
    g_log.set_sink(saved);
    if (devnull) std::fclose(devnull);
}

}  // namespace

TEST_CASE("SIF: MSFLG/SMFLG follow the per-side set/clear rule; MSCOM/SMCOM/CTRL/BD6 are plain stores") {
    Fix f;
    f.s.ee_write_reg(sif::MSFLAG, 0x00030000u);   // EE sets bits
    CHECK(f.s.msflg() == 0x00030000u);
    f.s.iop_write_reg(sif::MSFLAG, 0x00010000u);  // IOP clears the bit it names
    CHECK(f.s.msflg() == 0x00020000u);
    f.s.iop_write_reg(sif::SMFLAG, 0x00040000u);  // IOP sets bits
    CHECK(f.s.smflg() == 0x00040000u);
    f.s.ee_write_reg(sif::SMFLAG, 0x00040000u);   // EE clears the bit it names
    CHECK(f.s.smflg() == 0u);

    f.s.ee_write_reg(sif::MAINADDR, 0xAAAAu);  // MSCOM: EE-writable
    CHECK(f.s.mscom() == 0xAAAAu);
    CHECK(f.s.ee_read_reg(sif::MAINADDR) == 0xAAAAu);
    CHECK(f.s.iop_read_reg(sif::MAINADDR) == 0xAAAAu);  // both sides read the same value
    f.s.iop_write_reg(sif::SUBADDR, 0xBBBBu);  // SMCOM: IOP-writable
    CHECK(f.s.smcom() == 0xBBBBu);
    CHECK(f.s.ee_read_reg(sif::SUBADDR) == 0xBBBBu);

    // The EE view (hub block 0xF2) and IOP view (0x1D000000) reach the same
    // registers via the register-view offset encoding.
    f.s.ee_view().write32(0x1000F240u, 0x77u);  // SIF_CTRL
    CHECK(f.s.ee_view().read32(0x1000F240u) == 0x77u);
    CHECK(f.s.iop_view().read(0x1D000240u, 4) == 0x77u);
    f.s.iop_view().write(0x1D000260u, 4, 0x99u);  // SIF_BD6
    CHECK(f.s.ee_view().read32(0x1000F260u) == 0x99u);
}

TEST_CASE("SIF1: a transfer copies EE -> IOP RAM the moment it starts moving, then paces to completion") {
    Fix f;
    u8 payload[16];
    for (unsigned i = 0; i < sizeof payload; ++i) payload[i] = static_cast<u8>(0xC0 + i);
    std::memcpy(f.ee.ram + 0x1000, payload, sizeof payload);

    struct Seen {
        int calls = 0;
        u32 dest = 0;
    } seen;
    f.s.set_iop_sink(sif::IopSink{&seen, [](void* self, const sif::Transfer& t) {
                          auto* s = static_cast<Seen*>(self);
                          ++s->calls;
                          s->dest = t.dest;
                      }});

    sif::Transfer t{};
    t.src = 0x1000;
    t.dest = 0x2000;
    t.bytes = 10;  // rounds up to 16
    t.attr = sif::kAttrIntO;
    CHECK(f.s.ee_set_dma(&t, 1) == 1);
    // The copy already happened (the queue was empty, so this transfer
    // started moving immediately); the sink has not fired yet.
    CHECK(std::memcmp(f.iop.ram + 0x2000, payload, sizeof payload) == 0);
    CHECK(seen.calls == 0);
    CHECK(f.s.ee_dma_stat(1) == 1);

    f.sched.advance_to(15);
    CHECK(seen.calls == 0);
    CHECK(f.s.ee_dma_stat(1) == 1);
    f.sched.advance_to(16);  // 16 bytes * kEeCyclesPerByte(1)
    CHECK(seen.calls == 1);
    CHECK(seen.dest == 0x2000u);
    CHECK(f.s.ee_dma_stat(1) == -1);
}

TEST_CASE("SIF1: a batch of transfers moves one at a time and is not done until the last one lands") {
    Fix f;
    std::memset(f.ee.ram + 0x3000, 0xAB, 16);
    std::memset(f.ee.ram + 0x4000, 0xCD, 32);
    sif::Transfer list[2]{};
    list[0].src = 0x3000;
    list[0].dest = 0x5000;
    list[0].bytes = 10;  // rounds to 16
    list[0].attr = sif::kAttrIntO;
    list[1].src = 0x4000;
    list[1].dest = 0x6000;
    list[1].bytes = 32;  // already 16-aligned
    list[1].attr = 0;    // no notification

    struct Seen {
        std::vector<u32> dests;
    } seen;
    f.s.set_iop_sink(sif::IopSink{&seen, [](void* self, const sif::Transfer& t) {
                          static_cast<Seen*>(self)->dests.push_back(t.dest);
                      }});

    const s32 id = f.s.ee_set_dma(list, 2);
    CHECK(id == 1);
    // Only the head has started moving.
    CHECK(std::memcmp(f.iop.ram + 0x5000, f.ee.ram + 0x3000, 16) == 0);
    CHECK(f.iop.ram[0x6000] == 0);

    f.sched.advance_to(16);  // list[0] lands: notified (INT_O); the batch continues
    CHECK(seen.dests == std::vector<u32>{0x5000u});
    CHECK(f.s.ee_dma_stat(id) == id);  // not done: list[1] is now moving
    CHECK(std::memcmp(f.iop.ram + 0x6000, f.ee.ram + 0x4000, 32) == 0);

    f.sched.advance_to(16 + 32);  // list[1] lands: no attr, no notification
    CHECK(seen.dests == std::vector<u32>{0x5000u});
    CHECK(f.s.ee_dma_stat(id) == -1);
}

TEST_CASE("SIF1: no room for the whole batch fails without touching the queue or burning an id") {
    Fix f;
    sif::Transfer one{};
    one.bytes = 16;
    std::vector<sif::Transfer> full(sif::kQueueDepth, one);
    CHECK(f.s.ee_set_dma(full.data(), sif::kQueueDepth) == 1);
    CHECK(f.s.ee_set_dma(&one, 1) == 0);  // queue is full
    // Draining one slot makes room again, and the next id follows on.
    f.sched.advance_to(16);
    CHECK(f.s.ee_set_dma(&one, 1) == 2);
}

TEST_CASE("SIF1: an out-of-range transfer is dropped and counted, not fatal") {
    Fix f;
    g_counters.clear();
    sif::Transfer t{};
    t.src = 0x12000000u;  // far outside any RAM mirror
    t.dest = 0x2000;
    t.bytes = 16;
    muted([&] { CHECK(f.s.ee_set_dma(&t, 1) == 1); });
    CHECK(g_counters.get(Cat::unmapped, t.src) == 1);
    f.sched.advance_to(16);
    CHECK(f.s.ee_dma_stat(1) == -1);  // still completes; just moved nothing
    g_counters.clear();
}

TEST_CASE("SIF0: the fake-IOP-endpoint contract (iop_set_dma / sif0_front / sif0_pop), no EeDmac attached") {
    Fix f;
    sif::Transfer list[2]{};
    list[0].src = 0x100;
    list[0].dest = 0x200;
    list[0].bytes = 5;  // rounds to 16
    list[1].src = 0x300;
    list[1].dest = 0x400;
    list[1].bytes = 16;
    const s32 idA = f.s.iop_set_dma(list, 2);
    CHECK(idA == 1);
    CHECK(f.s.iop_dma_stat(idA) == 0);  // at the head: "moving"

    // A second batch queued behind the first is merely "queued".
    sif::Transfer other{};
    other.bytes = 16;
    const s32 idB = f.s.iop_set_dma(&other, 1);
    CHECK(idB == 2);
    CHECK(f.s.iop_dma_stat(idB) == 1);

    sif::Transfer out{};
    REQUIRE(f.s.sif0_front(out));
    CHECK(out.src == 0x100u);
    CHECK(out.bytes == 16u);
    f.s.sif0_pop();
    CHECK(f.s.iop_dma_stat(idA) == 0);  // list[1] of the same batch remains
    REQUIRE(f.s.sif0_front(out));
    CHECK(out.src == 0x300u);
    f.s.sif0_pop();
    CHECK(f.s.iop_dma_stat(idA) == -1);  // batch A fully drained
    CHECK(f.s.iop_dma_stat(idB) == 0);   // B is now at the head

    REQUIRE(f.s.sif0_front(out));
    CHECK(out.bytes == 16u);
    f.s.sif0_pop();
    CHECK(f.s.iop_dma_stat(idB) == -1);
    CHECK_FALSE(f.s.sif0_front(out));
}

TEST_CASE("SIF: serialize round-trips registers, both queues and the in-flight SIF1 event") {
    Fix f;
    f.s.ee_write_reg(sif::MSFLAG, 0x123u);
    sif::Transfer t{};
    t.src = 0x1000;
    t.dest = 0x2000;
    t.bytes = 10;
    t.attr = sif::kAttrIntO;
    CHECK(f.s.ee_set_dma(&t, 1) == 1);
    sif::Transfer sif0{};
    sif0.bytes = 16;
    CHECK(f.s.iop_set_dma(&sif0, 1) == 1);

    MemoryStream save;
    f.sched.serialize(save);
    f.s.serialize(save);
    REQUIRE(save.ok());

    Scheduler sched2;
    EeMemory ee2;
    IopMemory iop2;
    sif::Sif s2(sched2, ee2, iop2);
    s2.bind(sched2);
    MemoryStream load(save.data());
    sched2.serialize(load);
    s2.serialize(load);
    REQUIRE_MESSAGE(load.ok(), load.error());
    CHECK(s2.msflg() == 0x123u);
    CHECK(s2.ee_dma_stat(1) == 1);
    sif::Transfer out{};
    REQUIRE(s2.sif0_front(out));
    CHECK(out.bytes == 16u);

    int calls1 = 0, calls2 = 0;
    f.s.set_iop_sink(sif::IopSink{&calls1, [](void* self, const sif::Transfer&) { ++*static_cast<int*>(self); }});
    s2.set_iop_sink(sif::IopSink{&calls2, [](void* self, const sif::Transfer&) { ++*static_cast<int*>(self); }});
    f.sched.advance_to(16);
    sched2.advance_to(16);
    CHECK(calls1 == 1);
    CHECK(calls2 == 1);
    CHECK(f.s.ee_dma_stat(1) == -1);
    CHECK(s2.ee_dma_stat(1) == -1);
}
