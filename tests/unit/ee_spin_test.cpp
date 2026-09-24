// Idle-loop fast-forward (ee_spin.h): every program runs twice, once with
// SpinSkip enabled and once with plain stepping, over the same sequence of
// run_to() slices and host-side pokes between slices; the architectural
// state (registers, pc/delay state, cycles, instructions, pc ring and its
// position, COP0) must be identical after every slice.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <functional>
#include <memory>
#include <vector>

#include "ee/ee_intc.h"
#include "ee/ee_io_hub.h"
#include "ee/ee_regs.h"
#include "ee/io_device.h"
#include "support/ee_fixture.h"
#include "support/mips_asm.h"

using namespace ps2;
using namespace ps2::ee;
using ps2::test::EeFixture;
namespace as = ps2::test::mips_asm;

namespace {

/// Counts reads; returns a fixed value.
struct CountDevice final : public IoDevice {
    u32 reads = 0;
    u32 value = 0;
    u32 read32(u32) override {
        ++reads;
        return value;
    }
    void write32(u32, u32) override {}
    const char* name() const override { return "test.count"; }
};

/// EeFixture with the real EE register hub and INTC behind 0x10000000.
struct Rig {
    EeFixture f;
    CountDevice timers, sio, dmac, sif, exit;
    Intc intc{IrqLine{}};
    EeIoHub hub{timers, intc, sio, dmac, sif, exit};
    explicit Rig(bool skip) {
        hub.attach(f.bus);
        f.core.spin.enabled = skip;
    }
};

constexpr u32 kV0 = mips::kV0, kV1 = mips::kV1, kA0 = mips::kA0, kT0 = mips::kT0;

void check_same(const EeState& a, const EeState& b) {
    for (unsigned i = 0; i < 32; ++i) {
        CHECK(a.gpr[i].d[0] == b.gpr[i].d[0]);
        CHECK(a.gpr[i].d[1] == b.gpr[i].d[1]);
    }
    CHECK(a.pc == b.pc);
    CHECK(a.next_pc == b.next_pc);
    CHECK(a.delay_pc == b.delay_pc);
    CHECK(a.branch_pending == b.branch_pending);
    CHECK(a.in_delay_slot == b.in_delay_slot);
    CHECK(a.cycles == b.cycles);
    CHECK(a.instructions == b.instructions);
    CHECK(a.pc_ring_pos == b.pc_ring_pos);
    CHECK(std::memcmp(a.pc_ring, b.pc_ring, sizeof a.pc_ring) == 0);
    CHECK(std::memcmp(a.cop0.r, b.cop0.r, sizeof a.cop0.r) == 0);
    CHECK(a.irq_recheck == b.irq_recheck);
    CHECK(a.stop == b.stop);
}

/// Runs `prog` on both rigs over `targets`, calling `between(rig, i)` on
/// each rig before slice i; returns the skip rig's skipped-iteration count.
u64 run_both(const std::vector<u32>& prog, const std::vector<Cycles>& targets,
             const std::function<void(Rig&, size_t)>& between) {
    auto plain = std::make_unique<Rig>(false);
    auto fast = std::make_unique<Rig>(true);
    plain->f.load(prog);
    fast->f.load(prog);
    for (size_t i = 0; i < targets.size(); ++i) {
        between(*plain, i);
        between(*fast, i);
        const StopReason a = plain->f.core.run_to(targets[i]);
        const StopReason b = fast->f.core.run_to(targets[i]);
        CHECK(a == b);
        check_same(plain->f.core.s, fast->f.core.s);
    }
    CHECK(plain->f.core.spin.skipped_iterations == 0);
    return fast->f.core.spin.skipped_iterations;
}

/// lui v1,0x1000; ori v1,v1,0xF000; loop: lw v0,0(v1); andi v0,v0,4; nop;
/// nop; beq v0,zero,loop; nop; then a counter the exit path bumps.
std::vector<u32> vsync_wait_prog() {
    std::vector<u32> p = {
        as::lui(kV1, 0x1000),        as::ori(kV1, kV1, 0xF000), as::lw(kV0, kV1, 0),
        as::andi(kV0, kV0, 4),       as::nop(),                 as::nop(),
        as::beq(kV0, 0, -5),         as::nop(),                 as::addiu(kA0, kA0, 1),
    };
    for (int i = 0; i < 64; ++i) p.push_back(as::addiu(kA0, kA0, 1));
    return p;
}

}  // namespace

TEST_CASE("EE spin: INTC_STAT vblank wait skips whole iterations, stops exactly at each target") {
    const std::vector<Cycles> targets = {5, 20, 1000, 1001, 1003, 5000, 5006, 100000, 100050, 100100, 100200};
    const u64 skipped = run_both(vsync_wait_prog(), targets, [](Rig& r, size_t i) {
        // Vblank start (INTC line 2) arrives "between slices", like a
        // scheduler event.
        if (i == 7) r.intc.raise(2);
    });
    CHECK(skipped > 500);
}

TEST_CASE("EE spin: Count == Compare inside the span is not skipped over") {
    for (u32 cmp : {100u, 101u, 102u, 103u, 104u, 105u, 106u, 777u, 4000u}) {
        const std::vector<Cycles> targets = {50, 5000, 9000};
        run_both(vsync_wait_prog(), targets, [cmp](Rig& r, size_t i) {
            if (i == 0) r.f.set_cop0(cop0::COMPARE, cmp);
        });
    }
}

TEST_CASE("EE spin: RAM flag poll; a host write between slices ends the loop identically") {
    // loop: lw t0,0x200(zero); nop; beq t0,zero,loop; nop
    std::vector<u32> p = {as::lw(kT0, 0, 0x200), as::nop(), as::beq(kT0, 0, -3), as::nop()};
    for (int i = 0; i < 32; ++i) p.push_back(as::addiu(kA0, kA0, 1));
    const u64 skipped = run_both(p, {3000, 3001, 7000, 7100}, [](Rig& r, size_t i) {
        if (i == 2) r.f.bus.write<u32>(0x200, 1);  // e.g. a DMA completion
    });
    CHECK(skipped > 500);
}

TEST_CASE("EE spin: loop code rewritten between slices is re-verified") {
    const u64 skipped = run_both(vsync_wait_prog(), {4000, 8000, 8100}, [](Rig& r, size_t i) {
        // Overwrite the closing beq with a nop: the loop falls through.
        if (i == 1) r.f.bus.write<u32>(EeFixture::kBase + 0x18, as::nop());
    });
    CHECK(skipped > 100);
}

TEST_CASE("EE spin: loops that are not fixed points, write memory or poll other registers are stepped") {
    // Counting by 2 (not the countdown shape): t0 changes every iteration.
    std::vector<u32> count = {as::addiu(kT0, 0, 1000), as::addiu(kT0, kT0, -2), as::nop(), as::bne(kT0, 0, -3),
                              as::nop(),              as::addiu(kA0, kA0, 1)};
    CHECK(run_both(count, {100, 2000, 2100}, [](Rig&, size_t) {}) == 0);
    // A store in the body.
    std::vector<u32> store = {as::sw(kA0, 0, 0x300), as::lw(kT0, 0, 0x200), as::beq(kT0, 0, -3), as::nop()};
    CHECK(run_both(store, {100, 2000}, [](Rig&, size_t) {}) == 0);
    // A load whose base register the loop writes.
    std::vector<u32> base = {as::lw(kT0, kT0, 0x200), as::nop(), as::beq(kT0, 0, -3), as::nop()};
    CHECK(run_both(base, {100, 2000}, [](Rig&, size_t) {}) == 0);
    // Timer block (0x10000000): not on the side-effect-free whitelist; every
    // read still reaches the device.
    std::vector<u32> timer = {as::lui(kV1, 0x1000), as::lw(kV0, kV1, 0), as::nop(), as::beq(kV0, 0, -3), as::nop()};
    auto plain = std::make_unique<Rig>(false);
    auto fast = std::make_unique<Rig>(true);
    plain->f.load(timer);
    fast->f.load(timer);
    plain->f.core.run_to(3000);
    fast->f.core.run_to(3000);
    check_same(plain->f.core.s, fast->f.core.s);
    CHECK(plain->timers.reads == fast->timers.reads);
    CHECK(fast->f.core.spin.skipped_iterations == 0);
}

TEST_CASE("EE spin: hook_pc inside the loop disables the skip") {
    const u64 skipped = run_both(vsync_wait_prog(), {3000}, [](Rig& r, size_t i) {
        if (i == 0) {
            r.f.core.s.hook_pc = EeFixture::kBase + 0x10;
            r.f.set64(mips::kRa, EeFixture::kBase + 0x14);
        }
    });
    CHECK(skipped == 0);
}

TEST_CASE("EE spin: countdown delay loops skip to exactly where stepping would be") {
    // lui/ori t0 = start; loop: addiu t0,t0,-1; nop x4; bne t0,zero,loop; nop; a0 += 1 ...
    for (u32 start : {1u, 2u, 3u, 7u, 1000u, 0x12345u, 0xFFFF8000u}) {
        std::vector<u32> p = {as::lui(kT0, static_cast<s32>(start >> 16)), as::ori(kT0, kT0, static_cast<s32>(start & 0xFFFFu)),
                              as::addiu(kT0, kT0, -1), as::nop(), as::nop(), as::nop(), as::nop(),
                              as::bne(kT0, 0, -6), as::nop()};
        for (int i = 0; i < 16; ++i) p.push_back(as::addiu(kA0, kA0, 1));
        p.push_back(as::beq(0, 0, -1));
        p.push_back(as::nop());
        const u64 skipped = run_both(p, {5, 9, 30, 7000, 7003, 250000, 250001, 600000}, [](Rig&, size_t) {});
        if (start >= 1000u) CHECK(skipped > 0);
    }
    // bne zero, t0 form, with Count == Compare inside the countdown.
    for (u32 cmp : {50u, 51u, 52u, 3000u}) {
        std::vector<u32> p = {as::addiu(kT0, 0, 900), as::addiu(kT0, kT0, -1), as::nop(), as::bne(0, kT0, -3), as::nop(),
                              as::addiu(kA0, kA0, 1), as::beq(0, 0, -1), as::nop()};
        run_both(p, {20, 4000, 8000}, [cmp](Rig& r, size_t i) {
            if (i == 0) r.f.set_cop0(cop0::COMPARE, cmp);
        });
    }
}
