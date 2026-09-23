// EeCore loop mechanics that hold regardless of which instruction families
// are implemented: fetch/pc/cycle accounting, the hook_pc intercept,
// SYSCALL routing, interrupt entry (EPC/BD/EXL/vector), fatal on a fetch
// from non-host memory, save-state round trip.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include "common/savestate.h"
#include "ee/ee_regs.h"
#include "support/ee_fixture.h"
#include "support/mips_asm.h"

using namespace ps2;
using namespace ps2::ee;
using ps2::test::EeFixture;
namespace as = ps2::test::mips_asm;

TEST_CASE("EE core: reset state is the post-BIOS boot contract") {
    EeFixture f;
    CHECK(f.pc() == EeFixture::kBase);
    CHECK(f.cop0(cop0::STATUS) == cop0::STATUS_BOOT);
    CHECK(f.cop0(cop0::PRID) == cop0::PRID_R5900);
    CHECK(f.core.cop0_count() == 0);
    CHECK(f.core.s.cop1.fcr31 == 0x01000001u);
    CHECK(f.core.s.vu0.vf[0].w[3] == 0x3F800000u);
    CHECK(f.core.s.gpr[0].d[0] == 0);
    CHECK(f.core.s.halted == false);
}

TEST_CASE("EE core: step advances pc, cycles and instruction count; gpr0 stays zero") {
    EeFixture f;
    f.load({as::nop(), as::nop(), as::nop()});
    f.core.s.gpr[0].d[0] = 123;  // must be cleared after the first step
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.pc() == EeFixture::kBase + 12);
    CHECK(f.core.s.cycles == 3 * kCyclesPerInstr);
    CHECK(f.core.s.instructions == 3);
    CHECK(f.core.s.gpr[0].d[0] == 0);
    CHECK(f.core.s.gpr[0].d[1] == 0);
}

TEST_CASE("EE core: run_to stops at the cycle target and the pc ring records fetches") {
    EeFixture f;
    std::vector<u32> prog(100, as::nop());
    f.load(prog);
    CHECK(f.core.run_to(70) == StopReason::SliceDone);
    CHECK(f.core.s.cycles == 70);
    CHECK(f.pc() == EeFixture::kBase + 70 * 4);
    // Ring holds the last 64 PCs, oldest first at pc_ring_pos & 63.
    const u32 oldest = f.core.s.pc_ring[f.core.s.pc_ring_pos & (kPcRingSize - 1)];
    CHECK(oldest == EeFixture::kBase + (70 - 64) * 4);
}

TEST_CASE("EE core: hook_pc intercept replaces the instruction and returns to ra") {
    EeFixture f;
    f.load({as::nop(), as::nop(), as::nop(), as::nop()});
    f.core.s.hook_pc = EeFixture::kBase + 4;
    f.set64(mips::kRa, EeFixture::kBase + 12);
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.hook.pc_hits == 1);
    CHECK(f.pc() == EeFixture::kBase + 12);
}

TEST_CASE("EE core: SYSCALL is routed to the kernel hook with $v1 (negative = i-variant)") {
    EeFixture f;
    f.load({as::syscall(), as::nop(), as::syscall()});
    f.set64(mips::kV1, 0x3C);
    f.set64(mips::kV0, 0xDEAD);
    CHECK(f.run(2) == StopReason::StepLimit);
    REQUIRE(f.hook.syscalls.size() == 1);
    CHECK(f.hook.syscalls[0] == 0x3C);
    CHECK(f.r64(mips::kV0) == 0);
    CHECK(f.pc() == EeFixture::kBase + 8);
    f.set64(mips::kV1, static_cast<u64>(static_cast<s64>(-0x34)));
    CHECK(f.run(1) == StopReason::StepLimit);
    REQUIRE(f.hook.syscalls.size() == 2);
    CHECK(f.hook.syscalls[1] == -0x34);
    // Cause.ExcCode is not touched by a hook-handled syscall.
    CHECK((f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) == 0);
}

TEST_CASE("EE core: unhandled BREAK is a fatal Breakpoint exception with a truthful Cause/EPC") {
    EeFixture f;
    f.load({as::nop(), as::brk(7)});
    CHECK(f.run(2) == StopReason::Fatal);
    CHECK(f.core.s.halted);
    CHECK(f.cop0(cop0::EPC) == EeFixture::kBase + 4);
    CHECK(((f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT) == cop0::exc::BREAKPOINT);
    CHECK((f.cop0(cop0::STATUS) & cop0::status::EXL) != 0);
    CHECK(g_counters.get(Cat::progress, fnv1a32("ee fatal")) == 1);
    // A halted core refuses to run.
    CHECK(f.run(1) == StopReason::Halted);
    CHECK(f.core.run_to(1000) == StopReason::Halted);
}

TEST_CASE("EE core: BREAK from the trampoline page reports a Trampoline stop with the slot") {
    EeFixture f;
    // Slot 5's BREAK lives at kseg0 0x9FC10050 (bus writes the table into the BIOS buffer).
    f.load({as::nop()});
    f.core.s.pc = EeBus::trampoline_addr(5);
    f.core.s.next_pc = f.core.s.pc + 4;
    CHECK(f.run(1) == StopReason::Trampoline);
    CHECK(f.core.s.stop_code == 5);
    CHECK_FALSE(f.core.s.halted);
}

namespace {

/// A hook that owns the trampoline page: every slot BREAK returns to $ra.
struct SlotHook final : KernelHook {
    u32 slot_seen = 0xFFFFFFFFu;
    bool on_syscall(EeCore&) override { return false; }
    bool on_break(EeCore&, u32) override { return false; }
    bool on_interrupt(EeCore&) override { return false; }
    bool on_trampoline(EeCore& c, u32 slot) override {
        slot_seen = slot;
        c.s.next_pc = c.s.gpr[mips::kRa].w[0];
        return true;
    }
    void on_pc_hit(EeCore&) override {}
    const char* name() const override { return "slot"; }
};

/// A hook whose syscall parks the core (what HleKernel::go_idle does).
struct IdleHook final : KernelHook {
    bool on_syscall(EeCore& c) override {
        c.s.idle = true;
        c.request_stop(StopReason::Idle, 0);
        return true;
    }
    bool on_break(EeCore&, u32) override { return false; }
    bool on_interrupt(EeCore&) override { return false; }
    bool on_trampoline(EeCore&, u32) override { return false; }
    void on_pc_hit(EeCore&) override {}
    const char* name() const override { return "idle"; }
};

}  // namespace

TEST_CASE("EE core: a hook that consumes a trampoline BREAK takes precedence over StopReason::Trampoline") {
    EeFixture f;
    SlotHook hook;
    f.core.attach(f.bus, hook);
    f.load({as::nop(), as::nop(), as::nop()});
    f.set64(mips::kRa, EeFixture::kBase + 4);
    f.core.s.pc = EeBus::trampoline_addr(0xF0);
    f.core.s.next_pc = f.core.s.pc + 4;
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(hook.slot_seen == 0xF0);
    CHECK(f.core.s.stop != StopReason::Trampoline);
    CHECK(f.pc() == EeFixture::kBase + 4);  // continued at $ra, no exception, not halted
    CHECK_FALSE(f.core.s.halted);
    CHECK((f.cop0(cop0::STATUS) & cop0::status::EXL) == 0);
    // Not a trampoline-page BREAK: the hook is not asked, the exception is taken.
    f.load({as::brk(0x1005)});
    CHECK(f.run(1) == StopReason::Fatal);
    CHECK(hook.slot_seen == 0xF0);
}

TEST_CASE("EE core: run_to / run_steps return Idle for a parked core and right after the step that parks it") {
    EeFixture f;
    IdleHook hook;
    f.core.attach(f.bus, hook);
    f.load({as::nop(), as::syscall(), as::nop(), as::nop()});
    CHECK(f.core.run_to(100) == StopReason::Idle);
    CHECK(f.core.s.idle);
    CHECK_FALSE(f.core.s.halted);
    CHECK(f.core.s.cycles == 2);  // nop + the parking syscall
    CHECK(f.pc() == EeFixture::kBase + 8);
    // Parked: nothing is fetched, time does not move.
    CHECK(f.core.run_to(100) == StopReason::Idle);
    CHECK(f.run(5) == StopReason::Idle);
    CHECK(f.core.s.cycles == 2);
    CHECK(f.pc() == EeFixture::kBase + 8);
    // Un-parked (wake_from_idle / a deliverable interrupt): runs on from pc.
    f.core.s.idle = false;
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.pc() == EeFixture::kBase + 12);
    CHECK(f.core.s.cycles == 3);
}

TEST_CASE("EE core: fetch from a non-host-backed address is fatal, not a NOP slide") {
    EeFixture f;
    f.load({as::nop()});
    f.core.s.pc = 0x10000000;  // EE register window: MMIO, no host pointer
    f.core.s.next_pc = 0x10000004;
    CHECK(f.run(1) == StopReason::Fatal);
    CHECK(g_counters.get(Cat::progress, fnv1a32("ee fatal")) == 1);
}

TEST_CASE("EE core: misaligned pc raises an address error (fatal) with BadVAddr") {
    EeFixture f;
    f.load({as::nop()});
    f.core.s.pc = EeFixture::kBase + 2;
    CHECK(f.run(1) == StopReason::Fatal);
    CHECK(f.cop0(cop0::BADVADDR) == EeFixture::kBase + 2);
    CHECK(((f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT) ==
          cop0::exc::ADDRESS_ERROR_LOAD);
}

TEST_CASE("EE core: interrupt delivery honours IE/EIE/EXL/IM and vectors to 0x80000200") {
    EeFixture f;
    std::vector<u32> prog(16, as::nop());
    f.load(prog);
    // Boot Status has IE|EIE|IM2|IM3; nothing pending -> no interrupt.
    CHECK_FALSE(f.core.interrupt_deliverable());
    f.core.set_int_line(0, true);
    CHECK((f.core.cop0_cause() & cop0::cause::IP2) != 0);
    CHECK(f.core.interrupt_deliverable());
    // Masked off -> not deliverable.
    f.set_cop0(cop0::STATUS, cop0::STATUS_BOOT & ~cop0::status::IM2);
    CHECK_FALSE(f.core.interrupt_deliverable());
    f.set_cop0(cop0::STATUS, cop0::STATUS_BOOT | cop0::status::EXL);
    CHECK_FALSE(f.core.interrupt_deliverable());
    f.set_cop0(cop0::STATUS, cop0::STATUS_BOOT & ~cop0::status::EIE);
    CHECK_FALSE(f.core.interrupt_deliverable());
    f.set_cop0(cop0::STATUS, cop0::STATUS_BOOT);
    // Two instructions in, then the line is raised: the exception is taken
    // before the third instruction executes. Hook declines (NullKernelHook).
    f.core.set_int_line(0, false);
    CHECK(f.run(2) == StopReason::StepLimit);
    f.core.set_int_line(0, true);
    CHECK(f.run(1) == StopReason::StepLimit);  // this step executed at the vector
    CHECK(f.hook.interrupts_seen == 1);
    CHECK(f.cop0(cop0::EPC) == EeFixture::kBase + 8);
    CHECK((f.cop0(cop0::CAUSE) & cop0::cause::BD) == 0);
    CHECK(((f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT) == cop0::exc::INTERRUPT);
    CHECK((f.cop0(cop0::STATUS) & cop0::status::EXL) != 0);
    // The instruction fetched after entry was the one at the vector.
    CHECK(f.pc() == cop0::VEC_INTERRUPT + 4);
    // EXL set: the still-asserted line does not re-enter.
    CHECK_FALSE(f.core.interrupt_deliverable());
}

TEST_CASE("EE core: interrupt between a branch and its slot charges the branch (BD set)") {
    EeFixture f;
    f.load({as::nop(), as::nop(), as::nop()});
    // Fake "a taken branch just executed": the next instruction is its slot.
    f.core.s.branch_pending = true;
    f.core.s.delay_pc = EeFixture::kBase + 0x100;
    f.core.s.pc = EeFixture::kBase + 4;
    f.core.set_int_line(0, true);
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.cop0(cop0::EPC) == EeFixture::kBase);  // the branch, not the slot
    CHECK((f.cop0(cop0::CAUSE) & cop0::cause::BD) != 0);
    CHECK(f.pc() == cop0::VEC_INTERRUPT + 4);
    CHECK_FALSE(f.core.s.branch_pending);
}

TEST_CASE("EE core: Count == Compare sets IP7 and is delivered only with IM7") {
    EeFixture f;
    std::vector<u32> prog(64, as::nop());
    f.load(prog);
    f.set_cop0(cop0::COMPARE, 10);
    CHECK(f.run(10) == StopReason::StepLimit);
    CHECK(f.core.cop0_count() == 10);
    CHECK((f.core.cop0_cause() & cop0::cause::IP7) != 0);
    CHECK_FALSE(f.core.interrupt_deliverable());  // IM7 clear at boot
    f.set_cop0(cop0::STATUS, cop0::STATUS_BOOT | cop0::status::IM7);
    f.core.s.irq_recheck = true;
    CHECK(f.core.interrupt_deliverable());
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.hook.interrupts_seen == 1);
    CHECK(f.cop0(cop0::EPC) == EeFixture::kBase + 40);
}

TEST_CASE("EE core: unimplemented ops count under Cat::ee_op keyed by op signature and continue") {
    EeFixture f;
    // Opcode 0x13 is reserved on the R5900 -> RI -> fatal; an *unimplemented*
    // family (any stubbed lane) just counts. Use the reporting helper directly.
    f.load({as::nop()});
    const u32 w = as::mmi0(opc::mmi::mmi0::PADDW, 1, 2, 3);
    unimplemented(f.core, w, "PADDW");
    unimplemented(f.core, as::mmi0(opc::mmi::mmi0::PADDW, 4, 5, 6), "PADDW");
    CHECK(g_counters.get(Cat::ee_op, op_signature(w)) == 2);
    CHECK(op_signature(w) == op_signature(as::mmi0(opc::mmi::mmi0::PADDW, 9, 9, 9)));
    CHECK(op_signature(w) != op_signature(as::mmi0(opc::mmi::mmi0::PSUBW, 1, 2, 3)));
    CHECK(g_counters.any_unimpl());
    CHECK_FALSE(f.core.s.halted);
}

TEST_CASE("EE core: reserved primary opcode is a fatal RI exception") {
    EeFixture f;
    f.load({as::i(0x13, 0, 0, 0)});  // ps2tek: ---- on the R5900
    CHECK(f.run(1) == StopReason::Fatal);
    CHECK(((f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT) ==
          cop0::exc::RESERVED_INSTRUCTION);
}

TEST_CASE("EE core: serialize round trip restores every field and the state hash matches") {
    EeFixture a;
    std::vector<u32> prog(32, as::nop());
    a.load(prog);
    a.set128(5, 0x1122334455667788ull, 0x99AABBCCDDEEFF00ull);
    a.core.s.hi.d[1] = 7;
    a.core.s.sa = 9;
    a.core.s.cop1.fpr[3] = 0x3F800000;
    a.core.s.cop1.acc = 0x40000000;
    a.core.s.vu0.vf[7].w[2] = 0x12345678;
    a.core.s.vu0.vi[3] = 0xBEEF;
    a.core.s.cop0.tlb[5].entry_hi = 0xABCD0000;
    a.core.s.hook_pc = 0x00102000;
    CHECK(a.run(7) == StopReason::StepLimit);

    MemoryStream save;
    a.core.serialize(save);
    REQUIRE(save.ok());
    HashStream ha;
    a.core.serialize(ha);

    EeFixture b;
    MemoryStream load(save.data());
    b.core.serialize(load);
    REQUIRE(load.ok());
    CHECK(b.core.s.pc == a.core.s.pc);
    CHECK(b.core.s.cycles == a.core.s.cycles);
    CHECK(b.core.s.instructions == 7);
    CHECK(b.core.s.gpr[5].d[0] == 0x99AABBCCDDEEFF00ull);
    CHECK(b.core.s.gpr[5].d[1] == 0x1122334455667788ull);
    CHECK(b.core.s.hi.d[1] == 7);
    CHECK(b.core.s.sa == 9);
    CHECK(b.core.s.cop1.fpr[3] == 0x3F800000);
    CHECK(b.core.s.cop1.acc == 0x40000000);
    CHECK(b.core.s.vu0.vf[7].w[2] == 0x12345678);
    CHECK(b.core.s.vu0.vi[3] == 0xBEEF);
    CHECK(b.core.s.vu0.vf[0].w[3] == 0x3F800000u);  // vf0 constant survives a load
    CHECK(b.core.s.cop0.tlb[5].entry_hi == 0xABCD0000);
    CHECK(b.core.s.hook_pc == 0x00102000);
    CHECK(b.core.s.pc_ring_pos == a.core.s.pc_ring_pos);
    HashStream hb;
    b.core.serialize(hb);
    CHECK(ha.hash() == hb.hash());
}
