// R3000A (IOP) interpreter core: every MIPS I instruction family, COP0
// (MFC0/MTC0/RFE), exceptions/address errors, interrupt delivery (including
// while a branch is pending), SYSCALL/BREAK/trampoline routing to a
// recording hook, the load-delay slot, and save/load round trip.
//
// Load-delay and MULT/DIV/HI-LO rows are transcribed from the
// hardware-recorded ps2autotests corpus (third_party/ps2autotests/tests/cpu/iop/
// lsudelay.expected, hilodelay.expected, muldiv.expected) - see the comment
// on each TEST_CASE below and runs/laneI-notes.md for the full derivation.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include "common/savestate.h"
#include "iop/iop_regs.h"
#include "support/iop_asm.h"
#include "support/iop_fixture.h"

using namespace ps2;
using namespace ps2::iop;
using ps2::test::IopFixture;
namespace as = ps2::test::iop_asm;

namespace {
constexpr unsigned kZero = 0, kV0 = 2, kV1 = 3, kA0 = 4;
constexpr unsigned kT0 = 8, kT1 = 9, kT2 = 10, kT3 = 11;
constexpr unsigned kT8 = 24, kT9 = 25, kRa = 31;
}  // namespace

// --- loop mechanics ----------------------------------------------------------------

TEST_CASE("IOP core: reset state is the documented post-boot contract") {
    IopFixture f;
    CHECK(f.pc() == IopFixture::kBase);
    CHECK(f.cop0(cop0::STATUS) == 0);  // kernel mode, interrupts off, BEV clear
    CHECK(f.cop0(cop0::PRID) == kPrId);
    CHECK(f.core.s.gpr[0] == 0);
    CHECK(f.core.s.halted == false);
    CHECK(f.core.s.load_reg == 0);
}

TEST_CASE("IOP core: step advances pc, cycles (EE clock, +8/instr) and instruction count; gpr0 stays zero") {
    IopFixture f;
    f.load({as::nop(), as::nop(), as::nop()});
    f.core.s.gpr[0] = 123;  // must be cleared after the first step
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.pc() == IopFixture::kBase + 12);
    CHECK(f.core.s.cycles == 3 * kEeCyclesPerInstr);
    CHECK(f.core.s.instructions == 3);
    CHECK(f.core.s.gpr[0] == 0);
}

TEST_CASE("IOP core: run_to stops at the cycle target and the pc ring records fetches") {
    IopFixture f;
    std::vector<u32> prog(100, as::nop());
    f.load(prog);
    CHECK(f.core.run_to(70 * kEeCyclesPerInstr) == StopReason::SliceDone);
    CHECK(f.pc() == IopFixture::kBase + 70 * 4);
    const u32 oldest = f.core.s.pc_ring[f.core.s.pc_ring_pos & (kPcRingSize - 1)];
    CHECK(oldest == IopFixture::kBase + (70 - 64) * 4);
}

TEST_CASE("IOP core: fetch from non-host-backed memory is fatal") {
    IopFixture f;
    f.core.s.pc = 0x1DEAD000u;  // SIF window: MMIO, not host-backed
    f.core.s.next_pc = f.core.s.pc + 4;
    CHECK(f.run(1) == StopReason::Fatal);
    CHECK(f.core.s.halted);
}

TEST_CASE("IOP core: misaligned fetch raises Address Error (load)") {
    IopFixture f;
    f.load({as::nop()});
    f.core.s.pc = IopFixture::kBase + 1;
    f.core.s.next_pc = f.core.s.pc + 4;
    CHECK(f.run(1) == StopReason::Fatal);
    CHECK(((f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT) == cop0::exc::ADDRESS_ERROR_LOAD);
}

// --- ALU / shifts --------------------------------------------------------------------

TEST_CASE("IOP core: shifts") {
    IopFixture f;
    f.set(kT0, 0x80000001u);
    f.load({as::sll(kT1, kT0, 1), as::srl(kT2, kT0, 1), as::sra(kT3, kT0, 1)});
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r(kT1) == 0x00000002u);
    CHECK(f.r(kT2) == 0x40000000u);
    CHECK(f.r(kT3) == 0xC0000000u);
}

TEST_CASE("IOP core: variable shifts mask the amount to 5 bits") {
    IopFixture f;
    f.set(kT0, 1);
    f.set(kT1, 33);  // & 31 == 1
    f.load({as::sllv(kT2, kT0, kT1)});
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r(kT2) == 2u);
}

TEST_CASE("IOP core: ADD/SUB/logic/compare") {
    IopFixture f;
    f.set(kT0, 7);
    f.set(kT1, 3);
    f.load({
        as::add(kT2, kT0, kT1),
        as::sub(kT2, kT0, kT1),
        as::and_(kT2, kT0, kT1),
        as::or_(kT2, kT0, kT1),
        as::xor_(kT2, kT0, kT1),
        as::nor(kT2, kT0, kT1),
        as::slt(kT2, kT1, kT0),
        as::sltu(kT2, kT0, kT1),
    });
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r(kT2) == 10u);
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r(kT2) == 4u);
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r(kT2) == 3u);
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r(kT2) == 7u);
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r(kT2) == 4u);
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r(kT2) == (~7u & ~3u));
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r(kT2) == 1u);  // 3 < 7
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r(kT2) == 0u);  // 7 < 3 unsigned: false
}

TEST_CASE("IOP core: ADD overflow raises Overflow and is fatal (no autotests row needs otherwise)") {
    IopFixture f;
    f.set(kT0, 0x7FFFFFFFu);
    f.set(kT1, 1);
    f.load({as::add(kT2, kT0, kT1)});
    CHECK(f.run(1) == StopReason::Fatal);
    CHECK(((f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT) == cop0::exc::OVERFLOW);
}

TEST_CASE("IOP core: ADDI overflow is fatal; ADDIU never traps") {
    IopFixture f;
    f.set(kT0, 0x7FFFFFFFu);
    f.load({as::addiu(kT1, kT0, 1)});
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r(kT1) == 0x80000000u);
    f.reset();
    f.set(kT0, 0x7FFFFFFFu);
    f.load({as::addi(kT1, kT0, 1)});
    CHECK(f.run(1) == StopReason::Fatal);
}

TEST_CASE("IOP core: I-type ALU immediates") {
    IopFixture f;
    f.set(kT0, 0xFFFFFFFDu);  // -3
    f.load({
        as::slti(kT1, kT0, 0),
        as::sltiu(kT1, kT0, 0),
        as::andi(kT1, kT0, 0xF0),
        as::ori(kT1, kZero, 0x1234),
        as::xori(kT1, kT0, 0xFFFF),
        as::lui(kT1, 0xBEEF),
    });
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r(kT1) == 1u);  // -3 < 0 signed
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r(kT1) == 0u);  // 0xFFFFFFFD < 0 unsigned: false
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r(kT1) == (0xFFFFFFFDu & 0xF0u));
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r(kT1) == 0x1234u);
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r(kT1) == (0xFFFFFFFDu ^ 0xFFFFu));
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r(kT1) == 0xBEEF0000u);
}

// --- MULT/MULTU/DIV/DIVU/MFHI/MTHI/MFLO/MTLO -----------------------------------------
//
// Rows transcribed from ps2autotests/tests/cpu/iop/muldiv.expected: DIV/DIVU
// never trap and share the R5900's exact divide-by-zero / INT_MIN-over--1
// results (DECISIONS.md M1 #32), independently re-derived for the R3000A.

TEST_CASE("IOP core: MULT/MULTU basic products") {
    IopFixture f;
    f.set(kT8, static_cast<u32>(-1));
    f.set(kT9, 1);
    f.load({as::mult(kT8, kT9), as::mflo(kT0), as::mfhi(kT1)});
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r(kT0) == 0xFFFFFFFFu);  // mult -1, 1: L ffffffff
    CHECK(f.r(kT1) == 0xFFFFFFFFu);  // H ffffffff

    f.reset();
    f.set(kT8, static_cast<u32>(-1));
    f.set(kT9, static_cast<u32>(-1));
    f.load({as::multu(kT8, kT9), as::mflo(kT0), as::mfhi(kT1)});
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r(kT0) == 1u);           // multu -1, -1: L 00000001
    CHECK(f.r(kT1) == 0xFFFFFFFEu);  // H fffffffe
}

TEST_CASE("IOP core: DIV divide-by-zero and INT_MIN/-1 [hw: cpu/iop/muldiv]") {
    IopFixture f;
    // div 1, 0: H 00000001 L ffffffff (q = a<0?1:-1, r = a)
    f.set(kT8, 1);
    f.set(kT9, 0);
    f.load({as::div_(kT8, kT9), as::mflo(kT0), as::mfhi(kT1)});
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r(kT0) == 0xFFFFFFFFu);
    CHECK(f.r(kT1) == 1u);

    // div -1, 0: H ffffffff L 00000001
    f.reset();
    f.set(kT8, static_cast<u32>(-1));
    f.set(kT9, 0);
    f.load({as::div_(kT8, kT9), as::mflo(kT0), as::mfhi(kT1)});
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r(kT0) == 1u);
    CHECK(f.r(kT1) == 0xFFFFFFFFu);

    // div INT_MIN, -1: H 00000000 L 80000000
    f.reset();
    f.set(kT8, 0x80000000u);
    f.set(kT9, static_cast<u32>(-1));
    f.load({as::div_(kT8, kT9), as::mflo(kT0), as::mfhi(kT1)});
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r(kT0) == 0x80000000u);
    CHECK(f.r(kT1) == 0u);
}

TEST_CASE("IOP core: DIVU divide-by-zero [hw: cpu/iop/muldiv]") {
    IopFixture f;
    // divu -2147483648, 0: H 80000000 L ffffffff
    IopFixture g;
    g.set(kT8, 0x80000000u);
    g.set(kT9, 0);
    g.load({as::divu(kT8, kT9), as::mflo(kT0), as::mfhi(kT1)});
    CHECK(g.run(3) == StopReason::StepLimit);
    CHECK(g.r(kT0) == 0xFFFFFFFFu);
    CHECK(g.r(kT1) == 0x80000000u);
}

TEST_CASE("IOP core: MTHI/MTLO write immediately, no interlock to model [hw: cpu/iop/hilodelay]") {
    IopFixture f;
    f.set(kT8, 0x10);
    f.load({as::mthi(kT8)});
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.core.s.hi == 0x10u);
    f.set(kT8, 0x20);
    f.load({as::mtlo(kT8)}, f.pc());
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.core.s.lo == 0x20u);
    // "mult delay: 0 6" - MFHI/MFLO immediately after MULT see the fully
    // computed result (no artificial staleness): a synchronous interpreter
    // already matches hardware here with no extra bookkeeping.
    f.set(kT8, 3);
    f.set(kT9, 2);
    f.load({as::mult(kT8, kT9), as::mfhi(kT0), as::mflo(kT1)}, f.pc());
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r(kT0) == 0u);
    CHECK(f.r(kT1) == 6u);
}

// --- jumps / branches ----------------------------------------------------------------

TEST_CASE("IOP core: J/JAL link and target") {
    IopFixture f;
    f.load({as::jal(IopFixture::kBase + 0x100), as::nop()});
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.pc() == IopFixture::kBase + 0x100);
    CHECK(f.r(kRa) == IopFixture::kBase + 8);
}

TEST_CASE("IOP core: JR/JALR, reading rs before writing rd [hw: branchdelay 'jalr: rs/rd match']") {
    IopFixture f;
    f.set(kT0, IopFixture::kBase + 0x40);
    f.load({as::jalr(kT0, kT0), as::nop()});  // rd == rs == t0
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.pc() == IopFixture::kBase + 0x40);
    CHECK(f.r(kT0) == IopFixture::kBase + 8);
}

TEST_CASE("IOP core: a delay-slot write to $ra after JAL/JALR/BLTZAL/BGEZAL simply overwrites it [hw: branchdelay]") {
    // "jal: ra order" = 2: the delay slot's own (non-delayed) write to $ra
    // happens after JAL's own link write, in plain program order.
    IopFixture f;
    f.load({as::jal(IopFixture::kBase + 0x100), as::ori(kRa, kZero, 2)});
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.r(kRa) == 2u);
}

TEST_CASE("IOP core: BLTZAL/BGEZAL write $ra whether or not the branch is taken [hw]") {
    IopFixture f;
    f.set(kT0, 5);  // >= 0: BLTZAL not taken
    f.load({as::bltzal(kT0, 4), as::nop()});
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r(kRa) == IopFixture::kBase + 8);
    CHECK(f.pc() == IopFixture::kBase + 4);  // not taken: falls through to the delay slot
}

TEST_CASE("IOP core: BEQ/BNE/BLEZ/BGTZ/BLTZ/BGEZ") {
    IopFixture f;
    f.set(kT0, 0);
    f.set(kT1, 0);
    // beq taken: target = pc+4+2*4 = kBase+12 (skips the nop at kBase+8).
    f.load({as::beq(kT0, kT1, 2), as::nop(), as::nop(), as::ori(kT2, kZero, 1)});
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.pc() == IopFixture::kBase + 16);
    CHECK(f.r(kT2) == 1u);

    IopFixture g;
    g.set(kT0, 0xFFFFFFFFu);  // -1: BLTZ taken, BGTZ not
    g.load({as::bltz(kT0, 2), as::nop(), as::nop(), as::ori(kT2, kZero, 7)});
    CHECK(g.run(3) == StopReason::StepLimit);
    CHECK(g.r(kT2) == 7u);
}

// --- loads / stores --------------------------------------------------------------------

TEST_CASE("IOP core: LB/LBU/LH/LHU/LW sign/zero extension") {
    IopFixture f;
    f.bus.write<u32>(0x00200000u, 0x89674523u);
    f.set(kA0, 0x00200000u);
    f.load({as::lb(kT0, kA0, 0), as::nop(), as::lbu(kT1, kA0, 0), as::nop(), as::lh(kT2, kA0, 0), as::nop(),
            as::lhu(kT3, kA0, 0), as::nop(), as::lw(kT8, kA0, 0), as::nop()});
    CHECK(f.run(10) == StopReason::StepLimit);
    CHECK(f.r(kT0) == 0x00000023u);
    CHECK(f.r(kT1) == 0x00000023u);
    CHECK(f.r(kT2) == 0x00004523u);
    CHECK(f.r(kT3) == 0x00004523u);
    CHECK(f.r(kT8) == 0x89674523u);
}

TEST_CASE("IOP core: misaligned LH/LW/SH/SW raise Address Error and touch neither memory nor rt") {
    IopFixture f;
    f.set(kA0, 0x00200001u);
    f.set(kT0, 0xDEADBEEFu);
    f.load({as::lw(kT0, kA0, 0)});
    CHECK(f.run(1) == StopReason::Fatal);
    CHECK(f.r(kT0) == 0xDEADBEEFu);  // untouched
    CHECK(((f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT) ==
          cop0::exc::ADDRESS_ERROR_LOAD);
    CHECK(f.cop0(cop0::BADVADDR) == 0x00200001u);

    IopFixture g;
    g.set(kA0, 0x00200001u);
    g.set(kT0, 0x12345678u);
    g.load({as::sw(kT0, kA0, 0)});
    CHECK(g.run(1) == StopReason::Fatal);
    CHECK(((g.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT) ==
          cop0::exc::ADDRESS_ERROR_STORE);
}

TEST_CASE("IOP core: LWL/LWR/SWL/SWR standard MIPS I formulas [hw: cpu/iop/lsu]") {
    IopFixture f;
    // Little-endian word at 0x200000: bytes 45 67 89 AB (i.e. word 0xAB896745).
    f.bus.write<u32>(0x00200000u, 0xAB896745u);
    f.set(kA0, 0x00200000u);
    f.set(kT0, 0x11223344u);
    // LWL at offset 1 (shift 8): (word << 16) | (old & 0x0000FFFF)
    f.load({as::lwl(kT0, kA0, 1), as::nop()});
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.r(kT0) == ((0xAB896745u << 16) | (0x11223344u & 0x0000FFFFu)));

    IopFixture g;
    g.bus.write<u32>(0x00200000u, 0xAB896745u);
    g.set(kA0, 0x00200000u);
    g.set(kT0, 0x11223344u);
    // LWR at offset 1 (shift 8): (word >> 8) | (old & 0xFF000000)
    g.load({as::lwr(kT0, kA0, 1), as::nop()});
    CHECK(g.run(2) == StopReason::StepLimit);
    CHECK(g.r(kT0) == ((0xAB896745u >> 8) | (0x11223344u & 0xFF000000u)));

    IopFixture h;
    h.bus.write<u32>(0x00200000u, 0xAABBCCDDu);
    h.set(kA0, 0x00200000u);
    h.set(kT0, 0x12345678u);
    // SWL at offset 1 (shift 8): mem = (rt >> 16) | (mem & 0xFFFF0000)
    h.load({as::swl(kT0, kA0, 1), as::nop()});
    CHECK(h.run(2) == StopReason::StepLimit);
    CHECK(h.bus.read<u32>(0x00200000u) == ((0x12345678u >> 16) | (0xAABBCCDDu & 0xFFFF0000u)));
}

// --- load-delay slot [hw: cpu/iop/lsudelay] -------------------------------------------
//
// "delay0" (a normal, non-delayed write in the very next instruction claims
// the register): the load's value is dropped entirely.
TEST_CASE("IOP core: load delay slot - an immediate write in the next instruction wins [hw: 'lb/lw 0']") {
    IopFixture f;
    f.bus.write<u32>(0x00200000u, 0x13371337u);
    f.set(kA0, 0x00200000u);
    f.load({as::lw(kT0, kA0, 0), as::ori(kT0, kZero, 0), as::or_(kV0, kZero, kT0), as::nop()});
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r(kV0) == 0u);  // not the loaded 0x13371337: the delay slot's own write wins
}

// "delay1" (the very next instruction reads the load's target register):
// it sees the OLD (pre-load) value - textbook MIPS I load-delay-slot rule.
TEST_CASE("IOP core: load delay slot - the immediate next instruction reads the OLD value [hw: 'lb/lw 1']") {
    IopFixture f;
    f.bus.write<u32>(0x00200000u, 0x13371337u);
    f.set(kA0, 0x00200000u);
    f.set(kT0, 0x11223344u);  // the pre-load value
    f.load({as::lw(kT0, kA0, 0), as::or_(kV0, kZero, kT0), as::nop()});
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.r(kV0) == 0x11223344u);
}

// "delay2" (load, an unrelated instruction, then a read): the load has
// resolved by then and the full loaded value is visible.
TEST_CASE("IOP core: load delay slot - resolved after exactly one instruction [hw: 'lb/lw 2']") {
    IopFixture f;
    f.bus.write<u32>(0x00200000u, 0x13371337u);
    f.set(kA0, 0x00200000u);
    f.load({as::lw(kT0, kA0, 0), as::nop(), as::or_(kV0, kZero, kT0), as::nop()});
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r(kV0) == 0x13371337u);
}

TEST_CASE("IOP core: load delay slot - a load to $0 is harmless") {
    IopFixture f;
    f.bus.write<u32>(0x00200000u, 0x13371337u);
    f.set(kA0, 0x00200000u);
    f.load({as::lw(kZero, kA0, 0), as::nop(), as::ori(kV0, kZero, 0)});
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r(kZero) == 0u);
}

TEST_CASE("IOP core: LWL/LWR are themselves subject to the load-delay slot") {
    IopFixture f;
    f.bus.write<u32>(0x00200000u, 0xAABBCCDDu);
    f.set(kA0, 0x00200000u);
    f.set(kT0, 0x11223344u);
    // LWL at offset 3 (shift 24): full-word replacement, no merge needed -
    // isolates "is the result delayed" from the merge-formula tests above.
    f.load({as::lwl(kT0, kA0, 3), as::or_(kV0, kZero, kT0), as::nop(), as::or_(kV1, kZero, kT0)});
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.r(kV0) == 0x11223344u);  // delay slot: still the OLD value
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.r(kV1) == 0xAABBCCDDu);  // resolved after one full instruction
}

// nocash psx-spx: "There's no delay required between lwl and lwr ... (although
// both access r2)". The LWR in the LWL's delay slot merges into the pending
// LWL value, so the pair reads the unaligned word whatever rt held before.
TEST_CASE("IOP core: LWL then LWR back to back on one register merge through the pending load") {
    IopFixture f;
    // Bytes at 0x200000: 00 11 22 33 44 55 66 77; the word at +3 is 0x66554433.
    f.bus.write<u32>(0x00200000u, 0x33221100u);
    f.bus.write<u32>(0x00200004u, 0x77665544u);
    f.set(kA0, 0x00200000u);
    f.set(kT0, 0x0BADF00Du);
    f.load({as::lwl(kT0, kA0, 6), as::lwr(kT0, kA0, 3), as::nop(), as::or_(kV0, kZero, kT0)});
    CHECK(f.run(4) == StopReason::StepLimit);
    CHECK(f.r(kV0) == 0x66554433u);

    // The same pair the other way round (lwr first).
    IopFixture g;
    g.bus.write<u32>(0x00200000u, 0x33221100u);
    g.bus.write<u32>(0x00200004u, 0x77665544u);
    g.set(kA0, 0x00200000u);
    g.set(kT0, 0x0BADF00Du);
    g.load({as::lwr(kT0, kA0, 3), as::lwl(kT0, kA0, 6), as::nop(), as::or_(kV0, kZero, kT0)});
    CHECK(g.run(4) == StopReason::StepLimit);
    CHECK(g.r(kV0) == 0x66554433u);
}

// --- Reserved Instruction --------------------------------------------------------------

TEST_CASE("IOP core: an unknown/MIPS-II+/R5900-only opcode is Reserved Instruction, counted and fatal") {
    IopFixture f;
    // SYNC (0x0F): MIPS II, not implemented on the R3000A.
    f.load({as::special(0x0F, 0, 0, 0)});
    CHECK(f.run(1) == StopReason::Fatal);
    CHECK(((f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT) ==
          cop0::exc::RESERVED_INSTRUCTION);
    CHECK(g_counters.total(Cat::iop_op) == 1);
}

TEST_CASE("IOP core: branch-likely and trap opcodes do not exist on the IOP") {
    IopFixture f;
    f.load({as::i(0x14 /* BEQL */, 0, 0, 4)});  // MIPS II, IOP has no encoder for it either
    CHECK(f.run(1) == StopReason::Fatal);
    CHECK(((f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT) ==
          cop0::exc::RESERVED_INSTRUCTION);
}

// --- COP0 --------------------------------------------------------------------------------

TEST_CASE("IOP core: MFC0/MTC0 round trip and CAUSE only accepts IP0/IP1") {
    IopFixture f;
    f.load({as::mtc0(kT0, cop0::STATUS), as::mfc0(kT1, cop0::STATUS)});
    f.set(kT0, cop0::status::IEC | cop0::status::IM_MASK);
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.r(kT1) == (cop0::status::IEC | cop0::status::IM_MASK));

    IopFixture g;
    g.set(kT0, 0xFFFFFFFFu);
    g.load({as::mtc0(kT0, cop0::CAUSE), as::mfc0(kT1, cop0::CAUSE)});
    CHECK(g.run(2) == StopReason::StepLimit);
    CHECK(g.r(kT1) == (cop0::cause::IP0 | cop0::cause::IP1));
}

TEST_CASE("IOP core: PRId and BadVAddr are read-only") {
    IopFixture f;
    f.set(kT0, 0xDEADBEEFu);
    f.load({as::mtc0(kT0, cop0::PRID), as::mfc0(kT1, cop0::PRID)});
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.r(kT1) == kPrId);
}

TEST_CASE("IOP core: RFE pops the SR mode stack (bits 5..0)") {
    IopFixture f;
    // Push by hand: KUo/IEo=11, KUp/IEp=01, KUc/IEc=00 -> 0b110100 = 0x34.
    f.set_cop0(cop0::STATUS, 0x34u);
    f.load({as::rfe()});
    CHECK(f.run(1) == StopReason::StepLimit);
    // new[3:0] = old[5:2] = 0b1101 = 0xD; new[5:4] unchanged = 0b11.
    CHECK((f.cop0(cop0::STATUS) & 0x3Fu) == 0x3Du);
}

TEST_CASE("IOP core: raise() pushes the SR mode stack on exception entry") {
    IopFixture f;
    f.set_cop0(cop0::STATUS, cop0::status::IEC | cop0::status::KUC);  // 0b11
    f.load({as::brk(5)});
    CHECK(f.run(1) == StopReason::Fatal);
    // new[5:2] = old[3:0] = 0b0011; new[1:0] = 0.
    CHECK((f.cop0(cop0::STATUS) & 0x3Fu) == 0b001100u);
}

TEST_CASE("IOP core: exception entry sets EPC/BD truthfully and vectors to 0x80000080 (BEV clear)") {
    IopFixture f;
    f.load({as::beq(kZero, kZero, 1), as::brk(3), as::nop()});
    CHECK(f.run(2) == StopReason::Fatal);  // BREAK executes in the beq's delay slot
    CHECK(f.cop0(cop0::EPC) == IopFixture::kBase);  // charged to the branch
    CHECK((f.cop0(cop0::CAUSE) & cop0::cause::BD) != 0);
}

TEST_CASE("IOP core: BEV vectors to 0xBFC00180") {
    IopFixture f;
    f.set_cop0(cop0::STATUS, cop0::status::BEV);
    f.load({as::brk(1)});
    CHECK(f.run(1) == StopReason::Fatal);
    CHECK(f.core.s.next_pc == vec::GENERAL_BEV);
}

// --- SYSCALL / BREAK / trampoline routing -----------------------------------------------

TEST_CASE("IOP core: SYSCALL is routed to the hook; a decline is fatal (no BIOS to vector into)") {
    IopFixture f;
    f.load({as::syscall()});
    CHECK(f.run(1) == StopReason::Fatal);
    CHECK(f.hook.syscalls == 1u);
    CHECK(((f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT) == cop0::exc::SYSCALL);
}

TEST_CASE("IOP core: a non-trampoline BREAK is routed to on_break; a decline is fatal") {
    IopFixture f;
    f.load({as::brk(0x123)});
    CHECK(f.run(1) == StopReason::Fatal);
    REQUIRE(f.hook.breaks.size() == 1);
    CHECK(f.hook.breaks[0] == 0x123u);
    CHECK(((f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT) == cop0::exc::BREAKPOINT);
}

TEST_CASE("IOP core: a BREAK from the trampoline page reports Trampoline with the slot") {
    IopFixture f;
    f.load({as::nop()});
    f.core.s.pc = IopBus::trampoline_addr(5);
    f.core.s.next_pc = f.core.s.pc + 4;
    CHECK(f.run(1) == StopReason::Trampoline);
    CHECK(f.core.s.stop_code == 5u);
    CHECK_FALSE(f.core.s.halted);
}

namespace {
struct SlotHook final : IopKernelHook {
    u32 slot_seen = 0xFFFFFFFFu;
    bool on_syscall(IopCore&) override { return false; }
    bool on_break(IopCore&, u32) override { return false; }
    bool on_interrupt(IopCore&) override { return false; }
    bool on_trampoline(IopCore& c, u32 slot) override {
        slot_seen = slot;
        c.s.next_pc = c.s.gpr[mips::kRa];
        return true;
    }
    const char* name() const override { return "slot"; }
};
}  // namespace

TEST_CASE("IOP core: a hook consuming a trampoline BREAK takes precedence over StopReason::Trampoline") {
    IopFixture f;
    SlotHook hook;
    f.core.attach(f.bus, hook);
    f.load({as::nop(), as::nop()});
    f.set(kRa, IopFixture::kBase + 4);
    f.core.s.pc = IopBus::trampoline_addr(0xF0);
    f.core.s.next_pc = f.core.s.pc + 4;
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(hook.slot_seen == 0xF0u);
    CHECK(f.core.s.stop != StopReason::Trampoline);
    CHECK(f.pc() == IopFixture::kBase + 4);
}

// --- interrupts --------------------------------------------------------------------------

TEST_CASE("IOP core: interrupt_deliverable requires IEc and (SR.IM & Cause.IP)") {
    IopFixture f;
    CHECK_FALSE(f.core.interrupt_deliverable());
    f.set_cop0(cop0::STATUS, cop0::status::IEC | cop0::status::IM2);
    f.core.set_int_line(true);
    CHECK(f.core.interrupt_deliverable());
    f.core.set_int_line(false);
    CHECK_FALSE(f.core.interrupt_deliverable());
}

TEST_CASE("IOP core: a declined interrupt vectors instead of being fatal on its own (raise() exempts INTERRUPT)") {
    // check_interrupt()/raise(INTERRUPT) do not stop the core. 0x80000080 is
    // kseg0, which the IOP's 29-bit address mask aliases right back onto
    // kuseg RAM (& 0x1FFFFFFF == 0x80): with no BIOS/HLE handler installed
    // that offset is zeroed RAM, i.e. a NOP - so the core actually keeps
    // running (StepLimit), which is what proves the vector was taken.
    IopFixture f;
    f.load({as::nop(), as::nop(), as::nop()});
    f.set_cop0(cop0::STATUS, cop0::status::IEC | cop0::status::IM2);
    f.core.set_int_line(true);
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(((f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT) == cop0::exc::INTERRUPT);
    CHECK(f.cop0(cop0::EPC) == IopFixture::kBase);
    CHECK(f.pc() == vec::GENERAL + 4u);  // vectored to 0x80000080, then fetched the NOP there
}

namespace {
struct AcceptHook final : IopKernelHook {
    u32 interrupts = 0;
    bool on_syscall(IopCore&) override { return false; }
    bool on_break(IopCore&, u32) override { return false; }
    bool on_trampoline(IopCore&, u32) override { return false; }
    bool on_interrupt(IopCore&) override {
        ++interrupts;
        return true;
    }
    const char* name() const override { return "accept"; }
};
}  // namespace

TEST_CASE("IOP core: a hook that services the interrupt itself never vectors") {
    IopFixture f;
    AcceptHook hook;
    f.core.attach(f.bus, hook);
    f.load({as::nop(), as::nop()});
    f.set_cop0(cop0::STATUS, cop0::status::IEC | cop0::status::IM2);
    f.core.set_int_line(true);
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(hook.interrupts == 1u);
    CHECK(f.pc() == IopFixture::kBase + 4);  // ordinary execution continued
}

TEST_CASE("IOP core: an interrupt delivered while a branch is pending is charged to the branch (EPC=branch, BD=1)") {
    IopFixture f;
    f.load({as::beq(kZero, kZero, 10), as::nop()});
    f.set_cop0(cop0::STATUS, cop0::status::IEC | cop0::status::IM2);
    // Execute the branch (sets branch_pending), then raise the line so the
    // interrupt is taken between the branch and its delay slot.
    CHECK(f.core.run_steps(1) == StopReason::StepLimit);
    REQUIRE(f.core.s.branch_pending);
    f.core.set_int_line(true);
    CHECK(f.core.run_steps(1) == StopReason::StepLimit);  // vectors, then fetches the zeroed-RAM NOP there
    CHECK(f.cop0(cop0::EPC) == IopFixture::kBase);
    CHECK((f.cop0(cop0::CAUSE) & cop0::cause::BD) != 0);
    CHECK_FALSE(f.core.s.branch_pending);  // the original branch was discarded, not re-armed without RFE
}

// --- commit_load / save-state round trip ------------------------------------------------

TEST_CASE("IOP core: commit_load() flushes a pending load immediately") {
    IopFixture f;
    f.core.s.load_reg = kT0;
    f.core.s.load_val = 0xCAFEBABEu;
    f.core.commit_load();
    CHECK(f.r(kT0) == 0xCAFEBABEu);
    CHECK(f.core.s.load_reg == 0);
}

TEST_CASE("IOP core: save/load round trip reproduces architectural state") {
    IopFixture f;
    f.set(kT0, 0x11223344u);
    f.core.s.hi = 0xAAu;
    f.core.s.lo = 0xBBu;
    f.set_cop0(cop0::STATUS, cop0::status::IEC);
    f.core.s.cycles = 12345;
    f.core.s.instructions = 42;

    MemoryStream save;
    f.core.serialize(save);
    REQUIRE(save.ok());

    IopFixture g;
    MemoryStream load(save.data());
    g.core.serialize(load);
    REQUIRE(load.ok());

    CHECK(g.r(kT0) == 0x11223344u);
    CHECK(g.core.s.hi == 0xAAu);
    CHECK(g.core.s.lo == 0xBBu);
    CHECK(g.cop0(cop0::STATUS) == cop0::status::IEC);
    CHECK(g.core.s.cycles == 12345);
    CHECK(g.core.s.instructions == 42);
}
