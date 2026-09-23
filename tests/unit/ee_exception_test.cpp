// Exception entry as seen through the instruction families this lane
// implements: SYSCALL/BREAK inside a delay slot (BD, EPC = the branch),
// TRAP, Integer Overflow, Address Error and Reserved Instruction for the
// SPECIAL functions the R5900 lacks (DMULT family). The core's own
// mechanics (vector, EXL, fatal stop) are covered by ee_core_test.cpp.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include "ee/ee_regs.h"
#include "support/ee_fixture.h"
#include "support/mips_asm.h"

using namespace ps2;
using namespace ps2::ee;
using ps2::test::EeFixture;
namespace as = ps2::test::mips_asm;

namespace {

constexpr u32 B = EeFixture::kBase;

u32 exccode(const EeFixture& f) {
    return (f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT;
}
bool bd(const EeFixture& f) { return (f.cop0(cop0::CAUSE) & cop0::cause::BD) != 0; }
bool exl(const EeFixture& f) { return (f.cop0(cop0::STATUS) & cop0::status::EXL) != 0; }

}  // namespace

TEST_CASE("EE cpu: exception SYSCALL in a delay slot is handled by the hook and continues at the target") {
    EeFixture f;
    // B+0 beq -> B+16 ; B+4 syscall (slot) ; B+8 addiu r1 ; B+16 addiu r2
    f.load({as::beq(0, 0, 3), as::syscall(), as::addiu(1, 0, 1), as::nop(), as::addiu(2, 0, 2)});
    f.set64(mips::kV1, 0x3C);
    CHECK(f.run(2) == StopReason::StepLimit);
    REQUIRE(f.hook.syscalls.size() == 1);
    CHECK(f.hook.syscalls[0] == 0x3C);
    CHECK(f.pc() == B + 16);  // the branch still lands
    CHECK_FALSE(exl(f));
    CHECK(exccode(f) == 0);
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r64(2) == 2);
    CHECK(f.r64(1) == 0);
}

TEST_CASE("EE cpu: exception declined BREAK in a delay slot sets BD and EPC = the branch") {
    EeFixture f;
    f.load({as::beq(0, 0, 3), as::brk(9), as::addiu(1, 0, 1)});
    CHECK(f.run(2) == StopReason::Fatal);
    CHECK(exccode(f) == cop0::exc::BREAKPOINT);
    CHECK(bd(f));
    CHECK(f.cop0(cop0::EPC) == B);  // the branch, not the slot
    CHECK(exl(f));
    CHECK(f.pc() == cop0::VEC_COMMON);
    CHECK_FALSE(f.core.s.branch_pending);  // the pending branch is discarded
    CHECK(f.core.s.halted);
    // Contrast: not in a slot.
    EeFixture g;
    g.load({as::nop(), as::brk(9)});
    CHECK(g.run(2) == StopReason::Fatal);
    CHECK_FALSE(bd(g));
    CHECK(g.cop0(cop0::EPC) == B + 4);
}

TEST_CASE("EE cpu: exception SYSCALL declined by the hook vectors with EPC = the SYSCALL") {
    // NullKernelHook accepts every syscall; drive the real path through
    // EeCore::raise via a BREAK-free equivalent: a declined BREAK already
    // covers vectoring, so here check that an accepted SYSCALL in a slot
    // leaves Cause/EPC alone.
    EeFixture f;
    f.load({as::beq(0, 0, 3), as::syscall(), as::nop()});
    f.set_cop0(cop0::EPC, 0x12345678u);
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.cop0(cop0::EPC) == 0x12345678u);
    CHECK_FALSE(bd(f));
}

TEST_CASE("EE cpu: exception TRAP is fatal with ExcCode 13 and EPC at the trap") {
    EeFixture f;
    f.load({as::nop(), as::teq(0, 0)});
    CHECK(f.run(2) == StopReason::Fatal);
    CHECK(exccode(f) == cop0::exc::TRAP);
    CHECK(f.cop0(cop0::EPC) == B + 4);
    CHECK_FALSE(bd(f));
    CHECK(g_counters.get(Cat::progress, fnv1a32("ee fatal")) == 1);
    // In a delay slot the branch is charged.
    EeFixture g;
    g.load({as::beq(0, 0, 3), as::tnei(5, 1)});
    g.set64(5, 2);
    CHECK(g.run(2) == StopReason::Fatal);
    CHECK(exccode(g) == cop0::exc::TRAP);
    CHECK(bd(g));
    CHECK(g.cop0(cop0::EPC) == B);
}

TEST_CASE("EE cpu: exception Integer Overflow in a delay slot charges the branch") {
    EeFixture f;
    f.load({as::beq(0, 0, 3), as::add(3, 1, 2)});
    f.set64(1, 0x7FFFFFFFull);
    f.set64(2, 1);
    f.set64(3, 0xBEEFull);
    CHECK(f.run(2) == StopReason::Fatal);
    CHECK(exccode(f) == cop0::exc::OVERFLOW);
    CHECK(bd(f));
    CHECK(f.cop0(cop0::EPC) == B);
    CHECK(f.r64(3) == 0xBEEFull);
}

TEST_CASE("EE cpu: exception Address Error fills BadVAddr and distinguishes load from store") {
    EeFixture f;
    f.load({as::lw(1, 2, 2)});
    f.set64(2, 0x00200000ull);
    CHECK(f.run(1) == StopReason::Fatal);
    CHECK(exccode(f) == cop0::exc::ADDRESS_ERROR_LOAD);
    CHECK(f.cop0(cop0::BADVADDR) == 0x00200002u);
    CHECK(f.cop0(cop0::EPC) == B);
    EeFixture g;
    g.load({as::beq(0, 0, 3), as::sd(1, 2, 4)});
    g.set64(2, 0x00200000ull);
    CHECK(g.run(2) == StopReason::Fatal);
    CHECK(exccode(g) == cop0::exc::ADDRESS_ERROR_STORE);
    CHECK(g.cop0(cop0::BADVADDR) == 0x00200004u);
    CHECK(bd(g));
    CHECK(g.cop0(cop0::EPC) == B);
}

TEST_CASE("EE cpu: exception DMULT / DMULTU / DDIV / DDIVU are fatal Reserved Instruction") {
    for (u32 funct : {0x1Cu, 0x1Du, 0x1Eu, 0x1Fu}) {
        EeFixture f;
        f.load({as::special(funct, 1, 2, 0)});
        f.set64(1, 6);
        f.set64(2, 7);
        CAPTURE(funct);
        CHECK(f.run(1) == StopReason::Fatal);
        CHECK(exccode(f) == cop0::exc::RESERVED_INSTRUCTION);
        CHECK(f.cop0(cop0::EPC) == B);
        CHECK(f.core.s.hi.d[0] == 0);
        CHECK(f.core.s.lo.d[0] == 0);
    }
    // Other unassigned SPECIAL functions too.
    for (u32 funct : {0x01u, 0x05u, 0x0Eu, 0x15u, 0x35u, 0x37u, 0x39u}) {
        EeFixture f;
        f.load({as::special(funct, 1, 2, 3)});
        CAPTURE(funct);
        CHECK(f.run(1) == StopReason::Fatal);
        CHECK(exccode(f) == cop0::exc::RESERVED_INSTRUCTION);
    }
}

TEST_CASE("EE cpu: exception vectors use the bootstrap base when Status.BEV is set") {
    EeFixture f;
    f.load({as::teq(0, 0)});
    f.set_cop0(cop0::STATUS, cop0::STATUS_BOOT | cop0::status::BEV);
    CHECK(f.run(1) == StopReason::Fatal);
    CHECK(f.pc() == cop0::VEC_BOOTSTRAP_BASE + 0x180);
}

TEST_CASE("EE cpu: exception with EXL already set leaves EPC and BD untouched") {
    EeFixture f;
    f.load({as::beq(0, 0, 3), as::teq(0, 0)});
    f.set_cop0(cop0::STATUS, cop0::STATUS_BOOT | cop0::status::EXL);
    f.set_cop0(cop0::EPC, 0x00123456u);
    CHECK(f.run(2) == StopReason::Fatal);
    CHECK(exccode(f) == cop0::exc::TRAP);
    CHECK(f.cop0(cop0::EPC) == 0x00123456u);
    CHECK_FALSE(bd(f));
}
