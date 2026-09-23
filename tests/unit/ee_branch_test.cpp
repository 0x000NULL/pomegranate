// Jumps, branches, REGIMM branches with link, immediate traps and
// MTSAB/MTSAH. Rows marked [hw] reproduce lines of
// third_party/ps2autotests/tests/cpu/ee/branch.expected,
// branchdelay.expected and ee_simd/funnel.expected.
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
constexpr u64 kHi = 0x1122334455667788ull;
constexpr u64 kNegOne = 0xFFFFFFFFFFFFFFFFull;
constexpr u64 kS64Min = 0x8000000000000000ull;
constexpr u64 kS64Max = 0x7FFFFFFFFFFFFFFFull;
constexpr u64 kGarbage1 = 0x0000133800001337ull;
constexpr u64 kGarbage2 = 0xDEADBEEEDEADBEEFull;
constexpr u64 kRaSentinel = 0xDEADull;

u32 exccode(const EeFixture& f) {
    return (f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT;
}

/// Standard branch harness. The branch word must use rs = r5, rt = r6 and
/// an offset of +3 words:
///   B+0  branch               (target = B+4 + 3*4 = B+16)
///   B+4  addiu r1, 0, 1       delay slot
///   B+8  addiu r2, 0, 2       fall-through path
///   B+12 addiu r3, 0, 3
///   B+16 addiu r4, 0, 4       branch target
/// Three steps are executed.
enum class Outcome { Taken, NotTaken, NotTakenSlotSkipped, Bad };

Outcome run_branch(EeFixture& f, u32 branch_word, u64 rs = 0, u64 rt = 0) {
    f.load({branch_word, as::addiu(1, 0, 1), as::addiu(2, 0, 2), as::addiu(3, 0, 3), as::addiu(4, 0, 4)});
    for (unsigned r = 1; r <= 4; ++r) f.set64(r, 0);  // registers persist across calls
    f.set64(5, rs);
    f.set64(6, rt);
    f.set128(mips::kRa, kHi, kRaSentinel);
    if (f.run(3) != StopReason::StepLimit) return Outcome::Bad;
    const u64 r1 = f.r64(1), r2 = f.r64(2), r3 = f.r64(3), r4 = f.r64(4);
    if (r1 == 1 && r2 == 0 && r3 == 0 && r4 == 4 && f.pc() == B + 20) return Outcome::Taken;
    if (r1 == 1 && r2 == 2 && r3 == 0 && r4 == 0 && f.pc() == B + 12) return Outcome::NotTaken;
    if (r1 == 0 && r2 == 2 && r3 == 3 && r4 == 0 && f.pc() == B + 16) return Outcome::NotTakenSlotSkipped;
    return Outcome::Bad;
}

constexpr s32 kOff = 3;

}  // namespace

// --- jumps ---------------------------------------------------------------------------

TEST_CASE("EE cpu: branch J forms the target from pc+4's top nibble and runs the delay slot") {
    EeFixture f;
    f.load({as::addiu(3, 0, 3)}, B + 0x100);
    f.load({as::j_(B + 0x100), as::addiu(1, 0, 1), as::addiu(2, 0, 2)});
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r64(1) == 1);  // slot ran
    CHECK(f.r64(2) == 0);  // fall-through skipped
    CHECK(f.r64(3) == 3);  // landed
    CHECK(f.pc() == B + 0x104);
    CHECK(f.r64(mips::kRa) == 0);  // no link
}

TEST_CASE("EE cpu: branch JAL links pc+8 into $ra (sign-extended) and runs the delay slot") {
    EeFixture f;
    f.load({as::addiu(3, 0, 3)}, B + 0x100);
    f.load({as::jal(B + 0x100), as::addiu(1, 0, 1), as::addiu(2, 0, 2)});
    f.set128(mips::kRa, kHi, 0);
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r64(mips::kRa) == B + 8);
    CHECK(f.r128(mips::kRa).d[1] == kHi);
    CHECK(f.r64(1) == 1);
    CHECK(f.r64(2) == 0);
    CHECK(f.r64(3) == 3);
    CHECK(f.pc() == B + 0x104);
    // From kseg0 the link is a negative 32-bit value: sign-extended.
    const u32 k0 = 0x80000000u | B;
    f.load({as::jal(k0 + 0x100), as::nop()}, k0);
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.r64(mips::kRa) == 0xFFFFFFFF80100008ull);
    CHECK(f.pc() == k0 + 0x100);
}

TEST_CASE("EE cpu: branch JAL with a delay slot that writes $ra: the slot wins [hw]") {
    // branchdelay.expected "jal: ra order: 00000002"
    EeFixture f;
    f.load({as::addiu(3, 31, 0)}, B + 0x100);  // r3 = ra
    f.load({as::jal(B + 0x100), as::addiu(31, 0, 2)});
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r64(3) == 2);
}

TEST_CASE("EE cpu: branch JR jumps to rs.w[0]") {
    EeFixture f;
    f.load({as::addiu(3, 0, 3)}, B + 0x100);
    f.load({as::jr(5), as::addiu(1, 0, 1), as::addiu(2, 0, 2)});
    f.set64(5, 0xFFFFFFFF00000000ull | (B + 0x100));  // upper bits ignored
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r64(1) == 1);
    CHECK(f.r64(2) == 0);
    CHECK(f.r64(3) == 3);
    CHECK(f.pc() == B + 0x104);
}

TEST_CASE("EE cpu: branch JALR links into rd, reads rs before writing rd, slot may clobber rs [hw]") {
    EeFixture f;
    f.load({as::addiu(3, 0, 3)}, B + 0x100);
    f.load({as::jalr(7, 5), as::addiu(1, 0, 1)});
    f.set64(5, B + 0x100);
    f.set128(7, kHi, 0);
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r64(7) == B + 8);
    CHECK(f.r128(7).d[1] == kHi);
    CHECK(f.r64(mips::kRa) == 0);  // rd was r7, not $ra
    CHECK(f.r64(1) == 1);
    CHECK(f.r64(3) == 3);
    CHECK(f.pc() == B + 0x104);

    // rd == rs: "jalr: rs/rd match: 00000002" - the target is the old rs.
    f.load({as::addiu(3, 0, 2)}, B + 0x100);
    f.load({as::jalr(5, 5), as::nop()});
    f.set64(5, B + 0x100);
    f.set64(3, 0);
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r64(5) == B + 8);
    CHECK(f.r64(3) == 2);

    // Slot clobbers rs: "jalr: clobber rs: 00000002" - target already latched.
    f.load({as::addiu(3, 0, 2)}, B + 0x100);
    f.load({as::jalr(31, 5), as::ori(5, 0, 5)});
    f.set64(5, B + 0x100);
    f.set64(3, 0);
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r64(3) == 2);
    CHECK(f.r64(5) == 5);
    CHECK(f.r64(mips::kRa) == B + 8);

    // "jalr: non-ra order: 00000001" - the slot overwrites the link.
    f.load({as::nop()}, B + 0x100);
    f.load({as::jalr(7, 5), as::addiu(7, 0, 1)});
    f.set64(5, B + 0x100);
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.r64(7) == 1);
}

// --- BEQ / BNE / BLEZ / BGTZ -------------------------------------------------------

TEST_CASE("EE cpu: branch BEQ / BNE compare all 64 bits") {
    EeFixture f;
    CHECK(run_branch(f, as::beq(5, 6, kOff), 0, 0) == Outcome::Taken);                  // [hw] beq 0, 0
    CHECK(run_branch(f, as::beq(5, 6, kOff), 0, 1) == Outcome::NotTaken);               // [hw] beq 0, 1
    CHECK(run_branch(f, as::beq(5, 6, kOff), kNegOne, 1) == Outcome::NotTaken);         // [hw] beq -1, 1
    CHECK(run_branch(f, as::beq(5, 6, kOff), kS64Min, kS64Min) == Outcome::Taken);      // [hw] beq C_S64_MIN
    CHECK(run_branch(f, as::beq(5, 6, kOff), 0x0000000100000001ull, 1) == Outcome::NotTaken);  // differ in the upper word
    CHECK(run_branch(f, as::bne(5, 6, kOff), 0x0000000100000001ull, 1) == Outcome::Taken);
    CHECK(run_branch(f, as::bne(5, 6, kOff), kGarbage1, kGarbage2) == Outcome::Taken);  // [hw] bne C_GARBAGE1, C_GARBAGE2
    CHECK(run_branch(f, as::bne(5, 6, kOff), 2, 2) == Outcome::NotTaken);               // [hw] bne 2, 2
    CHECK(f.r64(mips::kRa) == kRaSentinel);  // never links
}

TEST_CASE("EE cpu: branch BLEZ / BGTZ are signed 64-bit compares against zero") {
    EeFixture f;
    CHECK(run_branch(f, as::blez(5, kOff), 0) == Outcome::Taken);                        // [hw] blez 0
    CHECK(run_branch(f, as::blez(5, kOff), 1) == Outcome::NotTaken);                     // [hw] blez 1
    CHECK(run_branch(f, as::blez(5, kOff), kNegOne) == Outcome::Taken);                  // [hw] blez -1
    CHECK(run_branch(f, as::blez(5, kOff), kS64Min) == Outcome::Taken);                  // [hw] blez C_S64_MIN
    CHECK(run_branch(f, as::blez(5, kOff), kS64Max) == Outcome::NotTaken);               // [hw] blez C_S64_MAX
    CHECK(run_branch(f, as::blez(5, kOff), kGarbage2) == Outcome::Taken);                // [hw] blez C_GARBAGE2
    CHECK(run_branch(f, as::blez(5, kOff), 0x0000000080000000ull) == Outcome::NotTaken); // positive in 64 bits
    CHECK(run_branch(f, as::bgtz(5, kOff), 0x0000000080000000ull) == Outcome::Taken);
    CHECK(run_branch(f, as::bgtz(5, kOff), 0) == Outcome::NotTaken);                     // [hw] bgtz 0
    CHECK(run_branch(f, as::bgtz(5, kOff), 0xFFFFFFFF80000000ull) == Outcome::NotTaken); // [hw] bgtz -2147483648
    CHECK(run_branch(f, as::bgtz(5, kOff), kGarbage1) == Outcome::Taken);                // [hw] bgtz C_GARBAGE1
}

TEST_CASE("EE cpu: branch BEQL / BNEL / BLEZL / BGTZL run the slot when taken and skip it otherwise") {
    EeFixture f;
    CHECK(run_branch(f, as::beql(5, 6, kOff), 1, 1) == Outcome::Taken);                        // [hw] beql 1, 1
    CHECK(run_branch(f, as::beql(5, 6, kOff), 1, 0) == Outcome::NotTakenSlotSkipped);          // [hw] beql 1, 0
    CHECK(run_branch(f, as::bnel(5, 6, kOff), kNegOne, 1) == Outcome::Taken);                  // [hw] bnel -1, 1
    CHECK(run_branch(f, as::bnel(5, 6, kOff), kNegOne, kNegOne) == Outcome::NotTakenSlotSkipped);  // [hw] bnel -1, -1
    CHECK(run_branch(f, as::blezl(5, kOff), kS64Min) == Outcome::Taken);                        // [hw] blezl C_S64_MIN
    CHECK(run_branch(f, as::blezl(5, kOff), 2) == Outcome::NotTakenSlotSkipped);                // [hw] blezl 2
    CHECK(run_branch(f, as::bgtzl(5, kOff), kS64Max) == Outcome::Taken);                        // [hw] bgtzl C_S64_MAX
    CHECK(run_branch(f, as::bgtzl(5, kOff), 0) == Outcome::NotTakenSlotSkipped);                // [hw] bgtzl 0
}

// --- REGIMM branches ---------------------------------------------------------------

TEST_CASE("EE cpu: branch BLTZ / BGEZ and the likely forms") {
    EeFixture f;
    CHECK(run_branch(f, as::bltz(5, kOff), kNegOne) == Outcome::Taken);                    // [hw] bltz -1
    CHECK(run_branch(f, as::bltz(5, kOff), 0) == Outcome::NotTaken);                       // [hw] bltz 0
    CHECK(run_branch(f, as::bltz(5, kOff), kGarbage2) == Outcome::Taken);                  // [hw] bltz C_GARBAGE2
    CHECK(run_branch(f, as::bltz(5, kOff), 0x0000000080000000ull) == Outcome::NotTaken);
    CHECK(run_branch(f, as::bgez(5, kOff), 0) == Outcome::Taken);                          // [hw] bgez 0
    CHECK(run_branch(f, as::bgez(5, kOff), kS64Min) == Outcome::NotTaken);                 // [hw] bgez C_S64_MIN
    CHECK(run_branch(f, as::bgez(5, kOff), kGarbage1) == Outcome::Taken);                  // [hw] bgez C_GARBAGE1
    CHECK(run_branch(f, as::bltzl(5, kOff), kS64Min) == Outcome::Taken);                   // [hw] bltzl C_S64_MIN
    CHECK(run_branch(f, as::bltzl(5, kOff), 1) == Outcome::NotTakenSlotSkipped);           // [hw] bltzl 1
    CHECK(run_branch(f, as::bgezl(5, kOff), 2) == Outcome::Taken);                         // [hw] bgezl 2
    CHECK(run_branch(f, as::bgezl(5, kOff), kNegOne) == Outcome::NotTakenSlotSkipped);     // [hw] bgezl -1
    CHECK(f.r64(mips::kRa) == kRaSentinel);
}

TEST_CASE("EE cpu: branch BLTZAL / BGEZAL always write $ra, even when not taken [hw]") {
    EeFixture f;
    CHECK(run_branch(f, as::bgezal(5, kOff), 0) == Outcome::Taken);        // [hw] bgezal 0: followed, set ra
    CHECK(f.r64(mips::kRa) == B + 8);
    CHECK(f.r128(mips::kRa).d[1] == kHi);
    CHECK(run_branch(f, as::bgezal(5, kOff), kNegOne) == Outcome::NotTaken);  // [hw] bgezal -1: skipped, set ra
    CHECK(f.r64(mips::kRa) == B + 8);
    CHECK(run_branch(f, as::bltzal(5, kOff), kNegOne) == Outcome::Taken);  // [hw] bltzal -1: followed, set ra
    CHECK(f.r64(mips::kRa) == B + 8);
    CHECK(run_branch(f, as::bltzal(5, kOff), 0) == Outcome::NotTaken);     // [hw] bltzal 0: skipped, set ra
    CHECK(f.r64(mips::kRa) == B + 8);
}

TEST_CASE("EE cpu: branch BLTZALL / BGEZALL link always and skip the slot when not taken [hw]") {
    EeFixture f;
    CHECK(run_branch(f, as::bgezall(5, kOff), kS64Max) == Outcome::Taken);  // [hw] bgezall C_S64_MAX
    CHECK(f.r64(mips::kRa) == B + 8);
    CHECK(run_branch(f, as::bgezall(5, kOff), kS64Min) == Outcome::NotTakenSlotSkipped);  // [hw] bgezall C_S64_MIN
    CHECK(f.r64(mips::kRa) == B + 8);
    CHECK(run_branch(f, as::bltzall(5, kOff), kS64Min) == Outcome::Taken);  // [hw] bltzall C_S64_MIN
    CHECK(f.r64(mips::kRa) == B + 8);
    CHECK(run_branch(f, as::bltzall(5, kOff), 2) == Outcome::NotTakenSlotSkipped);  // [hw] bltzall 2
    CHECK(f.r64(mips::kRa) == B + 8);
}

TEST_CASE("EE cpu: branch BGEZAL with a slot that writes $ra: the slot wins [hw]") {
    // branchdelay.expected "bgezal: ra order: 00000002" / "bltzall: ra order: 00000002"
    EeFixture f;
    f.load({as::addiu(3, 31, 0)}, B + 16);
    f.load({as::bgezal(0, kOff), as::addiu(31, 0, 2)});
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r64(3) == 2);
    f.load({as::addiu(3, 31, 0)}, B + 16);
    f.load({as::bltzall(5, kOff), as::addiu(31, 0, 2)});
    f.set64(5, kNegOne);
    f.set64(3, 0);
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r64(3) == 2);
}

// --- misc mechanics ---------------------------------------------------------------------

TEST_CASE("EE cpu: branch backward offsets") {
    EeFixture f;
    // B+0: addiu r1, r1, 1 ; B+4: bne r1, r6(=3), -2 (target B+8-8 = B) ; B+8: nop (slot)
    f.load({as::addiu(1, 1, 1), as::bne(1, 6, -2), as::nop(), as::addiu(2, 0, 9)});
    f.set64(6, 3);
    // 3 iterations of 3 instructions, then the fall-through addiu.
    CHECK(f.run(10) == StopReason::StepLimit);
    CHECK(f.r64(1) == 3);
    CHECK(f.r64(2) == 9);
    CHECK(f.pc() == B + 16);
}

TEST_CASE("EE cpu: branch in a delay slot overrides: outer target runs as the inner slot [hw]") {
    // ps2autotests cpu/ee/branchdelay "beq: delay branch" = 2: the inner
    // branch's target wins after the outer target's first instruction ran.
    EeFixture f;
    const u32 inner = as::beq(0, 0, 5);  // targets B+8+20 = B+28
    // B+0 beq -> B+12 ; B+4 (slot) beq -> B+28 ; B+8 addiu r1 ; B+12 addiu r2 ; B+28 addiu r3
    f.load({as::beq(0, 0, 2), inner, as::addiu(1, 0, 1), as::addiu(2, 0, 2)});
    f.load({as::addiu(3, 0, 3)}, B + 28);
    f.core.s.pc = B;
    f.core.s.next_pc = B + 4;
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.pc() == B + 12);  // outer target executes next, as the inner branch's slot
    CHECK(g_counters.get(Cat::ee_op, op_signature(inner)) == 0);
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r64(2) == 2);
    CHECK(f.pc() == B + 28);  // then the inner target
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r64(3) == 3);
    CHECK(f.r64(1) == 0);
    // JAL in a delay slot: links pc+8 and its target wins the same way.
    f.load({as::beq(0, 0, 2), as::jal(B + 0x200), as::addiu(1, 0, 1), as::addiu(2, 0, 2)});
    f.load({as::addiu(4, 0, 4)}, B + 0x200);
    f.core.s.pc = B;
    f.core.s.next_pc = B + 4;
    f.set64(mips::kRa, kRaSentinel);
    f.set64(2, 0);
    CHECK(f.run(4) == StopReason::StepLimit);
    CHECK(f.r64(mips::kRa) == B + 12);
    CHECK(f.r64(2) == 2);
    CHECK(f.r64(4) == 4);
    CHECK(f.r64(1) == 0);
}

// --- REGIMM traps and SA writes ------------------------------------------------------

TEST_CASE("EE cpu: branch TGEI / TGEIU / TLTI / TLTIU / TEQI / TNEI trap when the condition holds") {
    struct Row {
        u32 word;
        u64 rs;
        bool traps;
    };
    const Row rows[] = {
        {as::tgei(5, 0), kNegOne, false},   // -1 >= 0 signed: no
        {as::tgeiu(5, 0), kNegOne, true},   // unsigned: yes
        {as::tgei(5, -1), kNegOne, true},   // -1 >= -1
        {as::tgeiu(5, -1), 5, false},       // 5 >= 0xFFFF...FFFF: no (imm is sign-extended then unsigned)
        {as::tlti(5, 0), kNegOne, true},
        {as::tltiu(5, 0), kNegOne, false},
        {as::tltiu(5, -1), 5, true},        // 5 < 0xFFFF...FFFF
        {as::teqi(5, -1), kNegOne, true},   // imm sign-extended to 64 bits
        {as::teqi(5, -1), 0xFFFFFFFFull, false},
        {as::tnei(5, 7), 7, false},
        {as::tnei(5, 7), 8, true},
    };
    for (const Row& r : rows) {
        EeFixture f;
        f.load({r.word, as::addiu(3, 0, 7)});
        f.set64(5, r.rs);
        CAPTURE(r.word);
        CAPTURE(r.rs);
        if (r.traps) {
            CHECK(f.run(2) == StopReason::Fatal);
            CHECK(exccode(f) == cop0::exc::TRAP);
            CHECK(f.cop0(cop0::EPC) == B);
            CHECK(f.r64(3) == 0);
        } else {
            CHECK(f.run(2) == StopReason::StepLimit);
            CHECK(f.r64(3) == 7);
        }
    }
}

TEST_CASE("EE cpu: branch MTSAB / MTSAH hardware rows [hw]") {
    // ee_simd/funnel.expected
    struct Row {
        u32 word;
        u64 rs;
        u32 sa;
    };
    const Row rows[] = {
        {as::mtsab(0, 15), 0, 0xF}, {as::mtsab(0, 16), 0, 0x0}, {as::mtsab(0, 17), 0, 0x1},
        {as::mtsab(5, 1), 4, 0x5},  {as::mtsab(5, 1), 5, 0x4},  {as::mtsab(0, 1), 0, 0x1},
        {as::mtsah(0, 7), 0, 0xE},  {as::mtsah(0, 8), 0, 0x0},  {as::mtsah(0, 9), 0, 0x2},
        {as::mtsah(5, 1), 4, 0xA},  {as::mtsah(5, 1), 5, 0x8},  {as::mtsah(0, 1), 0, 0x2},
        {as::mtsab(5, 0), 0x0000000100000000ull | 3, 0x3},  // only rs.w[0] takes part
    };
    for (const Row& r : rows) {
        EeFixture f;
        f.load({r.word});
        f.set64(5, r.rs);
        f.core.s.sa = 0xB;
        CAPTURE(r.word);
        CHECK(f.run(1) == StopReason::StepLimit);
        CHECK(f.core.s.sa == r.sa);
    }
}

TEST_CASE("EE cpu: branch unlisted REGIMM sub-opcode is a fatal Reserved Instruction") {
    EeFixture f;
    f.load({as::regimm(0x04, 5, 0)});
    CHECK(f.run(1) == StopReason::Fatal);
    CHECK(exccode(f) == cop0::exc::RESERVED_INSTRUCTION);
}
