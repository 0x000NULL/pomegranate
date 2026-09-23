// SPECIAL and I-type ALU semantics. Rows marked [hw] reproduce lines of
// third_party/ps2autotests/tests/cpu/ee/alu.expected (hardware-recorded;
// the printed order is d[1] hi, d[1] lo, d[0] hi, d[0] lo) or
// ee_simd/funnel.expected (MFSA/MTSA).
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

constexpr u64 kHi = 0x1122334455667788ull;  // upper-64 sentinel
constexpr u64 kGarbage1 = 0x0000133800001337ull;  // ps2autotests C_GARBAGE1 d[0]
constexpr u64 kGarbage2 = 0xDEADBEEEDEADBEEFull;  // C_GARBAGE2 d[0]
constexpr u64 kS64Max = 0x7FFFFFFFFFFFFFFFull;
constexpr u64 kS64Min = 0x8000000000000000ull;
constexpr u64 kNegOne = 0xFFFFFFFFFFFFFFFFull;

u32 exccode(const EeFixture& f) {
    return (f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT;
}

/// Runs one three-register op with rs = r1, rt = r2, rd = r3 (all d[1] =
/// sentinel) and returns r3.d[0]. `f` keeps the state for extra checks.
u64 run_rrr(EeFixture& f, u32 word, u64 rs, u64 rt, u64 rd_before = 0xDEADull) {
    f.load({word});
    f.set128(1, kHi, rs);
    f.set128(2, kHi, rt);
    f.set128(3, kHi, rd_before);
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r128(3).d[1] == kHi);
    return f.r64(3);
}

/// Runs one immediate op with rs = r1, rt = r3.
u64 run_rri(EeFixture& f, u32 word, u64 rs) {
    f.load({word});
    f.set128(1, kHi, rs);
    f.set128(3, kHi, 0xDEADull);
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r128(3).d[1] == kHi);
    return f.r64(3);
}

void check_overflow_fatal(EeFixture& f, u32 word, u64 rs, u64 rt) {
    f.load({word});
    f.set64(1, rs);
    f.set64(2, rt);
    f.set64(3, 0xDEADull);
    CHECK(f.run(1) == StopReason::Fatal);
    CHECK(f.core.s.halted);
    CHECK(exccode(f) == cop0::exc::OVERFLOW);
    CHECK(f.cop0(cop0::EPC) == EeFixture::kBase);
    CHECK((f.cop0(cop0::CAUSE) & cop0::cause::BD) == 0);
    CHECK(f.r64(3) == 0xDEADull);  // rd/rt not written
}

}  // namespace

// --- 32-bit add / sub -----------------------------------------------------------

TEST_CASE("EE cpu: alu ADDU sign-extends the 32-bit result and preserves the upper 64 bits") {
    EeFixture f;
    CHECK(run_rrr(f, as::addu(3, 1, 2), 0x7FFFFFFFull, 1) == 0xFFFFFFFF80000000ull);
    CHECK(run_rrr(f, as::addu(3, 1, 2), 0xFFFFFFFFull, 1) == 0);  // [hw] addu -1, 1
    // Only the low 32 bits of the operands take part.
    CHECK(run_rrr(f, as::addu(3, 1, 2), 0x0000000100000001ull, 2) == 3);
    CHECK(run_rrr(f, as::addu(3, 1, 2), kNegOne, kNegOne) == 0xFFFFFFFFFFFFFFFEull);  // [hw] addu -1, -1
}

TEST_CASE("EE cpu: alu ADD without overflow behaves like ADDU") {
    EeFixture f;
    CHECK(run_rrr(f, as::add(3, 1, 2), 0x80000000ull, 0x7FFFFFFFull) == kNegOne);
    CHECK(run_rrr(f, as::add(3, 1, 2), 0xFFFFFFFFull, 0xFFFFFFFFull) == 0xFFFFFFFFFFFFFFFEull);
    CHECK(run_rrr(f, as::add(3, 1, 2), 5, 7) == 12);
}

TEST_CASE("EE cpu: alu ADD overflow raises Integer Overflow (fatal), EPC set, rd unwritten") {
    EeFixture f;
    check_overflow_fatal(f, as::add(3, 1, 2), 0x7FFFFFFFull, 1);
    EeFixture g;
    check_overflow_fatal(g, as::add(3, 1, 2), 0x80000000ull, 0x80000000ull);
    CHECK(g.pc() == cop0::VEC_COMMON);  // vectored to the common handler (BEV clear)
}

TEST_CASE("EE cpu: alu SUB / SUBU") {
    EeFixture f;
    CHECK(run_rrr(f, as::subu(3, 1, 2), 0, 1) == kNegOne);
    CHECK(run_rrr(f, as::subu(3, 1, 2), 0x80000000ull, 1) == 0x7FFFFFFFull);
    CHECK(run_rrr(f, as::sub(3, 1, 2), 5, 7) == 0xFFFFFFFFFFFFFFFEull);
    CHECK(run_rrr(f, as::sub(3, 1, 2), 0x80000001ull, 1) == 0xFFFFFFFF80000000ull);
    EeFixture g;
    check_overflow_fatal(g, as::sub(3, 1, 2), 0x80000000ull, 1);
    EeFixture h;
    check_overflow_fatal(h, as::sub(3, 1, 2), 0x7FFFFFFFull, 0xFFFFFFFFull /* -1 */);
}

// --- immediates ----------------------------------------------------------------------

TEST_CASE("EE cpu: alu ADDIU sign-extends and wraps") {
    EeFixture f;
    CHECK(run_rri(f, as::addiu(3, 1, 1), 0x7FFFFFFFull) == 0xFFFFFFFF80000000ull);
    CHECK(run_rri(f, as::addiu(3, 1, -1), 0) == kNegOne);
    CHECK(run_rri(f, as::addiu(3, 1, -1), 1) == 0);
    CHECK(run_rri(f, as::addiu(3, 1, 0x7FFF), 0x0000000100000000ull) == 0x7FFF);  // upper input bits ignored
    CHECK(run_rri(f, as::addiu(3, 1, -0x8000), kS64Min) == 0xFFFFFFFFFFFF8000ull);  // [hw] addiu C_S64_MIN, 0x8000
}

TEST_CASE("EE cpu: alu ADDI overflow is fatal; ADDI otherwise adds the sign-extended immediate") {
    EeFixture f;
    CHECK(run_rri(f, as::addi(3, 1, -1), 0x80000001ull) == 0xFFFFFFFF80000000ull);
    CHECK(run_rri(f, as::addi(3, 1, 0x7FFF), 1) == 0x8000);
    EeFixture g;
    g.load({as::addi(3, 1, 1)});
    g.set64(1, 0x7FFFFFFFull);
    g.set64(3, 0xDEADull);
    CHECK(g.run(1) == StopReason::Fatal);
    CHECK(exccode(g) == cop0::exc::OVERFLOW);
    CHECK(g.r64(3) == 0xDEADull);
    EeFixture h;
    h.load({as::addi(3, 1, -1)});
    h.set64(1, 0x80000000ull);  // INT_MIN - 1 overflows too
    CHECK(h.run(1) == StopReason::Fatal);
    CHECK(exccode(h) == cop0::exc::OVERFLOW);
}

TEST_CASE("EE cpu: alu SLTI / SLTIU compare 64 bits against the sign-extended immediate") {
    EeFixture f;
    CHECK(run_rri(f, as::slti(3, 1, 31), kNegOne) == 1);     // [hw] slti -1, 31
    CHECK(run_rri(f, as::sltiu(3, 1, 31), kNegOne) == 0);    // [hw] sltiu -1, 31
    CHECK(run_rri(f, as::slti(3, 1, 3), kS64Min) == 1);      // [hw] slti C_S64_MIN, 3
    CHECK(run_rri(f, as::sltiu(3, 1, 3), kS64Min) == 0);     // [hw] sltiu C_S64_MIN, 3
    CHECK(run_rri(f, as::sltiu(3, 1, 3), 0xFFFFFFFFFFFF8000ull) == 0);  // [hw] sltiu C_S16_MIN, 3
    CHECK(run_rri(f, as::slti(3, 1, 3), 0xFFFFFFFFFFFF8000ull) == 1);   // [hw] slti C_S16_MIN, 3
    CHECK(run_rri(f, as::slti(3, 1, 2), 1) == 1);            // [hw] slti C_ONE, 2
    CHECK(run_rri(f, as::slti(3, 1, 1), 1) == 0);
    CHECK(run_rri(f, as::sltiu(3, 1, -1), 0) == 1);          // 0 < 0xFFFF_FFFF_FFFF_FFFF
    CHECK(run_rri(f, as::sltiu(3, 1, -1), kNegOne) == 0);
    CHECK(run_rri(f, as::slti(3, 1, 3), 0x0000000080000000ull) == 0);  // positive as 64-bit
    CHECK(run_rri(f, as::slti(3, 1, 5), kGarbage1) == 0);    // [hw] slti C_GARBAGE1, 5
}

TEST_CASE("EE cpu: alu ANDI / ORI / XORI zero-extend the immediate and operate on 64 bits") {
    EeFixture f;
    CHECK(run_rri(f, as::andi(3, 1, -1), 0xFFFFFFFFFFFF0000ull) == 0);
    CHECK(run_rri(f, as::andi(3, 1, -0x8000), 0x0000000100008000ull) == 0x8000);
    CHECK(run_rri(f, as::ori(3, 1, -0x8000), 0xFFFFFFFFFFFF0000ull) == 0xFFFFFFFFFFFF8000ull);
    CHECK(run_rri(f, as::ori(3, 1, -1), 0x0000000100000000ull) == 0x000000010000FFFFull);
    CHECK(run_rri(f, as::xori(3, 1, -1), 0xFFFFFFFFFFFF0000ull) == kNegOne);
    CHECK(run_rri(f, as::xori(3, 1, 0x7FFF), 0x7FFF) == 0);
    CHECK(run_rri(f, as::xori(3, 1, -0x2153 /* 0xDEAD */), kGarbage1) == (kGarbage1 ^ 0xDEADull));  // [hw]
}

TEST_CASE("EE cpu: alu LUI sign-extends imm << 16") {
    EeFixture f;
    CHECK(run_rri(f, as::lui(3, 1), 0) == 0x10000);                       // [hw] lui 1
    CHECK(run_rri(f, as::lui(3, 0x7FFF), 0) == 0x7FFF0000);               // [hw] lui 32767
    CHECK(run_rri(f, as::lui(3, -0x8000), 0) == 0xFFFFFFFF80000000ull);   // [hw] lui 32768
    CHECK(run_rri(f, as::lui(3, -0x2153), 0) == 0xFFFFFFFFDEAD0000ull);   // [hw] lui 57005
    CHECK(run_rri(f, as::lui(3, -1), 0) == 0xFFFFFFFFFFFF0000ull);        // [hw] lui 65535
}

// --- 64-bit add / sub --------------------------------------------------------------

TEST_CASE("EE cpu: alu DADDU / DADDIU / DSUBU wrap at 64 bits") {
    EeFixture f;
    CHECK(run_rrr(f, as::daddu(3, 1, 2), kS64Max, 1) == kS64Min);
    CHECK(run_rrr(f, as::daddu(3, 1, 2), kNegOne, 1) == 0);
    CHECK(run_rrr(f, as::daddu(3, 1, 2), 0xFFFFFFFFull, 1) == 0x100000000ull);  // no 32-bit truncation
    CHECK(run_rri(f, as::daddiu(3, 1, -1), 0) == kNegOne);
    CHECK(run_rri(f, as::daddiu(3, 1, 1), kS64Max) == kS64Min);
    CHECK(run_rri(f, as::daddiu(3, 1, 0x7FFF), 0x0000000100000000ull) == 0x0000000100007FFFull);
    CHECK(run_rrr(f, as::dsubu(3, 1, 2), 0, 1) == kNegOne);
    CHECK(run_rrr(f, as::dsubu(3, 1, 2), kS64Min, 1) == kS64Max);
}

TEST_CASE("EE cpu: alu DADD / DADDI / DSUB trap on 64-bit signed overflow only") {
    EeFixture f;
    CHECK(run_rrr(f, as::dadd(3, 1, 2), 0x7FFFFFFFull, 1) == 0x80000000ull);  // 32-bit overflow is fine here
    CHECK(run_rrr(f, as::dadd(3, 1, 2), kNegOne, 1) == 0);
    CHECK(run_rrr(f, as::dsub(3, 1, 2), 0, 1) == kNegOne);
    CHECK(run_rri(f, as::daddi(3, 1, -1), kS64Min + 1) == kS64Min);
    EeFixture g;
    check_overflow_fatal(g, as::dadd(3, 1, 2), kS64Max, 1);
    EeFixture h;
    check_overflow_fatal(h, as::dsub(3, 1, 2), kS64Min, 1);
    EeFixture i;
    i.load({as::daddi(3, 1, 1)});
    i.set64(1, kS64Max);
    i.set64(3, 0xDEADull);
    CHECK(i.run(1) == StopReason::Fatal);
    CHECK(exccode(i) == cop0::exc::OVERFLOW);
    CHECK(i.r64(3) == 0xDEADull);
}

// --- compares, logic, moves --------------------------------------------------------

TEST_CASE("EE cpu: alu SLT / SLTU compare the full 64-bit registers") {
    EeFixture f;
    CHECK(run_rrr(f, as::slt(3, 1, 2), 0x0000000080000000ull, 1) == 0);  // positive in 64 bits
    CHECK(run_rrr(f, as::sltu(3, 1, 2), 0x0000000080000000ull, 1) == 0);
    CHECK(run_rrr(f, as::slt(3, 1, 2), 0xFFFFFFFF80000000ull, 1) == 1);
    CHECK(run_rrr(f, as::sltu(3, 1, 2), 0xFFFFFFFF80000000ull, 1) == 0);
    CHECK(run_rrr(f, as::slt(3, 1, 2), kS64Min, kS64Max) == 1);
    CHECK(run_rrr(f, as::sltu(3, 1, 2), kS64Min, kS64Max) == 0);
    CHECK(run_rrr(f, as::slt(3, 1, 2), 1, 1) == 0);
    CHECK(run_rrr(f, as::sltu(3, 1, 2), 1, kNegOne) == 1);   // [hw] sltu C_ONE, C_NEGONE
    CHECK(run_rrr(f, as::slt(3, 1, 2), 1, kNegOne) == 0);    // [hw] slt C_ONE, C_NEGONE
}

TEST_CASE("EE cpu: alu AND / OR / XOR / NOR are 64-bit") {
    EeFixture f;
    CHECK(run_rrr(f, as::and_(3, 1, 2), kGarbage1, kGarbage2) == (kGarbage1 & kGarbage2));
    CHECK(run_rrr(f, as::or_(3, 1, 2), kGarbage1, kGarbage2) == (kGarbage1 | kGarbage2));
    CHECK(run_rrr(f, as::xor_(3, 1, 2), kGarbage1, kGarbage2) == (kGarbage1 ^ kGarbage2));
    CHECK(run_rrr(f, as::nor(3, 1, 2), kGarbage1, kGarbage2) == ~(kGarbage1 | kGarbage2));
    CHECK(run_rrr(f, as::nor(3, 1, 2), 0, 0) == kNegOne);
    CHECK(run_rrr(f, as::or_(3, 1, 2), 0x0000000100000000ull, 1) == 0x0000000100000001ull);
}

TEST_CASE("EE cpu: alu MOVZ / MOVN move 64 bits and test all 64 bits of rt") {
    EeFixture f;
    CHECK(run_rrr(f, as::movn(3, 1, 2), 0, 0, 0x1337) == 0x1337);            // [hw] movn 0, 0: unchanged
    CHECK(run_rrr(f, as::movn(3, 1, 2), kS64Max, kS64Max, 0x1337) == kS64Max);  // [hw] movn C_S64_MAX
    CHECK(run_rrr(f, as::movn(3, 1, 2), kGarbage1, 0x0000000100000000ull, 0x1337) == kGarbage1);  // rt != 0 in the upper half
    CHECK(run_rrr(f, as::movz(3, 1, 2), kGarbage2, 0, 0x1337) == kGarbage2);
    CHECK(run_rrr(f, as::movz(3, 1, 2), kGarbage2, 1, 0x1337) == 0x1337);
    CHECK(run_rrr(f, as::movz(3, 1, 2), kGarbage2, 0x0000000100000000ull, 0x1337) == 0x1337);
}

// --- shifts -------------------------------------------------------------------------------

TEST_CASE("EE cpu: alu SLL / SRL / SRA act on the low 32 bits and sign-extend") {
    EeFixture f;
    CHECK(run_rrr(f, as::sll(3, 2, 31), 0, 1) == 0xFFFFFFFF80000000ull);  // [hw] sll C_ONE, 31
    CHECK(run_rrr(f, as::sll(3, 2, 0), 0, 0x0000000100000001ull) == 1);  // sa 0 still truncates + sx
    CHECK(run_rrr(f, as::sll(3, 2, 5), 0, kGarbage1) == 0x266E0);         // [hw] sll C_GARBAGE1, 5
    CHECK(run_rrr(f, as::srl(3, 2, 1), 0, kNegOne) == 0x7FFFFFFF);         // [hw] srl -1, 1
    CHECK(run_rrr(f, as::srl(3, 2, 0), 0, 0x80000000ull) == 0xFFFFFFFF80000000ull);
    CHECK(run_rrr(f, as::sra(3, 2, 3), 0, 0xFFFFFFFF80000000ull) == 0xFFFFFFFFF0000000ull);  // [hw] sra C_S32_MIN, 3
    CHECK(run_rrr(f, as::sra(3, 2, 3), 0, kS64Max) == kNegOne);                              // [hw] sra C_S64_MAX, 3
    CHECK(run_rrr(f, as::sra(3, 2, 3), 0, kS64Min) == 0);                                    // [hw] sra C_S64_MIN, 3
    CHECK(run_rrr(f, as::sra(3, 2, 31), 0, kNegOne) == kNegOne);                             // [hw] sra -1, 31
    CHECK(run_rrr(f, as::sra(3, 2, 3), 0, 0x7FFFFFFFull) == 0x0FFFFFFF);                     // [hw] sra C_S32_MAX, 3
    CHECK(run_rrr(f, as::sra(3, 2, 5), 0, kGarbage1) == 0x99);                                // [hw] sra C_GARBAGE1, 5
}

TEST_CASE("EE cpu: alu SLLV / SRLV / SRAV mask the shift amount to 5 bits") {
    EeFixture f;
    // encoder: sllv(rd, rt, rs); here rt = r2 (value), rs = r1 (amount)
    CHECK(run_rrr(f, as::sllv(3, 2, 1), kNegOne, kNegOne) == 0xFFFFFFFF80000000ull);  // [hw] sllv -1, -1 (shift 31)
    CHECK(run_rrr(f, as::sllv(3, 2, 1), 32, 1) == 1);                                  // 32 & 31 == 0
    CHECK(run_rrr(f, as::sllv(3, 2, 1), kGarbage2, kGarbage1) == 0x099B8000);           // [hw] sllv C_GARBAGE1, C_GARBAGE2
    CHECK(run_rrr(f, as::sllv(3, 2, 1), kS64Min, kS64Min) == 0);                        // [hw] low words are 0
    CHECK(run_rrr(f, as::srlv(3, 2, 1), 33, 0xFFFFFFFFull) == 0x7FFFFFFF);
    CHECK(run_rrr(f, as::srlv(3, 2, 1), 0, 0xFFFFFFFFull) == kNegOne);
    CHECK(run_rrr(f, as::srav(3, 2, 1), kS64Max, kS64Max) == kNegOne);                  // [hw] srav C_S64_MAX, C_S64_MAX
    CHECK(run_rrr(f, as::srav(3, 2, 1), 0xFFFFFFFFFFFF8000ull, 0xFFFFFFFFFFFF8000ull) == 0xFFFFFFFFFFFF8000ull);  // [hw] srav C_S16_MIN, C_S16_MIN (shift 0)
    CHECK(run_rrr(f, as::srav(3, 2, 1), 4, 0x80000000ull) == 0xFFFFFFFFF8000000ull);
}

TEST_CASE("EE cpu: alu DSLL / DSRL / DSRA and the +32 forms") {
    EeFixture f;
    CHECK(run_rrr(f, as::dsll(3, 2, 31), 0, 1) == 0x80000000ull);                              // [hw] dsll C_ONE, 31
    CHECK(run_rrr(f, as::dsll(3, 2, 3), 0, kS64Max) == 0xFFFFFFFFFFFFFFF8ull);                 // [hw] dsll C_S64_MAX, 3
    CHECK(run_rrr(f, as::dsll32(3, 2, 3), 0, 0x7FFFull) == 0x0003FFF800000000ull);             // [hw] dsll32 C_S16_MAX, 3
    CHECK(run_rrr(f, as::dsll32(3, 2, 31), 0, kNegOne) == kS64Min);                            // [hw] dsll32 -1, 31
    CHECK(run_rrr(f, as::dsll32(3, 2, 5), 0, kGarbage1) == 0x000266E000000000ull);             // [hw] dsll32 C_GARBAGE1, 5
    CHECK(run_rrr(f, as::dsrl(3, 2, 3), 0, kS64Min) == 0x1000000000000000ull);
    CHECK(run_rrr(f, as::dsrl32(3, 2, 31), 0, kNegOne) == 1);                                  // [hw] dsrl32 -1, 31
    CHECK(run_rrr(f, as::dsrl32(3, 2, 3), 0, kS64Min) == 0x10000000);                          // [hw] dsrl32 C_S64_MIN, 3
    CHECK(run_rrr(f, as::dsrl32(3, 2, 3), 0, 0xFFFFFFFF80000000ull) == 0x1FFFFFFF);            // [hw] dsrl32 C_S32_MIN, 3
    CHECK(run_rrr(f, as::dsra(3, 2, 31), 0, kS64Min) == 0xFFFFFFFF00000000ull);  // sa is 5 bits: 31 max
    CHECK(run_rrr(f, as::dsra32(3, 2, 31), 0, kS64Min) == kNegOne);              // shift 63
    CHECK(run_rrr(f, as::dsra(3, 2, 0), 0, kS64Min) == kS64Min);
    CHECK(run_rrr(f, as::dsra32(3, 2, 3), 0, kS64Min) == 0xFFFFFFFFF0000000ull);               // [hw] dsra32 C_S64_MIN, 3
    CHECK(run_rrr(f, as::dsra32(3, 2, 3), 0, kS64Max) == 0x0FFFFFFF);                          // [hw] dsra32 C_S64_MAX, 3
    CHECK(run_rrr(f, as::dsra32(3, 2, 5), 0, kGarbage1) == 0x99);                              // [hw] dsra32 C_GARBAGE1, 5
    CHECK(run_rrr(f, as::dsra32(3, 2, 0), 0, kNegOne) == kNegOne);
}

TEST_CASE("EE cpu: alu DSLLV / DSRLV / DSRAV mask the shift amount to 6 bits") {
    EeFixture f;
    CHECK(run_rrr(f, as::dsllv(3, 2, 1), kNegOne, kNegOne) == kS64Min);                  // [hw] dsllv -1, -1 (63)
    CHECK(run_rrr(f, as::dsllv(3, 2, 1), 64, 1) == 1);                                    // 64 & 63 == 0
    CHECK(run_rrr(f, as::dsllv(3, 2, 1), kGarbage2, kGarbage1) == 0x099B800000000000ull);  // [hw] dsllv C_GARBAGE1, C_GARBAGE2 (47)
    CHECK(run_rrr(f, as::dsllv(3, 2, 1), 0xFFFFFFFFFFFF8000ull, 0xFFFFFFFFFFFF8000ull) == 0xFFFFFFFFFFFF8000ull);  // [hw] shift 0
    CHECK(run_rrr(f, as::dsrlv(3, 2, 1), 63, kS64Min) == 1);
    CHECK(run_rrr(f, as::dsrlv(3, 2, 1), 65, kS64Min) == 0x4000000000000000ull);
    CHECK(run_rrr(f, as::dsrav(3, 2, 1), 63, kS64Min) == kNegOne);
    CHECK(run_rrr(f, as::dsrav(3, 2, 1), 65, kS64Min) == 0xC000000000000000ull);
    CHECK(run_rrr(f, as::dsrav(3, 2, 1), 0, kS64Min) == kS64Min);
}

// --- HI/LO, SA, SYNC ---------------------------------------------------------------------

TEST_CASE("EE cpu: alu MFHI / MFLO / MTHI / MTLO use d[0] only") {
    EeFixture f;
    f.load({as::mfhi(1), as::mflo(2), as::mthi(3), as::mtlo(4)});
    f.core.s.hi.d[0] = 0xAAAAull;
    f.core.s.hi.d[1] = 0xBBBBull;
    f.core.s.lo.d[0] = 0xCCCCull;
    f.core.s.lo.d[1] = 0xDDDDull;
    f.set128(1, kHi, 0);
    f.set128(2, kHi, 0);
    f.set64(3, 0x3333ull);
    f.set64(4, 0x4444ull);
    CHECK(f.run(4) == StopReason::StepLimit);
    CHECK(f.r64(1) == 0xAAAAull);
    CHECK(f.r128(1).d[1] == kHi);
    CHECK(f.r64(2) == 0xCCCCull);
    CHECK(f.r128(2).d[1] == kHi);
    CHECK(f.core.s.hi.d[0] == 0x3333ull);
    CHECK(f.core.s.hi.d[1] == 0xBBBBull);  // HI1 untouched
    CHECK(f.core.s.lo.d[0] == 0x4444ull);
    CHECK(f.core.s.lo.d[1] == 0xDDDDull);
}

TEST_CASE("EE cpu: alu MTSA masks to a byte count 0..15, MFSA zero-extends into d[0] [hw]") {
    EeFixture f;
    f.load({as::mtsa(1), as::mfsa(2)});
    f.set64(1, 16);  // [hw] mfsa 16 -> 0
    f.set128(2, 0x000000001234ABCDull, 0xDEADull);
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.core.s.sa == 0);
    CHECK(f.r64(2) == 0);
    CHECK(f.r128(2).d[1] == 0x000000001234ABCDull);  // [hw] "mfsa 16: 00000000 1234abcd 00000000 00000000"
    f.load({as::mtsa(1), as::mfsa(2)});
    f.set64(1, 0xFFFF);  // [hw] mfsa 0xFFFF -> 0xF
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.core.s.sa == 0xF);
    CHECK(f.r64(2) == 0xF);
    f.load({as::mtsa(1), as::mfsa(2)});
    f.set64(1, 8);
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.r64(2) == 8);
    f.load({as::mtsa(1)});
    f.set64(1, 0x7FFF);  // [hw] mfsa C_S16_MAX -> 0xF
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.core.s.sa == 0xF);
}

TEST_CASE("EE cpu: alu SYNC is a no-op") {
    EeFixture f;
    f.load({as::sync(), as::addiu(1, 0, 1)});
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.pc() == EeFixture::kBase + 8);
    CHECK(f.r64(1) == 1);
}

// --- traps ----------------------------------------------------------------------------------

TEST_CASE("EE cpu: alu TEQ / TNE / TGE / TGEU / TLT / TLTU trap when the condition holds (fatal)") {
    struct Row {
        u32 word;
        u64 rs, rt;
        bool traps;
    };
    const Row rows[] = {
        {as::teq(1, 2), 5, 5, true},
        {as::teq(1, 2), 5, 6, false},
        {as::tne(1, 2), 5, 6, true},
        {as::tne(1, 2), 5, 5, false},
        {as::tge(1, 2), kNegOne, 0, false},   // -1 >= 0 signed: no
        {as::tgeu(1, 2), kNegOne, 0, true},   // unsigned: yes
        {as::tge(1, 2), 0, 0, true},
        {as::tlt(1, 2), kNegOne, 0, true},
        {as::tltu(1, 2), kNegOne, 0, false},
        {as::tlt(1, 2), 0x0000000080000000ull, 0, false},  // positive 64-bit
        {as::tltu(1, 2), 1, 2, true},
    };
    for (const Row& r : rows) {
        EeFixture f;
        f.load({r.word, as::addiu(3, 0, 7)});
        f.set64(1, r.rs);
        f.set64(2, r.rt);
        CAPTURE(r.word);
        CAPTURE(r.rs);
        CAPTURE(r.rt);
        if (r.traps) {
            CHECK(f.run(2) == StopReason::Fatal);
            CHECK(exccode(f) == cop0::exc::TRAP);
            CHECK(f.cop0(cop0::EPC) == EeFixture::kBase);
            CHECK(f.r64(3) == 0);
        } else {
            CHECK(f.run(2) == StopReason::StepLimit);
            CHECK(f.r64(3) == 7);
        }
    }
}

// --- upper-64 preservation sweep ---------------------------------------------------

TEST_CASE("EE cpu: alu every 32/64-bit writer leaves d[1] of rd untouched") {
    const u32 ops[] = {
        as::sll(3, 1, 4),      as::srl(3, 1, 4),      as::sra(3, 1, 4),      as::sllv(3, 1, 2),
        as::srlv(3, 1, 2),     as::srav(3, 1, 2),     as::movz(3, 1, 0),     as::movn(3, 1, 2),
        as::mfhi(3),           as::mflo(3),           as::dsllv(3, 1, 2),    as::dsrlv(3, 1, 2),
        as::dsrav(3, 1, 2),    as::add(3, 1, 2),      as::addu(3, 1, 2),     as::sub(3, 1, 2),
        as::subu(3, 1, 2),     as::and_(3, 1, 2),     as::or_(3, 1, 2),      as::xor_(3, 1, 2),
        as::nor(3, 1, 2),      as::mfsa(3),           as::slt(3, 1, 2),      as::sltu(3, 1, 2),
        as::dadd(3, 1, 2),     as::daddu(3, 1, 2),    as::dsub(3, 1, 2),     as::dsubu(3, 1, 2),
        as::dsll(3, 1, 4),     as::dsrl(3, 1, 4),     as::dsra(3, 1, 4),     as::dsll32(3, 1, 4),
        as::dsrl32(3, 1, 4),   as::dsra32(3, 1, 4),   as::addi(3, 1, 5),     as::addiu(3, 1, 5),
        as::slti(3, 1, 5),     as::sltiu(3, 1, 5),    as::andi(3, 1, 5),     as::ori(3, 1, 5),
        as::xori(3, 1, 5),     as::lui(3, 5),         as::daddi(3, 1, 5),    as::daddiu(3, 1, 5),
    };
    for (u32 w : ops) {
        EeFixture f;
        f.load({w});
        f.set128(1, kHi, 0x0000000012345678ull);
        f.set128(2, kHi, 3);
        f.set128(3, kHi, 0x00000000DEADBEEFull);
        CAPTURE(w);
        CHECK(f.run(1) == StopReason::StepLimit);
        CHECK(f.r128(3).d[1] == kHi);
        CHECK(f.r128(1).d[1] == kHi);
    }
}
