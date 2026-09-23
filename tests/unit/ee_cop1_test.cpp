// EE FPU (COP1). Rows marked [hw] are transcribed from the hardware-
// recorded ps2autotests outputs in third_party/ps2autotests/tests/cpu/
// ee_fpu/*.expected (fcr, convert, sqrt, muldiv, arithmetic, compare,
// transfer, branch). Values are raw bit patterns; no host FP type anywhere.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include "ee/ee_regs.h"
#include "support/ee_fixture.h"
#include "support/mips_asm.h"

using namespace ps2;
using namespace ps2::ee;
using ps2::test::EeFixture;
namespace as = ps2::test::mips_asm;
namespace fs_ = opc::cop1::s;

namespace {

constexpr u32 ZERO = 0x00000000u, NEGZERO = 0x80000000u;
constexpr u32 ONE = 0x3F800000u, NEGONE = 0xBF800000u, TWO = 0x40000000u, THREE = 0x40400000u;
constexpr u32 FOUR = 0x40800000u, FIVE = 0x40A00000u, SIX = 0x40C00000u, NINE = 0x41100000u;
constexpr u32 TWENTYFIVE = 0x41C80000u;
constexpr u32 MAX = 0x7FFFFFFFu, MIN = 0xFFFFFFFFu;
constexpr u32 MAX_MANTISSA = 0x3FFFFFFFu, MAX_EXP = 0x7F800001u, MIN_EXP = 0x00000001u;
constexpr u32 G1 = 0x00001337u, G2 = 0xDEADBEEFu;
constexpr u32 FLT_MAX_BITS = 0x7F7FFFFFu, FLT_MIN_BITS = 0x00800000u;
constexpr u32 FCR_RESET = 0x01000001u;
constexpr u32 FCR_C = 1u << 23;

/// Runs `fd = op(fs, ft)` with fs = f1, ft = f2, fd = f3 (preloaded with
/// 0x1337 so an unwritten fd is visible). Returns fd.
u32 op3(EeFixture& f, u32 funct, u32 a, u32 b) {
    f.set_fpr(1, a);
    f.set_fpr(2, b);
    f.set_fpr(3, 0x1337u);
    f.load({as::cop1_s(funct, 2, 1, 3)});
    REQUIRE(f.run(1) == StopReason::StepLimit);
    return f.fpr(3);
}

/// Two-operand form `fd = op(fs)`: fs = f1, fd = f3. SQRT.S is the one
/// EE form whose operand lives in the ft field (the hardware test ELFs
/// encode `sqrt.s fd, fs` as ft = fs, fs = 0), so it goes through op_ft.
u32 op2(EeFixture& f, u32 funct, u32 a) {
    f.set_fpr(1, a);
    f.set_fpr(3, 0x1337u);
    f.load({as::cop1_s(funct, 0, 1, 3)});
    REQUIRE(f.run(1) == StopReason::StepLimit);
    return f.fpr(3);
}
u32 op_ft(EeFixture& f, u32 funct, u32 a) {
    f.set_fpr(2, a);
    f.set_fpr(1, 0xBAD0BAD0u);  // an fs operand would be visibly wrong
    f.set_fpr(3, 0x1337u);
    f.load({as::cop1_s(funct, 2, 1, 3)});
    REQUIRE(f.run(1) == StopReason::StepLimit);
    return f.fpr(3);
}

void set_acc(EeFixture& f, u32 v) { f.core.s.cop1.acc = v; }
u32 fcr31(const EeFixture& f) { return f.core.s.cop1.fcr31; }
void clear_fcr31(EeFixture& f) { f.core.s.cop1.fcr31 = FCR_RESET; }

u32 ctc1_then_read(EeFixture& f, u32 v) {
    f.set64(8, v);
    f.load({as::ctc1(8, 31), as::cfc1(9, 31)});
    REQUIRE(f.run(2) == StopReason::StepLimit);
    return f.r32(9);
}

}  // namespace

TEST_CASE("EE cpu: CFC1 reads FCR0 for fcr0..15 and FCR31 for fcr16..31, sign-extended [hw]") {
    EeFixture f;
    for (u32 n = 0; n < 32; ++n) {
        f.set128(8, 0x1122334455667788ull, 0x99AABBCCDDEEFF00ull);
        f.load({as::cfc1(8, n)});
        REQUIRE(f.run(1) == StopReason::StepLimit);
        CHECK(f.r32(8) == (n < 16 ? 0x00002E30u : FCR_RESET));
        CHECK(f.r64(8) == (n < 16 ? 0x00002E30ull : 0x01000001ull));
        CHECK(f.core.s.gpr[8].d[1] == 0x1122334455667788ull);  // upper half preserved
    }
    // cfc1 -> $0 stays 0.
    f.load({as::cfc1(0, 31)});
    REQUIRE(f.run(1) == StopReason::StepLimit);
    CHECK(f.r64(0) == 0);
}

TEST_CASE("EE cpu: CTC1 keeps only C, cause and sticky bits; bits 24 and 0 read as 1 [hw fcr.expected]") {
    EeFixture f;
    CHECK(ctc1_then_read(f, 0x00000003u) == 0x01000001u);  // rounding mode ignored
    CHECK(ctc1_then_read(f, 0x0000007Cu) == 0x01000079u);  // sticky bits 6..3 kept, bit 2 dropped
    CHECK(ctc1_then_read(f, 0x00000F80u) == 0x01000001u);  // enables ignored, sticky cleared
    CHECK(ctc1_then_read(f, 0x0001F000u) == 0x0101C001u);  // cause bits 16..14 kept
    CHECK(ctc1_then_read(f, 0x00020000u) == 0x01020001u);  // cause bit 17 (I)
    CHECK(ctc1_then_read(f, 0x01000000u) == 0x01000001u);
    CHECK(ctc1_then_read(f, 0x00400000u) == 0x01000001u);
    CHECK(ctc1_then_read(f, 0x00200000u) == 0x01000001u);
    CHECK(ctc1_then_read(f, 0x00800000u) == 0x01800001u);  // C
    CHECK(ctc1_then_read(f, 0xFE000000u) == 0x01000001u);
    CHECK(ctc1_then_read(f, 0x001C0000u) == 0x01000001u);
    CHECK(ctc1_then_read(f, 0xFFFFFFFFu) == 0x0183C079u);  // [hw transfer.expected]
    // CTC1 to fcr0..15 is ignored.
    f.set64(8, 0xDEADBEEFu);
    f.load({as::ctc1(8, 0), as::cfc1(9, 0), as::cfc1(10, 31)});
    REQUIRE(f.run(3) == StopReason::StepLimit);
    CHECK(f.r32(9) == 0x00002E30u);
    CHECK(f.r32(10) == 0x0183C079u);
}

TEST_CASE("EE cpu: FPU flag situations replace the cause bits and accumulate the sticky bits [hw fcr.expected]") {
    EeFixture f;
    clear_fcr31(f);
    CHECK(op_ft(f, fs_::SQRT, NEGONE) == ONE);  // sqrt.s fd, ft: ft is the operand
    CHECK(fcr31(f) == 0x01020041u);           // I + SI
    clear_fcr31(f);
    CHECK(op3(f, fs_::DIV, ZERO, ZERO) == MAX);
    CHECK(fcr31(f) == 0x01020041u);  // 0/0: I + SI
    clear_fcr31(f);
    CHECK(op3(f, fs_::DIV, ONE, ZERO) == MAX);
    CHECK(fcr31(f) == 0x01010021u);  // 1/0: D + SD
    clear_fcr31(f);
    op3(f, fs_::ADD, MAX_EXP, MAX_EXP);
    CHECK(fcr31(f) == 0x01008011u);  // overflow: O + SO
    clear_fcr31(f);
    CHECK(op3(f, fs_::MUL, FLT_MAX_BITS, FLT_MAX_BITS) == MAX);
    CHECK(fcr31(f) == 0x01008011u);
    clear_fcr31(f);
    CHECK(op3(f, fs_::DIV, FLT_MIN_BITS, THREE) == ZERO);  // DIV reports no U
    CHECK(fcr31(f) == 0x01000001u);
    clear_fcr31(f);
    op3(f, fs_::DIV, ONE, 0x4040FFFFu);  // inexact: nothing
    CHECK(fcr31(f) == 0x01000001u);
    // Cause bits are replaced by the next op, sticky bits survive.
    clear_fcr31(f);
    op_ft(f, fs_::SQRT, NEGONE);
    CHECK(op3(f, fs_::ADD, ONE, ONE) == TWO);
    CHECK(fcr31(f) == 0x01000041u);
    // C bit is untouched by arithmetic.
    f.core.s.cop1.fcr31 = FCR_RESET | FCR_C;
    op3(f, fs_::DIV, ONE, ZERO);
    CHECK(fcr31(f) == (0x01010021u | FCR_C));
}

TEST_CASE("EE cpu: CVT.W.S truncates and saturates [hw convert.expected]") {
    EeFixture f;
    struct Row { u32 in, out; };
    const Row rows[] = {
        {0x00000000u, 0x00000000u}, {0x80000000u, 0x00000000u}, {0x3F800000u, 0x00000001u},
        {0x40000000u, 0x00000002u}, {0x40400000u, 0x00000003u}, {0x7FFFFFFFu, 0x7FFFFFFFu},
        {0xFFFFFFFFu, 0x80000000u}, {0x7F800000u, 0x7FFFFFFFu}, {0xFF800000u, 0x80000000u},
        {0x00000005u, 0x00000000u}, {0x0000FFFFu, 0x00000000u}, {0x4F000000u, 0x7FFFFFFFu},
        {0xCF000000u, 0x80000000u}, {0x4EFFFFFFu, 0x7FFFFF80u}, {0xCEFFFFFFu, 0x80000080u},
        {0x3FBEB852u, 0x00000001u}, {0x3FC00000u, 0x00000001u}, {0x3FC147AEu, 0x00000001u},
        {0xBFBEB852u, 0xFFFFFFFFu}, {0xBFC00000u, 0xFFFFFFFFu}, {0xBFC147AEu, 0xFFFFFFFFu},
        {MAX_MANTISSA, 0x00000001u}, {MAX_EXP, 0x7FFFFFFFu}, {MIN_EXP, 0x00000000u},
        {G1, 0x00000000u}, {G2, 0x80000000u},
    };
    for (const Row& r : rows) {
        CAPTURE(r.in);
        CHECK(op2(f, fs_::CVT_W, r.in) == r.out);
    }
}

TEST_CASE("EE cpu: CVT.S.W truncates to the 24-bit mantissa [hw convert.expected]") {
    EeFixture f;
    struct Row { u32 in, out; };
    const Row rows[] = {
        {0x00000000u, 0x00000000u}, {0x80000000u, 0xCF000000u}, {0x3F800000u, 0x4E7E0000u},
        {0x40000000u, 0x4E800000u}, {0x40400000u, 0x4E808000u}, {0x7FFFFFFFu, 0x4EFFFFFFu},
        {0xFFFFFFFFu, 0xBF800000u}, {0x7F800000u, 0x4EFF0000u}, {0xFF800000u, 0xCB000000u},
        {0x00000005u, 0x40A00000u}, {0x0000FFFFu, 0x477FFF00u}, {0x4F000000u, 0x4E9E0000u},
        {0xCF000000u, 0xCE440000u}, {0x4EFFFFFFu, 0x4E9DFFFFu}, {0xCEFFFFFFu, 0xCE440000u},
        {0x3FBEB852u, 0x4E7EFAE1u}, {0x3FC00000u, 0x4E7F0000u}, {0x3FC147AEu, 0x4E7F051Eu},
        {0xBFBEB852u, 0xCE80828Fu}, {0xBFC00000u, 0xCE808000u}, {0xBFC147AEu, 0xCE807D70u},
        {MAX_MANTISSA, 0x4E7FFFFFu}, {MAX_EXP, 0x4EFF0000u}, {MIN_EXP, 0x3F800000u},
        {G1, 0x4599B800u}, {G2, 0xCE054904u}, {NEGONE, 0xCE810000u},
    };
    for (const Row& r : rows) {
        CAPTURE(r.in);
        f.set_fpr(1, r.in);
        f.set_fpr(3, 0x1337u);
        f.load({as::cop1_w(opc::cop1::w::CVT_S, 0, 1, 3)});
        REQUIRE(f.run(1) == StopReason::StepLimit);
        CHECK(f.fpr(3) == r.out);
    }
}

TEST_CASE("EE cpu: SQRT computes on |ft|, -0 -> +0, negative sets I [hw sqrt.expected]") {
    EeFixture f;
    struct Row { u32 in, out; };
    const Row rows[] = {
        {ZERO, ZERO}, {NEGZERO, ZERO}, {ONE, ONE}, {TWENTYFIVE, FIVE}, {FOUR, TWO},
        {NEGONE, ONE}, {MIN_EXP, ZERO}, {G1, ZERO}, {0xC1C80000u, FIVE},
    };
    for (const Row& r : rows) {
        CAPTURE(r.in);
        clear_fcr31(f);
        CHECK(op_ft(f, fs_::SQRT, r.in) == r.out);
        const bool negative = (r.in & 0x80000000u) != 0 && r.in != NEGZERO;
        CHECK(fcr31(f) == (negative ? 0x01020041u : FCR_RESET));
    }
}

TEST_CASE("EE cpu: RSQRT fd = fs / sqrt(|ft|); ft = +-0 -> D with fs's sign, ft < 0 -> I [hw sqrt.expected]") {
    EeFixture f;
    struct Row { u32 a, b, out, fcr; };
    const Row rows[] = {
        {ZERO, ZERO, MAX, 0x01010021u},       {ZERO, NEGZERO, MAX, 0x01010021u},
        {NEGZERO, ZERO, MIN, 0x01010021u},    {NEGZERO, NEGZERO, MIN, 0x01010021u},
        {ZERO, ONE, ZERO, FCR_RESET},         {ONE, ONE, ONE, FCR_RESET},
        {ONE, ZERO, MAX, 0x01010021u},        {THREE, ONE, THREE, FCR_RESET},
        {MAX, ZERO, MAX, 0x01010021u},        {ZERO, MAX, ZERO, FCR_RESET},
        {FIVE, TWENTYFIVE, ONE, FCR_RESET},   {TWENTYFIVE, TWENTYFIVE, FIVE, FCR_RESET},
        {ONE, NEGONE, ONE, 0x01020041u},      {MAX_MANTISSA, ONE, MAX_MANTISSA, FCR_RESET},
        {ONE, MIN_EXP, MAX, 0x01010021u},     {MAX, ONE, MAX, FCR_RESET},
        {MIN, ONE, MIN, FCR_RESET},           {G1, G2, ZERO, 0x01020041u},
        {ONE, 0xC1C80000u, 0x3E4CCCCCu, 0x01020041u},  // 1/sqrt(|-25|), exact truncation of 0.2
    };
    for (const Row& r : rows) {
        CAPTURE(r.a);
        CAPTURE(r.b);
        clear_fcr31(f);
        CHECK(op3(f, fs_::RSQRT, r.a, r.b) == r.out);
        CHECK(fcr31(f) == r.fcr);
    }
}

TEST_CASE("EE cpu: DIV [hw muldiv.expected]") {
    EeFixture f;
    struct Row { u32 a, b, out; };
    const Row rows[] = {
        {ZERO, ZERO, MAX},        {ZERO, NEGZERO, MIN},   {NEGZERO, ZERO, MIN},  {NEGZERO, NEGZERO, MAX},
        {ZERO, ONE, ZERO},        {ONE, ONE, ONE},        {ONE, ZERO, MAX},      {TWO, TWO, ONE},
        {THREE, ONE, THREE},      {THREE, THREE, ONE},    {MAX, MAX, ONE},       {MAX, MIN, NEGONE},
        {MIN, MAX, NEGONE},       {MIN, MIN, ONE},        {MAX, ZERO, MAX},      {ZERO, MAX, ZERO},
        {MAX_MANTISSA, ONE, MAX_MANTISSA}, {MIN_EXP, ONE, ZERO}, {ONE, MIN_EXP, MAX}, {ONE, MAX, ZERO},
        {ONE, MIN, NEGZERO},      {G1, G2, NEGZERO},      {SIX, TWO, THREE},
    };
    for (const Row& r : rows) {
        CAPTURE(r.a);
        CAPTURE(r.b);
        CHECK(op3(f, fs_::DIV, r.a, r.b) == r.out);
    }
}

TEST_CASE("EE cpu: MUL/MULA [hw muldiv.expected]") {
    EeFixture f;
    struct Row { u32 a, b, out; };
    const Row rows[] = {
        {ZERO, ZERO, ZERO},  {ZERO, NEGZERO, NEGZERO}, {NEGZERO, NEGZERO, ZERO}, {ONE, ONE, ONE},
        {TWO, TWO, FOUR},    {THREE, THREE, NINE},     {MAX, MAX, MAX},          {MAX, MIN, MIN},
        {MIN, MIN, MAX},     {MAX, ZERO, ZERO},        {MAX_MANTISSA, ONE, MAX_MANTISSA},
        {MIN_EXP, ONE, ZERO}, {MAX, ONE, MAX},         {MIN, ONE, MIN},          {G1, G2, NEGZERO},
        {MAX_MANTISSA, MAX_MANTISSA, 0x407FFFFEu},
    };
    for (const Row& r : rows) {
        CAPTURE(r.a);
        CAPTURE(r.b);
        CHECK(op3(f, fs_::MUL, r.a, r.b) == r.out);
        set_acc(f, 0xCCCCCCCCu);
        CHECK(op3(f, fs_::MULA, r.a, r.b) == 0x1337u);  // fd untouched
        CHECK(f.core.s.cop1.acc == r.out);
    }
}

TEST_CASE("EE cpu: MADD/MSUB/MADDA/MSUBA: acc +- fs*ft, overflowing product dominates [hw muldiv.expected]") {
    EeFixture f;
    struct Row { u32 acc, a, b, madd, msub; };
    const Row rows[] = {
        {ZERO, ZERO, ZERO, ZERO, ZERO},       {NEGZERO, ZERO, NEGZERO, NEGZERO, ZERO},
        {NEGZERO, NEGZERO, NEGZERO, ZERO, NEGZERO}, {NEGZERO, ZERO, ZERO, ZERO, NEGZERO},
        {ZERO, ONE, ONE, ONE, NEGONE},        {ONE, ONE, ONE, TWO, ZERO},
        {ONE, ONE, ZERO, ONE, ONE},           {TWO, TWO, TWO, SIX, 0xC0000000u},
        {THREE, THREE, ONE, SIX, ZERO},       {ZERO, THREE, THREE, NINE, 0xC1100000u},
        {ZERO, MAX, MAX, MAX, MIN},           {MAX, ZERO, ZERO, MAX, MAX},
        {MAX, MAX, MAX, MAX, MIN},            {MIN, MAX, MAX, MAX, MIN},
        {ZERO, MAX, MIN, MIN, MAX},           {MAX, MAX, MIN, MIN, MAX},
        {MIN, MAX, MIN, MIN, MAX},            {ZERO, MIN, MIN, MAX, MIN},
        {MIN, MIN, MIN, MAX, MIN},            {MIN, ZERO, ZERO, MIN, MIN},
        {ZERO, MAX, ZERO, ZERO, ZERO},        {ZERO, MAX_MANTISSA, MAX_MANTISSA, 0x407FFFFEu, 0xC07FFFFEu},
        {ZERO, MAX, ONE, MAX, MIN},           {ZERO, MIN, ONE, MIN, MAX},
        {ZERO, G1, G2, ZERO, ZERO},           {MIN_EXP, ONE, ONE, ONE, NEGONE},
    };
    for (const Row& r : rows) {
        CAPTURE(r.acc);
        CAPTURE(r.a);
        CAPTURE(r.b);
        set_acc(f, r.acc);
        CHECK(op3(f, fs_::MADD, r.a, r.b) == r.madd);
        CHECK(f.core.s.cop1.acc == r.acc);  // MADD does not write ACC
        set_acc(f, r.acc);
        CHECK(op3(f, fs_::MSUB, r.a, r.b) == r.msub);
        set_acc(f, r.acc);
        CHECK(op3(f, fs_::MADDA, r.a, r.b) == 0x1337u);
        CHECK(f.core.s.cop1.acc == r.madd);
        set_acc(f, r.acc);
        CHECK(op3(f, fs_::MSUBA, r.a, r.b) == 0x1337u);
        CHECK(f.core.s.cop1.acc == r.msub);
    }
    // Two independent truncations, never fused (ps2float's contract).
    set_acc(f, 0x34000000u);
    const u32 product = op3(f, fs_::MUL, 0x3FFFF447u, 0x3FFFF447u);
    const u32 summed = op3(f, fs_::ADD, 0x34000000u, product);
    set_acc(f, 0x34000000u);
    CHECK(op3(f, fs_::MADD, 0x3FFFF447u, 0x3FFFF447u) == summed);
    // Product overflow sets O even when the accumulator would cancel it.
    clear_fcr31(f);
    set_acc(f, MIN);
    CHECK(op3(f, fs_::MADD, MAX, MAX) == MAX);
    CHECK(fcr31(f) == 0x01008011u);
}

TEST_CASE("EE cpu: ADD/SUB/ADDA/SUBA [hw arithmetic.expected]") {
    EeFixture f;
    struct Row { u32 a, b, add, sub; };
    const Row rows[] = {
        {ZERO, ZERO, ZERO, ZERO},         {ZERO, NEGZERO, ZERO, ZERO},     {NEGZERO, ZERO, ZERO, NEGZERO},
        {NEGZERO, NEGZERO, NEGZERO, ZERO}, {ZERO, ONE, ONE, NEGONE},       {ONE, ONE, TWO, ZERO},
        {ONE, ZERO, ONE, ONE},            {TWO, TWO, FOUR, ZERO},          {THREE, ONE, FOUR, TWO},
        {THREE, THREE, SIX, ZERO},        {MAX, MAX, MAX, ZERO},           {MAX, MIN, ZERO, MAX},
        {MIN, MAX, ZERO, MIN},            {MIN, MIN, MIN, ZERO},           {MAX, ZERO, MAX, MAX},
        {ZERO, MAX, MAX, MIN},            {ONE, NEGONE, ZERO, TWO},        {MAX_MANTISSA, ONE, 0x403FFFFFu, 0x3F7FFFFEu},
        {MIN_EXP, ONE, ONE, NEGONE},      {ONE, MAX_MANTISSA, 0x403FFFFFu, 0xBF7FFFFEu}, {ONE, MIN_EXP, ONE, ONE},
        {MAX, ONE, MAX, MAX},             {MIN, ONE, MIN, MIN},            {ONE, MAX, MAX, MIN},
        {ONE, MIN, MIN, MAX},             {G1, G2, G2, 0x5EADBEEFu},
    };
    for (const Row& r : rows) {
        CAPTURE(r.a);
        CAPTURE(r.b);
        CHECK(op3(f, fs_::ADD, r.a, r.b) == r.add);
        CHECK(op3(f, fs_::SUB, r.a, r.b) == r.sub);
        set_acc(f, 0xCCCCCCCCu);
        CHECK(op3(f, fs_::ADDA, r.a, r.b) == 0x1337u);
        CHECK(f.core.s.cop1.acc == r.add);
        CHECK(op3(f, fs_::SUBA, r.a, r.b) == 0x1337u);
        CHECK(f.core.s.cop1.acc == r.sub);
    }
}

TEST_CASE("EE cpu: ABS/NEG/MOV are bit operations, no sanitize, no flags [hw arithmetic.expected]") {
    EeFixture f;
    const u32 ins[] = {ZERO, NEGZERO, ONE, TWO, THREE, MAX, MIN, 0x7F800000u, 0xFF800000u,
                       NEGONE, MAX_MANTISSA, MAX_EXP, MIN_EXP, G1, G2};
    for (u32 v : ins) {
        CAPTURE(v);
        clear_fcr31(f);
        CHECK(op2(f, fs_::ABS, v) == (v & 0x7FFFFFFFu));
        CHECK(op2(f, fs_::NEG, v) == (v ^ 0x80000000u));
        CHECK(op2(f, fs_::MOV, v) == v);
        CHECK(fcr31(f) == FCR_RESET);
    }
    CHECK(op2(f, fs_::ABS, G2) == 0x5EADBEEFu);
    CHECK(op2(f, fs_::NEG, G1) == 0x80001337u);
}

TEST_CASE("EE cpu: MAX/MIN order -0 below +0 and return raw bits [hw arithmetic.expected]") {
    EeFixture f;
    struct Row { u32 a, b, max, min; };
    const Row rows[] = {
        {ZERO, ZERO, ZERO, ZERO},          {ZERO, NEGZERO, ZERO, NEGZERO},   {NEGZERO, ZERO, ZERO, NEGZERO},
        {NEGZERO, NEGZERO, NEGZERO, NEGZERO}, {ZERO, ONE, ONE, ZERO},        {ONE, ZERO, ONE, ZERO},
        {THREE, ONE, THREE, ONE},          {MAX, MAX, MAX, MAX},             {MAX, MIN, MAX, MIN},
        {MIN, MAX, MAX, MIN},              {MIN, MIN, MIN, MIN},             {MAX, ZERO, MAX, ZERO},
        {0xFF800000u, 0x7F800000u, 0x7F800000u, 0xFF800000u},               {ONE, NEGONE, ONE, NEGONE},
        {MAX_MANTISSA, ONE, MAX_MANTISSA, ONE}, {MAX_EXP, ONE, MAX_EXP, ONE}, {MIN_EXP, ONE, ONE, MIN_EXP},
        {ONE, MIN_EXP, ONE, MIN_EXP},      {MIN, ONE, ONE, MIN},             {ONE, MIN, ONE, MIN},
        {G1, G2, G1, G2},
    };
    for (const Row& r : rows) {
        CAPTURE(r.a);
        CAPTURE(r.b);
        clear_fcr31(f);
        CHECK(op3(f, fs_::MAX, r.a, r.b) == r.max);
        CHECK(op3(f, fs_::MIN, r.a, r.b) == r.min);
        CHECK(fcr31(f) == FCR_RESET);
    }
}

TEST_CASE("EE cpu: C.F/C.EQ/C.LT/C.LE write only the C bit [hw compare.expected]") {
    EeFixture f;
    struct Row { u32 a, b; bool eq, lt, le; };
    const Row rows[] = {
        {ZERO, ZERO, true, false, true},        {ZERO, NEGZERO, true, false, true},
        {NEGZERO, ZERO, true, false, true},     {ZERO, ONE, false, true, true},
        {ONE, ZERO, false, false, false},       {THREE, ONE, false, false, false},
        {MAX, MAX, true, false, true},          {MAX, MIN, false, false, false},
        {MIN, MAX, false, true, true},          {MAX, ZERO, false, false, false},
        {ZERO, MIN_EXP, true, false, true},     {MIN_EXP, ZERO, true, false, true},
        {ZERO, 0x7F800000u, false, true, true}, {0x7F800000u, 0x7F800000u, true, false, true},
        {0x7F800000u, 0x7F800001u, false, true, true}, {0x7F800001u, 0x7F800000u, false, false, false},
        {0xFF800000u, 0x7F800000u, false, true, true}, {ONE, NEGONE, false, false, false},
        {MAX_MANTISSA, ONE, false, false, false}, {MIN_EXP, ONE, false, true, true},
        {ONE, MAX_EXP, false, true, true},      {ONE, MIN_EXP, false, false, false},
        {MIN, ONE, false, true, true},          {G1, G2, false, false, false},
    };
    for (const Row& r : rows) {
        CAPTURE(r.a);
        CAPTURE(r.b);
        const u32 sticky = FCR_RESET | 0x78u;
        f.set_fpr(1, r.a);
        f.set_fpr(2, r.b);
        f.core.s.cop1.fcr31 = sticky;
        f.load({as::cop1_s(fs_::C_EQ, 2, 1, 0)});
        REQUIRE(f.run(1) == StopReason::StepLimit);
        CHECK(((fcr31(f) & FCR_C) != 0) == r.eq);
        CHECK((fcr31(f) & ~FCR_C) == sticky);
        f.load({as::cop1_s(fs_::C_LT, 2, 1, 0)});
        REQUIRE(f.run(1) == StopReason::StepLimit);
        CHECK(((fcr31(f) & FCR_C) != 0) == r.lt);
        f.load({as::cop1_s(fs_::C_LE, 2, 1, 0)});
        REQUIRE(f.run(1) == StopReason::StepLimit);
        CHECK(((fcr31(f) & FCR_C) != 0) == r.le);
        f.load({as::cop1_s(fs_::C_F, 2, 1, 0)});
        REQUIRE(f.run(1) == StopReason::StepLimit);
        CHECK((fcr31(f) & FCR_C) == 0);
        CHECK(fcr31(f) == sticky);
    }
}

TEST_CASE("EE cpu: BC1F/BC1T/BC1FL/BC1TL on FCR31.C; likely forms skip the slot when not taken [hw branch.expected]") {
    namespace k = opc::cop1;
    struct Row { u32 cond; bool c; bool taken; bool slot_runs; };
    const Row rows[] = {
        {k::BC1F, true, false, true},  {k::BC1F, false, true, true},
        {k::BC1FL, true, false, false}, {k::BC1FL, false, true, true},
        {k::BC1T, true, true, true},   {k::BC1T, false, false, true},
        {k::BC1TL, true, true, true},  {k::BC1TL, false, false, false},
    };
    for (const Row& r : rows) {
        CAPTURE(r.cond);
        CAPTURE(r.c);
        EeFixture f;
        f.core.s.cop1.fcr31 = r.c ? (FCR_RESET | FCR_C) : FCR_RESET;
        // +0: bc1x +3 ; +4: slot ori v0,1 ; +8: ori v0,2 ; +12: ori v0,4 ; +16: target ori v0,8 ; +20: nop
        f.load({as::bc1(r.cond, 3), as::ori(2, 2, 1), as::ori(2, 2, 2), as::ori(2, 2, 4), as::ori(2, 2, 8), as::nop()});
        REQUIRE(f.run(4) == StopReason::StepLimit);
        // Four steps: taken -> slot, target, nop (9); not taken -> slot, +8, +12 (7);
        // not taken with the slot skipped -> +8, +12, +16 (14).
        const u32 expect = r.taken ? 9u : (r.slot_runs ? 7u : 14u);
        CHECK(f.r32(2) == expect);
    }
    // The condition is sampled through C.EQ / C.F like the hardware test does.
    EeFixture f;
    f.load({as::cop1_s(fs_::C_EQ, 0, 0, 0), as::bc1(opc::cop1::BC1T, 2), as::ori(2, 2, 1), as::ori(2, 2, 2),
            as::ori(2, 2, 4)});
    REQUIRE(f.run(4) == StopReason::StepLimit);
    CHECK(f.r32(2) == 5u);
    f.load({as::cop1_s(fs_::C_F, 0, 0, 0), as::bc1(opc::cop1::BC1TL, 2), as::ori(3, 3, 1), as::ori(3, 3, 2),
            as::ori(3, 3, 4)});
    REQUIRE(f.run(4) == StopReason::StepLimit);
    CHECK(f.r32(3) == 6u);
}

TEST_CASE("EE cpu: MFC1 sign-extends into d[0] and keeps d[1]; MTC1 takes the low word [hw transfer.expected]") {
    EeFixture f;
    f.set_fpr(4, NEGONE);
    f.set128(8, 0x0000000080F0000Full, 0x0000000080F0000Full);
    f.load({as::mfc1(8, 4)});
    REQUIRE(f.run(1) == StopReason::StepLimit);
    CHECK(f.core.s.gpr[8].d[1] == 0x0000000080F0000Full);
    CHECK(f.r64(8) == 0xFFFFFFFFBF800000ull);
    f.set_fpr(4, ONE);
    f.set128(8, 0x0000000000F0000Full, 0x0000000000F0000Full);
    f.load({as::mfc1(8, 4)});
    REQUIRE(f.run(1) == StopReason::StepLimit);
    CHECK(f.core.s.gpr[8].d[1] == 0x0000000000F0000Full);
    CHECK(f.r64(8) == 0x000000003F800000ull);
    f.load({as::mfc1(0, 4)});
    REQUIRE(f.run(1) == StopReason::StepLimit);
    CHECK(f.r64(0) == 0);
    // MTC1 negative / positive.
    f.set128(9, 0x0000000080F0000Full, 0x0000000080F0000Full);
    f.load({as::mtc1(9, 5)});
    REQUIRE(f.run(1) == StopReason::StepLimit);
    CHECK(f.fpr(5) == 0x80F0000Fu);
    f.set128(9, 0xFFFFFFFF00F0000Full, 0xFFFFFFFF00F0000Full);
    f.load({as::mtc1(9, 5)});
    REQUIRE(f.run(1) == StopReason::StepLimit);
    CHECK(f.fpr(5) == 0x00F0000Fu);
}

TEST_CASE("EE cpu: LWC1/SWC1 with signed offsets [hw transfer.expected]; misaligned address traps") {
    EeFixture f;
    const u32 base = 0x00200000u;
    const u32 pattern[4] = {0x23456789u, 0xABCDEF01u, 0xBEEFDEADu, 0xC0DEC0DEu};
    for (u32 i = 0; i < 4; ++i) f.bus.write<u32>(base + 4 * i, pattern[i]);
    f.set64(8, base + 4);
    f.load({as::lwc1(1, 8, 0), as::lwc1(2, 8, 4), as::lwc1(3, 8, -4)});
    REQUIRE(f.run(3) == StopReason::StepLimit);
    CHECK(f.fpr(1) == 0xABCDEF01u);
    CHECK(f.fpr(2) == 0xBEEFDEADu);
    CHECK(f.fpr(3) == 0x23456789u);
    f.set_fpr(4, 0x3F800001u);
    f.set_fpr(5, G1);
    f.load({as::swc1(4, 8, 0), as::swc1(5, 8, 4), as::swc1(4, 8, -4)});
    REQUIRE(f.run(3) == StopReason::StepLimit);
    CHECK(f.bus.read<u32>(base + 4) == 0x3F800001u);
    CHECK(f.bus.read<u32>(base + 8) == G1);
    CHECK(f.bus.read<u32>(base) == 0x3F800001u);
    CHECK(f.bus.read<u32>(base + 12) == 0xC0DEC0DEu);

    f.load({as::lwc1(1, 8, 2)});
    CHECK(f.run(1) == StopReason::Fatal);
    CHECK(f.cop0(cop0::BADVADDR) == base + 6);
    CHECK(((f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT) ==
          cop0::exc::ADDRESS_ERROR_LOAD);
    EeFixture g;
    g.set64(8, base + 1);
    g.load({as::swc1(1, 8, 0)});
    CHECK(g.run(1) == StopReason::Fatal);
    CHECK(g.cop0(cop0::BADVADDR) == base + 1);
    CHECK(((g.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT) ==
          cop0::exc::ADDRESS_ERROR_STORE);
}

TEST_CASE("EE cpu: reserved COP1 encodings raise RI (fatal)") {
    {
        EeFixture f;
        f.load({as::cop1_s(0x3Fu, 1, 2, 3)});
        CHECK(f.run(1) == StopReason::Fatal);
        CHECK(((f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT) ==
              cop0::exc::RESERVED_INSTRUCTION);
    }
    {
        EeFixture f;
        f.load({as::cop1_w(0x00u, 1, 2, 3)});  // fmt W has only CVT.S
        CHECK(f.run(1) == StopReason::Fatal);
    }
    {
        EeFixture f;
        f.load({as::r(opc::COP1, 0x0Au, 1, 2, 0, 0)});  // rs 0x0A: not a COP1 form
        CHECK(f.run(1) == StopReason::Fatal);
    }
}
