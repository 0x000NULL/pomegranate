// MULT/MULTU/DIV/DIVU/MADD/MADDU on both pipelines plus MFHI1/MFLO1/MTHI1/
// MTLO1. Every expected value is transcribed from the hardware recording
// third_party/ps2autotests/tests/cpu/ee/muldiv.expected (C_HILO preset:
// HI = 0123456789abcdef, HI1 = 23456789abcdef01, LO = 123456789abcdef0,
// LO1 = 456789abcdef0123; register inputs built like the test's SET_U32:
// both doublewords = sx32(value)).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstdio>
#include <string>

#include "ee/ee_interp.h"
#include "ee/ee_muldiv.h"
#include "support/ee_fixture.h"
#include "support/mips_asm.h"

using namespace ps2;
using namespace ps2::ee;
using ps2::test::EeFixture;
namespace as = ps2::test::mips_asm;

namespace {

constexpr u64 HI0 = 0x0123456789ABCDEFull;
constexpr u64 LO0 = 0x123456789ABCDEF0ull;
constexpr u64 HI1 = 0x23456789ABCDEF01ull;
constexpr u64 LO1 = 0x456789ABCDEF0123ull;
constexpr u64 NEG1 = 0xFFFFFFFFFFFFFFFFull;

constexpr unsigned RS = 8, RT = 9, RD = 10;

struct HiLo {
    u64 hi, hi1, lo, lo1;  // the .expected print order: H: hi hi1 L: lo lo1
};

void set_hilo(EeFixture& f) {
    f.core.s.hi.d[0] = HI0;
    f.core.s.hi.d[1] = HI1;
    f.core.s.lo.d[0] = LO0;
    f.core.s.lo.d[1] = LO1;
}
HiLo get_hilo(const EeFixture& f) {
    return {f.core.s.hi.d[0], f.core.s.hi.d[1], f.core.s.lo.d[0], f.core.s.lo.d[1]};
}

/// ps2autotests SET_U32<i>: lui/ori/pcpyld leaves sx32(i) in both halves.
void set_u32(EeFixture& f, unsigned reg, u32 v) {
    const u64 x = interp::sx32(v);
    f.set128(reg, x, x);
}
/// SET_M from a 4-word constant in memory order (w0 first).
void set_words(EeFixture& f, unsigned reg, u32 w0, u32 w1, u32 w2, u32 w3) {
    f.core.s.gpr[reg].w[0] = w0;
    f.core.s.gpr[reg].w[1] = w1;
    f.core.s.gpr[reg].w[2] = w2;
    f.core.s.gpr[reg].w[3] = w3;
}

std::string hex16(u64 v) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%016llx", static_cast<unsigned long long>(v));
    return buf;
}

void check_hilo(const char* what, const HiLo& got, const HiLo& want) {
    INFO(what << ": H: " << hex16(got.hi) << " " << hex16(got.hi1) << " L: " << hex16(got.lo) << " "
              << hex16(got.lo1) << " want H: " << hex16(want.hi) << " " << hex16(want.hi1)
              << " L: " << hex16(want.lo) << " " << hex16(want.lo1));
    CHECK(got.hi == want.hi);
    CHECK(got.hi1 == want.hi1);
    CHECK(got.lo == want.lo);
    CHECK(got.lo1 == want.lo1);
}

/// Executes `word` with rs/rt preset (SET_U32 style), HI/LO = C_HILO,
/// rd = SET_U32<0x1337>.
HiLo run_op(EeFixture& f, u32 word, u32 rs, u32 rt) {
    set_u32(f, RS, rs);
    set_u32(f, RT, rt);
    set_u32(f, RD, 0x1337);
    set_hilo(f);
    f.load({word});
    REQUIRE(f.run(1) == StopReason::StepLimit);
    return get_hilo(f);
}

struct Row {
    u32 rs, rt;
    u64 hi, lo;  // result in the pipe being exercised
};

// --- DIV / DIVU rows (muldiv.expected "div:" and "divu:") ---------------------

constexpr Row kDiv[] = {
    {0, 0, 0, NEG1},
    {0, 1, 0, 0},
    {1, 0, 1, NEG1},
    {1, 1, 0, 1},
    {2, 2, 0, 1},
    {53, 2, 1, 0x1a},
    {53, 0, 0x35, NEG1},
    {0xFFFFFFFF, 1, 0, NEG1},
    {1, 0xFFFFFFFF, 0, NEG1},
    {0xFFFFFFFF, 0, NEG1, 1},
    {0xFFFFFFCB, 0, 0xffffffffffffffcbull, 1},
    {0xFFFFFFFF, 0xFFFFFFFF, 0, 1},
    {0x80000000, 0xFFFFFFFF, 0, 0xffffffff80000000ull},
    {0x80000000, 0, 0xffffffff80000000ull, 1},
    {0x12341234, 0x56785678, 0x12341234, 0},
};

constexpr Row kDivu[] = {
    {0, 0, 0, NEG1},
    {0, 1, 0, 0},
    {1, 0, 1, NEG1},
    {1, 1, 0, 1},
    {2, 2, 0, 1},
    {53, 2, 1, 0x1a},
    {53, 0, 0x35, NEG1},
    {0xFFFFFFFF, 1, 0, NEG1},
    {1, 0xFFFFFFFF, 1, 0},
    {0xFFFFFFFF, 0, NEG1, NEG1},
    {0xFFFFFFCB, 0, 0xffffffffffffffcbull, NEG1},
    {0xFFFFFFFF, 0xFFFFFFFF, 0, 1},
    {0x80000000, 0xFFFFFFFF, 0xffffffff80000000ull, 0},
    {0x80000000, 0, 0xffffffff80000000ull, NEG1},
    {0x12341234, 0x56785678, 0x12341234, 0},
};

// --- MULT / MULTU rows ("mult:" / "multu:") -----------------------------------

constexpr Row kMult[] = {
    {0, 0, 0, 0},
    {1, 1, 0, 1},
    {2, 2, 0, 4},
    {53, 2, 0, 0x6a},
    {53, 0, 0, 0},
    {0xFFFFFFFF, 1, NEG1, NEG1},
    {1, 0xFFFFFFFF, NEG1, NEG1},
    {0xFFFFFFFF, 0xFFFFFFFF, 0, 1},
    {0x80000000, 0xFFFFFFFF, 0, 0xffffffff80000000ull},
    {0x80000000, 0, 0, 0},
    {0x12341234, 0x56785678, 0x06260cac, 0x06e60060},
    // MM rows: only w0 of the constants matters (C_S16_MIN.w0 = 0xFFFF8000 ...)
    {0x7FFF, 0x7FFF, 0, 0x3fff0001},
    {0xFFFF8000, 0xFFFF8000, 0, 0x40000000},
    {0x7FFFFFFF, 0x7FFFFFFF, 0x3fffffff, 1},
    {0x80000000, 0x80000000, 0x40000000, 0},
    {0x1337, 0xDEADBEEF, 0xfffffffffffffd7full, 0xffffffffbc7fc259ull},
    {2, 1, 0, 2},
};

constexpr Row kMultu[] = {
    {0, 0, 0, 0},
    {1, 1, 0, 1},
    {53, 2, 0, 0x6a},
    {0xFFFFFFFF, 1, 0, NEG1},
    {1, 0xFFFFFFFF, 0, NEG1},
    {0xFFFFFFFF, 0xFFFFFFFF, 0xfffffffffffffffeull, 1},
    {0x80000000, 0xFFFFFFFF, 0x7fffffff, 0xffffffff80000000ull},
    {0x80000000, 0, 0, 0},
    {0x12341234, 0x56785678, 0x06260cac, 0x06e60060},
    {0x7FFF, 0x7FFF, 0, 0x3fff0001},
    {0xFFFF8000, 0xFFFF8000, 0xffffffffffff0000ull, 0x40000000},
    {0x7FFFFFFF, 0x7FFFFFFF, 0x3fffffff, 1},
    {0x80000000, 0x80000000, 0x40000000, 0},
    {0x1337, 0xDEADBEEF, 0x10b6, 0xffffffffbc7fc259ull},
    {2, 1, 0, 2},
};

// --- MADD / MADDU rows, pipe 0 accumulator = HI.w0:LO.w0 = 89abcdef9abcdef0 --

constexpr Row kMadd[] = {
    {0, 0, 0xffffffff89abcdefull, 0xffffffff9abcdef0ull},
    {0, 1, 0xffffffff89abcdefull, 0xffffffff9abcdef0ull},
    {1, 1, 0xffffffff89abcdefull, 0xffffffff9abcdef1ull},
    {2, 2, 0xffffffff89abcdefull, 0xffffffff9abcdef4ull},
    {53, 2, 0xffffffff89abcdefull, 0xffffffff9abcdf5aull},
    {0xFFFFFFFF, 1, 0xffffffff89abcdefull, 0xffffffff9abcdeefull},
    {1, 0xFFFFFFFF, 0xffffffff89abcdefull, 0xffffffff9abcdeefull},
    {0xFFFFFFFF, 0xFFFFFFFF, 0xffffffff89abcdefull, 0xffffffff9abcdef1ull},
    {0x80000000, 0xFFFFFFFF, 0xffffffff89abcdf0ull, 0x000000001abcdef0ull},
    {0x80000000, 0, 0xffffffff89abcdefull, 0xffffffff9abcdef0ull},
    {0x12341234, 0x56785678, 0xffffffff8fd1da9bull, 0xffffffffa1a2df50ull},
    {0x7FFF, 0x7FFF, 0xffffffff89abcdefull, 0xffffffffdabbdef1ull},
    {0xFFFF8000, 0xFFFF8000, 0xffffffff89abcdefull, 0xffffffffdabcdef0ull},
    {0x7FFFFFFF, 0x7FFFFFFF, 0xffffffffc9abcdeeull, 0xffffffff9abcdef1ull},
    {0x80000000, 0x80000000, 0xffffffffc9abcdefull, 0xffffffff9abcdef0ull},
    {0xFFFFFFFF, 0xFFFFFFFF, 0xffffffff89abcdefull, 0xffffffff9abcdef1ull},
    {0x1337, 0xDEADBEEF, 0xffffffff89abcb6full, 0x00000000573ca149ull},
    {2, 1, 0xffffffff89abcdefull, 0xffffffff9abcdef2ull},
};

constexpr Row kMaddu[] = {
    {0, 0, 0xffffffff89abcdefull, 0xffffffff9abcdef0ull},
    {1, 1, 0xffffffff89abcdefull, 0xffffffff9abcdef1ull},
    {53, 2, 0xffffffff89abcdefull, 0xffffffff9abcdf5aull},
    {0xFFFFFFFF, 1, 0xffffffff89abcdf0ull, 0xffffffff9abcdeefull},
    {1, 0xFFFFFFFF, 0xffffffff89abcdf0ull, 0xffffffff9abcdeefull},
    {0xFFFFFFFF, 0xFFFFFFFF, 0xffffffff89abcdedull, 0xffffffff9abcdef1ull},
    {0x80000000, 0xFFFFFFFF, 0x0000000009abcdefull, 0x000000001abcdef0ull},
    {0x80000000, 0, 0xffffffff89abcdefull, 0xffffffff9abcdef0ull},
    {0x12341234, 0x56785678, 0xffffffff8fd1da9bull, 0xffffffffa1a2df50ull},
    {0x7FFF, 0x7FFF, 0xffffffff89abcdefull, 0xffffffffdabbdef1ull},
    {0xFFFF8000, 0xFFFF8000, 0xffffffff89aacdefull, 0xffffffffdabcdef0ull},
    {0x7FFFFFFF, 0x7FFFFFFF, 0xffffffffc9abcdeeull, 0xffffffff9abcdef1ull},
    {0x80000000, 0x80000000, 0xffffffffc9abcdefull, 0xffffffff9abcdef0ull},
    {0x1337, 0xDEADBEEF, 0xffffffff89abdea6ull, 0x00000000573ca149ull},
    {2, 1, 0xffffffff89abcdefull, 0xffffffff9abcdef2ull},
};

// --- MADD1 / MADDU1 rows, pipe 1 accumulator = HI1.w0:LO1.w0 = abcdef01cdef0123

constexpr Row kMadd1[] = {
    {0, 0, 0xffffffffabcdef01ull, 0xffffffffcdef0123ull},
    {1, 1, 0xffffffffabcdef01ull, 0xffffffffcdef0124ull},
    {2, 2, 0xffffffffabcdef01ull, 0xffffffffcdef0127ull},
    {53, 2, 0xffffffffabcdef01ull, 0xffffffffcdef018dull},
    {0xFFFFFFFF, 1, 0xffffffffabcdef01ull, 0xffffffffcdef0122ull},
    {0xFFFFFFFF, 0xFFFFFFFF, 0xffffffffabcdef01ull, 0xffffffffcdef0124ull},
    {0x80000000, 0xFFFFFFFF, 0xffffffffabcdef02ull, 0x000000004def0123ull},
    {0x12341234, 0x56785678, 0xffffffffb1f3fbadull, 0xffffffffd4d50183ull},
    {0x7FFF, 0x7FFF, 0xffffffffabcdef02ull, 0x000000000dee0124ull},
    {0xFFFF8000, 0xFFFF8000, 0xffffffffabcdef02ull, 0x000000000def0123ull},
    {0x7FFFFFFF, 0x7FFFFFFF, 0xffffffffebcdef00ull, 0xffffffffcdef0124ull},
    {0x80000000, 0x80000000, 0xffffffffebcdef01ull, 0xffffffffcdef0123ull},
    {0x1337, 0xDEADBEEF, 0xffffffffabcdec81ull, 0xffffffff8a6ec37cull},
    {2, 1, 0xffffffffabcdef01ull, 0xffffffffcdef0125ull},
};

constexpr Row kMaddu1[] = {
    {0, 0, 0xffffffffabcdef01ull, 0xffffffffcdef0123ull},
    {1, 1, 0xffffffffabcdef01ull, 0xffffffffcdef0124ull},
    {0xFFFFFFFF, 1, 0xffffffffabcdef02ull, 0xffffffffcdef0122ull},
    {0xFFFFFFFF, 0xFFFFFFFF, 0xffffffffabcdeeffull, 0xffffffffcdef0124ull},
    {0x80000000, 0xFFFFFFFF, 0x000000002bcdef01ull, 0x000000004def0123ull},
    {0x12341234, 0x56785678, 0xffffffffb1f3fbadull, 0xffffffffd4d50183ull},
    {0x7FFF, 0x7FFF, 0xffffffffabcdef02ull, 0x000000000dee0124ull},
    {0xFFFF8000, 0xFFFF8000, 0xffffffffabccef02ull, 0x000000000def0123ull},
    {0x7FFFFFFF, 0x7FFFFFFF, 0xffffffffebcdef00ull, 0xffffffffcdef0124ull},
    {0x1337, 0xDEADBEEF, 0xffffffffabcdffb8ull, 0xffffffff8a6ec37cull},
    {2, 1, 0xffffffffabcdef01ull, 0xffffffffcdef0125ull},
};

/// Runs each row through the pipe-0 word and its pipe-1 twin; the other
/// pipe must keep its C_HILO value (the recordings show exactly that).
template <size_t N>
void check_rows(const char* name, const Row (&rows)[N], u32 (*enc0)(u32, u32, u32), u32 (*enc1)(u32, u32, u32),
                bool writes_rd) {
    EeFixture f;
    for (const Row& r : rows) {
        HiLo got = run_op(f, enc0(RS, RT, RD), r.rs, r.rt);
        check_hilo(name, got, {r.hi, HI1, r.lo, LO1});
        if (writes_rd) {
            CHECK(f.r64(RD) == r.lo);
            CHECK(f.core.s.gpr[RD].d[1] == 0x1337);  // upper half preserved
        } else {
            CHECK(f.r64(RD) == 0x1337);
        }
        got = run_op(f, enc1(RS, RT, RD), r.rs, r.rt);
        check_hilo(name, got, {HI0, r.hi, LO0, r.lo});
        if (writes_rd) {
            CHECK(f.r64(RD) == r.lo);
            CHECK(f.core.s.gpr[RD].d[1] == 0x1337);
        }
    }
}

u32 enc_div(u32 rs, u32 rt, u32) { return as::div(rs, rt); }
u32 enc_div1(u32 rs, u32 rt, u32) { return as::div1(rs, rt); }
u32 enc_divu(u32 rs, u32 rt, u32) { return as::divu(rs, rt); }
u32 enc_divu1(u32 rs, u32 rt, u32) { return as::divu1(rs, rt); }
u32 enc_mult(u32 rs, u32 rt, u32 rd) { return as::mult(rs, rt, rd); }
u32 enc_mult1(u32 rs, u32 rt, u32 rd) { return as::mult1(rs, rt, rd); }
u32 enc_multu(u32 rs, u32 rt, u32 rd) { return as::multu(rs, rt, rd); }
u32 enc_multu1(u32 rs, u32 rt, u32 rd) { return as::multu1(rs, rt, rd); }

}  // namespace

TEST_CASE("EE cpu: DIV/DIV1 hardware corner rows (0/0, x/0, INT_MIN/-1)") {
    check_rows("div", kDiv, enc_div, enc_div1, false);
}

TEST_CASE("EE cpu: DIVU/DIVU1 hardware corner rows (x/0 -> LO = -1, HI = x)") {
    check_rows("divu", kDivu, enc_divu, enc_divu1, false);
}

TEST_CASE("EE cpu: MULT/MULT1 rd form writes LO to rd and keeps rd.d[1]") {
    check_rows("mult", kMult, enc_mult, enc_mult1, true);
}

TEST_CASE("EE cpu: MULTU/MULTU1 unsigned product split") {
    check_rows("multu", kMultu, enc_multu, enc_multu1, true);
}

TEST_CASE("EE cpu: MADD/MADDU accumulate HI.w0:LO.w0 + product (pipe 0)") {
    EeFixture f;
    for (const Row& r : kMadd) {
        const HiLo got = run_op(f, as::madd(RS, RT, RD), r.rs, r.rt);
        check_hilo("madd", got, {r.hi, HI1, r.lo, LO1});
        CHECK(f.r64(RD) == r.lo);
        CHECK(f.core.s.gpr[RD].d[1] == 0x1337);
    }
    for (const Row& r : kMaddu) {
        const HiLo got = run_op(f, as::maddu(RS, RT, RD), r.rs, r.rt);
        check_hilo("maddu", got, {r.hi, HI1, r.lo, LO1});
        CHECK(f.r64(RD) == r.lo);
    }
}

TEST_CASE("EE cpu: MADD1/MADDU1 accumulate HI1.w0:LO1.w0 + product (pipe 1)") {
    EeFixture f;
    for (const Row& r : kMadd1) {
        const HiLo got = run_op(f, as::madd1(RS, RT, RD), r.rs, r.rt);
        check_hilo("madd1", got, {HI0, r.hi, LO0, r.lo});
        CHECK(f.r64(RD) == r.lo);
        CHECK(f.core.s.gpr[RD].d[1] == 0x1337);
    }
    for (const Row& r : kMaddu1) {
        const HiLo got = run_op(f, as::maddu1(RS, RT, RD), r.rs, r.rt);
        check_hilo("maddu1", got, {HI0, r.hi, LO0, r.lo});
        CHECK(f.r64(RD) == r.lo);
    }
}

TEST_CASE("EE cpu: MULT/DIV read only the low word of 128-bit operands") {
    EeFixture f;
    // C_S64_MIN = {0, 0x80000000, -1, -1}: w0 = 0 so 0/0 and 0*0.
    set_words(f, RS, 0, 0x80000000, 0xFFFFFFFF, 0xFFFFFFFF);
    set_words(f, RT, 0, 0x80000000, 0xFFFFFFFF, 0xFFFFFFFF);
    set_hilo(f);
    f.load({as::div(RS, RT)});
    REQUIRE(f.run(1) == StopReason::StepLimit);
    check_hilo("div C_S64_MIN", get_hilo(f), {0, HI1, NEG1, LO1});
    set_hilo(f);
    f.load({as::mult(RS, RT, RD)});
    REQUIRE(f.run(1) == StopReason::StepLimit);
    check_hilo("mult C_S64_MIN", get_hilo(f), {0, HI1, 0, LO1});
    // C_GARBAGE1 / C_GARBAGE2: 0x1337 / s32(0xDEADBEEF) -> q 0, r 0x1337.
    set_words(f, RS, 0x1337, 0x1338, 0x1339, 0x133A);
    set_words(f, RT, 0xDEADBEEF, 0xDEADBEEE, 0xDEADBEED, 0xDEADBEEC);
    set_hilo(f);
    f.load({as::divu1(RS, RT)});
    REQUIRE(f.run(1) == StopReason::StepLimit);
    check_hilo("divu1 C_GARBAGE", get_hilo(f), {HI0, 0x1337, LO0, 0});
}

TEST_CASE("EE cpu: MULT/MADD with rd = 0 discard the register result") {
    EeFixture f;
    set_u32(f, RS, 0x1337);
    set_u32(f, RT, 0x1337);
    set_hilo(f);
    f.load({as::mult(RS, RT, 0), as::madd1(RS, RT, 0)});
    REQUIRE(f.run(2) == StopReason::StepLimit);
    CHECK(f.core.s.gpr[0].d[0] == 0);
    CHECK(f.core.s.gpr[0].d[1] == 0);
    CHECK(f.core.s.lo.d[0] == interp::sx32(0x1337u * 0x1337u));
}

TEST_CASE("EE cpu: MFHI1/MFLO1 read pipe 1 into d[0] only; MTHI1/MTLO1 write pipe 1 only") {
    EeFixture f;
    set_hilo(f);
    set_words(f, RD, 0x1337, 0x1338, 0x1339, 0x133A);  // C_GARBAGE1
    f.load({as::mfhi1(RD)});
    REQUIRE(f.run(1) == StopReason::StepLimit);
    CHECK(f.r64(RD) == HI1);
    CHECK(f.core.s.gpr[RD].d[1] == 0x0000133a00001339ull);
    check_hilo("mfhi1", get_hilo(f), {HI0, HI1, LO0, LO1});

    set_words(f, RD, 0x1337, 0x1338, 0x1339, 0x133A);
    f.load({as::mflo1(RD)});
    REQUIRE(f.run(1) == StopReason::StepLimit);
    CHECK(f.r64(RD) == LO1);
    CHECK(f.core.s.gpr[RD].d[1] == 0x0000133a00001339ull);

    set_words(f, RS, 0x1337, 0x1338, 0x1339, 0x133A);
    f.load({as::mthi1(RS)});
    REQUIRE(f.run(1) == StopReason::StepLimit);
    check_hilo("mthi1 C_GARBAGE1", get_hilo(f), {HI0, 0x0000133800001337ull, LO0, LO1});

    set_hilo(f);
    set_u32(f, RS, 0x80000000);
    f.load({as::mtlo1(RS)});
    REQUIRE(f.run(1) == StopReason::StepLimit);
    check_hilo("mtlo1 -2147483648", get_hilo(f), {HI0, HI1, LO0, 0xffffffff80000000ull});

    set_hilo(f);
    set_u32(f, RS, 0xFFFFFFFF);
    f.load({as::mthi1(RS)});
    REQUIRE(f.run(1) == StopReason::StepLimit);
    check_hilo("mthi1 -1", get_hilo(f), {HI0, NEG1, LO0, LO1});
}

TEST_CASE("EE cpu: div_s32/divu_u32 helpers follow the hardware rules") {
    using interp::div_s32;
    using interp::divu_u32;
    CHECK(div_s32(0, 0).q == 0xFFFFFFFFu);
    CHECK(div_s32(0, 0).r == 0);
    CHECK(div_s32(-53, 0).q == 1);
    CHECK(div_s32(-53, 0).r == static_cast<u32>(-53));
    CHECK(div_s32(static_cast<s32>(0x80000000u), -1).q == 0x80000000u);
    CHECK(div_s32(static_cast<s32>(0x80000000u), -1).r == 0);
    CHECK(div_s32(-7, 2).q == static_cast<u32>(-3));
    CHECK(div_s32(-7, 2).r == static_cast<u32>(-1));
    CHECK(div_s32(7, -2).q == static_cast<u32>(-3));
    CHECK(div_s32(7, -2).r == 1);
    CHECK(divu_u32(5, 0).q == 0xFFFFFFFFu);
    CHECK(divu_u32(5, 0).r == 5);
    CHECK(divu_u32(0xFFFFFFFFu, 0x80000000u).q == 1);
    CHECK(divu_u32(0xFFFFFFFFu, 0x80000000u).r == 0x7FFFFFFFu);
}
