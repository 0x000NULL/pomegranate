// MMI (128-bit SIMD) instruction tests: property loops over the lane
// domains for the saturating ops, and hardware rows transcribed from
// third_party/ps2autotests/tests/cpu/ee_simd/{arithmetic,compare,funnel,
// logic,muldiv,shuffle}.expected using the constants of ee_simd/shared.h.
//
// Conventions of the recordings: registers print as w[3] w[2] w[1] w[0]
// (hw() below takes that order; arr() takes memory order like the C
// arrays); SET_U32<i> leaves sx32(i) in both doublewords (pat()); HI/LO
// print as "H: hi hi1 L: lo lo1"; C_HILO = 0123456789abcdef /
// 123456789abcdef0 / 23456789abcdef01 / 456789abcdef0123.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <algorithm>
#include <cstdio>
#include <string>

#include "ee/ee_interp.h"
#include "ee/ee_mmi_lanes.h"
#include "support/ee_fixture.h"
#include "support/mips_asm.h"

using namespace ps2;
using namespace ps2::ee;
using ps2::test::EeFixture;
namespace as = ps2::test::mips_asm;
namespace m0 = opc::mmi::mmi0;
namespace m1 = opc::mmi::mmi1;
namespace m2 = opc::mmi::mmi2;
namespace m3 = opc::mmi::mmi3;

namespace {

constexpr unsigned RS = 8, RT = 9, RD = 10;

constexpr u64 HI0 = 0x0123456789ABCDEFull;
constexpr u64 LO0 = 0x123456789ABCDEF0ull;
constexpr u64 HI1 = 0x23456789ABCDEF01ull;
constexpr u64 LO1 = 0x456789ABCDEF0123ull;
constexpr u64 NEG1 = 0xFFFFFFFFFFFFFFFFull;

/// Memory order (w0 first), like the C arrays in shared.h.
u128 arr(u32 w0, u32 w1, u32 w2, u32 w3) {
    u128 r{};
    r.w[0] = w0;
    r.w[1] = w1;
    r.w[2] = w2;
    r.w[3] = w3;
    return r;
}
/// Print order of the .expected files (w3 first).
u128 hw(u32 w3, u32 w2, u32 w1, u32 w0) { return arr(w0, w1, w2, w3); }
/// SET_U32<v>: lui/ori/pcpyld -> both doublewords hold sx32(v).
u128 pat(u32 v) {
    u128 r{};
    r.d[0] = interp::sx32(v);
    r.d[1] = r.d[0];
    return r;
}

const u128 C_ZERO = arr(0, 0, 0, 0);
const u128 C_ONE = arr(1, 0, 0, 0);
const u128 C_NEGONE = arr(0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF);
const u128 C_S16_MAX = arr(0x7FFF, 0, 0, 0);
const u128 C_S16_MIN = arr(0xFFFF8000, 0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF);
const u128 C_S32_MAX = arr(0x7FFFFFFF, 0, 0, 0);
const u128 C_S32_MIN = arr(0x80000000, 0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF);
const u128 C_S64_MAX = arr(0xFFFFFFFF, 0x7FFFFFFF, 0, 0);
const u128 C_S64_MIN = arr(0, 0x80000000, 0xFFFFFFFF, 0xFFFFFFFF);
const u128 C_GARBAGE1 = arr(0x1337, 0x1338, 0x1339, 0x133A);
const u128 C_GARBAGE2 = arr(0xDEADBEEF, 0xDEADBEEE, 0xDEADBEED, 0xDEADBEEC);
const u128 C_P_S8_A = arr(0x80808080, 0xFFFFFFFF, 0x12345678, 0x7F7F7F7F);
const u128 C_P_S8_B = arr(0x80FF127F, 0xFF807F34, 0x567F80FF, 0x7F78FF80);
const u128 C_P_S16_A = arr(0x80008000, 0xFFFFFFFF, 0x12345678, 0x7FFF7FFF);
const u128 C_P_S16_B = arr(0x8000FFFF, 0x12347FFF, 0xFFFF8000, 0x7FFF5678);
const u128 C_P_S32_A = arr(0x80000000, 0xFFFFFFFF, 0x12345678, 0x7FFFFFFF);
const u128 C_P_S32_B = arr(0xFFFFFFFF, 0x80000000, 0x7FFFFFFF, 0x12345678);
const u128 C_P_S32_C = arr(0x80000000, 0xFFFFFFFF, 0x12345678, 0x7FFFFFFF);
const u128 C_P_S32_D = arr(0x7FFFFFFF, 0x12345678, 0xFFFFFFFF, 0x80000000);
const u128 C_P_S32_E = arr(0x00000000, 0x7FFFFFFF, 0xFFFFFFFF, 0x80000000);
const u128 C_P_S32_F = arr(0xFFFFFFFF, 0x80000000, 0x00000000, 0x7FFFFFFF);
const u128 C_SHIFT_PATTERN1 = arr(0x12345678, 0x9ABCDEF0, 0x11223344, 0xDEADBEEF);
const u128 C_SHIFT_PATTERN2 = arr(0xAABBCCDD, 0x12121212, 0xFFFFFFFF, 0x1337C0DE);

struct HiLo {
    u64 hi, hi1, lo, lo1;
};
const HiLo C_HILO{HI0, HI1, LO0, LO1};
const HiLo C_HILO_ZERO{0, 0, 0, 0};
const HiLo C_HILO_PATTERN{0, 0, 0x10001234ull, 0xF000ABCDull};

std::string hexq(const u128& q) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "%08x %08x %08x %08x", q.w[3], q.w[2], q.w[1], q.w[0]);
    return buf;
}
std::string hex16(u64 v) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%016llx", static_cast<unsigned long long>(v));
    return buf;
}
bool same(const u128& a, const u128& b) { return a.d[0] == b.d[0] && a.d[1] == b.d[1]; }

void check_q(const std::string& what, const u128& got, const u128& want) {
    INFO(what << ": got " << hexq(got) << " want " << hexq(want));
    CHECK(same(got, want));
}
void check_hilo(const std::string& what, const HiLo& got, const HiLo& want) {
    INFO(what << ": H: " << hex16(got.hi) << " " << hex16(got.hi1) << " L: " << hex16(got.lo) << " "
              << hex16(got.lo1) << " want H: " << hex16(want.hi) << " " << hex16(want.hi1)
              << " L: " << hex16(want.lo) << " " << hex16(want.lo1));
    CHECK(got.hi == want.hi);
    CHECK(got.hi1 == want.hi1);
    CHECK(got.lo == want.lo);
    CHECK(got.lo1 == want.lo1);
}

struct Mmi {
    EeFixture f;

    void set_hilo(const HiLo& h) {
        f.core.s.hi.d[0] = h.hi;
        f.core.s.hi.d[1] = h.hi1;
        f.core.s.lo.d[0] = h.lo;
        f.core.s.lo.d[1] = h.lo1;
    }
    HiLo hilo() const { return {f.core.s.hi.d[0], f.core.s.hi.d[1], f.core.s.lo.d[0], f.core.s.lo.d[1]}; }

    void exec(u32 word) {
        f.load({word});
        REQUIRE(f.run(1) == StopReason::StepLimit);
    }
    /// Three-operand form; rd starts as C_GARBAGE1 like the recordings.
    u128 rrr(u32 word, const u128& rs, const u128& rt, const u128& rd = C_GARBAGE1) {
        f.core.s.gpr[RS] = rs;
        f.core.s.gpr[RT] = rt;
        f.core.s.gpr[RD] = rd;
        exec(word);
        return f.r128(RD);
    }
    /// Two-operand (rd, rt) form.
    u128 rr(u32 word, const u128& rt, const u128& rd = C_GARBAGE1) { return rrr(word, C_ZERO, rt, rd); }
    /// Three-operand form with HI/LO preset.
    u128 rrr_hl(u32 word, const u128& rs, const u128& rt, const HiLo& hl = C_HILO) {
        set_hilo(hl);
        return rrr(word, rs, rt);
    }
};

// Encoders for the forms mips_asm.h leaves generic.
u32 enc0(u32 sub, u32 rs = RS, u32 rt = RT, u32 rd = RD) { return as::mmi0(sub, rs, rt, rd); }
u32 enc1(u32 sub, u32 rs = RS, u32 rt = RT, u32 rd = RD) { return as::mmi1(sub, rs, rt, rd); }
u32 enc2(u32 sub, u32 rs = RS, u32 rt = RT, u32 rd = RD) { return as::mmi2(sub, rs, rt, rd); }
u32 enc3(u32 sub, u32 rs = RS, u32 rt = RT, u32 rd = RD) { return as::mmi3(sub, rs, rt, rd); }
/// PSLLVW/PSRLVW/PSRAVW rd, rt, rs: value in rt, shift in rs.
u32 enc_vshift(u32 table_sub, bool mmi3_table, u32 value_reg, u32 shift_reg) {
    return mmi3_table ? as::mmi3(table_sub, shift_reg, value_reg, RD) : as::mmi2(table_sub, shift_reg, value_reg, RD);
}

}  // namespace

// --- property loops -------------------------------------------------------------

TEST_CASE("EE cpu: PADDSB/PSUBSB/PADDUB/PSUBUB over the full 8-bit lane domain") {
    Mmi m;
    for (u32 a = 0; a < 256; ++a) {
        for (u32 b0 = 0; b0 < 256; b0 += 16) {
            u128 rs{}, rt{};
            for (unsigned i = 0; i < 16; ++i) {
                rs.b[i] = static_cast<u8>(a);
                rt.b[i] = static_cast<u8>(b0 + i);
            }
            const u128 add_s = m.rrr(enc0(m0::PADDSB), rs, rt);
            const u128 sub_s = m.rrr(enc0(m0::PSUBSB), rs, rt);
            const u128 add_u = m.rrr(enc1(m1::PADDUB), rs, rt);
            const u128 sub_u = m.rrr(enc1(m1::PSUBUB), rs, rt);
            for (unsigned i = 0; i < 16; ++i) {
                const s32 sa = static_cast<s8>(rs.b[i]), sb = static_cast<s8>(rt.b[i]);
                const s32 ua = rs.b[i], ub = rt.b[i];
                REQUIRE(add_s.b[i] == static_cast<u8>(std::clamp(sa + sb, -128, 127)));
                REQUIRE(sub_s.b[i] == static_cast<u8>(std::clamp(sa - sb, -128, 127)));
                REQUIRE(add_u.b[i] == static_cast<u8>(std::clamp(ua + ub, 0, 255)));
                REQUIRE(sub_u.b[i] == static_cast<u8>(std::clamp(ua - ub, 0, 255)));
            }
        }
    }
}

TEST_CASE("EE cpu: PADDSH/PSUBSH/PADDUH/PSUBUH/PABSH over the full 16-bit lane domain") {
    Mmi m;
    for (u32 a = 0; a < 65536; ++a) {
        u128 rs{}, rt{};
        const u16 partners[8] = {0, 1, 0xFFFF, 0x7FFF, 0x8000, static_cast<u16>(a), static_cast<u16>(0u - a),
                                 static_cast<u16>(a ^ 0x5555u)};
        for (unsigned i = 0; i < 8; ++i) {
            rs.h[i] = static_cast<u16>(a);
            rt.h[i] = partners[i];
        }
        const u128 add_s = m.rrr(enc0(m0::PADDSH), rs, rt);
        const u128 sub_s = m.rrr(enc0(m0::PSUBSH), rs, rt);
        const u128 add_u = m.rrr(enc1(m1::PADDUH), rs, rt);
        const u128 sub_u = m.rrr(enc1(m1::PSUBUH), rs, rt);
        for (unsigned i = 0; i < 8; ++i) {
            const s32 sa = static_cast<s16>(rs.h[i]), sb = static_cast<s16>(rt.h[i]);
            const s32 ua = rs.h[i], ub = rt.h[i];
            REQUIRE(add_s.h[i] == static_cast<u16>(std::clamp(sa + sb, -32768, 32767)));
            REQUIRE(sub_s.h[i] == static_cast<u16>(std::clamp(sa - sb, -32768, 32767)));
            REQUIRE(add_u.h[i] == static_cast<u16>(std::clamp(ua + ub, 0, 65535)));
            REQUIRE(sub_u.h[i] == static_cast<u16>(std::clamp(ua - ub, 0, 65535)));
        }
        if ((a & 7u) == 0) {
            u128 src{};
            for (unsigned i = 0; i < 8; ++i) src.h[i] = static_cast<u16>(a + i);
            const u128 absr = m.rr(enc1(m1::PABSH), src);
            for (unsigned i = 0; i < 8; ++i) {
                const s32 v = static_cast<s16>(src.h[i]);
                REQUIRE(absr.h[i] == static_cast<u16>(std::clamp(v < 0 ? -v : v, 0, 32767)));
            }
        }
    }
}

TEST_CASE("EE cpu: PADDSW/PSUBSW/PADDUW/PSUBUW/PABSW at +-1 around the 32-bit boundaries") {
    Mmi m;
    const u32 edge[] = {0x7FFFFFFF, 0x7FFFFFFE, 0x80000000, 0x80000001, 0, 1, 0xFFFFFFFF, 0xFFFFFFFE, 0x40000000,
                        0xC0000000};
    for (u32 a : edge) {
        u128 rs{}, rt{};
        for (unsigned i = 0; i < 4; ++i) rs.w[i] = a;
        for (u32 b0 = 0; b0 < 10; b0 += 4) {
            for (unsigned i = 0; i < 4; ++i) rt.w[i] = edge[(b0 + i) % 10];
            const u128 add_s = m.rrr(enc0(m0::PADDSW), rs, rt);
            const u128 sub_s = m.rrr(enc0(m0::PSUBSW), rs, rt);
            const u128 add_u = m.rrr(enc1(m1::PADDUW), rs, rt);
            const u128 sub_u = m.rrr(enc1(m1::PSUBUW), rs, rt);
            for (unsigned i = 0; i < 4; ++i) {
                const s64 sa = static_cast<s32>(rs.w[i]), sb = static_cast<s32>(rt.w[i]);
                const s64 ua = rs.w[i], ub = rt.w[i];
                constexpr s64 kMin = -2147483648LL, kMax = 2147483647LL, kUMax = 0xFFFFFFFFLL, kZero = 0;
                REQUIRE(add_s.w[i] == static_cast<u32>(std::clamp(sa + sb, kMin, kMax)));
                REQUIRE(sub_s.w[i] == static_cast<u32>(std::clamp(sa - sb, kMin, kMax)));
                REQUIRE(add_u.w[i] == static_cast<u32>(std::clamp(ua + ub, kZero, kUMax)));
                REQUIRE(sub_u.w[i] == static_cast<u32>(std::clamp(ua - ub, kZero, kUMax)));
            }
        }
        const u128 absr = m.rr(enc1(m1::PABSW), rs);
        const s64 v = static_cast<s32>(a);
        constexpr s64 kZero = 0, kMax = 2147483647LL;
        CHECK(absr.w[0] == static_cast<u32>(std::clamp(v < 0 ? -v : v, kZero, kMax)));
    }
    // Hardware rows.
    check_q("pabsw C_S32_MIN", m.rr(enc1(m1::PABSW), C_S32_MIN), hw(1, 1, 1, 0x7fffffff));
    check_q("pabsw C_P_S16_A", m.rr(enc1(m1::PABSW), C_P_S16_A), hw(0x7fff7fff, 0x12345678, 1, 0x7fff8000));
    check_q("pabsh C_S16_MIN", m.rr(enc1(m1::PABSH), C_S16_MIN), hw(0x00010001, 0x00010001, 0x00010001, 0x00017fff));
    check_q("pabsh C_P_S8_A", m.rr(enc1(m1::PABSH), C_P_S8_A), hw(0x7f7f7f7f, 0x12345678, 0x00010001, 0x7f807f80));
    check_q("paddsw C_P_S8_A,B", m.rrr(enc0(m0::PADDSW), C_P_S8_A, C_P_S8_B), hw(0x7fffffff, 0x68b3d777, 0xff807f33, 0x80000000));
    check_q("paddsw C_P_S32_A,B", m.rrr(enc0(m0::PADDSW), C_P_S32_A, C_P_S32_B), hw(0x7fffffff, 0x7fffffff, 0x80000000, 0x80000000));
    check_q("psubsw C_P_S32_C,D", m.rrr(enc0(m0::PSUBSW), C_P_S32_C, C_P_S32_D), hw(0x7fffffff, 0x12345679, 0xedcba987, 0x80000000));
    check_q("padduw C_P_S16_A,B", m.rrr(enc1(m1::PADDUW), C_P_S16_A, C_P_S16_B), hw(0xfffed677, 0xffffffff, 0xffffffff, 0xffffffff));
    check_q("psubuw C_P_S8_A,B", m.rrr(enc1(m1::PSUBUW), C_P_S8_A, C_P_S8_B), hw(0x00067fff, 0, 0x007f80cb, 0));
}

TEST_CASE("EE cpu: PLZCW bit sweep and hardware rows; rd.d[1] untouched") {
    Mmi m;
    for (unsigned bit = 0; bit < 32; ++bit) {
        const u32 v = 1u << bit;
        // 1<<bit: leading zeros minus one; ~(1<<bit): leading ones minus one.
        // Both are 30-bit, and 0 for bit 31 (0x80000000 / 0x7FFFFFFF).
        const u32 want_pos = bit == 31 ? 0u : 30u - bit;
        const u32 want_neg = want_pos;
        const u128 r = m.rrr(as::plzcw(RD, RS), arr(v, ~v, 0, 0), C_ZERO, pat(0x1337));
        CHECK(r.w[0] == want_pos);
        CHECK(r.w[1] == want_neg);
        CHECK(r.d[1] == 0x1337);
    }
    check_q("plzcw 0", m.rrr(as::plzcw(RD, RS), pat(0), C_ZERO, pat(0x1337)), hw(0, 0x1337, 0x1f, 0x1f));
    check_q("plzcw 1", m.rrr(as::plzcw(RD, RS), pat(1), C_ZERO, pat(0x1337)), hw(0, 0x1337, 0x1f, 0x1e));
    check_q("plzcw 2", m.rrr(as::plzcw(RD, RS), pat(2), C_ZERO, pat(0x1337)), hw(0, 0x1337, 0x1f, 0x1d));
    check_q("plzcw -1", m.rrr(as::plzcw(RD, RS), pat(0xFFFFFFFF), C_ZERO, pat(0x1337)), hw(0, 0x1337, 0x1f, 0x1f));
    check_q("plzcw C_GARBAGE1", m.rrr(as::plzcw(RD, RS), C_GARBAGE1, C_ZERO), hw(0x133a, 0x1339, 0x12, 0x12));
    check_q("plzcw C_S16_MAX", m.rrr(as::plzcw(RD, RS), C_S16_MAX, C_ZERO), hw(0x133a, 0x1339, 0x1f, 0x10));
    check_q("plzcw C_S16_MIN", m.rrr(as::plzcw(RD, RS), C_S16_MIN, C_ZERO), hw(0x133a, 0x1339, 0x1f, 0x10));
    check_q("plzcw C_S32_MAX", m.rrr(as::plzcw(RD, RS), C_S32_MAX, C_ZERO), hw(0x133a, 0x1339, 0x1f, 0));
    check_q("plzcw C_S32_MIN", m.rrr(as::plzcw(RD, RS), C_S32_MIN, C_ZERO), hw(0x133a, 0x1339, 0x1f, 0));
    check_q("plzcw C_S64_MAX", m.rrr(as::plzcw(RD, RS), C_S64_MAX, C_ZERO), hw(0x133a, 0x1339, 0, 0x1f));
    check_q("plzcw C_S64_MIN", m.rrr(as::plzcw(RD, RS), C_S64_MIN, C_ZERO), hw(0x133a, 0x1339, 0, 0x1f));
}

TEST_CASE("EE cpu: PMFHL .LW/.UW/.SLW/.LH/.SH and PMTHL.LW against hand-set HI/LO") {
    Mmi m;
    namespace v = opc::mmi::pmfhl;
    auto mf = [&](u32 variant, const HiLo& hl) {
        m.set_hilo(hl);
        return m.rr(as::pmfhl(variant, RD), C_ZERO);
    };
    check_q("pmfhl.lw C_HILO", mf(v::LW, C_HILO), hw(0xabcdef01, 0xcdef0123, 0x89abcdef, 0x9abcdef0));
    check_q("pmfhl.uw C_HILO", mf(v::UW, C_HILO), hw(0x23456789, 0x456789ab, 0x01234567, 0x12345678));
    check_q("pmfhl.slw C_HILO", mf(v::SLW, C_HILO), hw(0xffffffff, 0x80000000, 0xffffffff, 0x80000000));
    check_q("pmfhl.lh C_HILO", mf(v::LH, C_HILO), hw(0x6789ef01, 0x89ab0123, 0x4567cdef, 0x5678def0));
    check_q("pmfhl.sh C_HILO", mf(v::SH, C_HILO), hw(0x7fff8000, 0x7fff8000, 0x7fff8000, 0x7fff8000));
    check_q("pmfhl.lw PATTERN", mf(v::LW, C_HILO_PATTERN), hw(0, 0xf000abcd, 0, 0x10001234));
    check_q("pmfhl.uw PATTERN", mf(v::UW, C_HILO_PATTERN), hw(0, 0, 0, 0));
    check_q("pmfhl.slw PATTERN", mf(v::SLW, C_HILO_PATTERN), hw(0, 0x7fffffff, 0, 0x10001234));
    check_q("pmfhl.lh PATTERN", mf(v::LH, C_HILO_PATTERN), hw(0, 0x0000abcd, 0, 0x00001234));
    check_q("pmfhl.sh PATTERN", mf(v::SH, C_HILO_PATTERN), hw(0, 0x00008000, 0, 0x00007fff));
    check_q("pmfhl.lw ZERO", mf(v::LW, C_HILO_ZERO), hw(0, 0, 0, 0));
    // PMFHL leaves HI/LO alone.
    check_hilo("pmfhl", m.hilo(), C_HILO_ZERO);
    // A negative accumulator that fits sign-extends; the .SLW clamp only fires past +-2^31.
    m.set_hilo({0xFFFFFFFFull, 0x00000000ull, 0x80000000ull, 0x7FFFFFFFull});
    check_q("pmfhl.slw -2^31 / +2^31-1", m.rr(as::pmfhl(v::SLW, RD), C_ZERO), hw(0, 0x7fffffff, 0xffffffff, 0x80000000));
    m.set_hilo({0xFFFFFFFEull, 0x00000001ull, 0x00000000ull, 0x00000000ull});
    check_q("pmfhl.slw saturates", m.rr(as::pmfhl(v::SLW, RD), C_ZERO), hw(0, 0x7fffffff, 0xffffffff, 0x80000000));

    // PMTHL.LW: rs.w0 -> LO.w0, rs.w1 -> HI.w0, rs.w2 -> LO.w2, rs.w3 -> HI.w2.
    m.set_hilo(C_HILO);
    m.rrr(as::pmthl(RS), C_GARBAGE1, C_ZERO);
    check_hilo("pmthl.lw C_GARBAGE1", m.hilo(), {0x0123456700001338ull, 0x234567890000133aull, 0x1234567800001337ull, 0x456789ab00001339ull});
    m.set_hilo(C_HILO);
    m.rrr(as::pmthl(RS), pat(0xFFFFFFFF), C_ZERO);
    check_hilo("pmthl.lw -1", m.hilo(), {0x01234567ffffffffull, 0x23456789ffffffffull, 0x12345678ffffffffull, 0x456789abffffffffull});
    m.set_hilo(C_HILO);
    m.rrr(as::pmthl(RS), C_P_S32_E, C_ZERO);
    check_hilo("pmthl.lw C_P_S32_E", m.hilo(), {0x012345677fffffffull, 0x2345678980000000ull, 0x1234567800000000ull, 0x456789abffffffffull});
}

TEST_CASE("EE cpu: PMFHI/PMFLO/PMTHI/PMTLO move all 128 bits") {
    Mmi m;
    m.set_hilo(C_HILO);
    check_q("pmfhi", m.rr(enc2(m2::PMFHI, 0, 0), C_ZERO), hw(0x23456789, 0xabcdef01, 0x01234567, 0x89abcdef));
    check_q("pmflo", m.rr(enc2(m2::PMFLO, 0, 0), C_ZERO), hw(0x456789ab, 0xcdef0123, 0x12345678, 0x9abcdef0));
    m.set_hilo(C_HILO_PATTERN);
    check_q("pmfhi PATTERN", m.rr(enc2(m2::PMFHI, 0, 0), C_ZERO), hw(0, 0, 0, 0));
    check_q("pmflo PATTERN", m.rr(enc2(m2::PMFLO, 0, 0), C_ZERO), hw(0, 0xf000abcd, 0, 0x10001234));
    m.set_hilo(C_HILO);
    m.rrr(enc3(m3::PMTHI, RS, 0, 0), C_P_S32_E, C_ZERO);
    check_hilo("pmthi C_P_S32_E", m.hilo(), {0x7fffffff00000000ull, 0x80000000ffffffffull, LO0, LO1});
    m.set_hilo(C_HILO);
    m.rrr(enc3(m3::PMTLO, RS, 0, 0), C_GARBAGE1, C_ZERO);
    check_hilo("pmtlo C_GARBAGE1", m.hilo(), {HI0, HI1, 0x0000133800001337ull, 0x0000133a00001339ull});
}

TEST_CASE("EE cpu: QFSRV byte funnel for sa 0..15 plus the hardware rows") {
    Mmi m;
    for (u32 sa = 0; sa < 16; ++sa) {
        m.f.core.s.sa = sa;
        const u128 r = m.rrr(enc1(m1::QFSRV), C_SHIFT_PATTERN1, C_SHIFT_PATTERN2);
        for (unsigned i = 0; i < 16; ++i) {
            const unsigned j = i + sa;
            const u8 want = j < 16 ? C_SHIFT_PATTERN2.b[j] : C_SHIFT_PATTERN1.b[j - 16];
            REQUIRE(r.b[i] == want);
        }
    }
    struct Row {
        u32 sa;
        u128 want;
    };
    const Row rows[] = {
        {0, hw(0x1337c0de, 0xffffffff, 0x12121212, 0xaabbccdd)},
        {1, hw(0x781337c0, 0xdeffffff, 0xff121212, 0x12aabbcc)},
        {2, hw(0x56781337, 0xc0deffff, 0xffff1212, 0x1212aabb)},
        {3, hw(0x34567813, 0x37c0deff, 0xffffff12, 0x121212aa)},
        {4, hw(0x12345678, 0x1337c0de, 0xffffffff, 0x12121212)},
        {7, hw(0xbcdef012, 0x34567813, 0x37c0deff, 0xffffff12)},
        {8, hw(0x9abcdef0, 0x12345678, 0x1337c0de, 0xffffffff)},
        {9, hw(0x449abcde, 0xf0123456, 0x781337c0, 0xdeffffff)},
        {15, hw(0xadbeef11, 0x2233449a, 0xbcdef012, 0x34567813)},
    };
    for (const Row& r : rows) {
        m.f.core.s.sa = r.sa;
        check_q("qfsrv " + std::to_string(r.sa), m.rrr(enc1(m1::QFSRV), C_SHIFT_PATTERN1, C_SHIFT_PATTERN2), r.want);
    }
    m.f.core.s.sa = 1;
    check_q("qfsrv same reg sa 1", m.rrr(enc1(m1::QFSRV), C_SHIFT_PATTERN1, C_SHIFT_PATTERN1),
            hw(0x78deadbe, 0xef112233, 0x449abcde, 0xf0123456));
}

TEST_CASE("EE cpu: PEXT5/PPAC5 round trip and hardware rows") {
    Mmi m;
    for (u32 v = 0; v < 65536; v += 4) {
        const u128 src = arr(v, v + 1, v + 2, v + 3);
        const u128 ext = m.rr(enc0(m0::PEXT5), src);
        const u128 back = m.rr(enc0(m0::PPAC5), ext);
        for (unsigned i = 0; i < 4; ++i) {
            REQUIRE(ext.w[i] == lanes::pext5(src.w[i]));
            REQUIRE(back.w[i] == src.w[i]);
        }
    }
    check_q("pext5 1", m.rr(enc0(m0::PEXT5), pat(1)), hw(0, 8, 0, 8));
    check_q("pext5 -1", m.rr(enc0(m0::PEXT5), pat(0xFFFFFFFF)), hw(0x80f8f8f8, 0x80f8f8f8, 0x80f8f8f8, 0x80f8f8f8));
    check_q("pext5 C_GARBAGE1", m.rr(enc0(m0::PEXT5), C_GARBAGE1), hw(0x0020c8d0, 0x0020c8c8, 0x0020c8c0, 0x0020c8b8));
    check_q("pext5 C_P_S8_A", m.rr(enc0(m0::PEXT5), C_P_S8_A), hw(0x00f8d8f8, 0x00a898c0, 0x80f8f8f8, 0x80002000));
    check_q("ppac5 -1", m.rr(enc0(m0::PPAC5), pat(0xFFFFFFFF)), hw(0xffff, 0xffff, 0xffff, 0xffff));
    check_q("ppac5 C_GARBAGE1", m.rr(enc0(m0::PPAC5), C_GARBAGE1), hw(0x47, 0x47, 0x47, 0x46));
    check_q("ppac5 C_P_S8_A", m.rr(enc0(m0::PPAC5), C_P_S8_A), hw(0x3def, 0x194f, 0xffff, 0xc210));
    check_q("ppac5 C_S16_MAX", m.rr(enc0(m0::PPAC5), C_S16_MAX), hw(0, 0, 0, 0x1ff));
}

// --- hardware rows per family -------------------------------------------------------

TEST_CASE("EE cpu: MMI wrapping add/sub, min/max, PADSBH hardware rows") {
    Mmi m;
    check_q("paddb G1,G2", m.rrr(enc0(m0::PADDB), C_GARBAGE1, C_GARBAGE2), hw(0xdeadd126, 0xdeadd126, 0xdeadd126, 0xdeadd126));
    check_q("paddb S8", m.rrr(enc0(m0::PADDB), C_P_S8_A, C_P_S8_B), hw(0xfef77eff, 0x68b3d677, 0xfe7f7e33, 0x007f92ff));
    check_q("paddh S8", m.rrr(enc0(m0::PADDH), C_P_S8_A, C_P_S8_B), hw(0xfef77eff, 0x68b3d777, 0xff7f7f33, 0x017f92ff));
    check_q("paddh S16", m.rrr(enc0(m0::PADDH), C_P_S16_A, C_P_S16_B), hw(0xfffed677, 0x1233d678, 0x12337ffe, 0x00007fff));
    check_q("paddw S8", m.rrr(enc0(m0::PADDW), C_P_S8_A, C_P_S8_B), hw(0xfef87eff, 0x68b3d777, 0xff807f33, 0x017f92ff));
    check_q("paddw S32 A,B", m.rrr(enc0(m0::PADDW), C_P_S32_A, C_P_S32_B), hw(0x92345677, 0x92345677, 0x7fffffff, 0x7fffffff));
    check_q("psubb S8", m.rrr(enc0(m0::PSUBB), C_P_S8_A, C_P_S8_B), hw(0x000780ff, 0xbcb5d679, 0x007f80cb, 0x00816e01));
    check_q("psubh S8", m.rrr(enc0(m0::PSUBH), C_P_S8_A, C_P_S8_B), hw(0x00077fff, 0xbbb5d579, 0x007f80cb, 0xff816e01));
    check_q("psubw S8", m.rrr(enc0(m0::PSUBW), C_P_S8_A, C_P_S8_B), hw(0x00067fff, 0xbbb4d579, 0x007f80cb, 0xff816e01));
    check_q("psubw C_ONE,C_NEGONE", m.rrr(enc0(m0::PSUBW), C_ONE, C_NEGONE), hw(1, 1, 1, 2));
    check_q("paddsb S8", m.rrr(enc0(m0::PADDSB), C_P_S8_A, C_P_S8_B), hw(0x7f7f7eff, 0x687fd677, 0xfe807e33, 0x808092ff));
    check_q("paddsb S16", m.rrr(enc0(m0::PADDSB), C_P_S16_A, C_P_S16_B), hw(0x7ffe7f77, 0x1133d678, 0x11337efe, 0x800080ff));
    check_q("paddsh S8", m.rrr(enc0(m0::PADDSH), C_P_S8_A, C_P_S8_B), hw(0x7fff7eff, 0x68b3d777, 0xff7f7f33, 0x800092ff));
    check_q("paddsh S16", m.rrr(enc0(m0::PADDSH), C_P_S16_A, C_P_S16_B), hw(0x7fff7fff, 0x1233d678, 0x12337ffe, 0x80008000));
    check_q("psubsb S8", m.rrr(enc0(m0::PSUBSB), C_P_S8_A, C_P_S8_B), hw(0x00077f7f, 0xbcb57f79, 0x007f80cb, 0x00818080));
    check_q("psubsh S8", m.rrr(enc0(m0::PSUBSH), C_P_S8_A, C_P_S8_B), hw(0x00077fff, 0xbbb57fff, 0x007f80cb, 0xff818000));
    check_q("paddub S8", m.rrr(enc1(m1::PADDUB), C_P_S8_A, C_P_S8_B), hw(0xfef7ffff, 0x68b3d6ff, 0xffffffff, 0xffff92ff));
    check_q("padduh S8", m.rrr(enc1(m1::PADDUH), C_P_S8_A, C_P_S8_B), hw(0xfef7ffff, 0x68b3d777, 0xffffffff, 0xffff92ff));
    check_q("psubub S8", m.rrr(enc1(m1::PSUBUB), C_P_S8_A, C_P_S8_B), hw(0x00070000, 0x00000000, 0x007f80cb, 0x00006e01));
    check_q("psubuh S8", m.rrr(enc1(m1::PSUBUH), C_P_S8_A, C_P_S8_B), hw(0x00070000, 0x00000000, 0x007f80cb, 0x00006e01));
    check_q("padsbh 0,1", m.rrr(enc1(m1::PADSBH), pat(0), pat(1)), hw(0, 1, 0, 0xffff));
    check_q("padsbh S8", m.rrr(enc1(m1::PADSBH), C_P_S8_A, C_P_S8_B), hw(0xfef77eff, 0x68b3d777, 0x007f80cb, 0xff816e01));
    check_q("padsbh S16", m.rrr(enc1(m1::PADSBH), C_P_S16_A, C_P_S16_B), hw(0xfffed677, 0x1233d678, 0xedcb8000, 0x00008001));
    check_q("pmaxh S8", m.rrr(enc0(m0::PMAXH), C_P_S8_A, C_P_S8_B), hw(0x7f7f7f7f, 0x567f5678, 0xffff7f34, 0x80ff127f));
    check_q("pmaxw S8", m.rrr(enc0(m0::PMAXW), C_P_S8_A, C_P_S8_B), hw(0x7f7f7f7f, 0x567f80ff, 0xffffffff, 0x80ff127f));
    check_q("pmaxw C_ONE,C_NEGONE", m.rrr(enc0(m0::PMAXW), C_ONE, C_NEGONE), hw(0, 0, 0, 1));
    check_q("pminh S8", m.rrr(enc1(m1::PMINH), C_P_S8_A, C_P_S8_B), hw(0x7f78ff80, 0x123480ff, 0xff80ffff, 0x80808080));
    check_q("pminw S8", m.rrr(enc1(m1::PMINW), C_P_S8_A, C_P_S8_B), hw(0x7f78ff80, 0x12345678, 0xff807f34, 0x80808080));
    check_q("pminw C_P_S32_E,F", m.rrr(enc1(m1::PMINW), C_P_S32_E, C_P_S32_F), hw(0x80000000, 0xffffffff, 0x80000000, 0xffffffff));
}

TEST_CASE("EE cpu: PCGT*/PCEQ* signed compares produce all-ones or zero per lane") {
    Mmi m;
    check_q("pceqb S8", m.rrr(enc1(m1::PCEQB), C_P_S8_A, C_P_S8_B), hw(0xff000000, 0x00000000, 0xff000000, 0xff000000));
    check_q("pceqb S16", m.rrr(enc1(m1::PCEQB), C_P_S16_A, C_P_S16_B), hw(0xffff0000, 0x00000000, 0x000000ff, 0xffff0000));
    check_q("pceqb 0,1", m.rrr(enc1(m1::PCEQB), pat(0), pat(1)), hw(0xffffffff, 0xffffff00, 0xffffffff, 0xffffff00));
    check_q("pceqh S16", m.rrr(enc1(m1::PCEQH), C_P_S16_A, C_P_S16_B), hw(0xffff0000, 0, 0, 0xffff0000));
    check_q("pceqh S8", m.rrr(enc1(m1::PCEQH), C_P_S8_A, C_P_S8_B), hw(0, 0, 0, 0));
    check_q("pceqw 0,1", m.rrr(enc1(m1::PCEQW), pat(0), pat(1)), hw(0xffffffff, 0, 0xffffffff, 0));
    check_q("pceqw C_ONE,C_ONE", m.rrr(enc1(m1::PCEQW), C_ONE, C_ONE), C_NEGONE);
    check_q("pcgtb S8", m.rrr(enc0(m0::PCGTB), C_P_S8_A, C_P_S8_B), hw(0x00ffffff, 0x0000ffff, 0x00ff0000, 0x00000000));
    check_q("pcgtb C_ONE,C_NEGONE", m.rrr(enc0(m0::PCGTB), C_ONE, C_NEGONE), C_NEGONE);
    check_q("pcgtb C,D", m.rrr(enc0(m0::PCGTB), C_P_S32_C, C_P_S32_D), hw(0xff000000, 0xffffffff, 0x00000000, 0x00ffffff));
    check_q("pcgth S8", m.rrr(enc0(m0::PCGTH), C_P_S8_A, C_P_S8_B), hw(0xffffffff, 0x0000ffff, 0xffff0000, 0x00000000));
    check_q("pcgth S16", m.rrr(enc0(m0::PCGTH), C_P_S16_A, C_P_S16_B), hw(0x0000ffff, 0xffffffff, 0, 0));
    check_q("pcgtw S8", m.rrr(enc0(m0::PCGTW), C_P_S8_A, C_P_S8_B), hw(0xffffffff, 0, 0xffffffff, 0));
    check_q("pcgtw C,D", m.rrr(enc0(m0::PCGTW), C_P_S32_C, C_P_S32_D), hw(0xffffffff, 0xffffffff, 0, 0));
    check_q("pcgtw D,C", m.rrr(enc0(m0::PCGTW), C_P_S32_D, C_P_S32_C), hw(0, 0, 0xffffffff, 0xffffffff));
}

TEST_CASE("EE cpu: PAND/POR/PXOR/PNOR are 128-bit") {
    Mmi m;
    check_q("pand G1,G2", m.rrr(enc2(m2::PAND), C_GARBAGE1, C_GARBAGE2), hw(0x00001228, 0x00001229, 0x00001228, 0x00001227));
    check_q("pand S8", m.rrr(enc2(m2::PAND), C_P_S8_A, C_P_S8_B), hw(0x7f787f00, 0x12340078, 0xff807f34, 0x80800000));
    check_q("por G1,G2", m.rrr(enc3(m3::POR), C_GARBAGE1, C_GARBAGE2), hw(0xdeadbffe, 0xdeadbffd, 0xdeadbffe, 0xdeadbfff));
    check_q("por S8", m.rrr(enc3(m3::POR), C_P_S8_A, C_P_S8_B), hw(0x7f7fffff, 0x567fd6ff, 0xffffffff, 0x80ff92ff));
    check_q("pxor G1,G2", m.rrr(enc2(m2::PXOR), C_GARBAGE1, C_GARBAGE2), hw(0xdeadadd6, 0xdeadadd4, 0xdeadadd6, 0xdeadadd8));
    check_q("pxor S8", m.rrr(enc2(m2::PXOR), C_P_S8_A, C_P_S8_B), hw(0x000780ff, 0x444bd687, 0x007f80cb, 0x007f92ff));
    check_q("pnor G1,G2", m.rrr(enc3(m3::PNOR), C_GARBAGE1, C_GARBAGE2), hw(0x21524001, 0x21524002, 0x21524001, 0x21524000));
    check_q("pnor S8", m.rrr(enc3(m3::PNOR), C_P_S8_A, C_P_S8_B), hw(0x80800000, 0xa9802900, 0x00000000, 0x7f006d00));
    check_q("pnor 0,0", m.rrr(enc3(m3::PNOR), pat(0), pat(0)), C_NEGONE);
}

TEST_CASE("EE cpu: PEXTL*/PEXTU*/PPAC* interleave and pack hardware rows") {
    Mmi m;
    check_q("pextlb G1,G2", m.rrr(enc0(m0::PEXTLB), C_GARBAGE1, C_GARBAGE2), hw(0x00de00ad, 0x13be38ee, 0x00de00ad, 0x13be37ef));
    check_q("pextlb S8", m.rrr(enc0(m0::PEXTLB), C_P_S8_A, C_P_S8_B), hw(0xffffff80, 0xff7fff34, 0x808080ff, 0x8012807f));
    check_q("pextlb C,D", m.rrr(enc0(m0::PEXTLB), C_P_S32_C, C_P_S32_D), hw(0xff12ff34, 0xff56ff78, 0x807f00ff, 0x00ff00ff));
    check_q("pextlh G1,G2", m.rrr(enc0(m0::PEXTLH), C_GARBAGE1, C_GARBAGE2), hw(0x0000dead, 0x1338beee, 0x0000dead, 0x1337beef));
    check_q("pextlh S8", m.rrr(enc0(m0::PEXTLH), C_P_S8_A, C_P_S8_B), hw(0xffffff80, 0xffff7f34, 0x808080ff, 0x8080127f));
    check_q("pextlw G1,G2", m.rrr(enc0(m0::PEXTLW), C_GARBAGE1, C_GARBAGE2), hw(0x00001338, 0xdeadbeee, 0x00001337, 0xdeadbeef));
    check_q("pextlw S8", m.rrr(enc0(m0::PEXTLW), C_P_S8_A, C_P_S8_B), hw(0xffffffff, 0xff807f34, 0x80808080, 0x80ff127f));
    check_q("pextub G1,G2", m.rrr(enc1(m1::PEXTUB), C_GARBAGE1, C_GARBAGE2), hw(0x00de00ad, 0x13be3aec, 0x00de00ad, 0x13be39ed));
    check_q("pextub S8", m.rrr(enc1(m1::PEXTUB), C_P_S8_A, C_P_S8_B), hw(0x7f7f7f78, 0x7fff7f80, 0x1256347f, 0x568078ff));
    check_q("pextuh G1,G2", m.rrr(enc1(m1::PEXTUH), C_GARBAGE1, C_GARBAGE2), hw(0x0000dead, 0x133abeec, 0x0000dead, 0x1339beed));
    check_q("pextuh S8", m.rrr(enc1(m1::PEXTUH), C_P_S8_A, C_P_S8_B), hw(0x7f7f7f78, 0x7f7fff80, 0x1234567f, 0x567880ff));
    check_q("pextuw G1,G2", m.rrr(enc1(m1::PEXTUW), C_GARBAGE1, C_GARBAGE2), hw(0x0000133a, 0xdeadbeec, 0x00001339, 0xdeadbeed));
    check_q("pextuw S8", m.rrr(enc1(m1::PEXTUW), C_P_S8_A, C_P_S8_B), hw(0x7f7f7f7f, 0x7f78ff80, 0x12345678, 0x567f80ff));
    check_q("ppacb G1,G2", m.rrr(enc0(m0::PPACB), C_GARBAGE1, C_GARBAGE2), hw(0x003a0039, 0x00380037, 0xadecaded, 0xadeeadef));
    check_q("ppacb S8", m.rrr(enc0(m0::PPACB), C_P_S8_A, C_P_S8_B), hw(0x7f7f3478, 0xffff8080, 0x78807fff, 0x8034ff7f));
    check_q("ppach G1,G2", m.rrr(enc0(m0::PPACH), C_GARBAGE1, C_GARBAGE2), hw(0x133a1339, 0x13381337, 0xbeecbeed, 0xbeeebeef));
    check_q("ppach S8", m.rrr(enc0(m0::PPACH), C_P_S8_A, C_P_S8_B), hw(0x7f7f5678, 0xffff8080, 0xff8080ff, 0x7f34127f));
    check_q("ppacw G1,G2", m.rrr(enc0(m0::PPACW), C_GARBAGE1, C_GARBAGE2), hw(0x00001339, 0x00001337, 0xdeadbeed, 0xdeadbeef));
    check_q("ppacw S8", m.rrr(enc0(m0::PPACW), C_P_S8_A, C_P_S8_B), hw(0x12345678, 0x80808080, 0x567f80ff, 0x80ff127f));
}

TEST_CASE("EE cpu: PCPY*/PEXC*/PEXE*/PREVH/PROT3W/PINTH/PINTEH shuffle hardware rows") {
    Mmi m;
    check_q("pcpyld G1,G2", m.rrr(enc2(m2::PCPYLD), C_GARBAGE1, C_GARBAGE2), hw(0x00001338, 0x00001337, 0xdeadbeee, 0xdeadbeef));
    check_q("pcpyld C,D", m.rrr(enc2(m2::PCPYLD), C_P_S32_C, C_P_S32_D), hw(0xffffffff, 0x80000000, 0x12345678, 0x7fffffff));
    check_q("pcpyud G1,G2", m.rrr(enc3(m3::PCPYUD), C_GARBAGE1, C_GARBAGE2), hw(0xdeadbeec, 0xdeadbeed, 0x0000133a, 0x00001339));
    check_q("pcpyud C,D", m.rrr(enc3(m3::PCPYUD), C_P_S32_C, C_P_S32_D), hw(0x80000000, 0xffffffff, 0x7fffffff, 0x12345678));
    check_q("pcpyh G1", m.rr(enc3(m3::PCPYH), C_GARBAGE1), hw(0x13391339, 0x13391339, 0x13371337, 0x13371337));
    check_q("pcpyh S8_A", m.rr(enc3(m3::PCPYH), C_P_S8_A), hw(0x56785678, 0x56785678, 0x80808080, 0x80808080));
    check_q("pexch G1", m.rr(enc3(m3::PEXCH), C_GARBAGE1), hw(0x00000000, 0x133a1339, 0x00000000, 0x13381337));
    check_q("pexch E", m.rr(enc3(m3::PEXCH), C_P_S32_E), hw(0x8000ffff, 0x0000ffff, 0x7fff0000, 0xffff0000));
    check_q("pexcw G1", m.rr(enc3(m3::PEXCW), C_GARBAGE1), hw(0x0000133a, 0x00001338, 0x00001339, 0x00001337));
    check_q("pexcw E", m.rr(enc3(m3::PEXCW), C_P_S32_E), hw(0x80000000, 0x7fffffff, 0xffffffff, 0x00000000));
    check_q("pexeh G1", m.rr(enc2(m2::PEXEH), C_GARBAGE1), hw(0x00001339, 0x0000133a, 0x00001337, 0x00001338));
    check_q("pexeh E", m.rr(enc2(m2::PEXEH), C_P_S32_E), hw(0x8000ffff, 0xffff0000, 0x7fff0000, 0x0000ffff));
    check_q("pexew G1", m.rr(enc2(m2::PEXEW), C_GARBAGE1), hw(0x0000133a, 0x00001337, 0x00001338, 0x00001339));
    check_q("pexew E", m.rr(enc2(m2::PEXEW), C_P_S32_E), hw(0x80000000, 0x00000000, 0x7fffffff, 0xffffffff));
    check_q("prevh G1", m.rr(enc2(m2::PREVH), C_GARBAGE1), hw(0x13390000, 0x133a0000, 0x13370000, 0x13380000));
    check_q("prevh S8_A", m.rr(enc2(m2::PREVH), C_P_S8_A), hw(0x56781234, 0x7f7f7f7f, 0x80808080, 0xffffffff));
    check_q("prot3w G1", m.rr(enc2(m2::PROT3W), C_GARBAGE1), hw(0x0000133a, 0x00001337, 0x00001339, 0x00001338));
    check_q("prot3w E", m.rr(enc2(m2::PROT3W), C_P_S32_E), hw(0x80000000, 0x00000000, 0xffffffff, 0x7fffffff));
    check_q("pinth G1,G2", m.rrr(enc2(m2::PINTH), C_GARBAGE1, C_GARBAGE2), hw(0x0000dead, 0x133abeee, 0x0000dead, 0x1339beef));
    check_q("pinth S8", m.rrr(enc2(m2::PINTH), C_P_S8_A, C_P_S8_B), hw(0x7f7fff80, 0x7f7f7f34, 0x123480ff, 0x5678127f));
    check_q("pinteh G1,G2", m.rrr(enc3(m3::PINTEH), C_GARBAGE1, C_GARBAGE2), hw(0x133abeec, 0x1339beed, 0x1338beee, 0x1337beef));
    check_q("pinteh S8", m.rrr(enc3(m3::PINTEH), C_P_S8_A, C_P_S8_B), hw(0x7f7fff80, 0x567880ff, 0xffff7f34, 0x8080127f));
}

TEST_CASE("EE cpu: PSLL*/PSRL*/PSRA* immediate shifts mask sa (H: 0xF, W: 0x1F)") {
    Mmi m;
    check_q("psllh -1,16", m.rr(as::psllh(RD, RT, 16), pat(0xFFFFFFFF)), C_NEGONE);
    check_q("psllh -1,31", m.rr(as::psllh(RD, RT, 31), pat(0xFFFFFFFF)), hw(0x80008000, 0x80008000, 0x80008000, 0x80008000));
    check_q("psllh G1,5", m.rr(as::psllh(RD, RT, 5), C_GARBAGE1), hw(0x6740, 0x6720, 0x6700, 0x66e0));
    check_q("psllh S16_MIN,3", m.rr(as::psllh(RD, RT, 3), C_S16_MIN), hw(0xfff8fff8, 0xfff8fff8, 0xfff8fff8, 0xfff80000));
    check_q("psrlh -1,15", m.rr(as::psrlh(RD, RT, 15), pat(0xFFFFFFFF)), hw(0x00010001, 0x00010001, 0x00010001, 0x00010001));
    check_q("psrlh -1,16", m.rr(as::psrlh(RD, RT, 16), pat(0xFFFFFFFF)), C_NEGONE);
    check_q("psrlh S16_MIN,3", m.rr(as::psrlh(RD, RT, 3), C_S16_MIN), hw(0x1fff1fff, 0x1fff1fff, 0x1fff1fff, 0x1fff1000));
    check_q("psrah S16_MIN,3", m.rr(as::psrah(RD, RT, 3), C_S16_MIN), hw(0xffffffff, 0xffffffff, 0xffffffff, 0xfffff000));
    check_q("psrah G1,5", m.rr(as::psrah(RD, RT, 5), C_GARBAGE1), hw(0x99, 0x99, 0x99, 0x99));
    check_q("psrah -1,31", m.rr(as::psrah(RD, RT, 31), pat(0xFFFFFFFF)), C_NEGONE);
    check_q("psllw -1,31", m.rr(as::psllw(RD, RT, 31), pat(0xFFFFFFFF)), hw(0x80000000, 0x80000000, 0x80000000, 0x80000000));
    check_q("psllw S16_MIN,3", m.rr(as::psllw(RD, RT, 3), C_S16_MIN), hw(0xfffffff8, 0xfffffff8, 0xfffffff8, 0xfffc0000));
    check_q("psllw G1,5", m.rr(as::psllw(RD, RT, 5), C_GARBAGE1), hw(0x00026740, 0x00026720, 0x00026700, 0x000266e0));
    check_q("psrlw S16_MIN,3", m.rr(as::psrlw(RD, RT, 3), C_S16_MIN), hw(0x1fffffff, 0x1fffffff, 0x1fffffff, 0x1ffff000));
    check_q("psrlw -1,16", m.rr(as::psrlw(RD, RT, 16), pat(0xFFFFFFFF)), hw(0xffff, 0xffff, 0xffff, 0xffff));
    check_q("psraw S16_MIN,3", m.rr(as::psraw(RD, RT, 3), C_S16_MIN), hw(0xffffffff, 0xffffffff, 0xffffffff, 0xfffff000));
    check_q("psraw S64_MIN,3", m.rr(as::psraw(RD, RT, 3), C_S64_MIN), hw(0xffffffff, 0xffffffff, 0xf0000000, 0x00000000));
    check_q("psraw -1,31", m.rr(as::psraw(RD, RT, 31), pat(0xFFFFFFFF)), C_NEGONE);
}

TEST_CASE("EE cpu: PSLLVW/PSRLVW/PSRAVW shift rt lanes w0/w2 by rs & 31 and sign-extend") {
    Mmi m;
    // Recorded as "psllvw first, second" = value first, shift second.
    auto vsh = [&](u32 sub, bool table3, const u128& value, const u128& shift) {
        m.f.core.s.gpr[RS] = shift;
        m.f.core.s.gpr[RT] = value;
        m.f.core.s.gpr[RD] = C_GARBAGE1;
        m.exec(enc_vshift(sub, table3, RT, RS));
        return m.f.r128(RD);
    };
    check_q("psllvw B,A", vsh(m2::PSLLVW, false, C_P_S32_B, C_P_S32_A), hw(0xffffffff, 0xff000000, 0xffffffff, 0xffffffff));
    check_q("psllvw A,B", vsh(m2::PSLLVW, false, C_P_S32_A, C_P_S32_B), hw(0, 0, 0, 0));
    check_q("psllvw S16_MIN", vsh(m2::PSLLVW, false, C_S16_MIN, C_S16_MIN), hw(0xffffffff, 0x80000000, 0xffffffff, 0xffff8000));
    check_q("psllvw G1,G2", vsh(m2::PSLLVW, false, C_GARBAGE1, C_GARBAGE2), hw(0x00000000, 0x02672000, 0x00000000, 0x099b8000));
    check_q("psllvw -1,-1", vsh(m2::PSLLVW, false, pat(0xFFFFFFFF), pat(0xFFFFFFFF)), hw(0xffffffff, 0x80000000, 0xffffffff, 0x80000000));
    check_q("psrlvw B,A", vsh(m2::PSRLVW, false, C_P_S32_B, C_P_S32_A), hw(0, 0x7f, 0xffffffff, 0xffffffff));
    check_q("psrlvw S16_MIN", vsh(m2::PSRLVW, false, C_S16_MIN, C_S16_MIN), hw(0, 1, 0xffffffff, 0xffff8000));
    check_q("psrlvw D,C", vsh(m2::PSRLVW, false, C_P_S32_D, C_P_S32_C), hw(0, 0xff, 0, 0x7fffffff));
    check_q("psrlvw -1,-1", vsh(m2::PSRLVW, false, pat(0xFFFFFFFF), pat(0xFFFFFFFF)), hw(0, 1, 0, 1));
    check_q("psravw B,A", vsh(m3::PSRAVW, true, C_P_S32_B, C_P_S32_A), hw(0, 0x7f, 0xffffffff, 0xffffffff));
    check_q("psravw D,C", vsh(m3::PSRAVW, true, C_P_S32_D, C_P_S32_C), hw(0xffffffff, 0xffffffff, 0, 0x7fffffff));
    check_q("psravw S16_MIN", vsh(m3::PSRAVW, true, C_S16_MIN, C_S16_MIN), hw(0xffffffff, 0xffffffff, 0xffffffff, 0xffff8000));
    check_q("psravw -1,-1", vsh(m3::PSRAVW, true, pat(0xFFFFFFFF), pat(0xFFFFFFFF)), C_NEGONE);
}

TEST_CASE("EE cpu: PMULTW/PMULTUW/PMADDW/PMADDUW/PMSUBW word lanes w0/w2 into rd and HI/LO") {
    Mmi m;
    check_q("pmultw A,B", m.rrr_hl(enc2(m2::PMULTW), C_P_S32_A, C_P_S32_B), hw(0x091a2b3b, 0xedcba988, 0x00000000, 0x80000000));
    check_hilo("pmultw A,B", m.hilo(), {0, 0x091a2b3b, 0xffffffff80000000ull, 0xffffffffedcba988ull});
    check_q("pmultw G1,G2", m.rrr_hl(enc2(m2::PMULTW), C_GARBAGE1, C_GARBAGE2), hw(0xfffffd7f, 0x79db19c5, 0xfffffd7f, 0xbc7fc259));
    check_hilo("pmultw G1,G2", m.hilo(), {0xfffffffffffffd7full, 0xfffffffffffffd7full, 0xffffffffbc7fc259ull, 0x0000000079db19c5ull});
    check_q("pmultw INT_MIN,-1", m.rrr_hl(enc2(m2::PMULTW), pat(0x80000000), pat(0xFFFFFFFF)), hw(0, 0x80000000, 0, 0x80000000));
    check_hilo("pmultw INT_MIN,-1", m.hilo(), {0, 0, 0xffffffff80000000ull, 0xffffffff80000000ull});
    check_q("pmultw C_ONE,C_NEGONE", m.rrr_hl(enc2(m2::PMULTW), C_ONE, C_NEGONE), hw(0, 0, 0xffffffff, 0xffffffff));
    check_hilo("pmultw C_ONE,C_NEGONE", m.hilo(), {NEG1, 0, NEG1, 0});

    check_q("pmultuw S16_MIN", m.rrr_hl(enc3(m3::PMULTUW), C_S16_MIN, C_S16_MIN), hw(0xfffffffe, 0x00000001, 0xffff0000, 0x40000000));
    check_hilo("pmultuw S16_MIN", m.hilo(), {0xffffffffffff0000ull, 0xfffffffffffffffeull, 0x0000000040000000ull, 1});
    check_q("pmultuw G1,G2", m.rrr_hl(enc3(m3::PMULTUW), C_GARBAGE1, C_GARBAGE2), hw(0x000010b8, 0x79db19c5, 0x000010b6, 0xbc7fc259));
    check_hilo("pmultuw G1,G2", m.hilo(), {0x10b6, 0x10b8, 0xffffffffbc7fc259ull, 0x79db19c5});
    check_q("pmultuw INT_MIN,-1", m.rrr_hl(enc3(m3::PMULTUW), pat(0x80000000), pat(0xFFFFFFFF)), hw(0x7fffffff, 0x80000000, 0x7fffffff, 0x80000000));
    check_hilo("pmultuw INT_MIN,-1", m.hilo(), {0x7fffffff, 0x7fffffff, 0xffffffff80000000ull, 0xffffffff80000000ull});

    check_q("pmaddw INT_MIN,-1", m.rrr_hl(enc2(m2::PMADDW), pat(0x80000000), pat(0xFFFFFFFF)), hw(0xabcdef02, 0x4def0123, 0x89abcdf0, 0x1abcdef0));
    check_hilo("pmaddw INT_MIN,-1", m.hilo(), {0xffffffff89abcdf0ull, 0xffffffffabcdef02ull, 0x000000001abcdef0ull, 0x000000004def0123ull});
    check_q("pmaddw G1,G2", m.rrr_hl(enc2(m2::PMADDW), C_GARBAGE1, C_GARBAGE2), hw(0xabcdec81, 0x47ca1ae8, 0x89abcb6f, 0x573ca149));
    check_hilo("pmaddw G1,G2", m.hilo(), {0xffffffff89abcb6full, 0xffffffffabcdec81ull, 0x00000000573ca149ull, 0x0000000047ca1ae8ull});
    check_q("pmaddw C,D", m.rrr_hl(enc2(m2::PMADDW), C_P_S32_C, C_P_S32_D), hw(0xabcdef01, 0xbbbaaaab, 0x49abcdf0, 0x1abcdef0));
    check_hilo("pmaddw C,D", m.hilo(), {0x0000000049abcdf0ull, 0xffffffffabcdef01ull, 0x000000001abcdef0ull, 0xffffffffbbbaaaabull});

    check_q("pmadduw INT_MIN,-1", m.rrr_hl(enc3(m3::PMADDUW), pat(0x80000000), pat(0xFFFFFFFF)), hw(0x2bcdef01, 0x4def0123, 0x09abcdef, 0x1abcdef0));
    check_hilo("pmadduw INT_MIN,-1", m.hilo(), {0x0000000009abcdefull, 0x000000002bcdef01ull, 0x000000001abcdef0ull, 0x000000004def0123ull});
    check_q("pmadduw G1,G2", m.rrr_hl(enc3(m3::PMADDUW), C_GARBAGE1, C_GARBAGE2), hw(0xabcdffba, 0x47ca1ae8, 0x89abdea6, 0x573ca149));
    check_hilo("pmadduw G1,G2", m.hilo(), {0xffffffff89abdea6ull, 0xffffffffabcdffbaull, 0x00000000573ca149ull, 0x0000000047ca1ae8ull});

    check_q("pmsubw INT_MIN,-1", m.rrr_hl(enc2(m2::PMSUBW), pat(0x80000000), pat(0xFFFFFFFF)), hw(0xabcdef01, 0x4def0123, 0x89abcdef, 0x1abcdef0));
    check_hilo("pmsubw INT_MIN,-1", m.hilo(), {0xffffffff89abcdefull, 0xffffffffabcdef01ull, 0x000000001abcdef0ull, 0x000000004def0123ull});
    check_q("pmsubw G1,G2", m.rrr_hl(enc2(m2::PMSUBW), C_GARBAGE1, C_GARBAGE2), hw(0xabcdf182, 0x5413e75e, 0x89abd06f, 0xde3d1c97));
    check_hilo("pmsubw G1,G2", m.hilo(), {0xffffffff89abd06full, 0xffffffffabcdf182ull, 0xffffffffde3d1c97ull, 0x000000005413e75eull});
    check_q("pmsubw A,B", m.rrr_hl(enc2(m2::PMSUBW), C_P_S32_A, C_P_S32_B), hw(0xa2b3c3c5, 0xe023579b, 0x89abcdef, 0x1abcdef0));
    check_hilo("pmsubw A,B", m.hilo(), {0xffffffff89abcdefull, 0xffffffffa2b3c3c5ull, 0x000000001abcdef0ull, 0xffffffffe023579bull});
}

TEST_CASE("EE cpu: PMULTH/PMADDH/PMSUBH halfword products: rd even lanes, LO/HI interleaved") {
    Mmi m;
    check_q("pmulth S16", m.rrr_hl(enc2(m2::PMULTH), C_P_S16_A, C_P_S16_B), hw(0x2b3ba988, 0xd4c40000, 0xffff8001, 0x00008000));
    check_hilo("pmulth S16", m.hilo(), {0xffffedccffff8001ull, 0x3fff00012b3ba988ull, 0x4000000000008000ull, 0xffffedccd4c40000ull});
    check_q("pmulth INT_MIN,-1", m.rrr_hl(enc2(m2::PMULTH), pat(0x80000000), pat(0xFFFFFFFF)), hw(1, 0, 1, 0));
    check_hilo("pmulth INT_MIN,-1", m.hilo(), {0x0000000100000001ull, 0x0000000100000001ull, 0x0000800000000000ull, 0x0000800000000000ull});
    check_q("pmulth G1,G2", m.rrr_hl(enc2(m2::PMULTH), C_GARBAGE1, C_GARBAGE2), hw(0xfb1cc578, 0xfb1d19c5, 0xfb1d6e10, 0xfb1dc259));
    check_hilo("pmulth G1,G2", m.hilo(), {0x00000000fb1d6e10ull, 0x00000000fb1cc578ull, 0x00000000fb1dc259ull, 0x00000000fb1d19c5ull});
    check_q("pmulth S8", m.rrr_hl(enc2(m2::PMULTH), C_P_S8_A, C_P_S8_B), hw(0xffc04080, 0xd51a2188, 0xffff80cc, 0xf6c9bf80));
    check_hilo("pmulth S8", m.hilo(), {0x00000080ffff80ccull, 0x3f7bc488ffc04080ull, 0x3f40ff80f6c9bf80ull, 0x06267fccd51a2188ull});

    check_q("pmaddh -1,-1", m.rrr_hl(enc2(m2::PMADDH), pat(0xFFFFFFFF), pat(0xFFFFFFFF)), hw(0xabcdef02, 0xcdef0124, 0x89abcdf0, 0x9abcdef1));
    check_hilo("pmaddh -1,-1", m.hilo(), {0x0123456889abcdf0ull, 0x2345678aabcdef02ull, 0x123456799abcdef1ull, 0x456789accdef0124ull});
    check_q("pmaddh S16", m.rrr_hl(enc2(m2::PMADDH), C_P_S16_A, C_P_S16_B), hw(0xd7099889, 0xa2b30123, 0x89ab4df0, 0x9abd5ef0));
    check_hilo("pmaddh S16", m.hilo(), {0x0123333389ab4df0ull, 0x6344678ad7099889ull, 0x523456789abd5ef0ull, 0x45677777a2b30123ull});
    check_q("pmaddh G1,G2", m.rrr_hl(enc2(m2::PMADDH), C_GARBAGE1, C_GARBAGE2), hw(0xa6eab479, 0xc90c1ae8, 0x84c93bff, 0x95daa149));
    check_hilo("pmaddh G1,G2", m.hilo(), {0x0123456784c93bffull, 0x23456789a6eab479ull, 0x1234567895daa149ull, 0x456789abc90c1ae8ull});

    check_q("pmsubh -1,-1", m.rrr_hl(enc2(m2::PMSUBH), pat(0xFFFFFFFF), pat(0xFFFFFFFF)), hw(0xabcdef00, 0xcdef0122, 0x89abcdee, 0x9abcdeef));
    check_hilo("pmsubh -1,-1", m.hilo(), {0x0123456689abcdeeull, 0x23456788abcdef00ull, 0x123456779abcdeefull, 0x456789aacdef0122ull});
    check_q("pmsubh S16", m.rrr_hl(enc2(m2::PMSUBH), C_P_S16_A, C_P_S16_B), hw(0x80924579, 0xf92b0123, 0x89ac4dee, 0x9abc5ef0));
    check_hilo("pmsubh S16", m.hilo(), {0x0123579b89ac4deeull, 0xe346678880924579ull, 0xd23456789abc5ef0ull, 0x45679bdff92b0123ull});
}

TEST_CASE("EE cpu: PHMADH/PHMSBH pair sums; odd HI/LO words hold the odd product / its complement [hw]") {
    Mmi m;
    check_q("phmadh S16", m.rrr_hl(enc2(m2::PHMADH), C_P_S16_A, C_P_S16_B), hw(0x6b3aa989, 0xd4c3edcc, 0xffff6dcd, 0x40008000));
    check_hilo("phmadh S16", m.hilo(), {0xffffedccffff6dcdull, 0x3fff00016b3aa989ull, 0x4000000040008000ull, 0xffffedccd4c3edccull});
    check_q("phmadh -1,-1", m.rrr_hl(enc2(m2::PHMADH), pat(0xFFFFFFFF), pat(0xFFFFFFFF)), hw(2, 2, 2, 2));
    check_hilo("phmadh -1,-1", m.hilo(), {0x0000000100000002ull, 0x0000000100000002ull, 0x0000000100000002ull, 0x0000000100000002ull});
    check_q("phmadh G1,G2", m.rrr_hl(enc2(m2::PHMADH), C_GARBAGE1, C_GARBAGE2), hw(0xfb1cc578, 0xfb1d19c5, 0xfb1d6e10, 0xfb1dc259));
    check_hilo("phmadh G1,G2", m.hilo(), {0x00000000fb1d6e10ull, 0x00000000fb1cc578ull, 0x00000000fb1dc259ull, 0x00000000fb1d19c5ull});
    check_q("phmadh S32_MAX", m.rrr_hl(enc2(m2::PHMADH), C_S32_MAX, C_S32_MAX), hw(0, 0, 0, 0x3fff0002));
    check_hilo("phmadh S32_MAX", m.hilo(), {0, 0, 0x3fff00013fff0002ull, 0});

    check_q("phmsbh S16", m.rrr_hl(enc2(m2::PHMSBH), C_P_S16_A, C_P_S16_B), hw(0x14c35679, 0x2b3bedcc, 0x00006dcb, 0x3fff8000));
    check_hilo("phmsbh S16", m.hilo(), {0x0000123300006dcbull, 0xc000fffe14c35679ull, 0xbfffffff3fff8000ull, 0x000012332b3bedccull});
    check_q("phmsbh 0,0", m.rrr_hl(enc2(m2::PHMSBH), pat(0), pat(0)), hw(0, 0, 0, 0));
    check_hilo("phmsbh 0,0", m.hilo(), {0xffffffff00000000ull, 0xffffffff00000000ull, 0xffffffff00000000ull, 0xffffffff00000000ull});
    check_q("phmsbh -1,-1", m.rrr_hl(enc2(m2::PHMSBH), pat(0xFFFFFFFF), pat(0xFFFFFFFF)), hw(0, 0, 0, 0));
    check_hilo("phmsbh -1,-1", m.hilo(), {0xfffffffe00000000ull, 0xfffffffe00000000ull, 0xfffffffe00000000ull, 0xfffffffe00000000ull});
    check_q("phmsbh G1,G2", m.rrr_hl(enc2(m2::PHMSBH), C_GARBAGE1, C_GARBAGE2), hw(0x04e33a88, 0x04e2e63b, 0x04e291f0, 0x04e23da7));
    check_hilo("phmsbh G1,G2", m.hilo(), {0xffffffff04e291f0ull, 0xffffffff04e33a88ull, 0xffffffff04e23da7ull, 0xffffffff04e2e63bull});
    check_q("phmsbh S32_MAX", m.rrr_hl(enc2(m2::PHMSBH), C_S32_MAX, C_S32_MAX), hw(0, 0, 0, 0x3fff0000));
    check_hilo("phmsbh S32_MAX", m.hilo(), {0xffffffff00000000ull, 0xffffffff00000000ull, 0xc000fffe3fff0000ull, 0xffffffff00000000ull});
}

TEST_CASE("EE cpu: PDIVW/PDIVUW lanes w0/w2 and PDIVBW four lanes by rt.h0") {
    Mmi m;
    auto div = [&](u32 word, const u128& rs, const u128& rt) {
        m.rrr_hl(word, rs, rt);
        return m.hilo();
    };
    check_hilo("pdivw 0,0", div(enc2(m2::PDIVW, RS, RT, 0), pat(0), pat(0)), {0, 0, NEG1, NEG1});
    check_hilo("pdivw -1,0", div(enc2(m2::PDIVW, RS, RT, 0), pat(0xFFFFFFFF), pat(0)), {NEG1, NEG1, 1, 1});
    check_hilo("pdivw -53,0", div(enc2(m2::PDIVW, RS, RT, 0), pat(0xFFFFFFCB), pat(0)), {0xffffffffffffffcbull, 0xffffffffffffffcbull, 1, 1});
    check_hilo("pdivw INT_MIN,-1", div(enc2(m2::PDIVW, RS, RT, 0), pat(0x80000000), pat(0xFFFFFFFF)), {0, 0, 0xffffffff80000000ull, 0xffffffff80000000ull});
    check_hilo("pdivw INT_MIN,0", div(enc2(m2::PDIVW, RS, RT, 0), pat(0x80000000), pat(0)), {0xffffffff80000000ull, 0xffffffff80000000ull, 1, 1});
    check_hilo("pdivw C_ZERO,C_ONE", div(enc2(m2::PDIVW, RS, RT, 0), C_ZERO, C_ONE), {0, 0, 0, NEG1});
    check_hilo("pdivw S8", div(enc2(m2::PDIVW, RS, RT, 0), C_P_S8_A, C_P_S8_B), {0xffffffffff816e01ull, 0x12345678, 1, 0});
    check_hilo("pdivw S16", div(enc2(m2::PDIVW, RS, RT, 0), C_P_S16_A, C_P_S16_B), {0xffffffffffff8001ull, 0x5678, 1, 0xffffffffffffdb98ull});
    check_hilo("pdivw B,A", div(enc2(m2::PDIVW, RS, RT, 0), C_P_S32_B, C_P_S32_A), {NEG1, 0x0091a2b7, 0, 7});
    check_hilo("pdivw C,D", div(enc2(m2::PDIVW, RS, RT, 0), C_P_S32_C, C_P_S32_D), {NEG1, 0, NEG1, 0xffffffffedcba988ull});

    check_hilo("pdivuw INT_MIN,-1", div(enc3(m3::PDIVUW, RS, RT, 0), pat(0x80000000), pat(0xFFFFFFFF)), {0xffffffff80000000ull, 0xffffffff80000000ull, 0, 0});
    check_hilo("pdivuw -1,0", div(enc3(m3::PDIVUW, RS, RT, 0), pat(0xFFFFFFFF), pat(0)), {NEG1, NEG1, NEG1, NEG1});
    check_hilo("pdivuw B,A", div(enc3(m3::PDIVUW, RS, RT, 0), C_P_S32_B, C_P_S32_A), {0x7fffffff, 0x0091a2b7, 1, 7});
    check_hilo("pdivuw D,C", div(enc3(m3::PDIVUW, RS, RT, 0), C_P_S32_D, C_P_S32_C), {0x7fffffff, 0x0123456f, 0, 0xe});
    check_hilo("pdivuw S64_MIN", div(enc3(m3::PDIVUW, RS, RT, 0), C_S64_MIN, C_S64_MIN), {0, 0, NEG1, 1});
    check_hilo("pdivuw E,F", div(enc3(m3::PDIVUW, RS, RT, 0), C_P_S32_E, C_P_S32_F), {0, NEG1, 0, NEG1});

    check_hilo("pdivbw INT_MIN,-1", div(enc2(m2::PDIVBW, RS, RT, 0), pat(0x80000000), pat(0xFFFFFFFF)), {0, 0, 0x0000000180000000ull, 0x0000000180000000ull});
    check_hilo("pdivbw 1,-1", div(enc2(m2::PDIVBW, RS, RT, 0), pat(1), pat(0xFFFFFFFF)), {0, 0, 0x00000000ffffffffull, 0x00000000ffffffffull});
    check_hilo("pdivbw -1,0", div(enc2(m2::PDIVBW, RS, RT, 0), pat(0xFFFFFFFF), pat(0)), {NEG1, NEG1, 0x0000000100000001ull, 0x0000000100000001ull});
    check_hilo("pdivbw S16_MIN", div(enc2(m2::PDIVBW, RS, RT, 0), C_S16_MIN, C_S16_MIN), {0xffffffff00000000ull, NEG1, 1, 0});
    check_hilo("pdivbw S8", div(enc2(m2::PDIVBW, RS, RT, 0), C_P_S8_A, C_P_S8_B), {0xfffffffffffff755ull, 0x000008aa00000b6eull, 0x00000000fff91b55ull, 0x0006e4ab0000fbf6ull});
    check_hilo("pdivbw C,D", div(enc2(m2::PDIVBW, RS, RT, 0), C_P_S32_C, C_P_S32_D), {0, 0, 0x0000000180000000ull, 0x80000001edcba988ull});
    check_hilo("pdivbw S64_MIN", div(enc2(m2::PDIVBW, RS, RT, 0), C_S64_MIN, C_S64_MIN), {0x8000000000000000ull, NEG1, 0x00000001ffffffffull, 0x0000000100000001ull});
    check_hilo("pdivbw 0x12341234,0x56785678", div(enc2(m2::PDIVBW, RS, RT, 0), pat(0x12341234), pat(0x56785678)), {0x3754, 0x3754, 0x35e4, 0x35e4});
    check_hilo("pdivbw G1,G2", div(enc2(m2::PDIVBW, RS, RT, 0), C_GARBAGE1, C_GARBAGE2), {0x0000133800001337ull, 0x0000133a00001339ull, 0, 0});
}

TEST_CASE("EE cpu: MMI results to $0 are discarded; rd may alias rs/rt") {
    Mmi m;
    m.f.core.s.gpr[RS] = C_GARBAGE1;
    m.f.core.s.gpr[RT] = C_GARBAGE2;
    m.exec(enc0(m0::PADDW, RS, RT, 0));
    CHECK(m.f.core.s.gpr[0].d[0] == 0);
    CHECK(m.f.core.s.gpr[0].d[1] == 0);
    // rd == rs == rt: PEXTLB must read both operands before writing.
    m.f.core.s.gpr[RS] = C_GARBAGE2;
    m.exec(enc0(m0::PEXTLB, RS, RS, RS));
    check_q("pextlb G2,G2 -> same reg", m.f.r128(RS), hw(0xdedeadad, 0xbebeeeee, 0xdedeadad, 0xbebeefef));
}

TEST_CASE("EE cpu: unlisted MMI sub-functions raise Reserved Instruction (fatal at M1)") {
    Mmi m;
    m.f.load({enc0(0x0B)});
    CHECK(m.f.run(1) == StopReason::Fatal);
    Mmi m2_;
    m2_.f.load({as::mmi(0x02, RS, RT, RD)});
    CHECK(m2_.f.run(1) == StopReason::Fatal);
    Mmi m3_;
    m3_.f.load({as::pmfhl(7, RD)});
    CHECK(m3_.f.run(1) == StopReason::Fatal);
}
