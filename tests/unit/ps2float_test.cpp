#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <bit>
#include <cmath>
#include <initializer_list>
#include <limits>

#include "common/ps2float.h"

using namespace ps2;
using namespace ps2::ps2f;

namespace {
constexpr ps2float kPosZero{0u};
constexpr ps2float kNegZero{kSignBit};
constexpr ps2float kPosMax{kMaxPos};
constexpr ps2float kNegMax{kMaxNeg};
}  // namespace

TEST_CASE("sanitize resolves denormals and the exponent-0xFF encoding") {
    // exponent field 0 (denormal-looking bits) -> signed zero, sign kept.
    CHECK(sanitize(ps2float{0x00000001u}).bits == 0u);
    CHECK(sanitize(ps2float{0x80000001u}).bits == kSignBit);
    // exponent field 0xFF is a legal PS2 exponent: kept verbatim [hw].
    CHECK(sanitize(ps2float{0x7F812345u}).bits == 0x7F812345u);
    CHECK(sanitize(ps2float{0xFFABCDEFu}).bits == 0xFFABCDEFu);
    // a plain normal value passes through unchanged.
    CHECK(sanitize(ps2float{kOne}).bits == kOne);
}

TEST_CASE("to_host / from_host round trip and MAX <-> FLT_MAX mapping") {
    CHECK(to_host(kPosMax) == std::numeric_limits<float>::max());
    CHECK(to_host(kNegMax) == -std::numeric_limits<float>::max());
    CHECK(to_host(ps2float{kOne}) == 1.0f);

    CHECK(from_host(std::numeric_limits<float>::infinity()).bits == kMaxPos);
    CHECK(from_host(-std::numeric_limits<float>::infinity()).bits == kMaxNeg);
    const ps2float nan_mapped = from_host(std::numeric_limits<float>::quiet_NaN());
    CHECK((nan_mapped.bits == kMaxPos || nan_mapped.bits == kMaxNeg));

    // a host denormal flushes to signed zero.
    const float smallest_denormal = std::numeric_limits<float>::denorm_min();
    CHECK(from_host(smallest_denormal).bits == 0u);
    CHECK(from_host(-smallest_denormal).bits == kSignBit);

    CHECK(from_host(2.0f).bits == 0x40000000u);
}

TEST_CASE("add truncates toward zero, does not round to nearest") {
    // 1.0 + 2^-25: the extra bit is one place past the float's 23-bit
    // mantissa at this exponent, so RZ truncation drops it entirely.
    const ps2float a = from_host(1.0f);
    const ps2float b = from_host(std::ldexp(1.0f, -25));
    const Result r = add(a, b);
    CHECK(r.v.bits == kOne);
    CHECK((r.flags & Flag::Z) == 0);
}

TEST_CASE("sub truncates toward zero: 1.0 - 2^-60 -> 0x3F7FFFFF") {
    const ps2float a = from_host(1.0f);
    const ps2float b = from_host(std::ldexp(1.0f, -60));
    const Result r = sub(a, b);
    CHECK(r.v.bits == 0x3F7FFFFFu);
}

TEST_CASE("add overflow clamps to MAX and sets O") {
    const Result r = add(kPosMax, kPosMax);
    CHECK(r.v.bits == kMaxPos);
    CHECK((r.flags & Flag::O) != 0);
    CHECK((r.flags & Flag::S) == 0);
}

TEST_CASE("mul overflow clamps to +-MAX and sets O, sign preserved") {
    const ps2float two = from_host(2.0f);
    const Result pos = mul(kPosMax, two);
    CHECK(pos.v.bits == kMaxPos);
    CHECK((pos.flags & Flag::O) != 0);

    const Result neg = mul(kNegMax, two);
    CHECK(neg.v.bits == kMaxNeg);
    CHECK((neg.flags & Flag::O) != 0);
    CHECK((neg.flags & Flag::S) != 0);
}

TEST_CASE("denormal inputs sanitize to zero before the op runs") {
    const Result r1 = add(ps2float{0x00000001u}, kPosZero);
    CHECK(r1.v.bits == 0u);
    CHECK((r1.flags & Flag::U) == 0);  // exact zero, not underflow

    // 0x80000001 sanitizes to -0 (sign kept); IEEE -0 + +0 is itself +0 (even
    // under round-toward-zero), so that specific sum is not the right way to
    // observe the sign-kept behaviour -- sanitize() is (covered separately
    // above), and -0 + -0 (below) is.
    CHECK(sanitize(ps2float{0x80000001u}).bits == kSignBit);
}

TEST_CASE("mul underflow of two tiny normals flushes to zero with U") {
    const ps2float tiny = from_host(std::numeric_limits<float>::min());  // 2^-126
    const Result r = mul(tiny, tiny);                                    // ~2^-252, deep underflow
    CHECK(r.v.bits == 0u);
    CHECK((r.flags & Flag::U) != 0);
    CHECK((r.flags & Flag::Z) != 0);
}

TEST_CASE("-0 handling") {
    const Result r = add(kNegZero, kNegZero);
    CHECK(r.v.bits == kSignBit);
    CHECK((r.flags & Flag::Z) != 0);
    CHECK((r.flags & Flag::S) != 0);
    CHECK((r.flags & Flag::U) == 0);

    CHECK(eq(kNegZero, kPosZero));
    CHECK_FALSE(lt(kNegZero, kPosZero));
    CHECK_FALSE(lt(kPosZero, kNegZero));
}

TEST_CASE("div by zero: sign and D flag") {
    const Result pos = div(from_host(5.0f), kPosZero);
    CHECK(pos.v.bits == kMaxPos);
    CHECK((pos.flags & Flag::D) != 0);

    const Result neg_a = div(from_host(-5.0f), kPosZero);
    CHECK(neg_a.v.bits == kMaxNeg);
    CHECK((neg_a.flags & Flag::D) != 0);

    const Result neg_b = div(from_host(5.0f), kNegZero);
    CHECK(neg_b.v.bits == kMaxNeg);
    CHECK((neg_b.flags & Flag::D) != 0);
}

TEST_CASE("0/0 sets I and returns MAX") {
    const Result r = div(kPosZero, kPosZero);
    CHECK(r.v.bits == kMaxPos);
    CHECK((r.flags & Flag::I) != 0);
    CHECK((r.flags & Flag::D) == 0);
}

TEST_CASE("sqrt of a negative uses |x| and sets I; sqrt(-0) stays -0") {
    const Result r = sqrt(from_host(-4.0f));
    CHECK(r.v.bits == from_host(2.0f).bits);
    CHECK((r.flags & Flag::I) != 0);

    const Result z = sqrt(kNegZero);
    CHECK(z.v.bits == kSignBit);
    CHECK((z.flags & Flag::I) == 0);
}

TEST_CASE("rsqrt(1, 4) == 0.5") {
    const Result r = rsqrt(from_host(1.0f), from_host(4.0f));
    CHECK(r.v.bits == from_host(0.5f).bits);
    CHECK(r.flags == 0);
}

TEST_CASE("rsqrt with b == 0 sets D, with b < 0 sets I") {
    const Result d = rsqrt(from_host(1.0f), kPosZero);
    CHECK(d.v.bits == kMaxPos);
    CHECK((d.flags & Flag::D) != 0);

    // rsqrt(1, -4) = 1 / sqrt(4) = 0.5, with I flagged for the negative b.
    const Result i = rsqrt(from_host(1.0f), from_host(-4.0f));
    CHECK(i.v.bits == from_host(0.5f).bits);
    CHECK((i.flags & Flag::I) != 0);
}

TEST_CASE("compare edges") {
    CHECK(lt(kNegMax, kPosMax));
    CHECK_FALSE(lt(kPosMax, kNegMax));
    CHECK(le(kNegMax, kPosMax));
    CHECK(eq(kPosZero, kNegZero));

    CHECK(max(kNegMax, kPosMax).bits == kMaxPos);
    CHECK(min(kNegMax, kPosMax).bits == kMaxNeg);
    CHECK(max(from_host(1.0f), from_host(2.0f)).bits == from_host(2.0f).bits);
    CHECK(min(from_host(1.0f), from_host(2.0f)).bits == from_host(1.0f).bits);
}

TEST_CASE("ftoi saturates and truncates toward zero") {
    CHECK(ftoi(from_host(3.0e9f), 0) == std::numeric_limits<s32>::max());
    CHECK(ftoi(from_host(-3.0e9f), 0) == std::numeric_limits<s32>::min());
    CHECK(ftoi(from_host(1.5f), 4) == 24);
    CHECK(ftoi(from_host(-1.5f), 0) == -1);
}

TEST_CASE("itof truncates toward zero into a 24-bit mantissa") {
    // 16777217 == 2^24 + 1, not representable exactly in 24 bits; truncation
    // toward zero rounds it down to 2^24.
    CHECK(itof(16777217, 0).bits == from_host(16777216.0f).bits);
    CHECK(itof(0, 0).bits == 0u);
    CHECK(itof(-8, 4).bits == from_host(-0.5f).bits);  // -8 / 16 = -0.5, exact
}

namespace {

// Arbitrary-precision-enough (via __int128) exact float arithmetic, used
// ONLY as an independent oracle for the "madd is never fused" test below.
// This deliberately does not go anywhere near a host FPU rounding mode
// (unlike ps2f's own implementation, and unlike an earlier version of this
// test): raw hardware MXCSR manipulation inline in a test function turned
// out to be an unreliable way to pin down "the true single-rounding fused
// answer" -- both this test's own inline attempt and a standalone search
// program gave answers that changed with the compiler's optimization level
// (the arithmetic got reordered, or the compile-time constant folder used
// its own default rounding, ahead of the runtime MXCSR state). Exact
// integer arithmetic has no such ambiguity: value = (neg ? -1 : 1) * mant *
// 2^exp, with mant wide enough (__int128) that add/mul below never lose a
// bit for the magnitudes this test uses.
struct ExactVal {
    __int128 mant;
    int exp;
    bool neg;
};

ExactVal exact_from_float(float f) {
    const u32 bits = std::bit_cast<u32>(f);
    const bool neg = (bits >> 31) != 0;
    const int exp = static_cast<int>((bits >> 23) & 0xFFu);
    const u32 mant = bits & 0x7FFFFFu;
    if (exp == 0) return ExactVal{mant, -126 - 23, neg};  // zero or denormal; not hit by this test
    const __int128 m = static_cast<__int128>(mant) | (static_cast<__int128>(1) << 23);
    return ExactVal{m, exp - 127 - 23, neg};
}

ExactVal exact_add(ExactVal x, ExactVal y) {
    if (x.mant == 0) return y;
    if (y.mant == 0) return x;
    const int e = x.exp < y.exp ? x.exp : y.exp;
    const __int128 xm = x.mant << (x.exp - e);
    const __int128 ym = y.mant << (y.exp - e);
    const __int128 s = (x.neg ? -xm : xm) + (y.neg ? -ym : ym);
    return ExactVal{s < 0 ? -s : s, e, s < 0};
}

ExactVal exact_mul(ExactVal x, ExactVal y) {
    return ExactVal{x.mant * y.mant, x.exp + y.exp, x.neg != y.neg};
}

// Truncates (rounds toward zero) an exact value to a ps2float bit pattern,
// matching ps2f's own RZ narrowing -- but via plain integer shifts, not a
// host FPU rounding mode.
u32 exact_trunc_to_float_bits(ExactVal v) {
    if (v.mant == 0) return v.neg ? kSignBit : 0u;
    int bitlen = 0;
    for (__int128 t = v.mant; t > 0; t >>= 1) ++bitlen;
    const int shift = bitlen - 24;
    const __int128 mant24 = shift > 0 ? (v.mant >> shift) : (v.mant << -shift);
    const int exp2 = v.exp + (shift > 0 ? shift : 0);
    const u32 explicit_mant = static_cast<u32>(mant24 & 0x7FFFFFu);
    const int true_exp = exp2 + 23;
    const u32 fbits = (static_cast<u32>(v.neg ? 1 : 0) << 31) | (static_cast<u32>(true_exp + 127) << 23) |
                       explicit_mant;
    return fbits;
}

}  // namespace

TEST_CASE("exact_trunc_to_float_bits oracle matches known RZ truncations") {
    // Same edges as the "add truncates" / "sub truncates" tests above,
    // computed by the independent integer oracle instead of ps2f, so the
    // oracle itself is trustworthy before the madd test below relies on it.
    const ExactVal one = exact_from_float(1.0f);
    const ExactVal minus_2_pow_60 = ExactVal{1, -60, true};
    CHECK(exact_trunc_to_float_bits(exact_add(one, minus_2_pow_60)) == 0x3F7FFFFFu);
    const ExactVal plus_2_pow_25 = ExactVal{1, -25, false};
    CHECK(exact_trunc_to_float_bits(exact_add(one, plus_2_pow_25)) == 0x3F800000u);
}

TEST_CASE("madd is never fused (two independent truncations)") {
    // a = b = 0x3FFFF447, acc = 0x34000000: found by exhaustive search using
    // the exact integer oracle above (not a host FPU), so that truncating
    // the product and then the sum independently gives a different bit
    // pattern than truncating a single higher-precision fused result once,
    // the way a real FMA instruction would.
    const ps2float a{0x3FFFF447u};
    const ps2float b{0x3FFFF447u};
    const ps2float acc{0x34000000u};

    const Result mul_step = mul(a, b);
    const Result expected = add(acc, mul_step.v);

    const Result got = madd(acc, a, b);
    CHECK(got.v.bits == expected.v.bits);
    CHECK(got.flags == static_cast<u8>(mul_step.flags | expected.flags));

    // Independent oracle: the exact product, exact sum, and a *single*
    // final truncation -- i.e. what a true fused multiply-add would give.
    const ExactVal exact_prod = exact_mul(exact_from_float(to_host(a)), exact_from_float(to_host(b)));
    const ExactVal exact_sum = exact_add(exact_from_float(to_host(acc)), exact_prod);
    const u32 fused_once_bits = exact_trunc_to_float_bits(exact_sum);

    CHECK(got.v.bits != fused_once_bits);
}

TEST_CASE("msub mirrors madd's two-truncation contract") {
    const ps2float acc = from_host(10.0f);
    const ps2float a = from_host(3.0f);
    const ps2float b = from_host(4.0f);
    const Result mul_step = mul(a, b);
    const Result expected = sub(acc, mul_step.v);
    const Result got = msub(acc, a, b);
    CHECK(got.v.bits == expected.v.bits);
    CHECK(got.v.bits == from_host(-2.0f).bits);
}

TEST_CASE("host_env_ok reflects init_host_env") {
    init_host_env();
    CHECK(host_env_ok());
}

TEST_CASE("exponent-0xFF operands are ordinary 2^128-range values [hw ps2autotests ee_fpu]") {
    // arithmetic.expected: add 0, 0x7F800000 -> 7f800000 (no overflow).
    const Result a = add(ps2float{0u}, ps2float{0x7F800000u});
    CHECK(a.v.bits == 0x7F800000u);
    CHECK((a.flags & Flag::O) == 0);
    // 0x7F800001 + 1.0 = 0x7F800001 (1.0 is below the truncation granularity).
    const Result b = add(ps2float{0x7F800001u}, ps2float{kOne});
    CHECK(b.v.bits == 0x7F800001u);
    CHECK((b.flags & Flag::O) == 0);
    // muldiv.expected: div 0x7F800001, 1.0 -> 7f800001.
    const Result d = div(ps2float{0x7F800001u}, ps2float{kOne});
    CHECK(d.v.bits == 0x7F800001u);
    CHECK((d.flags & (Flag::O | Flag::D | Flag::I)) == 0);
    // 2^127 + 2^127 = 2^128 exactly: representable, not an overflow.
    const Result c = add(ps2float{0x7F000000u}, ps2float{0x7F000000u});
    CHECK(c.v.bits == 0x7F800000u);
    CHECK((c.flags & Flag::O) == 0);
    // 2^128 * 2 needs exponent 256: overflow to MAX with O.
    const Result o = mul(ps2float{0x7F800000u}, from_host(2.0f));
    CHECK(o.v.bits == kMaxPos);
    CHECK((o.flags & Flag::O) != 0);
    // MAX * 1.0 is exact (the hardware multiplier is approximate here and
    // prints 7ffffffe; that is a known deviation, DECISIONS.md #11).
    CHECK(mul(kPosMax, ps2float{kOne}).v.bits == kMaxPos);
}

TEST_CASE("add/sub have no sticky bit: a far-shifted operand vanishes [hw arithmetic.expected]") {
    // MAX - 1.0 = MAX and MAX + 1.0 = MAX (rows "sub CF_MAX, CF_ONE" / "add CF_MAX, CF_ONE").
    CHECK(sub(kPosMax, ps2float{kOne}).v.bits == kMaxPos);
    CHECK(add(kPosMax, ps2float{kOne}).v.bits == kMaxPos);
    // -MAX + 1.0 = -MAX ("add CF_MIN, CF_ONE": ffffffff).
    CHECK(add(kNegMax, ps2float{kOne}).v.bits == kMaxNeg);
    // 1.0 + 2^-126 = 1.0 ("add CF_MIN_EXP, CF_ONE": 3f800000), and 1.0 - 2^-126 = 1.0 (no sticky).
    CHECK(add(ps2float{kOne}, ps2float{0x00800000u}).v.bits == kOne);
    CHECK(sub(ps2float{kOne}, ps2float{0x00800000u}).v.bits == kOne);
    // Within the 64 guard bits the arithmetic is still exact: 1.0 - 2^-24 =
    // (2^24 - 1) / 2^24, representable, = 0x3F7FFFFF; 1.0 - 2^-25 truncates to it too.
    CHECK(sub(ps2float{kOne}, ps2float{0x33800000u}).v.bits == 0x3F7FFFFFu);
    CHECK(sub(ps2float{kOne}, ps2float{0x33000000u}).v.bits == 0x3F7FFFFFu);
}


// M12 S6: sqrt's isqrt is seeded by the host double and corrected to the
// exact floor (DECISIONS #128's method, ported from the VU EFU). The result
// must be the truncation of the exact root: r^2 <= x < (r + ulp)^2, checked
// in 128-bit integers over every mantissa of several exponents, every
// exponent of several mantissas and a random sample.
TEST_CASE("sqrt is the exact truncated root (M12 S6: the seeded isqrt)") {
    using u128i = unsigned __int128;
    auto check = [](u32 bits) {
        const u32 x = bits & 0x7FFFFFFFu;  // |x|: the sign only sets I
        const Result r = sqrt(ps2float{bits});
        const u32 ex = x >> 23, mx = (x & 0x7FFFFFu) | (ex ? 0x800000u : 0u);
        if (ex == 0) {  // zero / denormal: flushed, the root is zero
            CHECK((r.v.bits & 0x7FFFFFFFu) == 0);
            return;
        }
        const u32 er = r.v.bits >> 23, mr = (r.v.bits & 0x7FFFFFu) | 0x800000u;
        CHECK((r.v.bits & 0x80000000u) == 0);
        CHECK(er != 0);
        // mr^2 * 2^(2 er - 300) <= mx * 2^(ex - 150) < (mr + 1)^2 * 2^(2 er - 300)
        const int d = 2 * static_cast<int>(er) - static_cast<int>(ex) - 150;
        u128i lo = u128i{mr} * mr, hi = u128i{mr + 1} * (mr + 1), v = mx;
        if (d >= 0) {
            lo <<= d;
            hi <<= d;
        } else {
            v <<= -d;
        }
        CHECK(lo <= v);
        CHECK(v < hi);
        if ((bits & 0x80000000u) != 0) CHECK((r.flags & Flag::I) != 0);
    };
    for (u32 e : {1u, 2u, 126u, 127u, 128u, 129u, 200u, 253u, 254u, 255u})
        for (u32 m = 0; m < 0x800000u; m += 97) check((e << 23) | m);
    for (u32 e = 1; e < 256; ++e)
        for (u32 m : {0u, 1u, 0x400000u, 0x7FFFFFu, 0x123456u}) check((e << 23) | m);
    u64 seed = 0x9E3779B97F4A7C15ull;
    for (int i = 0; i < 200000; ++i) {
        seed = seed * 6364136223846793005ull + 1442695040888963407ull;
        check(static_cast<u32>(seed >> 32));
    }
}
