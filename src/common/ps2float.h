// PS2 float: the ONE float contract shared by COP1 (EE FPU) and both VUs.
//
// Guest state is `struct ps2float { u32 bits; }` — a POD bit pattern, never a
// host float. Rules (ps2tek "Floating Point Unit"):
//   - no NaN, no Inf, no denormals.
//   - exponent field 0 (bits [30:23]) => value is a signed zero.
//   - exponent field 0xFF is an ordinary exponent (2^128): 0x7F800000 is
//     exactly 2^128 and 0x7FFFFFFF ("MAX") is the largest value. Hardware
//     keeps such operands with their mantissa (ps2autotests ee_fpu:
//     0x7F800001 + 1.0 = 0x7F800001, 0 + 0x7F800000 = 0x7F800000); only a
//     result that would need exponent 256 or more overflows.
//   - rounding = truncate toward zero.
//   - overflow clamps to +-MAX (sign kept) and sets the O flag.
//   - underflow (magnitude too small to represent as a normal) flushes to
//     signed zero and sets the U flag.
//
// Flags: Z (zero result), S (sign/negative result), U (underflow),
// O (overflow), I (invalid: 0/0, sqrt of a negative...), D (divide by zero).
//
// Implementation notes (read before touching this file):
//   - Every op sanitizes its inputs (sanitize()) before doing any host math,
//     so a caller can feed raw guest register bits straight in.
//   - PURE INTEGER ARITHMETIC, no host float at all. Each op unpacks
//     (sign, biased exponent, 24-bit mantissa with the implicit 1), forms the
//     exact result as a wide integer times a power of two (add/sub keep 64
//     guard bits plus a sticky unit, mul is a 48-bit product, div is a
//     64-bit-scaled integer quotient, sqrt an integer square root), and
//     `normalize()` truncates toward zero to 24 bits by shifting. Every
//     result is the exact truncation of the exact mathematical value. This
//     is what makes results identical host to host (determinism rule) and
//     immune to compiler/MXCSR rounding surprises (an earlier host-float
//     design was miscompiled by GCC 13 hoisting `ldmxcsr`).
//   - Exponent-field-0xFF operands are real exponent-128 numbers in
//     [2^128, 2^129), kept verbatim; any result with magnitude >= 2^129
//     clamps to signed MAX and sets O.
//   - The adder has no sticky bit: an operand shifted entirely below the
//     guard bits vanishes (MAX - 1.0 == MAX on hardware), so "a - tiny" is
//     a, not prev(a). Known unmatched hardware rows: 2^128 + 1.0 reads
//     0x7F800001 on hardware (one ulp up; mechanism unknown), and the
//     divide/sqrt/multiply units are approximate (DIV 1/(2-eps) = 0.5+ulp,
//     SQRT MAX rounds up, MAX * 1.0 = 0x7FFFFFFE); ours are exact.
//   - Known deviation: the hardware's divide/sqrt units are approximate
//     (ps2tek); ours are exactly truncated IEEE quotients/roots.
//   - Underflow vs. exact zero: a result of exactly zero (e.g. x + (-x)) and
//     a result that *should* be a tiny nonzero value but cannot be
//     represented without denormals are different things -- only the latter
//     sets U. Every op that can legitimately produce an exact zero (add,
//     sub, mul, div) works out analytically from its *inputs* whether the
//     exact mathematical result is zero (mul is zero iff either input is
//     zero; add is zero iff the operands are exact negatives), and a zero
//     result gets Z if so, U otherwise. Any result below 2^-126 (incl. a
//     double denormal) is U and flushes to signed zero.
//   - madd/msub are NEVER fused: they are literally `add(acc, mul(a, b))` /
//     `sub(acc, mul(a, b))`, so the product is independently truncated to a
//     ps2float before the add/sub truncates again. The flags reported are
//     the bitwise OR of both steps' flags -- the spec does not say which
//     step's flags should win for a single MADD/MSUB instruction, and OR is
//     the conservative choice that never drops information.
//   - rsqrt(a, b) is literally a / sqrt(b). Its b == 0 case reuses div's
//     sign rule (sign(a) xor sign(b)) since sqrt(+-0) == +-0 makes the b==0
//     rsqrt case reduce to a divide-by-signed-zero; the spec does not spell
//     out that sign rule explicitly, so this is the documented resolution.
//   - M7 speed: add/sub/mul are inline 64-bit fast paths in this header
//     (add falls back to the 128-bit general core only for exponent gaps
//     above 39), div divides in 64 bits. Results and flags are identical
//     to the M6 implementation for every input; tests/unit/
//     ps2float_diff_test.cpp keeps that implementation frozen and compares
//     both over edge-case classes and random operands.
//   - Host `float`/`double` are used only as scratch inside these
//     functions; guest state is always the `ps2float` POD.
#pragma once
#include <bit>
#include <limits>

#include "common/types.h"

namespace ps2 {

/// Guest (PS2) 32-bit float bit pattern. Never a host float.
struct ps2float {
    u32 bits;
};

namespace ps2f {

inline constexpr u32 kMaxPos = 0x7FFFFFFFu;
inline constexpr u32 kMaxNeg = 0xFFFFFFFFu;
inline constexpr u32 kSignBit = 0x80000000u;
inline constexpr u32 kOne = 0x3F800000u;

/// Bitmask flags produced by an op. Unscoped so `Z | S` etc. work directly.
enum Flag : u8 {
    Z = 1,   // zero result
    S = 2,   // sign bit set (negative result)
    U = 4,   // underflow (flushed to zero)
    O = 8,   // overflow (clamped to +-MAX)
    I = 16,  // invalid operation
    D = 32,  // divide by zero
};

struct Result {
    ps2float v;
    u8 flags;
};

/// Clamp a raw bit pattern into the PS2 float domain: exponent 0 -> signed
/// zero (denormals flush), anything else unchanged (exponent 0xFF is a
/// legal value on the PS2, see the file header). Every op applies this to
/// its inputs first, so callers may pass raw guest bits.
constexpr ps2float sanitize(ps2float x) {
    const u32 sign = x.bits & kSignBit;
    const u32 exp = (x.bits >> 23) & 0xFFu;
    if (exp == 0u) return ps2float{sign};
    return x;
}

/// PS2 MAX <-> host FLT_MAX (a real finite host value; the raw PS2 MAX bit
/// pattern is a host NaN encoding, so this is never a plain bit_cast).
constexpr float to_host(ps2float x) {
    const u32 exp = (x.bits >> 23) & 0xFFu;
    if (exp == 0xFFu) {
        const bool neg = (x.bits & kSignBit) != 0;
        return neg ? -std::numeric_limits<float>::max() : std::numeric_limits<float>::max();
    }
    return std::bit_cast<float>(x.bits);
}

/// Host float -> ps2float. Host NaN/Inf map to signed MAX (the host has no
/// finite exponent-0xFF values, so this is the only sensible mapping);
/// host denormals and exact zero map to signed zero.
constexpr ps2float from_host(float f) {
    const u32 bits = std::bit_cast<u32>(f);
    if (((bits >> 23) & 0xFFu) == 0xFFu) return ps2float{(bits & kSignBit) | kMaxPos};
    return sanitize(ps2float{bits});
}

namespace detail {
/// Sign-magnitude comparison key: +0 and -0 both map to 0, everything else
/// maps to its signed integer magnitude. Not part of the public API.
constexpr s64 cmp_key(ps2float x) {
    x = sanitize(x);
    const u32 mag = x.bits & 0x7FFFFFFFu;
    const bool neg = (x.bits & kSignBit) != 0;
    return neg ? -static_cast<s64>(mag) : static_cast<s64>(mag);
}
}  // namespace detail

constexpr bool lt(ps2float a, ps2float b) {
    return detail::cmp_key(a) < detail::cmp_key(b);
}
constexpr bool le(ps2float a, ps2float b) {
    return detail::cmp_key(a) <= detail::cmp_key(b);
}
constexpr bool eq(ps2float a, ps2float b) {
    return detail::cmp_key(a) == detail::cmp_key(b);
}
constexpr ps2float max(ps2float a, ps2float b) {
    return detail::cmp_key(a) >= detail::cmp_key(b) ? sanitize(a) : sanitize(b);
}
constexpr ps2float min(ps2float a, ps2float b) {
    return detail::cmp_key(a) <= detail::cmp_key(b) ? sanitize(a) : sanitize(b);
}

/// Truncate-toward-zero, saturating float -> int conversion (FTOI0/4/12/15,
/// CVT.W.S). `shift` is one of {0, 4, 12, 15}: the value is scaled by 2^shift
/// before truncation. The scale-then-truncate is done in double precision,
/// which is exact for every representable ps2float times 2^15, so this needs
/// no host rounding-mode control.
constexpr s32 ftoi(ps2float x, unsigned shift) {
    const float f = to_host(sanitize(x));
    const double scaled = static_cast<double>(f) * static_cast<double>(u64{1} << shift);
    if (scaled >= static_cast<double>(std::numeric_limits<s32>::max())) return std::numeric_limits<s32>::max();
    if (scaled <= static_cast<double>(std::numeric_limits<s32>::min())) return std::numeric_limits<s32>::min();
    return static_cast<s32>(scaled);
}

/// Int -> float, i / 2^shift, truncated toward zero to the 24-bit ps2float
/// mantissa (ITOF0/4/12/15, CVT.S.W). The scaled integer is exact in double
/// and goes through the same narrowing step as the arithmetic ops.
ps2float itof(s32 i, unsigned shift);

namespace detail {
/// The general add core (128-bit, 64 guard bits; see the file header) on raw
/// bits, `b` already carrying the operand sign the add should use (sub
/// passes b with its sign flipped). Out of line: add() below handles the
/// common cases itself and hands this only exponent gaps above 39.
Result add_general(u32 a, u32 b);

/// Fast add on raw bits (M7, lane F). Same results and flags as
/// add_general for every input, proved by tests/unit/ps2float_diff_test.cpp
/// against the frozen pre-M7 implementation:
///   - operands ordered by raw magnitude (x >= y): the result sign is x's
///     (add_general takes the sign of the larger aligned mantissa, the same
///     thing), and x's exponent is the larger one. A denormal encoding
///     orders below every normal, so y is the one that reads as zero.
///   - both exponent fields 0: +0 unless both are -0 (Z).
///   - y reads as zero: x's bits unchanged (normalize() of an already-normal
///     value is the value itself).
///   - exponent gap <= 39: the 64-guard-bit sum of add_general scaled down
///     by 2^25 still holds every bit exactly (X = mx << 39 < 2^63, Y = my <<
///     (39 - gap)), and truncation depends only on the value, so a 64-bit
///     sum / difference (never negative, x being the larger) gives the same
///     24 result bits. Gaps above 39 with a nonzero y go to add_general.
///   - the sum is normalized by shifting its top bit to bit 63 and keeping
///     bits 63..40: the same bits as normalize()'s right or left shift.
constexpr Result add_bits(u32 a, u32 b) {
    constexpr u32 kMag = 0x7FFFFFFFu;
    const bool swap = (a & kMag) < (b & kMag);
    const u32 x = swap ? b : a;
    const u32 y = swap ? a : b;
    const u32 ex = (x >> 23) & 0xFFu;
    const u32 ey = (y >> 23) & 0xFFu;
    const u32 sign = x & kSignBit;
    const u8 sflag = static_cast<u8>(sign ? Flag::S : 0);
    if (ex == 0u) {  // |y| <= |x| < 2^-126: both read as zero
        const u32 s = a & b & kSignBit;
        return Result{ps2float{s}, static_cast<u8>(Flag::Z | (s ? Flag::S : 0))};
    }
    const u32 gap = ex - ey;
    const u64 X = static_cast<u64>((x & 0x7FFFFFu) | 0x800000u) << 39;
    u64 Y = 0;
    if (gap <= 39u) {
        const u32 my = ey ? ((y & 0x7FFFFFu) | 0x800000u) : 0u;
        Y = static_cast<u64>(my) << (39u - gap);
    } else if (ey != 0u) {
        return add_general(a, b);
    }
    // Opposite signs: X - Y (>= 0); same signs: X + Y (< 2^64).
    const u64 neg = u64{0} - static_cast<u64>((x ^ y) >> 31);
    const u64 R = X + ((Y ^ neg) - neg);
    if (R == 0u) return Result{ps2float{0u}, static_cast<u8>(Flag::Z)};
    // value = R * 2^(ex - 127 - 39 - 23); top bit 63 - lz -> biased exponent ex + 1 - lz.
    const int lz = std::countl_zero(R);
    const s32 biased = static_cast<s32>(ex) + 1 - lz;
    if (static_cast<u32>(biased - 1) >= 255u) {
        if (biased >= 256) return Result{ps2float{sign | kMaxPos}, static_cast<u8>(Flag::O | sflag)};
        return Result{ps2float{sign}, static_cast<u8>(Flag::U | Flag::Z | sflag)};
    }
    const u32 m = static_cast<u32>((R << lz) >> 40) & 0x7FFFFFu;
    return Result{ps2float{sign | (static_cast<u32>(biased) << 23) | m}, sflag};
}

/// Multiply on raw bits: the 48-bit mantissa product fits a u64, its top
/// bit is 46 or 47, so the exponent and the truncated mantissa come out
/// directly (identical to normalize() of the same product).
constexpr Result mul_bits(u32 a, u32 b) {
    const u32 ea = (a >> 23) & 0xFFu;
    const u32 eb = (b >> 23) & 0xFFu;
    const u32 sign = (a ^ b) & kSignBit;
    const u8 sflag = static_cast<u8>(sign ? Flag::S : 0);
    if (ea == 0u || eb == 0u) return Result{ps2float{sign}, static_cast<u8>(Flag::Z | sflag)};
    const u64 P = static_cast<u64>((a & 0x7FFFFFu) | 0x800000u) * ((b & 0x7FFFFFu) | 0x800000u);
    const u32 hi = static_cast<u32>(P >> 47);
    const s32 biased = static_cast<s32>(ea + eb + hi) - 127;
    if (static_cast<u32>(biased - 1) >= 255u) {
        if (biased >= 256) return Result{ps2float{sign | kMaxPos}, static_cast<u8>(Flag::O | sflag)};
        return Result{ps2float{sign}, static_cast<u8>(Flag::U | Flag::Z | sflag)};
    }
    const u32 m = static_cast<u32>(P >> (23u + hi)) & 0x7FFFFFu;
    return Result{ps2float{sign | (static_cast<u32>(biased) << 23) | m}, sflag};
}
}  // namespace detail

/// Sanitizes inputs (exponent field 0 reads as a signed zero), adds exactly
/// and truncates toward zero. See the file header comment for the rules.
/// Inline fast paths (detail::add_bits / mul_bits) so every caller -- COP1,
/// the COP2 macro ops, the VU interpreters -- gets them without a call.
inline Result add(ps2float a, ps2float b) { return detail::add_bits(a.bits, b.bits); }
/// a + (-b): exactly add with b's sign flipped (sanitize keeps the sign).
inline Result sub(ps2float a, ps2float b) { return detail::add_bits(a.bits, b.bits ^ kSignBit); }
inline Result mul(ps2float a, ps2float b) { return detail::mul_bits(a.bits, b.bits); }
/// b == 0 && a != 0 -> D flag, result +-MAX, sign = sign(a) xor sign(b).
/// a == 0 && b == 0 -> I flag, result +-MAX, same sign rule.
Result div(ps2float a, ps2float b);
/// sqrt of a negative (nonzero) input uses |x| and sets the I flag;
/// sqrt(+-0) == +-0 with no flag (sign preserved, IEEE convention).
Result sqrt(ps2float a);
/// VU RSQRT: a / sqrt(b). b == 0 -> D flag (see file header for the sign
/// rule). b < 0 -> I flag, computed using |b|.
Result rsqrt(ps2float a, ps2float b);
/// = add(acc, mul(a, b)) with two independent truncations, never fused.
Result madd(ps2float acc, ps2float a, ps2float b);
/// = sub(acc, mul(a, b)) with two independent truncations, never fused.
Result msub(ps2float acc, ps2float a, ps2float b);

/// Host FP environment hook. The implementation is MXCSR-independent (see
/// the file header), so this is a no-op kept for the API; call once at
/// start-up anyway so a future host-dependent fast path has a single place
/// to configure itself.
void init_host_env();
/// True iff the host FP environment is acceptable. Always true today.
bool host_env_ok();

}  // namespace ps2f
}  // namespace ps2
