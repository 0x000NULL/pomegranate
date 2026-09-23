#include "common/ps2float.h"

// Implementation: PURE INTEGER ARITHMETIC. No host float, no MXCSR, nothing
// the compiler can re-round. Every op unpacks (sign, biased exponent, 24-bit
// mantissa with the implicit 1), forms the exact result as a wide integer
// with a power-of-two scale, and `normalize()` truncates it toward zero to
// 24 bits (a right shift drops the low bits, which IS round-toward-zero for
// a magnitude). Results at or above 2^128 clamp to signed MAX with O;
// results below 2^-126 flush to signed zero with U. See ps2float.h.

namespace ps2::ps2f {

namespace detail {

using u128i = unsigned __int128;

struct Unpacked {
    bool neg;
    u32 exp;  // biased, 0 for zero, 1..255 otherwise (255 is a real exponent on the PS2)
    u32 mant; // 24 bits with the implicit 1, 0 for zero
};

constexpr Unpacked unpack(ps2float x) {
    Unpacked u{};
    u.neg = (x.bits & kSignBit) != 0;
    u.exp = (x.bits >> 23) & 0xFFu;
    u.mant = (u.exp == 0u) ? 0u : ((x.bits & 0x7FFFFFu) | 0x800000u);
    return u;
}

constexpr bool is_zero(const Unpacked& u) {
    return u.exp == 0u;
}

constexpr ps2float signed_zero(bool neg) {
    return ps2float{neg ? kSignBit : 0u};
}

constexpr Result zero_result(bool neg, u8 extra) {
    return Result{signed_zero(neg), static_cast<u8>(Flag::Z | (neg ? Flag::S : 0) | extra)};
}

constexpr Result max_result(bool neg) {
    return Result{ps2float{neg ? kMaxNeg : kMaxPos}, static_cast<u8>(Flag::O | (neg ? Flag::S : 0))};
}

/// Index of the highest set bit; v must be nonzero.
constexpr int top_bit(u128i v) {
    const u64 hi = static_cast<u64>(v >> 64);
    const u64 lo = static_cast<u64>(v);
    if (hi) return 127 - __builtin_clzll(hi);
    return 63 - __builtin_clzll(lo);
}

/// value = mag * 2^(scale - 23) where mag is an exact integer magnitude
/// (the -23 makes a 24-bit mag with scale == biased exponent - 127 land on
/// the usual 1.m * 2^(exp-127) form). Truncates toward zero to 24 bits.
constexpr Result normalize(bool neg, u128i mag, s64 scale) {
    if (mag == 0) return zero_result(neg, 0);
    const int p = top_bit(mag);  // mag in [2^p, 2^(p+1))
    // value = (mag / 2^p) * 2^(p + scale - 23)  ->  unbiased exponent p + scale - 23
    const s64 unbiased = static_cast<s64>(p) + scale - 23;
    const s64 biased = unbiased + 127;
    if (biased >= 256) return max_result(neg);  // exponent 255 is representable; 256+ overflows
    if (biased <= 0) return Result{signed_zero(neg), static_cast<u8>(Flag::U | Flag::Z | (neg ? Flag::S : 0))};
    u32 m24;
    if (p >= 23)
        m24 = static_cast<u32>(mag >> (p - 23));
    else
        m24 = static_cast<u32>(mag << (23 - p));
    const u32 bits = (neg ? kSignBit : 0u) | (static_cast<u32>(biased) << 23) | (m24 & 0x7FFFFFu);
    return Result{ps2float{bits}, static_cast<u8>(neg ? Flag::S : 0)};
}

constexpr u128i isqrt(u128i n) {
    u128i x = 0;
    u128i bit = u128i{1} << 126;
    while (bit > n) bit >>= 2;
    while (bit) {
        if (n >= x + bit) {
            n -= x + bit;
            x = (x >> 1) + bit;
        } else {
            x >>= 1;
        }
        bit >>= 2;
    }
    return x;
}

/// Shared add/sub core: computes a + (negate_b ? -b : b) exactly.
constexpr Result add_core(Unpacked a, Unpacked b, bool negate_b) {
    b.neg ^= negate_b;
    if (is_zero(a) && is_zero(b)) {
        // (+0)+(+0)=+0, (-0)+(-0)=-0, mixed = +0 (round-toward-zero convention)
        return zero_result(a.neg && b.neg, 0);
    }
    if (is_zero(a)) return normalize(b.neg, b.mant, static_cast<s64>(b.exp) - 127);
    if (is_zero(b)) return normalize(a.neg, a.mant, static_cast<s64>(a.exp) - 127);
    if (a.exp < b.exp) {
        const Unpacked t = a;
        a = b;
        b = t;
    }
    const u32 diff = a.exp - b.exp;
    // Both mantissas on a common scale: A carries 64 guard bits, B is shifted
    // right by the exponent difference. Bits shifted out are LOST - there is
    // no sticky bit. Hardware-recorded rows (ps2autotests ee_fpu
    // arithmetic.expected: MAX - 1.0 = MAX, -MAX + 1.0 = -MAX) show the
    // far-shifted operand vanishing entirely, whereas a sticky unit would
    // pull the result down one ulp. TODO(verify): the real alignment width
    // is unknown; 64 guard bits keep every case up to a 2^64 ratio exact.
    const u128i A = u128i{a.mant} << 64;
    const u128i B = (diff < 64) ? (u128i{b.mant} << (64 - diff)) : u128i{0};
    bool neg;
    u128i R;
    if (a.neg == b.neg) {
        R = A + B;
        neg = a.neg;
    } else if (A >= B) {
        R = A - B;
        neg = a.neg;
    } else {
        R = B - A;
        neg = b.neg;
    }
    if (R == 0) return zero_result(false, 0);
    return normalize(neg, R, static_cast<s64>(a.exp) - 127 - 64);
}

}  // namespace detail

Result add(ps2float a, ps2float b) {
    return detail::add_core(detail::unpack(sanitize(a)), detail::unpack(sanitize(b)), false);
}

Result sub(ps2float a, ps2float b) {
    return detail::add_core(detail::unpack(sanitize(a)), detail::unpack(sanitize(b)), true);
}

Result mul(ps2float a, ps2float b) {
    const auto ua = detail::unpack(sanitize(a));
    const auto ub = detail::unpack(sanitize(b));
    const bool neg = ua.neg != ub.neg;
    if (detail::is_zero(ua) || detail::is_zero(ub)) return detail::zero_result(neg, 0);
    // (ma * 2^(ea-127-23)) * (mb * 2^(eb-127-23)) = (ma*mb) * 2^(ea+eb-254-23-23)
    const detail::u128i R = detail::u128i{ua.mant} * ub.mant;
    return detail::normalize(neg, R, static_cast<s64>(ua.exp) + ub.exp - 254 - 23);
}

Result div(ps2float a, ps2float b) {
    const auto ua = detail::unpack(sanitize(a));
    const auto ub = detail::unpack(sanitize(b));
    const bool neg = ua.neg != ub.neg;
    if (detail::is_zero(ub)) {
        const u8 f = static_cast<u8>((detail::is_zero(ua) ? Flag::I : Flag::D) | (neg ? Flag::S : 0));
        return Result{ps2float{neg ? kMaxNeg : kMaxPos}, f};
    }
    if (detail::is_zero(ua)) return detail::zero_result(neg, 0);
    // (ma / mb) * 2^(ea-eb): integer division of ma<<64 by mb floors, and a
    // floor followed by the truncating shift in normalize() equals the floor
    // of the exact quotient, so the result is the exact truncation.
    const detail::u128i R = (detail::u128i{ua.mant} << 64) / ub.mant;
    return detail::normalize(neg, R, static_cast<s64>(ua.exp) - ub.exp - 64 + 23);
}

Result sqrt(ps2float a) {
    auto ua = detail::unpack(sanitize(a));
    u8 extra = 0;
    if (ua.neg && !detail::is_zero(ua)) {
        extra |= Flag::I;  // use |x|
        ua.neg = false;
    }
    if (detail::is_zero(ua)) return detail::zero_result(ua.neg, extra);
    // value = m * 2^E with E = exp - 150. Make E even, then
    // sqrt(m * 2^E) = isqrt(m << 64) * 2^((E - 64) / 2); floor(isqrt) then
    // the truncating shift is again the floor of the exact root.
    s64 E = static_cast<s64>(ua.exp) - 150;
    detail::u128i m = ua.mant;
    if (E & 1) {
        m <<= 1;
        E -= 1;
    }
    const detail::u128i R = detail::isqrt(m << 64);
    Result r = detail::normalize(false, R, (E - 64) / 2 + 23);
    r.flags = static_cast<u8>(r.flags | extra);
    return r;
}

Result rsqrt(ps2float a, ps2float b) {
    a = sanitize(a);
    b = sanitize(b);
    if (detail::is_zero(detail::unpack(b))) {
        const bool sign = ((a.bits ^ b.bits) & kSignBit) != 0;
        return Result{ps2float{sign ? kMaxNeg : kMaxPos}, static_cast<u8>(Flag::D | (sign ? Flag::S : 0))};
    }
    u8 extra = 0;
    ps2float bb = b;
    if ((b.bits & kSignBit) != 0) {
        extra |= Flag::I;
        bb.bits = b.bits & 0x7FFFFFFFu;  // use |b|
    }
    const Result sq = sqrt(bb);
    const Result d = div(a, sq.v);
    return Result{d.v, static_cast<u8>(extra | sq.flags | d.flags)};
}

Result madd(ps2float acc, ps2float a, ps2float b) {
    const Result m = mul(a, b);
    const Result s = add(acc, m.v);
    return Result{s.v, static_cast<u8>(m.flags | s.flags)};
}

Result msub(ps2float acc, ps2float a, ps2float b) {
    const Result m = mul(a, b);
    const Result s = sub(acc, m.v);
    return Result{s.v, static_cast<u8>(m.flags | s.flags)};
}

ps2float itof(s32 i, unsigned shift) {
    if (i == 0) return ps2float{0};
    const bool neg = i < 0;
    const u64 mag = neg ? (u64{0} - static_cast<u64>(static_cast<s64>(i))) : static_cast<u64>(i);
    // value = mag * 2^(-shift) = mag * 2^((23 - shift) - 23)
    return detail::normalize(neg, mag, 23 - static_cast<s64>(shift)).v;
}

void init_host_env() {
    // Nothing to configure: the implementation never touches host floats.
}

bool host_env_ok() {
    return true;
}

}  // namespace ps2::ps2f
