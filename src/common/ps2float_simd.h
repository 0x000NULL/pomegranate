// Four-lane ps2float add / sub / mul / madd / msub (M9, DECISIONS #86):
// the VU FMAC's arithmetic on a whole vector at once with SSE2 (the x86-64
// baseline). Every lane's value and Z/S/U/O flags are exactly those of the
// scalar ps2f::add / sub / mul (ps2float.h) and vu_alu.h's fmadd / fmsub;
// tests/unit/ps2float_simd_test.cpp compares them lane by lane over the
// edge classes and random operands.
//
// Guest values are computed with integer instructions only. Two host float
// conversions are used as integer tools, never on guest values (ps2float.h:
// host floats only as scratch): a power of two 2^k (0 <= k <= 31) is built
// as the float bit pattern (k + 127) << 23 and converted with truncation
// (exact; 2^31 converts to the bit pattern 0x80000000, which pmuludq reads
// as the unsigned 2^31), and the top bit of a positive integer is read from
// the exponent of its int -> float conversion, which may round up by one,
// so an exact integer compare corrects it. Neither result depends on the
// MXCSR rounding mode.
//
// Add: the scalar core forms the exact sum with 64 guard bits and no sticky
// unit, then truncates: every exponent gap up to 63 is exact truncation of
// the exact result, and at 64 or more the smaller operand vanishes. Here a
// lane holds X = mx << 6 (the larger magnitude, top bit 29) and the smaller
// Y = my << 6 shifted right by the gap (a 64-bit product with 2^(31 - gap):
// the value above bit 31, the bits shifted out below it, the sticky). A
// same-sign sum truncates the same with or without the lost bits (they
// never carry into a kept bit); an opposite-sign difference X - Y_exact lies
// strictly between X - Yt - 1 and X - Yt when bits were lost, so truncating
// X - Yt - sticky gives the same kept bits as long as the result's last kept
// bit is at or above guard bit 0: a gap of 2 or more loses at most one
// leading bit (the kept bits start at guard bit 5 or higher), and a gap of 0
// or 1 loses nothing (sticky 0). Gaps of 32..63 keep only the sticky (Y
// shifted out entirely, the result one below X when subtracting), gaps of 64
// or more drop Y, as the scalar core does.
#pragma once
#include <emmintrin.h>

#include "common/types.h"

namespace ps2::ps2f::simd {

/// Values and per-lane flags (ps2f::Flag Z/S/U/O in each lane's low bits).
struct R4 {
    __m128i v;
    __m128i f;
};

namespace detail {

inline __m128i c32(u32 x) { return _mm_set1_epi32(static_cast<int>(x)); }
/// m ? a : b, lane by lane (m all ones or all zeros).
inline __m128i sel(__m128i m, __m128i a, __m128i b) {
    return _mm_or_si128(_mm_and_si128(m, a), _mm_andnot_si128(m, b));
}
inline __m128i is_zero(__m128i x) { return _mm_cmpeq_epi32(x, _mm_setzero_si128()); }
inline __m128i flag_if(__m128i m, u32 flag) { return _mm_and_si128(m, c32(flag)); }
/// Lane bit 31 -> all ones / zeros.
inline __m128i sign_mask(__m128i x) { return _mm_srai_epi32(x, 31); }
/// 2^k per lane, k in [0, 31] (2^31 as the bit pattern 0x80000000).
inline __m128i pow2(__m128i k) {
    return _mm_cvttps_epi32(_mm_castsi128_ps(_mm_slli_epi32(_mm_add_epi32(k, c32(127)), 23)));
}
/// Even (0, 2) and odd (1, 3) lanes' 64-bit results -> their low 32 bits in lane order.
inline __m128i join_lo(__m128i even, __m128i odd) {
    return _mm_unpacklo_epi32(_mm_shuffle_epi32(even, _MM_SHUFFLE(0, 0, 2, 0)),
                              _mm_shuffle_epi32(odd, _MM_SHUFFLE(0, 0, 2, 0)));
}
/// Low 32 bits of a * b per lane (unsigned).
inline __m128i mul_lo(__m128i a, __m128i b) {
    return join_lo(_mm_mul_epu32(a, b), _mm_mul_epu32(_mm_srli_epi64(a, 32), _mm_srli_epi64(b, 32)));
}
/// Index of the top set bit of each lane, x in [1, 2^31).
inline __m128i top_bit(__m128i x) {
    const __m128i e = _mm_sub_epi32(_mm_srli_epi32(_mm_castps_si128(_mm_cvtepi32_ps(x)), 23), c32(127));
    const __m128i e30 = sel(_mm_cmpgt_epi32(e, c32(30)), c32(30), e);  // x < 2^31 always
    return _mm_add_epi32(e30, _mm_cmplt_epi32(x, pow2(e30)));          // rounded up: one less
}

}  // namespace detail

/// Exactly ps2f::add on each lane (raw bits in, sanitize implied).
inline R4 add4(__m128i a, __m128i b) {
    using namespace detail;
    const __m128i mag = c32(0x7FFFFFFFu), mant = c32(0x7FFFFFu), hidden = c32(0x800000u), ff = c32(0xFFu);
    const __m128i swap = _mm_cmpgt_epi32(_mm_and_si128(b, mag), _mm_and_si128(a, mag));
    const __m128i x = sel(swap, b, a), y = sel(swap, a, b);
    const __m128i ex = _mm_and_si128(_mm_srli_epi32(x, 23), ff);
    const __m128i ey = _mm_and_si128(_mm_srli_epi32(y, 23), ff);
    const __m128i sign = _mm_and_si128(x, c32(0x80000000u));
    const __m128i X = _mm_slli_epi32(_mm_or_si128(_mm_and_si128(x, mant), hidden), 6);
    const __m128i my = _mm_andnot_si128(is_zero(ey), _mm_or_si128(_mm_and_si128(y, mant), hidden));
    const __m128i Y0 = _mm_slli_epi32(my, 6);
    const __m128i gap = _mm_sub_epi32(ex, ey);
    // Y0 * 2^(31 - gap) for gap <= 31: bits 31.. are Y >> gap, bits 0..30 the lost ones.
    const __m128i far = _mm_cmpgt_epi32(gap, c32(31));
    const __m128i K = pow2(_mm_andnot_si128(far, _mm_sub_epi32(c32(31), gap)));
    const __m128i pe = _mm_mul_epu32(Y0, K);
    const __m128i po = _mm_mul_epu32(_mm_srli_epi64(Y0, 32), _mm_srli_epi64(K, 32));
    const __m128i low31 = _mm_set_epi32(0, 0x7FFFFFFF, 0, 0x7FFFFFFF);
    const __m128i Y = _mm_andnot_si128(far, join_lo(_mm_srli_epi64(pe, 31), _mm_srli_epi64(po, 31)));
    const __m128i lost = join_lo(_mm_and_si128(pe, low31), _mm_and_si128(po, low31));
    // Sticky: lost bits (gap <= 31), any mantissa (gap 32..63), none beyond.
    __m128i st = _mm_andnot_si128(is_zero(lost), c32(1));
    st = sel(far, _mm_andnot_si128(is_zero(my), c32(1)), st);
    st = _mm_andnot_si128(_mm_cmpgt_epi32(gap, c32(63)), st);
    // Same signs: X + Y; opposite: X - Y - sticky (X is the larger magnitude).
    const __m128i opp = sign_mask(_mm_xor_si128(x, y));
    const __m128i R0 = sel(opp, _mm_sub_epi32(_mm_sub_epi32(X, Y), st), _mm_add_epi32(X, Y));
    const __m128i rzero = is_zero(R0);
    // Normalise: top bit p to bit 30; biased = ex + p - 29.
    const __m128i p = top_bit(_mm_or_si128(R0, rzero));  // (a zero lane is replaced below)
    const __m128i Rn = mul_lo(R0, pow2(_mm_sub_epi32(c32(30), p)));
    const __m128i biased = _mm_add_epi32(ex, _mm_sub_epi32(p, c32(29)));
    const __m128i m = _mm_and_si128(_mm_srli_epi32(Rn, 7), mant);
    const __m128i sflag = flag_if(sign_mask(sign), 2u);
    const __m128i ovf = _mm_cmpgt_epi32(biased, c32(255));
    const __m128i unf = _mm_cmplt_epi32(biased, c32(1));
    __m128i v = _mm_or_si128(_mm_or_si128(sign, _mm_slli_epi32(biased, 23)), m);
    __m128i f = sflag;
    v = sel(unf, sign, v);
    f = sel(unf, _mm_or_si128(sflag, c32(4u | 1u)), f);
    v = sel(ovf, _mm_or_si128(sign, mag), v);
    f = sel(ovf, _mm_or_si128(sflag, c32(8u)), f);
    v = _mm_andnot_si128(rzero, v);
    f = sel(rzero, c32(1u), f);
    // Both read as zero: +0 unless both are -0.
    const __m128i bz = is_zero(ex);
    const __m128i s0 = _mm_and_si128(_mm_and_si128(a, b), c32(0x80000000u));
    v = sel(bz, s0, v);
    f = sel(bz, _mm_or_si128(c32(1u), flag_if(sign_mask(s0), 2u)), f);
    return R4{v, f};
}

inline R4 sub4(__m128i a, __m128i b) { return add4(a, _mm_xor_si128(b, detail::c32(0x80000000u))); }

/// Exactly ps2f::mul on each lane.
inline R4 mul4(__m128i a, __m128i b) {
    using namespace detail;
    const __m128i mant = c32(0x7FFFFFu), hidden = c32(0x800000u), ff = c32(0xFFu);
    const __m128i ea = _mm_and_si128(_mm_srli_epi32(a, 23), ff);
    const __m128i eb = _mm_and_si128(_mm_srli_epi32(b, 23), ff);
    const __m128i sign = _mm_and_si128(_mm_xor_si128(a, b), c32(0x80000000u));
    const __m128i zero = _mm_or_si128(is_zero(ea), is_zero(eb));
    const __m128i ma = _mm_or_si128(_mm_and_si128(a, mant), hidden);
    const __m128i mb = _mm_or_si128(_mm_and_si128(b, mant), hidden);
    // 48-bit products of lanes 0/2 and 1/3; the top bit is 46 or 47.
    const __m128i pe = _mm_mul_epu32(ma, mb);
    const __m128i po = _mm_mul_epu32(_mm_srli_epi64(ma, 32), _mm_srli_epi64(mb, 32));
    const __m128i m23 = join_lo(_mm_srli_epi64(pe, 23), _mm_srli_epi64(po, 23));
    const __m128i hi = join_lo(_mm_srli_epi64(pe, 47), _mm_srli_epi64(po, 47));  // 0 or 1
    // P >> (23 + hi) = m23 >> hi.
    const __m128i m = _mm_and_si128(sel(_mm_cmpeq_epi32(hi, c32(1)), _mm_srli_epi32(m23, 1), m23), mant);
    const __m128i biased = _mm_sub_epi32(_mm_add_epi32(_mm_add_epi32(ea, eb), hi), c32(127));
    const __m128i sflag = flag_if(sign_mask(sign), 2u);
    const __m128i ovf = _mm_cmpgt_epi32(biased, c32(255));
    const __m128i unf = _mm_cmplt_epi32(biased, c32(1));
    __m128i v = _mm_or_si128(_mm_or_si128(sign, _mm_slli_epi32(biased, 23)), m);
    __m128i f = sflag;
    v = sel(unf, sign, v);
    f = sel(unf, _mm_or_si128(sflag, c32(4u | 1u)), f);
    v = sel(ovf, _mm_or_si128(sign, c32(0x7FFFFFFFu)), v);
    f = sel(ovf, _mm_or_si128(sflag, c32(8u)), f);
    v = sel(zero, sign, v);
    f = sel(zero, _mm_or_si128(sflag, c32(1u)), f);
    return R4{v, f};
}

/// vu_alu.h fmadd on each lane: acc + (a * b), the product truncated first;
/// an overflowing product is the result; the product's U is kept.
inline R4 madd4(__m128i acc, __m128i a, __m128i b) {
    using namespace detail;
    const R4 p = mul4(a, b);
    const R4 s = add4(acc, p.v);
    const __m128i o = is_zero(_mm_and_si128(p.f, c32(8u)));  // all ones = no overflow
    return R4{sel(o, s.v, p.v), sel(o, _mm_or_si128(s.f, _mm_and_si128(p.f, c32(4u))), p.f)};
}

/// vu_alu.h fmsub on each lane: acc - (a * b); an overflowing product gives
/// its negation with O (and S when the negation is negative).
inline R4 msub4(__m128i acc, __m128i a, __m128i b) {
    using namespace detail;
    const R4 p = mul4(a, b);
    const __m128i neg = _mm_xor_si128(p.v, c32(0x80000000u));
    const R4 s = add4(acc, neg);
    const __m128i o = is_zero(_mm_and_si128(p.f, c32(8u)));
    const __m128i of = _mm_or_si128(c32(8u), flag_if(sign_mask(neg), 2u));
    return R4{sel(o, s.v, neg), sel(o, _mm_or_si128(s.f, _mm_and_si128(p.f, c32(4u))), of)};
}

}  // namespace ps2::ps2f::simd
