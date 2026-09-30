// The AVX-512 four-lane kernels as inline functions (M9, DECISIONS #86), so
// callers compiled for AVX-512 (the VU's specialized upper handlers,
// vu_ops_upper.cpp) inline them. Contract, proof sketch and the lanes that
// go to the integer kernels: ps2float_avx512.h. Call them only when
// ps2f::avx512::available() is true, from a function with
// __attribute__((target("avx512f"))).
#pragma once
#include <immintrin.h>

#include "common/ps2float_simd.h"

namespace ps2::ps2f::avx512::inl {

using simd::R4;

#define PS2F_AVX512 __attribute__((target("avx512f"))) inline

namespace d = simd::detail;

inline constexpr int kRz = _MM_FROUND_TO_ZERO | _MM_FROUND_NO_EXC;

inline __m128i expo(__m128i x) { return _mm_and_si128(_mm_srli_epi32(x, 23), d::c32(0xFFu)); }
/// Exponent-field-0 lanes -> signed zero (the PS2 reads them as zero).
inline __m128i sanitize(__m128i x, __m128i e) {
    return d::sel(d::is_zero(e), _mm_and_si128(x, d::c32(0x80000000u)), x);
}
inline bool any(__m128i m) { return _mm_movemask_epi8(m) != 0; }

/// Lanes an add of a, b cannot take on the host (see ps2float_avx512.h).
inline __m128i add_unsafe(__m128i ea, __m128i eb) {
    const __m128i big = _mm_or_si128(_mm_cmpgt_epi32(ea, d::c32(253)), _mm_cmpgt_epi32(eb, d::c32(253)));
    const __m128i both = _mm_andnot_si128(_mm_or_si128(d::is_zero(ea), d::is_zero(eb)), d::c32(0xFFFFFFFFu));
    const __m128i diff = _mm_sub_epi32(ea, eb);
    const __m128i far =
        _mm_or_si128(_mm_cmpgt_epi32(diff, d::c32(63)), _mm_cmplt_epi32(diff, d::c32(static_cast<u32>(-63))));
    return _mm_or_si128(big, _mm_and_si128(both, far));
}

/// Lanes a product of a, b cannot take on the host.
inline __m128i mul_unsafe(__m128i ea, __m128i eb) {
    const __m128i both = _mm_andnot_si128(_mm_or_si128(d::is_zero(ea), d::is_zero(eb)), d::c32(0xFFFFFFFFu));
    const __m128i s = _mm_add_epi32(ea, eb);
    const __m128i out = _mm_or_si128(_mm_cmplt_epi32(s, d::c32(128)), _mm_cmpgt_epi32(s, d::c32(380)));
    // Exponent 255 is Inf/NaN on the host even against a zero (0 * Inf).
    const __m128i e255 = _mm_or_si128(_mm_cmpeq_epi32(ea, d::c32(255)), _mm_cmpeq_epi32(eb, d::c32(255)));
    return _mm_or_si128(_mm_and_si128(both, out), e255);
}

PS2F_AVX512 __m128i host_add(__m128i a, __m128i b) {
    const __m512 r = _mm512_add_round_ps(_mm512_zextps128_ps512(_mm_castsi128_ps(a)),
                                         _mm512_zextps128_ps512(_mm_castsi128_ps(b)), kRz);
    return _mm_castps_si128(_mm512_castps512_ps128(r));
}
PS2F_AVX512 __m128i host_mul(__m128i a, __m128i b) {
    const __m512 r = _mm512_mul_round_ps(_mm512_zextps128_ps512(_mm_castsi128_ps(a)),
                                         _mm512_zextps128_ps512(_mm_castsi128_ps(b)), kRz);
    return _mm_castps_si128(_mm512_castps512_ps128(r));
}

/// Flags of a host sum: zero -> Z (and S for -0), a denormal -> the signed
/// zero with U|Z, else S from the sign.
inline R4 add_flags(__m128i r) {
    const __m128i sign = _mm_and_si128(r, d::c32(0x80000000u));
    const __m128i sflag = _mm_and_si128(d::sign_mask(sign), d::c32(2u));
    const __m128i zero = d::is_zero(_mm_and_si128(r, d::c32(0x7FFFFFFFu)));
    const __m128i denorm = _mm_andnot_si128(zero, d::is_zero(expo(r)));
    const __m128i v = d::sel(denorm, sign, r);
    __m128i f = d::sel(zero, _mm_or_si128(sflag, d::c32(1u)), sflag);
    f = d::sel(denorm, _mm_or_si128(sflag, d::c32(4u | 1u)), f);
    return R4{v, f};
}

/// Product lanes (inputs sanitized, safe lanes): zero -> Z|S, else S.
inline R4 mul_flags(__m128i r) {
    const __m128i sflag = _mm_and_si128(d::sign_mask(r), d::c32(2u));
    const __m128i zero = d::is_zero(_mm_and_si128(r, d::c32(0x7FFFFFFFu)));
    return R4{r, d::sel(zero, _mm_or_si128(sflag, d::c32(1u)), sflag)};
}

PS2F_AVX512 R4 add4(__m128i a, __m128i b) {
    const __m128i ea = expo(a), eb = expo(b);
    if (any(add_unsafe(ea, eb))) return simd::add4(a, b);
    return add_flags(host_add(sanitize(a, ea), sanitize(b, eb)));
}

PS2F_AVX512 R4 sub4(__m128i a, __m128i b) { return add4(a, _mm_xor_si128(b, d::c32(0x80000000u))); }

PS2F_AVX512 R4 mul4(__m128i a, __m128i b) {
    const __m128i ea = expo(a), eb = expo(b);
    if (any(mul_unsafe(ea, eb))) return simd::mul4(a, b);
    return mul_flags(host_mul(sanitize(a, ea), sanitize(b, eb)));
}

PS2F_AVX512 R4 madd4(__m128i acc, __m128i a, __m128i b) {
    const __m128i ea = expo(a), eb = expo(b);
    if (any(mul_unsafe(ea, eb))) return simd::madd4(acc, a, b);
    const __m128i p = host_mul(sanitize(a, ea), sanitize(b, eb));  // exact; zero only if an input is
    const __m128i ec = expo(acc), ep = expo(p);
    if (any(add_unsafe(ec, ep))) return simd::madd4(acc, a, b);
    return add_flags(host_add(sanitize(acc, ec), p));
}

PS2F_AVX512 R4 msub4(__m128i acc, __m128i a, __m128i b) {
    const __m128i ea = expo(a), eb = expo(b);
    if (any(mul_unsafe(ea, eb))) return simd::msub4(acc, a, b);
    const __m128i p = _mm_xor_si128(host_mul(sanitize(a, ea), sanitize(b, eb)), d::c32(0x80000000u));
    const __m128i ec = expo(acc), ep = expo(p);
    if (any(add_unsafe(ec, ep))) return simd::msub4(acc, a, b);
    return add_flags(host_add(sanitize(acc, ec), p));
}

#undef PS2F_AVX512

}  // namespace ps2::ps2f::avx512::inl
