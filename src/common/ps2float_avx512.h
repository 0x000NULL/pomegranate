// Four-lane ps2float add / sub / mul / madd / msub on the host's float unit
// (M9, DECISIONS #86, user decision 2026-09-29): AVX-512 add / multiply with
// per-instruction round-toward-zero ({rz-sae}: no MXCSR state is read or
// written for the rounding, no exception is raised). Every lane's value and
// Z/S/U/O flags are exactly those of the scalar ps2f::add / sub / mul
// (ps2float.h) and vu_alu.h's fmadd / fmsub; tests/unit/
// ps2float_simd_test.cpp proves it lane by lane. This is the one place a
// host float operation computes guest values; everything else keeps the
// integer rule.
//
// Why truncating IEEE arithmetic is the PS2's. For two normal operands
// whose result stays a normal number, IEEE round-toward-zero returns the
// exact result truncated to 24 bits, and the PS2 multiplier and adder are
// exact truncation too (ps2float.h: the product of the 24-bit mantissas;
// the sum with 64 guard bits, exact for every exponent gap up to 63). The
// lanes where the two differ are handled apart:
//   - exponent-field-0 inputs are zeros on the PS2 (denormal encodings
//     included): they are made signed zeros before the host operation;
//   - exponent-255 operands are ordinary values on the PS2 and Inf/NaN on
//     the host; a sum with an operand at exponent 254 or more, or a
//     product whose exponent could leave [1, 254], may need exponent 255 or
//     overflow; an add whose exponent gap is 64 or more drops the smaller
//     operand on the PS2 (the host would subtract one ulp): a vector with
//     any such lane goes to the exact integer kernels (ps2float_simd.h);
//   - a sum below 2^-126 is a host denormal (a nonzero exact result of two
//     normals is at least 2^-149, so it never truncates to zero): it
//     becomes the PS2's signed zero with U.
// The host must run with MXCSR FTZ and DAZ clear (the default): available()
// checks it and the CPU / OS support once.
#pragma once
#include "common/ps2float_simd.h"

namespace ps2::ps2f::avx512 {

/// True when this host can run the kernels below (AVX-512F with OS support,
/// MXCSR FTZ / DAZ clear). Checked once.
bool available();
/// Whether vu_alu's FMAC ops use these kernels (default: available()).
/// Tests turn it off to run the integer kernels on an AVX-512 host.
bool enabled();
void set_enabled(bool on);

simd::R4 add4(__m128i a, __m128i b);
simd::R4 sub4(__m128i a, __m128i b);
simd::R4 mul4(__m128i a, __m128i b);
simd::R4 madd4(__m128i acc, __m128i a, __m128i b);
simd::R4 msub4(__m128i acc, __m128i a, __m128i b);

}  // namespace ps2::ps2f::avx512
