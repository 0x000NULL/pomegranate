#include "common/ps2float_avx512.h"

#include "common/ps2float_avx512_inl.h"

// Contract and proof sketch in ps2float_avx512.h; the kernels themselves
// are the inline ones in ps2float_avx512_inl.h, wrapped here for callers
// not compiled for AVX-512. Callers check available() / enabled().

namespace ps2::ps2f::avx512 {

namespace {

bool check_available() {
    __builtin_cpu_init();
    if (!__builtin_cpu_supports("avx512f")) return false;
    const unsigned csr = _mm_getcsr();
    return (csr & ((1u << 15) | (1u << 6))) == 0;  // FTZ, DAZ
}

}  // namespace

bool available() {
    static const bool ok = check_available();
    return ok;
}

namespace {
bool g_enabled = available();
}

bool enabled() { return g_enabled; }
void set_enabled(bool on) { g_enabled = on && available(); }

__attribute__((target("avx512f"))) simd::R4 add4(__m128i a, __m128i b) { return inl::add4(a, b); }
__attribute__((target("avx512f"))) simd::R4 sub4(__m128i a, __m128i b) { return inl::sub4(a, b); }
__attribute__((target("avx512f"))) simd::R4 mul4(__m128i a, __m128i b) { return inl::mul4(a, b); }
__attribute__((target("avx512f"))) simd::R4 madd4(__m128i acc, __m128i a, __m128i b) {
    return inl::madd4(acc, a, b);
}
__attribute__((target("avx512f"))) simd::R4 msub4(__m128i acc, __m128i a, __m128i b) {
    return inl::msub4(acc, a, b);
}

}  // namespace ps2::ps2f::avx512
