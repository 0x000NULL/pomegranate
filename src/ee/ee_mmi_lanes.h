// Header-only saturation and lane helpers for the R5900 MMI (128-bit SIMD)
// instructions. Shared by ee_mmi.cpp and the unit tests so a test can state
// its expectation with the same clamp the implementation uses.
//
// Every helper computes in a wider type and clamps; nothing here can
// overflow a signed type (UBSan-clean). Lane order follows common/types.h:
// b[0]/h[0]/w[0] is the lowest address.
#pragma once
#include <bit>

#include "common/types.h"

namespace ps2::ee::lanes {

// --- saturation ---------------------------------------------------------------

constexpr s32 sat_s8(s32 v) { return v < -128 ? -128 : (v > 127 ? 127 : v); }
constexpr s32 sat_s16(s32 v) { return v < -32768 ? -32768 : (v > 32767 ? 32767 : v); }
constexpr s64 sat_s32(s64 v) {
    return v < -2147483648LL ? -2147483648LL : (v > 2147483647LL ? 2147483647LL : v);
}
/// Unsigned clamps take a signed wider input so "below zero" (PSUBU*) and
/// "above max" (PADDU*) are both one comparison away.
constexpr u32 sat_u8(s32 v) { return v < 0 ? 0u : (v > 255 ? 255u : static_cast<u32>(v)); }
constexpr u32 sat_u16(s32 v) { return v < 0 ? 0u : (v > 65535 ? 65535u : static_cast<u32>(v)); }
constexpr u32 sat_u32(s64 v) {
    return v < 0 ? 0u : (v > 0xFFFFFFFFLL ? 0xFFFFFFFFu : static_cast<u32>(v));
}

// --- lane casts -----------------------------------------------------------------

constexpr s32 s8_of(u8 v) { return static_cast<s32>(static_cast<s8>(v)); }
constexpr s32 s16_of(u16 v) { return static_cast<s32>(static_cast<s16>(v)); }
constexpr s32 s32_of(u32 v) { return static_cast<s32>(v); }
/// |v| with the saturating rule PABSH/PABSW use: |MIN| = MAX.
constexpr s32 abs_sat_s16(s32 v) { return v == -32768 ? 32767 : (v < 0 ? -v : v); }
constexpr s64 abs_sat_s32(s64 v) { return v == -2147483648LL ? 2147483647LL : (v < 0 ? -v : v); }

/// PLZCW per word: number of leading bits equal to the sign bit, minus one
/// (0 -> 31, -1 -> 31, 1 -> 30).
constexpr u32 plzc(u32 v) {
    const u32 x = (v & 0x80000000u) ? ~v : v;
    return static_cast<u32>(std::countl_zero(x)) - 1u;
}

/// PEXT5: 1:5:5:5 (bit 15, 14..10, 9..5, 4..0) of the low halfword expands
/// to 8:8:8:8 with each field left-justified in its byte.
constexpr u32 pext5(u32 v) {
    return ((v & 0x1Fu) << 3) | (((v >> 5) & 0x1Fu) << 11) | (((v >> 10) & 0x1Fu) << 19) |
           ((v & 0x8000u) << 16);
}
/// PPAC5: the inverse; keeps the top 5 bits of each byte and bit 31.
constexpr u32 ppac5(u32 v) {
    return ((v >> 3) & 0x1Fu) | (((v >> 11) & 0x1Fu) << 5) | (((v >> 19) & 0x1Fu) << 10) |
           ((v >> 31) << 15);
}

// --- per-lane iteration -----------------------------------------------------------

template <class F>
u128 map_b(const u128& a, const u128& b, F f) {
    u128 r{};
    for (unsigned i = 0; i < 16; ++i) r.b[i] = static_cast<u8>(f(a.b[i], b.b[i]));
    return r;
}
template <class F>
u128 map_h(const u128& a, const u128& b, F f) {
    u128 r{};
    for (unsigned i = 0; i < 8; ++i) r.h[i] = static_cast<u16>(f(a.h[i], b.h[i]));
    return r;
}
template <class F>
u128 map_w(const u128& a, const u128& b, F f) {
    u128 r{};
    for (unsigned i = 0; i < 4; ++i) r.w[i] = static_cast<u32>(f(a.w[i], b.w[i]));
    return r;
}
template <class F>
u128 map1_h(const u128& a, F f) {
    u128 r{};
    for (unsigned i = 0; i < 8; ++i) r.h[i] = static_cast<u16>(f(a.h[i]));
    return r;
}
template <class F>
u128 map1_w(const u128& a, F f) {
    u128 r{};
    for (unsigned i = 0; i < 4; ++i) r.w[i] = static_cast<u32>(f(a.w[i]));
    return r;
}

}  // namespace ps2::ee::lanes
