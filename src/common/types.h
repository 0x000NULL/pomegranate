// Core scalar types shared by every subsystem.
#pragma once
#include <cstddef>
#include <cstdint>

namespace ps2 {

using u8 = std::uint8_t;
using u16 = std::uint16_t;
using u32 = std::uint32_t;
using u64 = std::uint64_t;
using s8 = std::int8_t;
using s16 = std::int16_t;
using s32 = std::int32_t;
using s64 = std::int64_t;

/// 128-bit quadword, the EE's native GPR / LQ / SQ / DMA unit. Little-endian
/// lane order: w[0] is the lowest address / the x component.
///   d = doublewords, w = words, h = halfwords, b = bytes.
union alignas(16) u128 {
    u64 d[2];
    u32 w[4];
    u16 h[8];
    u8 b[16];
};
static_assert(sizeof(u128) == 16);

/// Master clock unit: EE cycles (294.912 MHz). Signed so deltas are safe.
using Cycles = std::int64_t;

}  // namespace ps2

// Assertions are active in the Check (sanitizer) build only; the release core
// never aborts on guest behaviour, it logs and continues.
#if defined(PS2EMU_CHECK)
#include <cstdio>
#include <cstdlib>
#define PS2_ASSERT(cond)                                                                        \
    do {                                                                                        \
        if (!(cond)) {                                                                          \
            std::fprintf(stderr, "PS2_ASSERT failed: %s (%s:%d)\n", #cond, __FILE__, __LINE__); \
            std::abort();                                                                       \
        }                                                                                       \
    } while (0)
#else
#define PS2_ASSERT(cond)    \
    do {                    \
        (void)sizeof(cond); \
    } while (0)
#endif
