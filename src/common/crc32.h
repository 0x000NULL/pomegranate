// Standard IEEE CRC-32 (the zlib / Ethernet / PNG / gzip polynomial
// 0xEDB88320 in reflected form; init 0xFFFFFFFF, final XOR 0xFFFFFFFF).
// Zlib-compatible: crc32(data, len, seed) matches zlib's crc32(seed, data,
// len) bit for bit, including the chaining convention (seed = 0 starts a
// new checksum; passing back a previously-returned value continues it).
#pragma once
#include <cstddef>

#include "common/types.h"

namespace ps2 {

/// One-shot checksum. `seed` is 0 to start a new checksum, or a value this
/// function previously returned to continue it over a later, possibly
/// non-contiguous, buffer: crc32(b, lb, crc32(a, la)) == crc32(a+b, la+lb).
u32 crc32(const void* data, size_t len, u32 seed = 0);

/// Streaming form, for hashing data as it arrives (e.g. frame buffers or
/// savestate bytes) without buffering it. `crc32(data, len, seed)` above is
/// exactly `crc32_final(crc32_update(~seed, data, len))` (bitwise NOT: it
/// un-finalizes `seed` back to the raw working state, and ~0 == 0xFFFFFFFF
/// == crc32_init(), so seed == 0 "starts fresh" falls out of the same
/// formula with no special case); use these directly to fold multiple
/// chunks with only one final-XOR at the end instead of one per chunk.
u32 crc32_init();
u32 crc32_update(u32 state, const void* data, size_t len);
u32 crc32_final(u32 state);

}  // namespace ps2
