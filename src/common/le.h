// Little-endian loads and stores on byte buffers: disc structures, ELF/IRX
// images, memory card images. One copy instead of one per parser (H1).
#pragma once
#include <cstddef>
#include <span>

#include "common/types.h"

namespace ps2 {

inline u16 le16(const u8* p) { return static_cast<u16>(p[0] | (static_cast<u16>(p[1]) << 8)); }
inline u32 le32(const u8* p) {
    return static_cast<u32>(p[0]) | (static_cast<u32>(p[1]) << 8) | (static_cast<u32>(p[2]) << 16) |
           (static_cast<u32>(p[3]) << 24);
}
inline void put_le32(u8* p, u32 v) {
    for (int i = 0; i < 4; ++i) p[i] = static_cast<u8>(v >> (8 * i));
}

inline u16 le16(std::span<const u8> d, size_t off) { return le16(&d[off]); }
inline u32 le32(std::span<const u8> d, size_t off) { return le32(&d[off]); }
inline void put_le32(std::span<u8> d, size_t off, u32 v) { put_le32(&d[off], v); }

}  // namespace ps2
