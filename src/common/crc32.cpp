#include "common/crc32.h"

#include <array>

namespace ps2 {

namespace {

constexpr u32 kPoly = 0xEDB88320u;  // reflected IEEE 802.3 / zlib polynomial
constexpr u32 kAllOnes = 0xFFFFFFFFu;

constexpr std::array<u32, 256> make_table() {
    std::array<u32, 256> t{};
    for (u32 i = 0; i < 256; ++i) {
        u32 c = i;
        for (int bit = 0; bit < 8; ++bit) {
            c = (c & 1u) ? (kPoly ^ (c >> 1)) : (c >> 1);
        }
        t[i] = c;
    }
    return t;
}

constexpr std::array<u32, 256> kTable = make_table();

}  // namespace

u32 crc32_init() {
    return kAllOnes;
}

u32 crc32_update(u32 state, const void* data, size_t len) {
    const u8* p = static_cast<const u8*>(data);
    for (size_t i = 0; i < len; ++i) {
        state = kTable[(state ^ p[i]) & 0xFFu] ^ (state >> 8);
    }
    return state;
}

u32 crc32_final(u32 state) {
    return state ^ kAllOnes;
}

u32 crc32(const void* data, size_t len, u32 seed) {
    return crc32_final(crc32_update(~seed, data, len));
}

}  // namespace ps2
