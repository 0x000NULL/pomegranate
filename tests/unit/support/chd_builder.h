// In-memory CHD builder for the disc/ CHD hardening tests: just enough of a
// v4 or v5 file for libchdr's chd_open to accept it, with the map entries
// chosen per hunk so a test can hand ps2emu a crafted (hostile) map. The
// spec is libchdr itself: header_read (field offsets), map_read and
// map_extract (the v4 map), decompress_v5_map (the v5 raw map) and
// chd_open_core_file_callbacks (what open validates).
#pragma once
#include <cstring>
#include <vector>

#include "common/types.h"

namespace ps2::disc::testsupport {

/// 2048-byte hunks: with no metadata, header_guess_unitbytes falls back to
/// unitbytes == hunkbytes, so ps2emu treats the file as a DVD CHD with one
/// logical sector per hunk (LBA == hunk index).
inline constexpr u32 kChdHunkBytes = 2048;

/// v3/v4 map entry types (libchdr's V34_MAP_ENTRY_TYPE_*).
enum class ChdV4Map : u8 { Uncompressed = 2, SelfHunk = 4, ParentHunk = 5 };

struct ChdV4Hunk {
    ChdV4Map type = ChdV4Map::Uncompressed;
    u32 target = 0;  // SelfHunk / ParentHunk: the hunk it points at
};

/// Byte `i` of uncompressed hunk `hunk`: distinct per hunk and offset, so a
/// read of the wrong hunk is caught by comparing contents.
inline u8 chd_hunk_byte(u32 hunk, u32 i) { return static_cast<u8>(hunk * 29u + i * 7u + (i >> 8)); }

inline void chd_put_be(std::vector<u8>& v, size_t off, u64 val, int bytes) {
    for (int b = 0; b < bytes; ++b) v[off + b] = static_cast<u8>(val >> (8 * (bytes - 1 - b)));
}

/// A v4 CHD (CHD_V4_HEADER_SIZE = 108 bytes, big-endian):
///   0 "MComprHD", 8 header length, 12 version, 16 flags (0: no parent),
///   20 compression (CHDCOMPRESSION_*), 24 totalhunks, 28 logicalbytes (u64),
///   36 metaoffset (u64, 0: no metadata), 44 hunkbytes, 48/68/88 sha1,
///   parentsha1, rawsha1 (zero: nothing checks them on open).
/// Then one 16-byte map entry per hunk (map_extract: offset u64, crc u32,
/// length u24, flags u8 = type | MAP_ENTRY_FLAG_NO_CRC), the 16-byte
/// END_OF_LIST_COOKIE, and one 2048-byte data slot per hunk (filled with
/// chd_hunk_byte; only Uncompressed entries point at theirs).
inline std::vector<u8> build_chd_v4(const std::vector<ChdV4Hunk>& hunks, u32 compression = 0) {
    constexpr size_t kHeader = 108, kEntry = 16;
    const size_t n = hunks.size();
    const size_t data_base = kHeader + (n + 1) * kEntry;
    std::vector<u8> f(data_base + n * kChdHunkBytes, 0);

    std::memcpy(f.data(), "MComprHD", 8);
    chd_put_be(f, 8, kHeader, 4);
    chd_put_be(f, 12, 4, 4);
    chd_put_be(f, 20, compression, 4);
    chd_put_be(f, 24, n, 4);
    chd_put_be(f, 28, static_cast<u64>(n) * kChdHunkBytes, 8);
    chd_put_be(f, 44, kChdHunkBytes, 4);

    for (size_t h = 0; h < n; ++h) {
        const size_t e = kHeader + h * kEntry;
        const bool raw = hunks[h].type == ChdV4Map::Uncompressed;
        chd_put_be(f, e + 0, raw ? data_base + h * kChdHunkBytes : hunks[h].target, 8);
        chd_put_be(f, e + 12, raw ? kChdHunkBytes : 0, 2);  // length low 16 bits; byte 14 stays 0
        f[e + 15] = static_cast<u8>(static_cast<u8>(hunks[h].type) | 0x10);  // | MAP_ENTRY_FLAG_NO_CRC
        for (u32 i = 0; i < kChdHunkBytes; ++i) f[data_base + h * kChdHunkBytes + i] = chd_hunk_byte(u32(h), i);
    }
    std::memcpy(f.data() + kHeader + n * kEntry, "EndOfListCookie", 16);  // 15 chars + NUL
    return f;
}

/// A one-hunk v5 CHD (CHD_V5_HEADER_SIZE = 124 bytes, big-endian):
///   0 "MComprHD", 8 header length, 12 version, 16..31 compression[0..3]
///   (CHD_CODEC_* tags), 32 logicalbytes (u64), 40 mapoffset (u64),
///   48 metaoffset (u64, 0), 56 hunkbytes, 60 unitbytes, 64/84/104 rawsha1,
///   sha1, parentsha1 (zero parentsha1: no parent).
/// With compression[0] == CHD_CODEC_NONE the map is decompress_v5_map's raw
/// form, one 4-byte big-endian entry per hunk (the hunk's file offset in
/// hunkbytes units), and chd_open succeeds whatever compression[1..3] name.
/// With compression[0] != NONE the map is the Huffman-coded form and this
/// writes no valid one (all zero), so libchdr's own map decode refuses it.
inline std::vector<u8> build_chd_v5(const u32 (&codecs)[4]) {
    constexpr size_t kHeader = 124;
    std::vector<u8> f(2 * kChdHunkBytes, 0);  // header + map in hunk-sized slot 0, the data in slot 1
    std::memcpy(f.data(), "MComprHD", 8);
    chd_put_be(f, 8, kHeader, 4);
    chd_put_be(f, 12, 5, 4);
    for (int i = 0; i < 4; ++i) chd_put_be(f, 16 + 4 * i, codecs[i], 4);
    chd_put_be(f, 32, kChdHunkBytes, 8);
    chd_put_be(f, 40, kHeader, 8);
    chd_put_be(f, 56, kChdHunkBytes, 4);
    chd_put_be(f, 60, kChdHunkBytes, 4);
    chd_put_be(f, kHeader, 1, 4);  // hunk 0 is at file offset 1 * hunkbytes
    for (u32 i = 0; i < kChdHunkBytes; ++i) f[kChdHunkBytes + i] = chd_hunk_byte(0, i);
    return f;
}

}  // namespace ps2::disc::testsupport
