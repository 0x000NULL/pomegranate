// GS local-memory layout as data (DECISIONS #47, settled in M8 lane S).
// Every table below is plain data read by GsMemory::locate() (gs_mem.cpp);
// the Swz fast-path lookup tables are generated from locate(), so the
// rasterizer, the transfers and the CRTC all follow these tables.
//
// Model (all formats): memory is 512 pages of 8 KB; a page is 32 blocks of
// 256 bytes; a block is 4 columns of 64 bytes. For pixel (x, y) of a buffer
// at block pointer bp with width bw (64-pixel units):
//   page  = (y / page_h) * pages_per_row(bw) + x / page_w
//   block = (bp + (page mod 512) * 32 + kBlock<fmt>[by][bx]) mod 16384
//           (bx, by = the block's column/row inside the page)
//   unit  = kPixel<bits>[y mod block_h][x mod block_w]
//           (the pixel's index inside the 256-byte block, counted in its own
//           width: words for 32-bit, halfwords for 16-bit, bytes, nibbles)
//   word  = block * 64 + unit / (32 / bits), shift = (unit mod (32 / bits)) * bits
// Units inside a word are little-endian (unit 0 = bits 7..0 for bytes).
//
// What is observable. The GS never exposes raw memory: every write and read
// goes through some format, so only the relations between formats (and the
// block numbering that TBP/CBP/FBP/ZBP address) are hardware facts. PSMCT32
// is the reference frame: its in-block word order (kPixel32) defines "raw
// word n" and every other table is stated relative to it.
//
// Sources (ps2dev/homebrew per PS2EMU_PROMPT_PHASE2 §1, cloned into
// runs/refs/ and grepped for emulator names before opening; no emulator
// code or docs were read). The strongest evidence is game data that is
// uploaded in one format and sampled in another on real hardware:
//  [librw]  github.com/aap/librw src/ps2/ps2raster.cpp (18532c2): the
//           blockmap_* tables (RenderWare PS2 mip-level / palette base
//           pointers) and swizzle(): RenderWare PS2 native textures store T8
//           pre-arranged to be uploaded as PSMCT32 and T4 as PSMCT16, both at
//           half width and height, then sampled as T8/T4 (GTA III/VC/SA data).
//  [openkh] github.com/OpenKH/OpenKh (7a3b945) OpenKh.Kh2/Ps2.Reform32.cs, Reform8.cs,
//           Reform4.cs, Imgd.cs, Ps2.Repl.cs: Kingdom Hearts II "swizzled"
//           IMGD textures are uploaded as PSMCT32 and sampled as T8 (page
//           128x64) or T4 (page 128x128); decode = Decode8/4(Encode32(data)).
//  [linux]  github.com/frno7/linux (ps2-main, 77174dd) drivers/ps2/gs.c
//           gs_psm_ct32_block_address / gs_psm_ct16_block_address and
//           drivers/gpu/drm/gs/gs_tile.c: the PS2 Linux console places PSMT4
//           glyph textures (TBW 0, one block each) and a CT32 CSM1 palette at
//           block addresses after a CT32/CT16 display buffer.
//  [gskit]  gsKit (8ef73d0) ee/gs/src/gsTexture.c gsKit_texture_size (block sizes and
//           the drawn start of each block order), ee/gs/src/gsMisc.c
//           gsKit_setup_tbw, ee/toolkit/src/gsToolkit.c (PNG/BMP CLUT
//           "rotate"), examples/clutcsm/clutcsm.c, examples/linuz-texture.
//  [ps2gl]  ps2gl (881fbae) src/gsmemory.cpp (page sizes per PSM);
//           [ps2stuff] (c8541ba) src/gsmem.cpp (8H/4HL/4HH area sizes);
//           [ps2sdk] (3304cd8) ee/graph/src/graph_vram.c.
// Every pixel of a page was re-derived from [openkh]'s tables and [librw]'s
// swizzle() and compared with these tables (0 mismatches); the relations are
// restated without the tables in tests/unit/gs_mem_xformat_test.cpp.
// ps2tek ("GS Local Memory") gives the 512 x 32 x 4 organisation but no
// arrangement tables; the psdevwiki captures in docs/refs have no GS page.
#pragma once
#include "common/types.h"
#include "gs/gs_state.h"

namespace ps2::gs::swz {

// --- block arrangement inside a page: kBlock<fmt>[block row][block column] ---

// PSMCT32 / PSMCT24 / PSMT8H / PSMT4HL / PSMT4HH (8 x 4 blocks of 8x8 px).
// Cited: [linux] gs_psm_ct32_block_address block[4][8], [librw]
// blockmap_PSMCT32, [openkh] tbl32bc, [gskit] gsKit_texture_size ("0145 /
// 2367"). 8H/4HL/4HH/CT24 share it: [librw] calcOffsets and [ps2stuff]
// CMemArea::XformDimensions give them the 64x32 32-bit page.
inline constexpr u8 kBlockCT32[4][8] = {
    { 0,  1,  4,  5, 16, 17, 20, 21},
    { 2,  3,  6,  7, 18, 19, 22, 23},
    { 8,  9, 12, 13, 24, 25, 28, 29},
    {10, 11, 14, 15, 26, 27, 30, 31},
};
// PSMZ32 / PSMZ24. Cited: [librw] blockmap_PSMZ32 (a data table in a
// library whose game data never uses Z formats, so it is one source that no
// game data exercises). It equals kBlockCT32 with bits 3 and 4 inverted.
inline constexpr u8 kBlockZ32[4][8] = {
    {24, 25, 28, 29,  8,  9, 12, 13},
    {26, 27, 30, 31, 10, 11, 14, 15},
    {16, 17, 20, 21,  0,  1,  4,  5},
    {18, 19, 22, 23,  2,  3,  6,  7},
};
// PSMCT16 (4 x 8 blocks of 16x8 px). Cited: [linux]
// gs_psm_ct16_block_address block[8][4], [librw] blockmap_PSMCT16,
// [gskit] gsKit_texture_size ("02 / 13 / 46 / 57").
inline constexpr u8 kBlockCT16[8][4] = {
    { 0,  2,  8, 10},
    { 1,  3,  9, 11},
    { 4,  6, 12, 14},
    { 5,  7, 13, 15},
    {16, 18, 24, 26},
    {17, 19, 25, 27},
    {20, 22, 28, 30},
    {21, 23, 29, 31},
};
// PSMCT16S. Cited: [librw] blockmap_PSMCT16S; [gskit] gsKit_texture_size
// draws blocks 0-3 in rows 0-1 and 4-7 in rows 4-5 and aligns 16 blocks to a
// 2 x 8 rectangle, which this table satisfies.
inline constexpr u8 kBlockCT16S[8][4] = {
    { 0,  2, 16, 18},
    { 1,  3, 17, 19},
    { 8, 10, 24, 26},
    { 9, 11, 25, 27},
    { 4,  6, 20, 22},
    { 5,  7, 21, 23},
    {12, 14, 28, 30},
    {13, 15, 29, 31},
};
// PSMZ16. Cited: [librw] blockmap_PSMZ16 (as kBlockZ32: one source).
inline constexpr u8 kBlockZ16[8][4] = {
    {24, 26, 16, 18},
    {25, 27, 17, 19},
    {28, 30, 20, 22},
    {29, 31, 21, 23},
    { 8, 10,  0,  2},
    { 9, 11,  1,  3},
    {12, 14,  4,  6},
    {13, 15,  5,  7},
};
// PSMZ16S. Cited: [librw] blockmap_PSMZ16S (as kBlockZ32: one source).
inline constexpr u8 kBlockZ16S[8][4] = {
    {24, 26,  8, 10},
    {25, 27,  9, 11},
    {16, 18,  0,  2},
    {17, 19,  1,  3},
    {28, 30, 12, 14},
    {29, 31, 13, 15},
    {20, 22,  4,  6},
    {21, 23,  5,  7},
};
// PSMT8 (8 x 4 blocks of 16x16 px): the PSMCT32 order. Cited: [librw]
// ("PSMCT24, PSMCT32, PSMT8" table), [openkh] Decode8 (tbl8bc ==
// tbl32bc, checked against KH2 data), [librw] swizzle() (T8 as CT32).
inline constexpr u8 kBlockT8[4][8] = {
    { 0,  1,  4,  5, 16, 17, 20, 21},
    { 2,  3,  6,  7, 18, 19, 22, 23},
    { 8,  9, 12, 13, 24, 25, 28, 29},
    {10, 11, 14, 15, 26, 27, 30, 31},
};
// PSMT4 (4 x 8 blocks of 32x16 px): the PSMCT16 order. Cited: [librw]
// ("PSMCT16, PSMT4" table and swizzle(), T4 as CT16), [openkh] Decode4
// tbl4bc, [gskit] gsKit_texture_size.
inline constexpr u8 kBlockT4[8][4] = {
    { 0,  2,  8, 10},
    { 1,  3,  9, 11},
    { 4,  6, 12, 14},
    { 5,  7, 13, 15},
    {16, 18, 24, 26},
    {17, 19, 25, 27},
    {20, 22, 28, 30},
    {21, 23, 29, 31},
};

// --- pixel arrangement inside a block: kPixel<bits>[y][x] -> unit -------------

// 32-bit formats (8x8 px; word 0..63; a column is 8x2 px = 16 words).
// PSMCT32: the reference frame (see above); the column order is [openkh]
// tbl32pao. PSMZ32/PSMZ24 use it too: TODO(verify) - no source relates a
// Z32 write to a CT32 read inside a block (capture request in
// docs/CAPTURE-REQUESTS.md).
inline constexpr u16 kPixel32[8][8] = {
    { 0,  1,  4,  5,  8,  9, 12, 13},
    { 2,  3,  6,  7, 10, 11, 14, 15},
    {16, 17, 20, 21, 24, 25, 28, 29},
    {18, 19, 22, 23, 26, 27, 30, 31},
    {32, 33, 36, 37, 40, 41, 44, 45},
    {34, 35, 38, 39, 42, 43, 46, 47},
    {48, 49, 52, 53, 56, 57, 60, 61},
    {50, 51, 54, 55, 58, 59, 62, 63},
};
// 16-bit formats (16x8 px; halfword 0..127). PSMCT16: cited by composition -
// [librw] swizzle() pins T4 relative to PSMCT16 and [openkh] Decode4 pins T4
// relative to PSMCT32, so PSMCT16 relative to PSMCT32 is fixed at every
// pixel (gs_mem_xformat_test). PSMCT16S / PSMZ16 / PSMZ16S reuse it inside the
// block: TODO(verify) - only their block tables are sourced.
inline constexpr u16 kPixel16[8][16] = {
    {  0,   2,   8,  10,  16,  18,  24,  26,   1,   3,   9,  11,  17,  19,  25,  27},
    {  4,   6,  12,  14,  20,  22,  28,  30,   5,   7,  13,  15,  21,  23,  29,  31},
    { 32,  34,  40,  42,  48,  50,  56,  58,  33,  35,  41,  43,  49,  51,  57,  59},
    { 36,  38,  44,  46,  52,  54,  60,  62,  37,  39,  45,  47,  53,  55,  61,  63},
    { 64,  66,  72,  74,  80,  82,  88,  90,  65,  67,  73,  75,  81,  83,  89,  91},
    { 68,  70,  76,  78,  84,  86,  92,  94,  69,  71,  77,  79,  85,  87,  93,  95},
    { 96,  98, 104, 106, 112, 114, 120, 122,  97,  99, 105, 107, 113, 115, 121, 123},
    {100, 102, 108, 110, 116, 118, 124, 126, 101, 103, 109, 111, 117, 119, 125, 127},
};
// PSMT8 (16x16 px; byte 0..255). Cited: [openkh] tbl8c0 (even columns) /
// tbl8c1 (odd columns) against KH2 data, and [librw] swizzle() (T8 as CT32)
// independently; both relative to kPixel32.
inline constexpr u16 kPixel8[16][16] = {
    {  0,   4,  16,  20,  32,  36,  48,  52,   2,   6,  18,  22,  34,  38,  50,  54},
    {  8,  12,  24,  28,  40,  44,  56,  60,  10,  14,  26,  30,  42,  46,  58,  62},
    { 33,  37,  49,  53,   1,   5,  17,  21,  35,  39,  51,  55,   3,   7,  19,  23},
    { 41,  45,  57,  61,   9,  13,  25,  29,  43,  47,  59,  63,  11,  15,  27,  31},
    { 96, 100, 112, 116,  64,  68,  80,  84,  98, 102, 114, 118,  66,  70,  82,  86},
    {104, 108, 120, 124,  72,  76,  88,  92, 106, 110, 122, 126,  74,  78,  90,  94},
    { 65,  69,  81,  85,  97, 101, 113, 117,  67,  71,  83,  87,  99, 103, 115, 119},
    { 73,  77,  89,  93, 105, 109, 121, 125,  75,  79,  91,  95, 107, 111, 123, 127},
    {128, 132, 144, 148, 160, 164, 176, 180, 130, 134, 146, 150, 162, 166, 178, 182},
    {136, 140, 152, 156, 168, 172, 184, 188, 138, 142, 154, 158, 170, 174, 186, 190},
    {161, 165, 177, 181, 129, 133, 145, 149, 163, 167, 179, 183, 131, 135, 147, 151},
    {169, 173, 185, 189, 137, 141, 153, 157, 171, 175, 187, 191, 139, 143, 155, 159},
    {224, 228, 240, 244, 192, 196, 208, 212, 226, 230, 242, 246, 194, 198, 210, 214},
    {232, 236, 248, 252, 200, 204, 216, 220, 234, 238, 250, 254, 202, 206, 218, 222},
    {193, 197, 209, 213, 225, 229, 241, 245, 195, 199, 211, 215, 227, 231, 243, 247},
    {201, 205, 217, 221, 233, 237, 249, 253, 203, 207, 219, 223, 235, 239, 251, 255},
};
// PSMT4 (32x16 px; nibble 0..511). Cited: [openkh] tbl4col0 / tbl4col1 (T4
// as CT32, KH2 data) and [librw] swizzle() (T4 as CT16).
inline constexpr u16 kPixel4[16][32] = {
    {  0,   8,  32,  40,  64,  72,  96, 104,   2,  10,  34,  42,  66,  74,  98, 106,
       4,  12,  36,  44,  68,  76, 100, 108,   6,  14,  38,  46,  70,  78, 102, 110},
    { 16,  24,  48,  56,  80,  88, 112, 120,  18,  26,  50,  58,  82,  90, 114, 122,
      20,  28,  52,  60,  84,  92, 116, 124,  22,  30,  54,  62,  86,  94, 118, 126},
    { 65,  73,  97, 105,   1,   9,  33,  41,  67,  75,  99, 107,   3,  11,  35,  43,
      69,  77, 101, 109,   5,  13,  37,  45,  71,  79, 103, 111,   7,  15,  39,  47},
    { 81,  89, 113, 121,  17,  25,  49,  57,  83,  91, 115, 123,  19,  27,  51,  59,
      85,  93, 117, 125,  21,  29,  53,  61,  87,  95, 119, 127,  23,  31,  55,  63},
    {192, 200, 224, 232, 128, 136, 160, 168, 194, 202, 226, 234, 130, 138, 162, 170,
     196, 204, 228, 236, 132, 140, 164, 172, 198, 206, 230, 238, 134, 142, 166, 174},
    {208, 216, 240, 248, 144, 152, 176, 184, 210, 218, 242, 250, 146, 154, 178, 186,
     212, 220, 244, 252, 148, 156, 180, 188, 214, 222, 246, 254, 150, 158, 182, 190},
    {129, 137, 161, 169, 193, 201, 225, 233, 131, 139, 163, 171, 195, 203, 227, 235,
     133, 141, 165, 173, 197, 205, 229, 237, 135, 143, 167, 175, 199, 207, 231, 239},
    {145, 153, 177, 185, 209, 217, 241, 249, 147, 155, 179, 187, 211, 219, 243, 251,
     149, 157, 181, 189, 213, 221, 245, 253, 151, 159, 183, 191, 215, 223, 247, 255},
    {256, 264, 288, 296, 320, 328, 352, 360, 258, 266, 290, 298, 322, 330, 354, 362,
     260, 268, 292, 300, 324, 332, 356, 364, 262, 270, 294, 302, 326, 334, 358, 366},
    {272, 280, 304, 312, 336, 344, 368, 376, 274, 282, 306, 314, 338, 346, 370, 378,
     276, 284, 308, 316, 340, 348, 372, 380, 278, 286, 310, 318, 342, 350, 374, 382},
    {321, 329, 353, 361, 257, 265, 289, 297, 323, 331, 355, 363, 259, 267, 291, 299,
     325, 333, 357, 365, 261, 269, 293, 301, 327, 335, 359, 367, 263, 271, 295, 303},
    {337, 345, 369, 377, 273, 281, 305, 313, 339, 347, 371, 379, 275, 283, 307, 315,
     341, 349, 373, 381, 277, 285, 309, 317, 343, 351, 375, 383, 279, 287, 311, 319},
    {448, 456, 480, 488, 384, 392, 416, 424, 450, 458, 482, 490, 386, 394, 418, 426,
     452, 460, 484, 492, 388, 396, 420, 428, 454, 462, 486, 494, 390, 398, 422, 430},
    {464, 472, 496, 504, 400, 408, 432, 440, 466, 474, 498, 506, 402, 410, 434, 442,
     468, 476, 500, 508, 404, 412, 436, 444, 470, 478, 502, 510, 406, 414, 438, 446},
    {385, 393, 417, 425, 449, 457, 481, 489, 387, 395, 419, 427, 451, 459, 483, 491,
     389, 397, 421, 429, 453, 461, 485, 493, 391, 399, 423, 431, 455, 463, 487, 495},
    {401, 409, 433, 441, 465, 473, 497, 505, 403, 411, 435, 443, 467, 475, 499, 507,
     405, 413, 437, 445, 469, 477, 501, 509, 407, 415, 439, 447, 471, 479, 503, 511},
};

// --- layouts ------------------------------------------------------------------------

/// One storage layout: page and block geometry (log2 pixels), the pixel
/// width the in-block units count, and the two tables (row-major).
struct Layout {
    u8 page_w_log, page_h_log;
    u8 block_w_log, block_h_log;
    u8 bits;          ///< 32, 16, 8 or 4
    const u8* block;  ///< [page_h / block_h][page_w / block_w]
    const u16* pixel; ///< [block_h][block_w]
};

/// Page sizes: [ps2gl] gsmemory.cpp ("64x32 PSMCT32/24, PSMZ32/24; 64x64
/// PSMCT16/16S; 128x64 PSMT8; 128x128 PSMT4"), [librw] ps2raster.cpp
/// memory-unit comment (Z16 formats with the 16-bit page); block sizes:
/// [gskit] gsKit_texture_size and [librw].
inline constexpr Layout kLayouts[8] = {
    {6, 5, 3, 3, 32, &kBlockCT32[0][0], &kPixel32[0][0]},   // 0 CT32 / CT24 / T8H / T4HL / T4HH
    {6, 5, 3, 3, 32, &kBlockZ32[0][0], &kPixel32[0][0]},    // 1 Z32 / Z24
    {6, 6, 4, 3, 16, &kBlockCT16[0][0], &kPixel16[0][0]},   // 2 CT16
    {6, 6, 4, 3, 16, &kBlockCT16S[0][0], &kPixel16[0][0]},  // 3 CT16S
    {6, 6, 4, 3, 16, &kBlockZ16[0][0], &kPixel16[0][0]},    // 4 Z16
    {6, 6, 4, 3, 16, &kBlockZ16S[0][0], &kPixel16[0][0]},   // 5 Z16S
    {7, 6, 4, 4, 8, &kBlockT8[0][0], &kPixel8[0][0]},       // 6 T8
    {7, 7, 5, 4, 4, &kBlockT4[0][0], &kPixel4[0][0]},       // 7 T4
};

/// The layout a psm is stored with; -1 for an invalid psm.
constexpr int layout_index(u32 p) {
    switch (p) {
        case psm::CT32: case psm::CT24: case psm::T8H: case psm::T4HL: case psm::T4HH: return 0;
        case psm::Z32: case psm::Z24: return 1;
        case psm::CT16: return 2;
        case psm::CT16S: return 3;
        case psm::Z16: return 4;
        case psm::Z16S: return 5;
        case psm::T8: return 6;
        case psm::T4: return 7;
        default: return -1;
    }
}

/// Where a format's value sits inside its layout's unit: CT24/Z24 are bits
/// 23..0 of the 32-bit word; T8H bits 31..24, T4HL 27..24, T4HH 31..28.
/// The 32-bit layout is sourced ([ps2stuff] CMemManager::Alloc8/Alloc4 size
/// an 8H/4HH/4HL slot at 4x the pages of the T8/T4 area, one texel per
/// word; [ps2sdk] graph_vram_size sizes them as 32-bit); the bit positions
/// come from the format names only: TODO(verify) (capture request in
/// docs/CAPTURE-REQUESTS.md).
struct Field {
    u8 shift, bits;
};
constexpr Field field_of(u32 p) {
    switch (p) {
        case psm::CT24: case psm::Z24: return {0, 24};
        case psm::T8H: return {24, 8};
        case psm::T4HL: return {24, 4};
        case psm::T4HH: return {28, 4};
        default: return {0, static_cast<u8>(psm::bpp(p))};
    }
}

/// Pages per buffer row. 64-wide pages: bw. The 128-wide T8/T4 pages: bw / 2,
/// and bw 1 -> 1. Every source uses an even TBW for T8/T4 ([gskit]
/// gsKit_setup_tbw rounds the width to 128, [ps2sdk] graph_vram_size too,
/// [librw] and [openkh] use whole pages) and [linux] uses TBW 0 for a
/// one-block T4 texture (page 0 either way); an odd TBW >= 3 truncating to
/// bw / 2 and TBW 1 acting as 2 are TODO(verify) (capture request in
/// docs/CAPTURE-REQUESTS.md).
constexpr u32 pages_per_row(u32 page_w_log, u32 bw) {
    if (page_w_log == 7) return bw == 1 ? 1u : bw / 2u;
    return bw;
}

// A bp that is not page aligned is added to the block number (then wraps at
// 4 MB). [linux] and [librw] put textures, mip levels and palettes at such
// block addresses, always so that bp + table never carries across a block
// bit the table uses (add == or there); a carrying bp is TODO(verify)
// (capture request in docs/CAPTURE-REQUESTS.md).

// --- CLUT storage order -------------------------------------------------------------

// CSM1, T8: entry e is read from position kClutCsm1T8[e] (= y * 16 + x) of
// the 16x16 CLUT image at CBP (buffer width 1): e with bits 3 and 4
// swapped. Cited: [gskit] examples/clutcsm/clutcsm.c (CT16, "(i & 0x18) ==
// 8" swap), [gskit] gsToolkit.c PNG and BMP loaders (CT32 "rotate clut"),
// [gskit] examples/linuz-texture (a PS2 Image Studio "CSM1 + PSMCT32" CLUT:
// the shipped T8 picture decodes to its image through this order and to
// noise through the identity), [openkh] Ps2.Repl (KH2 CLUTs).
inline constexpr u8 kClutCsm1T8[256] = {
      0,   1,   2,   3,   4,   5,   6,   7,  16,  17,  18,  19,  20,  21,  22,  23,
      8,   9,  10,  11,  12,  13,  14,  15,  24,  25,  26,  27,  28,  29,  30,  31,
     32,  33,  34,  35,  36,  37,  38,  39,  48,  49,  50,  51,  52,  53,  54,  55,
     40,  41,  42,  43,  44,  45,  46,  47,  56,  57,  58,  59,  60,  61,  62,  63,
     64,  65,  66,  67,  68,  69,  70,  71,  80,  81,  82,  83,  84,  85,  86,  87,
     72,  73,  74,  75,  76,  77,  78,  79,  88,  89,  90,  91,  92,  93,  94,  95,
     96,  97,  98,  99, 100, 101, 102, 103, 112, 113, 114, 115, 116, 117, 118, 119,
    104, 105, 106, 107, 108, 109, 110, 111, 120, 121, 122, 123, 124, 125, 126, 127,
    128, 129, 130, 131, 132, 133, 134, 135, 144, 145, 146, 147, 148, 149, 150, 151,
    136, 137, 138, 139, 140, 141, 142, 143, 152, 153, 154, 155, 156, 157, 158, 159,
    160, 161, 162, 163, 164, 165, 166, 167, 176, 177, 178, 179, 180, 181, 182, 183,
    168, 169, 170, 171, 172, 173, 174, 175, 184, 185, 186, 187, 188, 189, 190, 191,
    192, 193, 194, 195, 196, 197, 198, 199, 208, 209, 210, 211, 212, 213, 214, 215,
    200, 201, 202, 203, 204, 205, 206, 207, 216, 217, 218, 219, 220, 221, 222, 223,
    224, 225, 226, 227, 228, 229, 230, 231, 240, 241, 242, 243, 244, 245, 246, 247,
    232, 233, 234, 235, 236, 237, 238, 239, 248, 249, 250, 251, 252, 253, 254, 255,
};
// CSM1, T4: entry e (0..15) is read from position kClutCsm1T4[e] (= y * 8
// + x) of the 8x2 CLUT image: no swap. Cited: [gskit] gsKit_texture_upload
// (8x2 CLUT, TBW 1) with the PNG loader's linear 16 entries; [linux]
// gs_tile.c (entries 0 and 1 at (0,0) and (1,0) of a CT32 one-block
// palette, CSM1).
inline constexpr u8 kClutCsm1T4[16] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
// CSM2: entry e is pixel (COU * 16 + e, COV) of a CBW-wide PSMCT16 buffer at
// CBP. Cited at COU = COV = 0: [gskit] examples/clutcsm/clutcsm.c (a 256x1
// CT16 strip, TEXCLUT(4, 0, 0)). CSM2 with a CPSM other than CT16 is read as
// CT16: TODO(verify) (capture request in docs/CAPTURE-REQUESTS.md).

}  // namespace ps2::gs::swz
