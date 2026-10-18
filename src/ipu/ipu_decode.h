// IPU pixel reconstruction (M6, lane I): pure, integer-only functions the
// Ipu command engine calls once a macroblock's coefficients are parsed.
//
// Sources: ITU-T H.262 | ISO/IEC 13818-2 (2000) (allowed from M6, DECISIONS
// #57): scan orders (figures 7-2/7-3), intra DC (7.2.1, tables 7-2/7-4),
// inverse quantisation 7.4 (table 7-6, saturation 7.4.3, mismatch control
// 7.4.4), the IDCT definition and accuracy requirements (annex A, IEEE
// 1180-1990), the colour matrix constants (6.3.6 table 6-9). ps2sdk ee/mpeg
// (libmpeg) for the PS2 data layouts it relies on: the RAW8 macroblock
// (_MPEGMacroBlock8: Y[16][16], Cb[8][8], Cr[8][8]) that CSC consumes, BDEC
// RAW16 being the same layout in s16 (_MPEG_put_block_fr copies it 1:1 into
// a _MPEGMacroBlock8), SETIQ matrices sent in zigzag order (s_QmIntra is the
// H.262 default intra matrix in scan order) and 16x16 RGBA32 CSC output per
// macroblock (RGBA32_BLOCK_SIZE). ps2sdk libgs primitives.c for the dither
// matrix. Everything else is marked unverified at its definition.
#pragma once
#include <array>

#include "common/types.h"

namespace ps2::ipu::dec {

using Block = std::array<s16, 64>;  ///< natural (raster) order, index v*8+u

/// Scan orders (H.262 figures 7-2 / 7-3 inverted): scan[n] = raster index
/// (v*8+u) of the n-th coefficient in bitstream order.
extern const u8 kZigzag[64];
extern const u8 kAlternate[64];

/// Quantiser scale for quantiser_scale_code 1..31 (H.262 table 7-6);
/// `q_scale_type` 0 = linear (2*code), 1 = non-linear table. Code 0 (forbidden)
/// and codes > 31 return 0.
u32 quantiser_scale(u32 code, bool q_scale_type);

/// Intra DC predictor reset value 128 << intra_dc_precision (H.262 table 7-2).
inline s32 dc_reset_value(u32 intra_dc_precision) { return 128 << (intra_dc_precision & 3u); }

struct QuantParams {
    const u8* matrix = nullptr;   ///< 64 weights, natural order
    u32 quantiser_scale = 0;      ///< from quantiser_scale()
    u32 intra_dc_precision = 0;   ///< 0..3 (IPU_CTRL.IDP): intra_dc_mult 8 >> idp
    bool intra = false;
    /// MPEG-1 reconstruction (IPU_CTRL.MP1): "oddification" of every AC
    /// coefficient instead of MPEG-2 mismatch control. TODO(verify): from
    /// general knowledge of ISO/IEC 11172-2 2.4.4, not an allowed source.
    bool mpeg1 = false;
};

/// Inverse quantisation of one block in place: `coeffs` natural order, as
/// parsed (QF: intra DC = the reconstructed QFS[0], other entries the signed
/// levels). H.262 7.4.1-7.4.4: F'' = intra_dc_mult*QF (intra DC), else
/// ((2*QF + k) * W * quantiser_scale) / 32 truncating toward zero; saturation
/// to [-2048, 2047]; mismatch control on F[7][7].
void dequantise(Block& coeffs, const QuantParams& q);

/// 8x8 inverse DCT in place: separable, integer (64-bit accumulators, 20-bit
/// cosine table), rounded half away from zero like annex A's reference
/// integer IDCT and saturated to [-256, 255]. Meets IEEE 1180 (see
/// tests/unit/ipu_decode_test.cpp).
void idct(Block& b);

/// One 16x16 macroblock in the IPU's RAW8 layout (ps2sdk _MPEGMacroBlock8):
/// 256 Y (raster) then 64 Cb then 64 Cr (8x8 raster, 4:2:0).
struct Macroblock8 {
    std::array<u8, 256> y{};
    std::array<u8, 64> cb{}, cr{};
};

/// YCbCr -> R'G'B' (ITU-R BT.601 / SMPTE 170M: H.262 table 6-9 entries 5/6,
/// KR 0.299 KB 0.114, Y 16..235, Cb/Cr 16..240 per 6.3.6), 16-bit fixed point:
///   R = 1.164383 (Y-16)                   + 1.596027 (Cr-128)
///   G = 1.164383 (Y-16) - 0.391762 (Cb-128) - 0.812968 (Cr-128)
///   B = 1.164383 (Y-16) + 2.017232 (Cb-128)
/// rounded to nearest and clamped to 0..255. TODO(verify): which matrix and
/// range the IPU uses is undocumented (ps2tek is silent); BT.601 studio range
/// is the MPEG-2 video norm for NTSC/PAL content.
void ycbcr_to_rgb(u8 y, u8 cb, u8 cr, u8& r, u8& g, u8& b);

/// Alpha for a converted pixel from the SETTH thresholds. TODO(verify)
/// (ps2tek names TH0 "transparent" and TH1 "translucent" only): 0 when R, G
/// and B are all below TH0, 0x40 when all are below TH1, else 0x80 (so the
/// reset thresholds 0/0 give 0x80 everywhere).
u8 csc_alpha(u8 r, u8 g, u8 b, u32 th0, u32 th1);

/// Dither matrix for RGB16 output (DTE), indexed [y & 3][x & 3], added to
/// each 8-bit component before truncation to 5 bits. TODO(verify): the IPU's
/// matrix is undocumented; this is the GS DIMX pattern ps2sdk libgs
/// (primitives.c) programs for 16-bit dithering.
extern const s8 kDither[4][4];

/// One RGBA32 pixel (R | G<<8 | B<<16 | A<<24, the GS CT32 layout) to RGB16
/// A1B5G5R5, dithered with kDither[y&3][x&3] when `dither`. A bit = (A != 0)
/// (TODO(verify)).
u16 rgb32_to_rgb16(u32 rgba, bool dither, unsigned x, unsigned y);

/// CSC to RGBA32: 256 pixels, 16x16 raster, u32 R | G<<8 | B<<16 | A<<24.
void csc_rgb32(const Macroblock8& mb, u32 th0, u32 th1, u32* out256);
/// CSC to RGB16 (A1B5G5R5), optionally dithered.
void csc_rgb16(const Macroblock8& mb, u32 th0, u32 th1, bool dither, u16* out256);

/// VQ (PACK to INDX4): index 0..15 of the CLUT entry (RGB16 A1B5G5R5, from
/// SETVQ) nearest to the pixel's 5-bit R,G,B by squared distance; ties pick
/// the lowest index. TODO(verify): the distance metric and whether alpha
/// takes part are undocumented.
u8 vq_index(u32 rgba, const u16* clut16);

}  // namespace ps2::ipu::dec
