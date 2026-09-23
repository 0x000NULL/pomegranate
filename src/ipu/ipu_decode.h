// IPU pixel reconstruction (M6, lane I): pure, integer-only functions the
// Ipu command engine calls once a macroblock's coefficients are parsed.
//
// Sources: ITU-T H.262 | ISO/IEC 13818-2 (allowed from M6, DECISIONS #57)
// for scan orders, inverse quantisation (7.4), saturation and mismatch
// control, and the IDCT definition (annex A; accuracy per IEEE 1180-1990 as
// the standard requires); ps2tek "IPU" for the PS2-specific output formats
// (BDEC RAW16 layout, CSC RGB32/RGB16 with dithering and the SETTH alpha
// thresholds, PACK, VQ/CLUT). Anything neither states is TODO(verify).
#pragma once
#include <array>

#include "common/types.h"

namespace ps2::ipu::dec {

using Block = std::array<s16, 64>;  ///< natural (raster) order after dequant

/// Scan orders (H.262 figure 7-2/7-3): scan[k] = raster index of the k-th
/// coefficient in bitstream order.
extern const u8 kZigzag[64];
extern const u8 kAlternate[64];

/// Quantiser scale for quantiser_scale_code 1..31 (H.262 table 7-6);
/// `q_scale_type` 0 = linear (2*code), 1 = non-linear table.
u32 quantiser_scale(u32 code, bool q_scale_type);

struct QuantParams {
    const u8* matrix = nullptr;   ///< 64 entries, natural order (SETIQ tables)
    u32 quantiser_scale = 0;      ///< from quantiser_scale()
    u32 intra_dc_precision = 0;   ///< 0..3 (IPU_CTRL.IDP): 8..11 bits
    bool intra = false;
};

/// Inverse quantisation of one block in place (`coeffs` natural order,
/// values as parsed: DC = dct_dc (intra), AC = signed levels), including
/// saturation to [-2048, 2047] and mismatch control (H.262 7.4.4).
void dequantise(Block& coeffs, const QuantParams& q);

/// 8x8 inverse DCT in place, integer, IEEE 1180 conformant, results clipped
/// to [-256, 255] (H.262 7.5).
void idct(Block& b);

/// One 16x16 macroblock in the IPU's internal YCbCr 4:2:0 layout (ps2tek):
/// 256 Y then 64 Cb then 64 Cr, unsigned 8-bit.
struct Macroblock8 {
    std::array<u8, 256> y{};
    std::array<u8, 64> cb{}, cr{};
};

/// CSC to RGBA32 (ps2tek IPU CSC): 256 pixels, u32 little-endian ABGR as the
/// GS stores CT32; alpha from the SETTH thresholds (th0/th1) per ps2tek;
/// `dither` applies the 4x4 dither matrix (only meaningful for RGB16 output).
void csc_rgb32(const Macroblock8& mb, u32 th0, u32 th1, u32* out256);
/// CSC/PACK to RGB16 (A1B5G5R5), optionally dithered.
void csc_rgb16(const Macroblock8& mb, u32 th0, u32 th1, bool dither, u16* out256);

}  // namespace ps2::ipu::dec
