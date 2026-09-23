#include "ipu/ipu_decode.h"

#include <cstring>

namespace ps2::ipu::dec {

// M6 step 0: interface only; lane I implements every function (the Ipu
// engine does not call them yet, so the M5 black output is unchanged).

const u8 kZigzag[64] = {};
const u8 kAlternate[64] = {};

u32 quantiser_scale(u32, bool) { return 0; }
void dequantise(Block& coeffs, const QuantParams&) { coeffs.fill(0); }
void idct(Block& b) { b.fill(0); }
void csc_rgb32(const Macroblock8&, u32, u32, u32* out256) { std::memset(out256, 0, 256 * sizeof(u32)); }
void csc_rgb16(const Macroblock8&, u32, u32, bool, u16* out256) { std::memset(out256, 0, 256 * sizeof(u16)); }

}  // namespace ps2::ipu::dec
