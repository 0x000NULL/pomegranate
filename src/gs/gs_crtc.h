// CRTC / PCRTC readback (lane C): turns the privileged display registers
// and GS local memory into one RGBA image per vblank.
//
// Inputs (ee_regs.h ee::gs bit layouts): PMODE (EN1/EN2 read circuits,
// MMOD/AMOD/SLBG/ALP merge), SMODE2 (INT interlace, FFMD field/frame),
// DISPFB1/2 (FBP pages, FBW, PSM, DBX/DBY), DISPLAY1/2 (DX/DY in VCK and
// raster units, MAGH/MAGV, DW/DH), BGCOLOR.
//
// Output convention (DECISIONS "M4 interface amendments"): the frame is the
// union of the enabled circuits' display rectangles, measured in framebuffer
// pixels: width = (DW + 1) / (MAGH + 1), height = DH + 1 (+ line doubling
// in interlaced FIELD mode, where each field holds every other line). Pixels
// outside every enabled circuit are BGCOLOR. Circuit 1 over circuit 2 is
// blended with ALP (MMOD=1) or circuit 1's alpha (MMOD=0); SLBG=1 blends
// against BGCOLOR instead of circuit 2. The output alpha channel is
// forced to 0xFF (a PNG of a game frame should be opaque). A 0x0 frame is
// never produced: with no circuit enabled the frame is 1x1 of BGCOLOR.
#pragma once
#include <vector>

#include "common/types.h"
#include "gs/gs_state.h"

namespace ps2::gs {

class GsMemory;

/// RGBA8 image, row-major, pixel = R | G << 8 | B << 16 | A << 24.
struct Frame {
    u32 width = 0, height = 0;
    std::vector<u32> rgba;
    /// CRC-32 (common/crc32.h) over the rgba bytes; 0 for an empty frame.
    u32 crc() const;
    /// True if any pixel's R, G or B is non-zero.
    bool nonblack() const;
};

class Crtc {
public:
    /// `odd_field` selects the field in interlaced FIELD mode.
    void readback(const GsPriv& priv, const GsMemory& mem, bool odd_field, Frame& out) const;
};

/// PNG encoding of a frame (stb_image_write into memory; no file I/O in the
/// core). Returns false on an empty frame or an encoder failure.
bool encode_png(const Frame& f, std::vector<u8>& out);

}  // namespace ps2::gs
