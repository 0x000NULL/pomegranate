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
#include "gs/gs_mem.h"
#include "gs/gs_state.h"

namespace ps2::gs {

/// RGBA8 image, row-major, pixel = R | G << 8 | B << 16 | A << 24.
struct Frame {
    u32 width = 0, height = 0;
    std::vector<u32> rgba;
    /// CRC-32 (common/crc32.h) over the rgba bytes; 0 for an empty frame.
    u32 crc() const;
    /// True if any pixel's R, G or B is non-zero.
    bool nonblack() const;
};

/// M12 (#123): what readback computes from the registers alone, before it
/// reads GS memory - the frame size, the merge, each circuit's source, and
/// per output column / line each circuit's source column / row (kOff where
/// it does not cover). Output pixel (x, y) is then a function of these and
/// two fetches; the GPU GS draws a capture from it (capture.comp).
struct CrtcLayout {
    static constexpr u32 kOff = 0xFFFFFFFFu;
    struct Circuit {
        bool on = false;
        u32 psm = 0, dbx = 0, dby = 0;
        GsMemory::Swz sw;
    };
    u32 width = 1, height = 1;
    u32 bg = 0;  ///< BGCOLOR, RGB
    bool slbg = false, mmod = false;
    u32 alp = 0;
    Circuit c[2];
    std::vector<u32> col[2], row[2];
};

class Crtc {
public:
    /// `odd_field` selects the field in interlaced FIELD mode.
    void readback(const GsPriv& priv, const GsMemory& mem, bool odd_field, Frame& out) const;
    static void layout(const GsPriv& priv, bool odd_field, CrtcLayout& out);

private:
    mutable CrtcLayout layout_;  ///< readback's scratch (derived, never saved)
};

/// PNG encoding of a frame (stb_image_write into memory; no file I/O in the
/// core). Returns false on an empty frame or an encoder failure.
bool encode_png(const Frame& f, std::vector<u8>& out);

}  // namespace ps2::gs
