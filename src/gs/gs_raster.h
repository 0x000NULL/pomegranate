// Software rasterizer (lane R): draws one Prim into GS local memory using
// the drawing context the prim selects. Synchronous, deterministic, integer
// / fixed-point arithmetic only (S/T/Q go through ps2float, never a raw
// host float op - PS2EMU_PROMPT.md 4.3, rule 6).
//
// Pipeline per pixel (ps2tek "GS Drawing"), in order:
//   coverage (12.4 vertices minus XYOFFSET; pixel centres and the fill rule
//   are recorded in DECISIONS) -> SCISSOR -> texture (TME: UV or STQ
//   coordinates, CLAMP modes, TEX1 nearest/bilinear at LOD 0, CLUT via
//   GsMemory::clut_entry, TEXA expansion for 16/24-bit, TFX/TCC) -> fog
//   (FGE, FOGCOL) -> alpha test (TEST.ATE/ATST/AREF/AFAIL) -> destination
//   alpha test (DATE/DATM) -> depth test (ZTE/ZTST on the ZBUF format) ->
//   alpha blend (ABE or AA1: ALPHA A/B/C/D/FIX, PABE) -> dither
//   (DTHE/DIMX, 16-bit targets) -> COLCLAMP -> FBA -> FBMSK -> FRAME and
//   ZBUF writes (ZMSK) in their pixel formats.
//
// Shading: IIP=0 takes the colour of the prim's last vertex (flat); IIP=1
// interpolates. Sprites are flat with (u,v)/(s,t) interpolated linearly
// between their two corners; the right and bottom edges are exclusive.
#pragma once
#include "common/types.h"
#include "gs/gs_state.h"

namespace ps2 {
class Stream;
}

namespace ps2::gs {

class GsMemory;

/// Cumulative drawing counters (never reset by the GS; the Machine takes
/// per-frame deltas). Indexed by prim_type POINT/LINE/TRIANGLE/SPRITE.
struct RasterStats {
    u64 prims[7]{};
    u64 pixels = 0;   ///< pixels that passed every test and were written
    u64 texels = 0;   ///< texture fetches
};

class Rasterizer {
public:
    virtual ~Rasterizer();
    /// Draws `p` with `regs` (the context from p.ctx(), plus the global
    /// registers TEXA, FOGCOL, DIMX, DTHE, COLCLAMP, PABE, SCANMSK).
    /// Virtual so GS front-end tests can record prims with a fake.
    virtual void draw(const Prim& p, const GsRegs& regs, GsMemory& mem);

    RasterStats stats;

private:
    /// The CLUT decoded to ABGR8888 by texel index (TEXA expansion and CSA
    /// applied), rebuilt when GsMemory's CLUT generation or the key changes.
    /// Derived data, never saved.
    struct ClutCache {
        u64 gen = 0;  ///< GsMemory::clut_generation() (never 0 once built)
        u32 key = 0;  ///< cpsm | csa << 4 | entries << 9 | TA0 << 18 ...
        u32 texa = 0;
        u32 rgba[256]{};
    } clut_;
};

}  // namespace ps2::gs
