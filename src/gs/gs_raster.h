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
#include <atomic>

#include "common/types.h"
#include "gs/gs_mem.h"
#include "gs/gs_state.h"

namespace ps2 {
class Stream;
}

namespace ps2::gs {

namespace detail {
struct State;
}

/// Cumulative drawing counters (never reset by the GS; the Machine takes
/// per-frame deltas). Indexed by prim_type POINT/LINE/TRIANGLE/SPRITE.
struct RasterStats {
    u64 prims[7]{};
    u64 pixels = 0;   ///< pixels that passed every test and were written
    u64 texels = 0;   ///< texture fetches
};

/// M9 diagnostics (host side, never state): which path triangle ([0]) and
/// sprite ([1]) rows took, counted only while `on` (bench --gs-stats).
/// Relaxed atomics: workers count concurrently, readers look after sync().
struct SpanDiag {
    std::atomic<bool> on{false};
    std::atomic<u64> span[2]{};     ///< prims drawn by span()
    std::atomic<u64> off[2]{};      ///< path switched off or no SSE4.1
    std::atomic<u64> fz[2]{};       ///< frame pages meet Z pages
    std::atomic<u64> tex[2]{};      ///< texture pages meet frame or Z pages
    std::atomic<u64> tex_box[2]{};  ///< ... of which a sprite's own texel box meets neither
};
inline SpanDiag g_span_diag;

/// The pixel rows one raster worker draws (M7 lane T): rows y with
/// ((y >> shift) % n) == k, i.e. blocks of 2^shift rows dealt round-robin to
/// n workers. n == 1 is every row. Rows never interact inside a prim, so a
/// prim drawn by n workers with k = 0..n-1 writes exactly what one pass does.
struct RowSel {
    u32 shift = 0, n = 1, k = 0;
    bool owns(s64 y) const { return n == 1 || static_cast<u32>((static_cast<u64>(y) >> shift) % n) == k; }
    /// The first owned row after `y` (y itself not owned; y >= 0).
    s64 next_owned(s64 y) const {
        const u64 b = static_cast<u64>(y) >> shift;
        const u64 add = (k + n - b % n) % n;
        return static_cast<s64>((b + (add ? add : n)) << shift);
    }
    /// True if some row in [y0, y1] is owned.
    bool any(s64 y0, s64 y1) const { return y0 <= y1 && (owns(y0) || next_owned(y0) <= y1); }
};

class Rasterizer {
public:
    virtual ~Rasterizer();
    /// Draws `p` with `regs` (the context from p.ctx(), plus the global
    /// registers TEXA, FOGCOL, DIMX, DTHE, COLCLAMP, PABE, SCANMSK).
    /// Virtual so GS front-end tests can record prims with a fake.
    /// = stats.prims[type]++, precheck(), then draw_rows() of every row.
    virtual void draw(const Prim& p, const GsRegs& regs, GsMemory& mem);
    /// M12: draw() after the prim was counted in stats.prims and passed
    /// precheck() elsewhere (a GS backend; Gs counts those at the kick).
    void draw_checked(const Prim& p, const GsRegs& regs, GsMemory& mem);

    /// The guest-error counters and one-time logs of a prim (invalid
    /// FRAME.PSM: false, the prim draws nothing; invalid TEX0.PSM: counted,
    /// texels read 0). Split out so the GS thread's emulation side counts
    /// them at the moment the prim is kicked (g_counters is not shared).
    static bool precheck(const Prim& p, const GsRegs& regs);
    /// The pixels of a prepared prim (detail::decode_state, XYOFFSET, the
    /// decoded CLUT when TexKind::Clut) in the rows `rows` selects: pixel and
    /// texel counts go to `stats`, cross-format reads to `xlog` (nullptr: to
    /// GsMemory at once). Touches nothing else, so workers with disjoint
    /// rows may run it on one prim at the same time.
    static void draw_rows(const Prim& p, const detail::State& st, s64 ofx, s64 ofy, const u32* clut, GsMemory& mem,
                          const RowSel& rows, RasterStats& stats, GsMemory::CrossLog* xlog);
    /// M9: the texels a textured sprite can read, a superset of what
    /// draw_rows samples (u in [u0, u1], v in [v0, v1], after wrapping and
    /// with the bilinear neighbours); false for any other prim (the caller
    /// then uses the texture's whole wrap rectangle). Lets the GS thread
    /// band-split a sprite that copies between two regions of one buffer.
    static bool sprite_texels(const Prim& p, const detail::State& st, u32& u0, u32& u1, u32& v0, u32& v1);
    /// M12 G3: a sprite as draw_rows sets it up (Drawer::sprite), for the
    /// GPU draw kernel: the clipped box, the last vertex's colour, Z and
    /// fog, and with TME u = u0 + trunc((x * 16 - ax) * du / den) (den > 0)
    /// and v = v0 + trunc((y * 16 - ay) * dv / dy) at pixel (x, y). False
    /// when it draws nothing (no box inside the scissor).
    struct SpriteSetup {
        s64 x0 = 0, x1 = 0, y0 = 0, y1 = 0;
        u32 r = 0, g = 0, b = 0, a = 0, z = 0, fog = 0;
        s64 u0 = 0, ax = 0, du = 0, den = 1, v0 = 0, ay = 0, dv = 0, dy = 1;
    };
    static bool sprite_setup(const Prim& p, const detail::State& st, s64 ofx, s64 ofy, SpriteSetup& out);
    /// M12 G3: a triangle as Drawer::triangle sets it up. Vertices in 1/16
    /// pixels after XYOFFSET; pixel (x, y) of the clipped box is drawn when
    /// every w_i = E_i(x * 16, y * 16) * sign >= bias_i (E_0 over edge b-c,
    /// E_1 over c-a, E_2 over a-b), which is exactly the row span the CPU
    /// computes; an interpolant is floor(sum w_i * a_i / area) there (the
    /// CPU's FloorStep), with STQ u = div_sat_shl(sum w_i * s_i, TW + 8,
    /// sum w_i * q_i). False when it draws nothing (zero area, empty box).
    struct TriSetup {
        s64 x0 = 0, x1 = 0, y0 = 0, y1 = 0;
        s64 vx[3]{}, vy[3]{};
        s64 sign = 1, area = 1;
        s64 bias[3]{};
        bool stq = false;
        s64 s[3]{}, t[3]{}, q[3]{};  ///< aligned S/T/Q (stq) or U/V << 4
    };
    static bool triangle_setup(const Prim& p, const detail::State& st, s64 ofx, s64 ofy, TriSetup& out);
    /// M12 G3: a line as Drawer::line sets it up: one pixel per major
    /// coordinate m = m0 + k * step (k < count), at n = (m * 16 - ma) *
    /// sign(dmaj), minor = na + floor(n * dmin / den), pixel (m, floor((minor
    /// + 8) / 16)) or its transpose (xmajor false), clamped to -1..4096 and
    /// then scissored; attributes p0 + (p1 - p0) * n / den (truncating), STQ
    /// u = div_sat_shl((den - n) * s0 + n * s1, TW + 8, (den - n) * q0 + n * q1).
    /// False when it draws nothing.
    struct LineSetup {
        bool xmajor = true;
        s64 ma = 0, na = 0, dmaj = 0, dmin = 0, den = 1, m0 = 0, step = 1;
        u32 count = 0;
        bool stq = false;
        s64 s[2]{}, t[2]{}, q[2]{};
    };
    static bool line_setup(const Prim& p, const detail::State& st, s64 ofx, s64 ofy, LineSetup& out);
    /// M12 G3: a point as Drawer::point: its pixel (inside the scissor) and,
    /// with TME, its u, v. False when it is outside the scissor.
    static bool point_setup(const Prim& p, const detail::State& st, s64 ofx, s64 ofy, s64& x, s64& y, s64& u,
                            s64& v);
    /// M9: whether triangle and sprite rows go through the span path (a row
    /// segment at a time, each stage a loop over its pixels: exactly the
    /// integers of the per-pixel path; default on). Tests and benchmarks
    /// switch it off to compare. Not thread safe against drawing.
    static void set_span_path(bool on);
    static bool span_path();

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
