// The rasterizer's decoded per-prim drawing state (lane R), shared with the
// GS thread (lane T, gs_thread.h) so it can decode a prim once and hand it
// to several raster workers. Internal to src/gs: everything here is derived
// from the registers of one prim and never saved.
#pragma once
#include "common/types.h"
#include "gs/gs_mem.h"
#include "gs/gs_state.h"

namespace ps2::gs::detail {

constexpr s64 clamp64(s64 v, s64 lo, s64 hi) { return v < lo ? lo : (v > hi ? hi : v); }

/// One axis of CLAMP (WMS/WMT with MIN/MAX) as clamp((i & andm) | orm, lo,
/// hi): REPEAT i & (W-1); CLAMP clamp(i, 0, W-1); REGION_CLAMP clamp(i, MIN,
/// max(MIN, MAX)); REGION_REPEAT (i & MIN) | MAX (already in 0..1023).
struct Wrap {
    s64 andm = -1, orm = 0, lo = 0, hi = 0;
    static Wrap of(u32 mode, u32 size_log2, u32 mn, u32 mx) {
        const s64 w = s64{1} << size_log2;
        switch (mode) {
            case 0: return {w - 1, 0, 0, w - 1};
            case 1: return {-1, 0, 0, w - 1};
            case 2: return {-1, 0, mn, mx < mn ? mn : mx};
            default: return {mn, mx, 0, 1023};
        }
    }
    u32 operator()(s64 i) const { return static_cast<u32>(clamp64((i & andm) | orm, lo, hi)); }
    /// Every value operator() can return lies in [min_out, max_out].
    u32 min_out() const { return static_cast<u32>(andm == -1 ? lo : clamp64(orm, lo, hi)); }
    u32 max_out() const { return static_cast<u32>(andm == -1 ? hi : clamp64(andm | orm, lo, hi)); }
    /// M9: a superset of operator()'s results over the inputs [i0, i1]
    /// (i0 <= i1) in [out0, out1]. Clamp and region clamp are monotone;
    /// repeat maps a range that stays inside one period in order; anything
    /// else (a wrapping range, region repeat) is the whole [min_out, max_out].
    void range(s64 i0, s64 i1, u32& out0, u32& out1) const {
        if (andm == -1) {
            out0 = (*this)(i0);
            out1 = (*this)(i1);
            return;
        }
        if (orm == 0 && lo == 0 && hi == andm && (i0 & ~andm) == (i1 & ~andm)) {
            out0 = (*this)(i0);
            out1 = (*this)(i1);
            return;
        }
        out0 = min_out();
        out1 = max_out();
    }
};

/// How a texel's raw value becomes ABGR8888 (from TEX0.PSM).
enum class TexKind : u8 { None, C32, C24, C16, Clut };

struct State {
    // frame
    u32 fpsm = 0, fbp = 0, fbw = 0, fbmsk = 0;
    unsigned fbits = 0;  // 32, 24, 16; 0 = invalid frame
    // depth
    u32 zpsm = 0, zbp = 0;
    bool zvalid = false, zmsk = false;
    u32 zmax = 0xFFFFFFFFu;
    // tests
    u32 ate = 0, atst = 0, aref = 0, afail = 0, date = 0, datm = 0, zte = 0, ztst = 0;
    // blend
    bool blend = false;
    u32 ba = 0, bb = 0, bc = 0, bd = 0, bfix = 0;
    bool pabe = false, colclamp = true, fba = false, dthe = false;
    u64 dimx = 0;
    u32 scanmsk = 0;
    // fog
    bool fge = false;
    u32 fogr = 0, fogg = 0, fogb = 0;
    // texture
    bool tme = false, fst = false;
    u32 tpsm = 0, tbp = 0, tbw = 0, tw = 0, th = 0, tcc = 0, tfx = 0, cpsm = 0, csa = 0;
    u32 wms = 0, wmt = 0, minu = 0, maxu = 0, minv = 0, maxv = 0;
    bool bilinear = false;
    u32 ta0 = 0, ta1 = 0, aem = 0;
    // scissor (inclusive, pixels)
    s32 sx0 = 0, sx1 = 0, sy0 = 0, sy1 = 0;
    bool iip = false;

    // Derived once per prim (M7 fast path; no effect on results).
    GsMemory::Swz fsw, zsw, tsw;  ///< frame, Z buffer and texture addressing
    TexKind tkind = TexKind::None;
    Wrap wu, wv;  ///< CLAMP for u / v
    /// The old frame pixel is only read when something uses it: DATE, a
    /// blend selector on Cd/Ad, FBMSK or the RGB_ONLY mask. Reads have no
    /// side effects, so skipping an unused one changes nothing.
    bool need_old = false;
};

/// Reads only regs.ctx(p.ctx()) and PABE, COLCLAMP, DTHE, DIMX, SCANMSK,
/// FOGCOL, TEXA - GsThread hands a draw over with exactly those
/// (gs_thread.cpp kGlobals); extend both together.
State decode_state(const Prim& p, const GsRegs& regs);

/// The CLUT entries a prim can index, decoded to ABGR8888 (TexKind::Clut):
/// `key`/`texa` identify the decode (together with the CLUT generation),
/// decode_clut() fills rgba[0..n).
struct ClutKey {
    u32 key = 0, texa = 0, n = 0, csa = 0;
};
ClutKey clut_key(const State& st);
void decode_clut(const State& st, const ClutKey& k, const GsMemory& mem, u32* rgba);

}  // namespace ps2::gs::detail
