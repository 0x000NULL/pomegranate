// Software rasterizer (lane R). The pipeline is specified in gs_raster.h;
// this file records the conventions it had to choose (DECISIONS entry).
//
// Sources: ps2tek "GS Primitives", "GS Vertex Attributes", "GS Frame and Z
// Buffers", "GS Textures", "GS Fog", "GS Alpha Blending", "GS Tests and
// Pixel Control". Everything ps2tek does not pin down is marked
// TODO(verify) below; no other emulator was consulted.
//
// Coordinates. Vertex X/Y are 12.4; XYOFFSET is subtracted here (window
// coordinates, signed, may be negative). Pixel (px, py) is SAMPLED at the
// integer window coordinate (px*16, py*16) in 12.4, i.e. pixel centres sit
// on integer coordinates (TODO(verify) against hardware captures).
//   * SPRITE: pixel covered iff x0 <= px*16 < x1 and y0 <= py*16 < y1
//     (corners sorted; left/top inclusive, right/bottom exclusive).
//   * POINT: drawn as the 1x1 sprite [x, x+16) x [y, y+16), i.e. pixel
//     (ceil(x/16), ceil(y/16)).
//   * TRIANGLE: edge functions over the 12.4 vertices at the pixel sample
//     point, exact in 64-bit integers. Top-left fill rule: a sample exactly
//     on an edge is drawn only if that edge is a top edge (horizontal, the
//     interior below it) or a left edge (the interior to its right), so two
//     triangles sharing an edge never both draw, and never both skip, a
//     pixel on it. Zero-area triangles draw nothing.
//   * LINE: DDA along the major axis (|dx| >= |dy| -> x-major), one pixel
//     per integer major coordinate m with m*16 in [start, end) walking from
//     v0 to v1 (first vertex inclusive, last exclusive, so line strips do
//     not double-draw the joints; a zero-length line draws nothing). The
//     minor coordinate is interpolated exactly and rounded to the nearest
//     pixel (ties up). TODO(verify): end-point inclusion.
//   All loops iterate the prim's bounding box intersected with SCISSOR
//   (itself inside 0..2047), so the work per prim is bounded by 2048x2048.
//
// Attribute interpolation (all integer). Triangles use barycentric weights
// w_i = the edge function opposite vertex i (sum = twice the area), so an
// attribute is (sum w_i * a_i) / sum w_i, truncated (colours, fog, Z are
// non-negative convex combinations; Z uses a 128-bit numerator). Lines
// and sprites interpolate linearly along x (and y) with the same truncating
// division. Flat shading (IIP=0) takes RGBA of the prim's last vertex;
// sprites are always flat and take Z and F of the last vertex too. Fog F
// is interpolated for lines and triangles regardless of IIP (ps2tek: "F is
// linearly interpolated for all vertices").
//
// Floats (S/T/Q). No host float arithmetic: each S/T/Q bit pattern is
// decoded with integer code into sign, exponent and the 24-bit mantissa
// (ps2float rules: exponent field 0 is zero; ST's low 8 mantissa bits are
// cleared first, per ps2tek "ST"). Per prim all of them are aligned to the
// largest exponent present, giving signed fixed-point integers of at most
// 24 bits that share one scale; a value more than 24 binades below the
// largest becomes 0 (precision: 24 bits relative to the prim's largest
// |S|, |T| or |Q|). Because S, T and Q share the scale and the same
// interpolation weights, u = S/Q is computed as
//     u (texels, 24.8) = (sum w_i S_i) * 2^(TW + 8) / (sum w_i Q_i)
// with a 128-bit numerator and one truncating division per pixel, which is
// exact perspective-correct interpolation of S, T, Q followed by the
// divide. Q == 0 (after alignment) saturates u to +-2^30 by the sign of S
// (TODO(verify)). SPRITE with STQ: u_i = S_i/Q_i, v_i = T_i/Q_i are formed
// at the two corners and then interpolated linearly (TODO(verify)).
//
// Texturing. Texel coordinates are carried with 8 fractional bits (UV's
// 10.4 values are shifted left by 4). Nearest: texel = floor(u). Bilinear
// (MMAG=1, or MMIN in {1,4,5} when minifying): texel centres are at i+0.5,
// so u' = u - 0.5, i0 = floor(u'), i1 = i0 + 1, 8-bit weight f = frac(u');
// the four texels are combined per channel as sum c * wx * wy >> 16.
// Only LOD 0 is sampled; the LOD sign picks MMAG vs MMIN: LCM=1 -> LOD = K,
// LCM=0 -> LOD = (floor(log2(1/|Q|)) << L) + K with Q the last vertex's
// (per prim, TODO(verify): hardware computes it per pixel). LOD > 0 ->
// MMIN. Wrap modes act on integer texel indices: REPEAT i & (W-1), CLAMP
// clamp(i, 0, W-1), REGION_CLAMP clamp(i, MINU, MAXU), REGION_REPEAT
// (i & MINU) | MAXU; W = min(2^TW, 1024). Texel colour expansion: CT32 as
// stored; CT24 A = (AEM && RGB == 0) ? 0 : TA0; CT16/CT16S (and 16-bit
// CLUT entries) R/G/B = c5 << 3 and A = bit15 ? TA1 : ((AEM && RGB == 0)
// ? 0 : TA0). Z-format textures are read like the matching CT format. CSA
// is applied for T4* only (gs_mem.h clut_entry contract).
//
// Colour functions (ps2tek table; results clamped to 255): MODULATE
// C = Cv*Ct >> 7, A = TCC ? Av*At >> 7 : Av; DECAL C = Ct, A = TCC ? At :
// Av; HIGHLIGHT C = (Cv*Ct >> 7) + Av, A = TCC ? At + Av : Av; HIGHLIGHT2
// as HIGHLIGHT but A = TCC ? At : Av. Fog: C = (F*C + (255-F)*FOGCOL) >> 8
// (one shift; ps2tek writes two separate shifts, they differ by at most 1,
// TODO(verify)).
//
// Per-pixel tests. Alpha test on the post-TFX alpha; on failure AFAIL
// KEEP drops the pixel, FB_ONLY writes the frame only, ZB_ONLY the Z only,
// RGB_ONLY the frame's RGB only (no Z). DATE tests bit 31 (32-bit frames)
// or bit 15 (16-bit frames) of the old frame pixel against DATM; CT24
// always passes. Depth test compares the pixel Z, saturated to the ZBUF
// format's width (24/16 bits, TODO(verify)), with the stored value;
// ZTE=0 is treated as ALWAYS (ps2tek calls it prohibited). An invalid ZBUF
// format disables the test and the Z write.
//
// Blend (ABE or AA1, AA1 coverage not modelled): per RGB channel
// ((A - B) * C >> 7) + D with an arithmetic (floor) shift; the reserved
// selector 3 reads as 0 for A/B/D and as FIX for C (TODO(verify)). Ad for
// a CT24 frame is 0x80, for a 16-bit frame bit15 ? 0x80 : 0 (TODO(verify));
// Cd of a 16-bit frame is c5 << 3. PABE: blend only when As bit 7 is set.
// Then dither (DTHE with a 16-bit frame: C += DIMX[y&3][x&3], signed 3-bit),
// then COLCLAMP (1 = clamp 0..255, 0 = & 0xFF). Output alpha is As (FBA
// ORs 0x80). FBMSK (1 = keep) is applied in the 32-bit ABGR8888 domain
// before converting to the frame format (ps2tek), RGB_ONLY adds 0xFF000000
// to it. 16-bit frames store c >> 3 and A >> 7; CT24 keeps the top byte
// (GsMemory::write). SCANMSK 2/3 skip even/odd lines.
//
// Speed (M7). Everything below produces exactly the integers of the plain
// per-pixel formulas above (tests/unit/gs_raster_diff_test.cpp runs the M6
// rasterizer against this one on random prims, state and memory):
//   * memory goes through GsMemory::Swz (per-format in-page tables, built
//     once per prim) instead of GsMemory::locate per access;
//   * a triangle row is one span (bounded by the edge functions), and the
//     interpolants step by quotient and remainder along it (FloorStep)
//     instead of dividing per pixel; STQ still divides per pixel (64-bit
//     when the operands fit); the sprite u steps the same way;
//   * the texture stage is a template per sampling mode and texel format,
//     picked once per prim; the CLUT is decoded to ABGR8888 once per load /
//     TEXA / CSA change (Rasterizer::ClutCache);
//   * reads nobody uses are skipped (the old frame pixel without DATE /
//     Cd / FBMSK; Z under ZTST ALWAYS), and a flat untextured sprite that
//     needs no read is a store loop (Pipe::fill_row).
// Speed (M9). Triangle and sprite rows go through Pipe::span4, four pixels
// at a time in SSE4.1 vectors, whenever the prim's texture pages meet
// neither its frame nor its Z pages (and those two do not meet): the same
// integers in 32-bit lanes, the reads of a group before its writes, the
// writes in pixel order. DATE and the depth test run before the texture;
// a group they reject entirely skips it when its texel reads cannot be
// cross-format, or are all of one (from, to) pair already noted (counted
// in bulk). STQ triangles divide u and v only for the groups that get that
// far. Interpolant stepping is branch-free, and a triangle's per-pixel
// steps are divided once per prim instead of once per row.
#include "gs/gs_raster.h"

#include <algorithm>
#include <atomic>
#include <cstring>
#include <initializer_list>

#include "common/counters.h"
#include "common/log.h"
#include "gs/gs_mem.h"
#include "gs/gs_raster_state.h"
#include "ee/ee_regs.h"

namespace ps2::gs {

Rasterizer::~Rasterizer() = default;

namespace {

namespace R = ::ps2::ee::gs::reg;
using s128 = __int128;

constexpr u32 kIdBadFrame = 0x1100u;
constexpr u32 kIdBadTex = 0x1101u;

// ---- small integer helpers -------------------------------------------------------------

constexpr s64 floor_div(s64 a, s64 b) {  // b > 0
    const s64 q = a / b;
    return (a % b != 0 && a < 0) ? q - 1 : q;
}
constexpr s64 ceil_div(s64 a, s64 b) { return -floor_div(-a, b); }  // b > 0
using detail::clamp64;
using detail::State;
using detail::TexKind;
using detail::Wrap;
constexpr u32 min255(s64 v) { return static_cast<u32>(clamp64(v, 0, 255)); }

/// a / b truncated toward zero for a 128-bit numerator, saturated to +-2^30
/// (texel coordinates; far beyond any texture). b == 0 -> +-2^30 by a's sign.
s64 div_sat(s128 a, s128 b) {
    constexpr s64 kLim = s64{1} << 30;
    if (b == 0) return a < 0 ? -kLim : kLim;
    if (b < 0) {
        a = -a;
        b = -b;
    }
    const s128 q = a / b;
    if (q > kLim) return kLim;
    if (q < -kLim) return -kLim;
    return static_cast<s64>(q);
}

/// div_sat(a << sh, b) (sh <= 18), with a 64-bit divide whenever the shifted
/// numerator and the divisor fit (same truncation and saturation).
s64 div_sat_shl(s64 a, unsigned sh, s64 b) {
    constexpr s64 kLim = s64{1} << 30;
    const s64 lim = s64{1} << (62 - sh);
    if (b != 0 && a > -lim && a < lim && b > -(s64{1} << 62) && b < (s64{1} << 62)) {
        s64 n = a * (s64{1} << sh);
        if (b < 0) {
            n = -n;
            b = -b;
        }
        const s64 q = n / b;
        return q > kLim ? kLim : (q < -kLim ? -kLim : q);
    }
    return div_sat(static_cast<s128>(a) << sh, b);
}

/// floor(N / d) for a numerator N that changes by a fixed dn per pixel
/// (d > 0): quotient/remainder stepping, exactly the per-pixel division.
struct FloorStep {
    s64 q = 0, r = 0, dq = 0, dr = 0, d = 1;
    void init(s128 n, s64 dn, s64 den) {
        step(dn, den);
        start(n);
    }
    /// The per-pixel step dn / den (den > 0): once per prim.
    void step(s64 dn, s64 den) {
        d = den;
        dq = dn / den;
        dr = dn % den;
        if (dr < 0) {
            dr += den;
            --dq;
        }
    }
    /// A new start numerator with the same step (a triangle row).
    void start(s128 n) {
        const s64 den = d;
        constexpr s128 kLim = s128{1} << 62;
        if (n > -kLim && n < kLim) {  // the usual case: a 64-bit divide
            q = static_cast<s64>(n) / den;
            r = static_cast<s64>(n) % den;
        } else {
            q = static_cast<s64>(n / den);
            r = static_cast<s64>(n % den);
        }
        if (r < 0) {
            r += den;
            --q;
        }
    }
    void next() {
        q += dq;
        r += dr;
        // if (r >= d) { r -= d; ++q; } without a branch (M9: the carry is
        // data dependent and mispredicted about half the time).
        const s64 c = -static_cast<s64>(r >= d);
        r -= d & c;
        q -= c;
    }
    /// N / d truncated toward zero.
    s64 trunc() const { return (q < 0 && r != 0) ? q + 1 : q; }
};

// ---- float decoding (integer only) ------------------------------------------------------

struct FParts {
    bool neg = false;
    s32 exp = 0;  ///< biased exponent field (0 = zero)
    u32 mant = 0; ///< 24-bit mantissa with the implicit 1, 0 for zero
};
FParts decode(u32 bits) {
    FParts f;
    f.neg = (bits & 0x80000000u) != 0;
    f.exp = static_cast<s32>((bits >> 23) & 0xFFu);
    f.mant = f.exp == 0 ? 0u : ((bits & 0x7FFFFFu) | 0x800000u);
    return f;
}
/// Aligns `f` to the exponent `emax`: a signed integer in units of the
/// prim's common scale (|value| < 2^24).
s64 align(const FParts& f, s32 emax) {
    if (f.mant == 0) return 0;
    const s32 sh = emax - f.exp;
    if (sh >= 24) return 0;
    const s64 m = static_cast<s64>(f.mant >> sh);
    return f.neg ? -m : m;
}

// ---- decoded drawing state ---------------------------------------------------------------

/// Per-pixel inputs produced by the coverage stage.
struct Frag {
    u32 r = 0, g = 0, b = 0, a = 0;
    u32 z = 0;
    u32 fog = 0;
    s64 u = 0, v = 0;  ///< texel coordinates, 8 fractional bits
};

/// M9: the fragments of up to kMax consecutive pixels x0, x0 + 1, ... of one
/// row (a triangle or sprite span), as arrays for Pipe::span. u and v fit 32
/// bits: every producer stays within div_sat's +-2^30.
struct Span {
    static constexpr unsigned kMax = 32;
    s32 y = 0, x0 = 0;
    unsigned n = 0;
    // Rounded up to whole groups of four; lanes past n are read (and
    // ignored) by Pipe::span4, so they start as 0.
    u32 r[kMax]{}, g[kMax]{}, b[kMax]{}, a[kMax]{}, z[kMax]{}, fog[kMax]{};
    s32 u[kMax]{}, v[kMax]{};
    /// STQ triangles leave u and v to Pipe::span4, which divides only for
    /// pixels that pass the depth test: pixel x0 + i has the numerators
    /// ns0 + i * dns (and t, q alike), u = div_sat_shl(ns, ush, nq).
    bool stq = false;
    unsigned ush = 0, vsh = 0;
    s64 ns0 = 0, nt0 = 0, nq0 = 0, dns = 0, dnt = 0, dnq = 0;
    void add(const Frag& f) {
        r[n] = f.r;
        g[n] = f.g;
        b[n] = f.b;
        a[n] = f.a;
        z[n] = f.z;
        fog[n] = f.fog;
        u[n] = static_cast<s32>(f.u);
        v[n] = static_cast<s32>(f.v);
        ++n;
    }
};

/// A conservative interval of 8 KB pages (not yet wrapped into the 512).
struct PageIv {
    u64 lo = 0, hi = 0;
    bool none = true;
};
/// The pages holding pixels [x0, x1] x [y0, y1] of `s` (page offsets grow
/// with the page row and column, and an unaligned base spills into the next
/// page: the upper end adds a page's worth of words).
PageIv page_iv(const GsMemory::Swz& s, u32 x0, u32 x1, u32 y0, u32 y1) {
    if (!s.valid()) return {};
    const u64 lo = (u64{s.base} + ((u64{y0 >> s.ph_log} * s.ppr + (x0 >> s.pw_log)) << 11)) >> 11;
    const u64 hi = (u64{s.base} + ((u64{y1 >> s.ph_log} * s.ppr + (x1 >> s.pw_log)) << 11) + 2047u) >> 11;
    return {lo, hi, false};
}
/// True if the two intervals can share a page of the 512 (wrapping).
bool meets(const PageIv& a, const PageIv& b) {
    if (a.none || b.none) return false;
    const u64 la = a.hi - a.lo + 1u, lb = b.hi - b.lo + 1u;
    if (la >= 512u || lb >= 512u) return true;
    return ((b.lo - a.lo) & 511u) < la || ((a.lo - b.lo) & 511u) < lb;
}

std::atomic<bool> g_span_path{true};

// SSE4.1 for the span path (GCC vector extensions; pmulld, pminsd, ...).
#define GS_SSE41 __attribute__((target("sse4.1")))
#define GS_SSE41_INL __attribute__((target("sse4.1"), always_inline)) inline
using v4s = s32 __attribute__((vector_size(16)));
using v4u = u32 __attribute__((vector_size(16)));
/// True when the host has SSE4.1 (checked once); else the per-pixel path.
bool span_isa() {
    static const bool ok = [] {
        __builtin_cpu_init();
        return __builtin_cpu_supports("sse4.1") != 0;
    }();
    return ok;
}
GS_SSE41_INL v4s splat(s32 x) { return v4s{x, x, x, x}; }
GS_SSE41_INL v4u splatu(u32 x) { return v4u{x, x, x, x}; }
GS_SSE41_INL v4s load4(const s32* p) {
    v4s v;
    std::memcpy(&v, p, sizeof v);
    return v;
}
GS_SSE41_INL v4u load4(const u32* p) {
    v4u v;
    std::memcpy(&v, p, sizeof v);
    return v;
}
GS_SSE41_INL v4s vmin(v4s a, v4s b) { return a < b ? a : b; }
GS_SSE41_INL v4s vmax(v4s a, v4s b) { return a > b ? a : b; }
/// A blend selector for A / B / D: Cs (0), Cd (1) or 0.
GS_SSE41_INL v4s pick3(u32 sel, v4s cs, v4s cd) { return sel == 0 ? cs : (sel == 1 ? cd : splat(0)); }

unsigned color_bits(u32 p) {
    switch (p) {
        case psm::CT32: case psm::Z32: return 32;
        case psm::CT24: case psm::Z24: return 24;
        case psm::CT16: case psm::CT16S: case psm::Z16: case psm::Z16S: return 16;
        default: return 0;
    }
}

}  // namespace

State detail::decode_state(const Prim& p, const GsRegs& regs) {
    State s;
    const GsRegs::Ctx c = regs.ctx(p.ctx());
    s.fpsm = f::frame_psm(c.frame);
    s.fbits = color_bits(s.fpsm);
    s.fbp = f::frame_fbp(c.frame) * 32u;
    s.fbw = f::frame_fbw(c.frame);
    s.fbmsk = f::frame_fbmsk(c.frame);

    s.zpsm = f::zbuf_psm(c.zbuf);
    s.zbp = f::zbuf_zbp(c.zbuf) * 32u;
    s.zmsk = f::zbuf_zmsk(c.zbuf) != 0;
    switch (s.zpsm) {
        case psm::Z32: s.zvalid = true; s.zmax = 0xFFFFFFFFu; break;
        case psm::Z24: s.zvalid = true; s.zmax = 0xFFFFFFu; break;
        case psm::Z16: case psm::Z16S: s.zvalid = true; s.zmax = 0xFFFFu; break;
        default: s.zvalid = false; break;
    }

    s.ate = f::test_ate(c.test);
    s.atst = f::test_atst(c.test);
    s.aref = f::test_aref(c.test);
    s.afail = f::test_afail(c.test);
    s.date = f::test_date(c.test);
    s.datm = f::test_datm(c.test);
    s.zte = f::test_zte(c.test);
    s.ztst = f::test_ztst(c.test);
    // M8 (lane X): ZTE = 0 turns the depth unit off, the Z write included
    // (TODO(verify): ps2tek calls ZTE 0 "prohibited?"; Fantavision's movie
    // player sets TEST = 0 after a GS reset and downscales the movie into
    // its frame buffer with ZBUF at block 0, which a Z write would stripe).
    if (!s.zte) s.zmsk = true;

    s.blend = (p.attr & (f::ABE | f::AA1)) != 0;
    s.ba = f::alpha_a(c.alpha);
    s.bb = f::alpha_b(c.alpha);
    s.bc = f::alpha_c(c.alpha);
    s.bd = f::alpha_d(c.alpha);
    s.bfix = f::alpha_fix(c.alpha);
    s.pabe = (regs.get(R::PABE) & 1u) != 0;
    s.colclamp = (regs.get(R::COLCLAMP) & 1u) != 0;
    s.fba = (c.fba & 1u) != 0;
    s.dthe = (regs.get(R::DTHE) & 1u) != 0;
    s.dimx = regs.get(R::DIMX);
    s.scanmsk = static_cast<u32>(regs.get(R::SCANMSK) & 3u);

    s.fge = (p.attr & f::FGE) != 0;
    const u64 fc = regs.get(R::FOGCOL);
    s.fogr = f::bits(fc, 0, 8);
    s.fogg = f::bits(fc, 8, 8);
    s.fogb = f::bits(fc, 16, 8);

    s.tme = (p.attr & f::TME) != 0;
    s.fst = (p.attr & f::FST) != 0;
    s.tpsm = f::tex0_psm(c.tex0);
    s.tbp = f::tex0_tbp0(c.tex0);
    s.tbw = f::tex0_tbw(c.tex0);
    s.tw = f::tex0_tw(c.tex0) > 10 ? 10u : f::tex0_tw(c.tex0);
    s.th = f::tex0_th(c.tex0) > 10 ? 10u : f::tex0_th(c.tex0);
    s.tcc = f::tex0_tcc(c.tex0);
    s.tfx = f::tex0_tfx(c.tex0);
    s.cpsm = f::tex0_cpsm(c.tex0);
    s.csa = f::tex0_csa(c.tex0);
    s.wms = f::clamp_wms(c.clamp);
    s.wmt = f::clamp_wmt(c.clamp);
    s.minu = f::clamp_minu(c.clamp);
    s.maxu = f::clamp_maxu(c.clamp);
    s.minv = f::clamp_minv(c.clamp);
    s.maxv = f::clamp_maxv(c.clamp);
    const u64 texa = regs.get(R::TEXA);
    s.ta0 = f::texa_ta0(texa);
    s.ta1 = f::texa_ta1(texa);
    s.aem = f::texa_aem(texa);

    // LOD 0 only; the LOD sign selects MMAG vs MMIN.
    const u32 lcm = f::tex1_lcm(c.tex1);
    s32 k = static_cast<s32>(f::bits(c.tex1, 32, 12));
    if (k & 0x800) k -= 0x1000;  // signed 7.4
    s32 lod16 = k;
    if (lcm == 0) {
        const FParts q = decode(p.v[p.nverts ? p.nverts - 1 : 0].q);
        const s32 l = static_cast<s32>(f::bits(c.tex1, 19, 2));
        // floor(log2(1/|Q|)) for |Q| = 1.m * 2^(exp-127): 127 - exp when m is
        // 0, one less otherwise (H1, #145; the rounding was up before). Q = 0
        // is an infinite LOD: minify.
        const s32 log2inv = 127 - q.exp - ((q.mant & 0x7FFFFFu) != 0 ? 1 : 0);
        lod16 = q.mant ? log2inv * (1 << l) * 16 + k : (1 << 20);
    }
    if (lod16 > 0) {
        const u32 mmin = f::tex1_mmin(c.tex1);
        s.bilinear = mmin == 1 || mmin == 4 || mmin == 5;
    } else {
        s.bilinear = f::tex1_mmag(c.tex1) != 0;
    }

    s.sx0 = static_cast<s32>(f::scissor_x0(c.scissor));
    s.sx1 = static_cast<s32>(f::scissor_x1(c.scissor));
    s.sy0 = static_cast<s32>(f::scissor_y0(c.scissor));
    s.sy1 = static_cast<s32>(f::scissor_y1(c.scissor));
    s.iip = (p.attr & f::IIP) != 0;

    s.wu = Wrap::of(s.wms, s.tw, s.minu, s.maxu);
    s.wv = Wrap::of(s.wmt, s.th, s.minv, s.maxv);
    s.fsw = GsMemory::swz(s.fpsm, s.fbp, s.fbw);
    s.zsw = GsMemory::swz(s.zpsm, s.zbp, s.fbw);  // the Z buffer uses FRAME.FBW
    s.tsw = GsMemory::swz(s.tpsm, s.tbp, s.tbw);
    switch (s.tpsm) {
        case psm::CT32: case psm::Z32: s.tkind = TexKind::C32; break;
        case psm::CT24: case psm::Z24: s.tkind = TexKind::C24; break;
        case psm::CT16: case psm::CT16S: case psm::Z16: case psm::Z16S: s.tkind = TexKind::C16; break;
        case psm::T8: case psm::T8H: case psm::T4: case psm::T4HL: case psm::T4HH: s.tkind = TexKind::Clut; break;
        default: s.tkind = TexKind::None; break;
    }
    const bool blend_cd = s.ba == 1 || s.bb == 1 || s.bd == 1 || s.bc == 1;
    s.need_old = (s.date && s.fbits != 24) || s.fbmsk != 0 || (s.ate && s.afail == 3) || (s.blend && blend_cd);
    return s;
}

namespace {

bool is_t4(u32 p) { return p == psm::T4 || p == psm::T4HL || p == psm::T4HH; }

// ---- the per-pixel pipeline ----------------------------------------------------------------

/// A 16-bit texel / CLUT entry (ABGR1555) as ABGR8888 with TEXA.
u32 expand16(const State& s, u32 c) {
    const u32 r5 = c & 31u, g5 = (c >> 5) & 31u, b5 = (c >> 10) & 31u;
    u32 a;
    if (c & 0x8000u) a = s.ta1;
    else a = (s.aem && (r5 | g5 | b5) == 0) ? 0u : s.ta0;
    return (r5 << 3) | (g5 << 11) | (b5 << 19) | (a << 24);
}

/// Texture sampling of a prim (selects the Pipe::pixel_t instantiation).
enum class TexMode : u8 { Off, Nearest, Bilinear };

class Pipe {
public:
    /// `clut` = the prim's CLUT decoded to ABGR8888 by index (TexKind::Clut).
    Pipe(const State& st, GsMemory& mem, RasterStats& stats, const u32* clut, const RowSel& rows,
         GsMemory::CrossLog* xlog)
        : s_(st), m_(mem), stats_(stats), clut_(clut), rows_(rows), xlog_(xlog), px_(select(st)), sx_(select_span(st)),
          wu_(w32(st.wu)), wv_(w32(st.wv)) {}

    /// The rows this pipe draws (GS thread workers draw interleaved rows).
    const RowSel& rows() const { return rows_; }

    /// SCANMSK: true if row y is skipped entirely.
    bool row_masked(s64 y) const { return (s_.scanmsk == 2 && (y & 1) == 0) || (s_.scanmsk == 3 && (y & 1) == 1); }
    /// One pixel already known to be inside the scissor and not scan-masked
    /// (the triangle/sprite/point loops clip their boxes and skip masked rows).
    void pixel(s32 x, s32 y, const Frag& fr) { (this->*px_)(x, y, fr); }
    /// True when every pixel of a flat untextured prim gets the same frame and
    /// Z value and no test reads memory (no alpha test, DATE, blend, FBMSK,
    /// dither; Z test off or ALWAYS): fill_row() then only stores.
    bool fill_ok() const {
        return !s_.tme && s_.fbits != 16 && !s_.ate && !s_.need_old && !s_.blend &&
               (!s_.zvalid || !s_.zte || s_.ztst == 1);
    }
    /// pixel() for x0..x1 of row y with one Frag, when fill_ok().
    void fill_row(s32 y, s32 x0, s32 x1, const Frag& fr);
    /// With the scissor and SCANMSK checks (lines only clip their major axis).
    void pixel_checked(s32 x, s32 y, const Frag& fr) {
        if (x < s_.sx0 || x > s_.sx1 || y < s_.sy0 || y > s_.sy1) return;
        if (row_masked(y) || !rows_.owns(y)) return;
        pixel(x, y, fr);
    }

    /// M9: decides whether this prim's rows may go through span(): every
    /// pixel of the prim lies in [x0, x1] x [y0, y1] (the clipped box). A
    /// span reads all its texels, old frame pixels and Z values before it
    /// writes, so it is only taken when no write can reach what another
    /// pixel of the span reads: the texture's pages meet neither the
    /// frame's nor the Z buffer's, and the frame's do not meet the Z
    /// buffer's (a prim sampling its own frame keeps the per-pixel path).
    /// Diagnostics only (bench --gs-stats): `kind` 0 triangle, 1 sprite;
    /// `tex_box` a sprite's own texels (Rasterizer::sprite_texels: u0, u1,
    /// v0, v1), to count the sprites refused here whose own box would pass
    /// (M9 wave 7 measured checking that box instead: not kept, DECISIONS
    /// #96), or nullptr.
    void begin(s64 x0, s64 x1, s64 y0, s64 y1, unsigned kind = 0, const u32* tex_box = nullptr) {
        vec_ = false;
        const bool diag = g_span_diag.on.load(std::memory_order_relaxed);
        if (!g_span_path.load(std::memory_order_relaxed) || !span_isa()) {
            if (diag) g_span_diag.off[kind].fetch_add(1, std::memory_order_relaxed);
            return;
        }
        const u32 ux0 = static_cast<u32>(x0), ux1 = static_cast<u32>(x1);
        const u32 uy0 = static_cast<u32>(y0), uy1 = static_cast<u32>(y1);
        const PageIv fp = page_iv(s_.fsw, ux0, ux1, uy0, uy1);
        const bool zused = s_.zvalid && ((s_.zte && s_.ztst >= 2) || !s_.zmsk);
        const PageIv zp = zused ? page_iv(s_.zsw, ux0, ux1, uy0, uy1) : PageIv{};
        if (meets(fp, zp)) {
            if (diag) g_span_diag.fz[kind].fetch_add(1, std::memory_order_relaxed);
            return;
        }
        if (s_.tme && s_.tkind != TexKind::None) {
            const PageIv tp = page_iv(s_.tsw, s_.wu.min_out(), s_.wu.max_out(), s_.wv.min_out(), s_.wv.max_out());
            if (meets(tp, fp) || meets(tp, zp)) {
                if (diag) {
                    g_span_diag.tex[kind].fetch_add(1, std::memory_order_relaxed);
                    if (tex_box) {
                        const PageIv bp = page_iv(s_.tsw, tex_box[0], tex_box[1], tex_box[2], tex_box[3]);
                        if (!meets(bp, fp) && !meets(bp, zp))
                            g_span_diag.tex_box[kind].fetch_add(1, std::memory_order_relaxed);
                    }
                }
                return;
            }
            // Texture pages: all clean (unwritten or the texture's class),
            // or all of one other class (every texel read is then a cross
            // read of that one pair)? The interval is conservative, and the
            // GS thread protects only the pages a prim reads (a sprite's own
            // texel box, #84): others in it may be drawn by other lanes
            // meanwhile (relaxed loads, TSan). Whatever they show, the
            // answer holds the pages actually read to a stricter standard,
            // so the result does not depend on it.
            const u8 cls = s_.tsw.cls, c0 = m_.class_at(static_cast<u32>(tp.lo));
            bool clean = tp.hi - tp.lo < 512u, uni = clean && c0 != 0 && c0 != cls;
            for (u64 pg = tp.lo; (clean || uni) && pg <= tp.hi; ++pg) {
                const u8 c = m_.class_at(static_cast<u32>(pg));
                clean = clean && (c == 0 || c == cls);
                uni = uni && c == c0;
            }
            nocross_ = clean;
            ucross_ = uni ? c0 : 0;
        }
        if (diag) g_span_diag.span[kind].fetch_add(1, std::memory_order_relaxed);
        vec_ = true;
    }
    /// True when begin() chose span(); else the caller draws with pixel().
    bool vec() const { return vec_; }
    /// The pixels of `sp` (inside the scissor, not scan-masked, owned rows),
    /// exactly as pixel() one after the other.
    void span(const Span& sp) { (this->*sx_)(sp); }

private:
    using PixelFn = void (Pipe::*)(s32, s32, const Frag&);
    using SpanFn = void (Pipe::*)(const Span&);

    /// Wrap with 32-bit fields (every field fits; texel indices are within
    /// +-2^22).
    struct Wrap32 {
        s32 andm, orm, lo, hi;
    };
    static Wrap32 w32(const Wrap& w) {
        return {static_cast<s32>(w.andm), static_cast<s32>(w.orm), static_cast<s32>(w.lo), static_cast<s32>(w.hi)};
    }
    GS_SSE41_INL static v4s wrap4(const Wrap32& w, v4s i) {
        return vmin(vmax((i & w.andm) | w.orm, splat(w.lo)), splat(w.hi));  // lo <= hi
    }
    /// Texels at wrapped (tx, ty) as ABGR8888 (texel()), with their words
    /// and the page classes seen, for the `na` active lanes (the others
    /// read nothing - their coordinates lie past the prim's texels - and
    /// are 0).
    template <TexKind TK>
    GS_SSE41_INL v4u fetch4(v4s tx, v4s ty, unsigned na, u32* word, u8* was) const {
        const GsMemory::Swz& ts = s_.tsw;
        const v4u utx = __builtin_convertvector(tx, v4u), uty = __builtin_convertvector(ty, v4u);
        const v4u base = ts.base + (((uty >> ts.ph_log) * ts.ppr) << 11) + ((utx >> ts.pw_log) << 11);
        const v4u idx = ((uty & ((1u << ts.ph_log) - 1u)) << ts.pw_log) | (utx & ((1u << ts.pw_log) - 1u));
        const u32* words = m_.words();
        const u8* pc = m_.page_classes();
        v4u raw = splatu(0);
        for (unsigned k = 0; k < 4; ++k) {
            word[k] = 0;
            was[k] = 0;
        }
        for (unsigned k = 0; k < na; ++k) {
            const u32 e = ts.lut[idx[k]];
            const u32 wd = (base[k] + (e & 0x7FFu)) & (GsMemory::kWords - 1u);
            word[k] = wd;
            was[k] = pc[wd >> 11];
            const u32 r = (words[wd] >> ((e >> 11) + ts.xshift)) & ts.mask;
            if constexpr (TK == TexKind::Clut) raw[k] = clut_[r];  // r < 256 (T8*) / 16 (T4*)
            else raw[k] = r;
        }
        if constexpr (TK == TexKind::C24) {
            const v4u rgb = raw & 0xFFFFFFu;
            const v4s clear = s_.aem ? (rgb == 0u) : splat(0);
            return rgb | ((clear ? splatu(0) : splatu(s_.ta0)) << 24);
        } else if constexpr (TK == TexKind::C16) {
            const v4u r5 = raw & 31u, g5 = (raw >> 5) & 31u, b5 = (raw >> 10) & 31u;
            const v4s clear = s_.aem ? ((r5 | g5 | b5) == 0u) : splat(0);
            const v4u a = (raw & 0x8000u) != 0u ? splatu(s_.ta1) : (clear ? splatu(0) : splatu(s_.ta0));
            return (r5 << 3) | (g5 << 11) | (b5 << 19) | (a << 24);
        } else {
            return raw;
        }
    }
    /// u, v of pixels g .. g + 3 (the active ones divided for STQ spans).
    GS_SSE41_INL static void uv4(const Span& sp, unsigned g, unsigned na, v4s& u, v4s& v) {
        if (!sp.stq) {
            u = load4(sp.u + g);
            v = load4(sp.v + g);
            return;
        }
        u = splat(0);
        v = splat(0);
        for (unsigned k = 0; k < na; ++k) {
            const s64 i = static_cast<s64>(g + k);
            const s64 nq = sp.nq0 + i * sp.dnq;
            u[k] = static_cast<s32>(div_sat_shl(sp.ns0 + i * sp.dns, sp.ush, nq));
            v[k] = static_cast<s32>(div_sat_shl(sp.nt0 + i * sp.dnt, sp.vsh, nq));
        }
    }
    template <TexMode TM, TexKind TK>
    GS_SSE41_INL v4u tex4(const Span& sp, unsigned g, unsigned na, bool notes);
    template <TexMode TM, TexKind TK>
    GS_SSE41 void span4(const Span& sp);
    template <TexMode TM>
    static SpanFn select_span_kind(TexKind k) {
        switch (k) {
            case TexKind::C32: return &Pipe::span4<TM, TexKind::C32>;
            case TexKind::C24: return &Pipe::span4<TM, TexKind::C24>;
            case TexKind::C16: return &Pipe::span4<TM, TexKind::C16>;
            case TexKind::Clut: return &Pipe::span4<TM, TexKind::Clut>;
            default: return &Pipe::span4<TM, TexKind::None>;
        }
    }
    static SpanFn select_span(const State& st) {
        if (!st.tme) return &Pipe::span4<TexMode::Off, TexKind::None>;
        return st.bilinear ? select_span_kind<TexMode::Bilinear>(st.tkind)
                           : select_span_kind<TexMode::Nearest>(st.tkind);
    }
    // The texture stage is specialised per prim (sampling mode x texel
    // format); everything after it is shared (tail()). TexKind::None with a
    // sampling mode is an invalid TEX0.PSM: texels count and read as 0.
    template <TexMode TM, TexKind TK>
    void pixel_t(s32 x, s32 y, const Frag& fr);
    void tail(u32 ux, u32 uy, s64 cr, s64 cg, s64 cb, u32 ca, u32 fz);

    template <TexMode TM>
    static PixelFn select_kind(TexKind k) {
        switch (k) {
            case TexKind::C32: return &Pipe::pixel_t<TM, TexKind::C32>;
            case TexKind::C24: return &Pipe::pixel_t<TM, TexKind::C24>;
            case TexKind::C16: return &Pipe::pixel_t<TM, TexKind::C16>;
            case TexKind::Clut: return &Pipe::pixel_t<TM, TexKind::Clut>;
            default: return &Pipe::pixel_t<TM, TexKind::None>;
        }
    }
    static PixelFn select(const State& st) {
        if (!st.tme) return &Pipe::pixel_t<TexMode::Off, TexKind::None>;
        return st.bilinear ? select_kind<TexMode::Bilinear>(st.tkind) : select_kind<TexMode::Nearest>(st.tkind);
    }

    u32 expand16(u32 c) const { return gs::expand16(s_, c); }
    /// One texel (already wrapped coordinates; row `r` of the texture) as
    /// ABGR8888. TK is a valid format.
    template <TexKind TK>
    u32 texel(GsMemory::Swz::Row r, GsMemory::Swz::Col c) const {
        const u32 raw = m_.read_tex(s_.tsw, s_.tsw.at(r, c), xlog_);
        if constexpr (TK == TexKind::C32) {
            return raw;
        } else if constexpr (TK == TexKind::C24) {
            const u32 rgb = raw & 0xFFFFFFu;
            const u32 a = (s_.aem && rgb == 0) ? 0u : s_.ta0;
            return rgb | (a << 24);
        } else if constexpr (TK == TexKind::C16) {
            return expand16(raw);
        } else {
            return clut_[raw];  // raw < 256 (T8*) / 16 (T4*)
        }
    }
    template <TexMode TM, TexKind TK>
    u32 sample(s64 u, s64 v) const {
        if constexpr (TK == TexKind::None) {
            stats_.texels += TM == TexMode::Bilinear ? 4u : 1u;
            return 0;
        } else if constexpr (TM == TexMode::Nearest) {
            const u32 tx = s_.wu(u >> 8), ty = s_.wv(v >> 8);
            ++stats_.texels;
            return texel<TK>(s_.tsw.row(ty), s_.tsw.col(tx));
        } else {
            const s64 uu = u - 128, vv = v - 128;
            const s64 i0 = uu >> 8, j0 = vv >> 8;
            const u32 fu = static_cast<u32>(uu & 255), fv = static_cast<u32>(vv & 255);
            stats_.texels += 4;
            const GsMemory::Swz::Row r0 = s_.tsw.row(s_.wv(j0)), r1 = s_.tsw.row(s_.wv(j0 + 1));
            const GsMemory::Swz::Col c0 = s_.tsw.col(s_.wu(i0)), c1 = s_.tsw.col(s_.wu(i0 + 1));
            const u32 t[4] = {texel<TK>(r0, c0), texel<TK>(r0, c1), texel<TK>(r1, c0), texel<TK>(r1, c1)};
            const u32 w[4] = {(256 - fu) * (256 - fv), fu * (256 - fv), (256 - fu) * fv, fu * fv};
            // Per channel sum c * w >> 16, two channels per 64-bit lane pair
            // (R|B and G|A at bits 0 and 32; each sum < 255 * 2^16 < 2^24,
            // so the lanes never carry into each other).
            u64 rb = 0, ga = 0;
            for (unsigned k = 0; k < 4; ++k) {
                const u64 c = t[k];
                rb += ((c & 0xFFu) | ((c & 0xFF0000u) << 16)) * w[k];
                ga += (((c >> 8) & 0xFFu) | ((c & 0xFF000000u) << 8)) * w[k];
            }
            return static_cast<u32>(((rb >> 16) & 0xFFu) | (((ga >> 16) & 0xFFu) << 8) | (((rb >> 48) & 0xFFu) << 16) |
                                    (((ga >> 48) & 0xFFu) << 24));
        }
    }
    bool atest(u32 a) const {
        switch (s_.atst) {
            case 0: return false;
            case 1: return true;
            case 2: return a < s_.aref;
            case 3: return a <= s_.aref;
            case 4: return a == s_.aref;
            case 5: return a >= s_.aref;
            case 6: return a > s_.aref;
            default: return a != s_.aref;
        }
    }

    const State& s_;
    GsMemory& m_;
    RasterStats& stats_;
    const u32* clut_;
    RowSel rows_;
    GsMemory::CrossLog* xlog_;  ///< nullptr: cross-format reads go straight to GsMemory
    PixelFn px_;
    SpanFn sx_;  ///< span4 for this prim's sampling mode and texel format
    Wrap32 wu_, wv_;
    bool vec_ = false;
    /// No texel of this prim can be a cross-format read (every texture page
    /// is unwritten or of the texture's layout class): span4 may then skip
    /// the texture of pixels already rejected.
    bool nocross_ = false;
    /// Nonzero: every texture page has this layout class, not the
    /// texture's; once the pair is noted, texel reads are counted in bulk.
    u8 ucross_ = 0;
};

template <TexMode TM, TexKind TK>
void Pipe::pixel_t(s32 x, s32 y, const Frag& fr) {
    s64 cr = fr.r, cg = fr.g, cb = fr.b;
    u32 ca = fr.a;

    // Texture + colour function.
    if constexpr (TM != TexMode::Off) {
        if (xlog_) xlog_->y = y;
        const u32 t = sample<TM, TK>(fr.u, fr.v);
        const u32 tr = t & 0xFFu, tg = (t >> 8) & 0xFFu, tb = (t >> 16) & 0xFFu, ta = t >> 24;
        const u32 av = ca;
        switch (s_.tfx) {
            case 0:  // MODULATE
                cr = min255((cr * tr) >> 7);
                cg = min255((cg * tg) >> 7);
                cb = min255((cb * tb) >> 7);
                if (s_.tcc) ca = min255((s64{av} * ta) >> 7);
                break;
            case 1:  // DECAL
                cr = tr;
                cg = tg;
                cb = tb;
                if (s_.tcc) ca = ta;
                break;
            default:  // HIGHLIGHT / HIGHLIGHT2
                cr = min255(((cr * tr) >> 7) + av);
                cg = min255(((cg * tg) >> 7) + av);
                cb = min255(((cb * tb) >> 7) + av);
                if (s_.tcc) ca = s_.tfx == 2 ? min255(s64{ta} + av) : ta;
                break;
        }
    }

    // Fog.
    if (s_.fge) {
        const s64 fo = fr.fog, nf = 255 - fo;
        cr = (fo * cr + nf * s_.fogr) >> 8;
        cg = (fo * cg + nf * s_.fogg) >> 8;
        cb = (fo * cb + nf * s_.fogb) >> 8;
    }
    tail(static_cast<u32>(x), static_cast<u32>(y), cr, cg, cb, ca, fr.z);
}

void Pipe::fill_row(s32 y, s32 x0, s32 x1, const Frag& fr) {
    // tail() with its outcome fixed: 32/24-bit frame written, Z written
    // unless ZMSK, colour = the fragment's (fogged) colour clamped or wrapped.
    s64 cr = fr.r, cg = fr.g, cb = fr.b;
    if (s_.fge) {
        const s64 fo = fr.fog, nf = 255 - fo;
        cr = (fo * cr + nf * s_.fogr) >> 8;
        cg = (fo * cg + nf * s_.fogg) >> 8;
        cb = (fo * cb + nf * s_.fogb) >> 8;
    }
    if (s_.colclamp) {
        cr = clamp64(cr, 0, 255);
        cg = clamp64(cg, 0, 255);
        cb = clamp64(cb, 0, 255);
    } else {
        cr &= 0xFF;
        cg &= 0xFF;
        cb &= 0xFF;
    }
    const u32 a_out = (fr.a & 0xFFu) | (s_.fba ? 0x80u : 0u);
    const u32 w = static_cast<u32>(cr) | (static_cast<u32>(cg) << 8) | (static_cast<u32>(cb) << 16) | (a_out << 24);
    const u32 z = fr.z > s_.zmax ? s_.zmax : fr.z;
    const bool z_write = s_.zvalid && !s_.zmsk;
    const GsMemory::Swz::Row fr_row = s_.fsw.row(static_cast<u32>(y));
    const GsMemory::Swz::Row z_row = z_write ? s_.zsw.row(static_cast<u32>(y)) : GsMemory::Swz::Row{0, 0};
    for (s32 x = x0; x <= x1; ++x) {
        m_.put(s_.fsw, s_.fsw.at(fr_row, static_cast<u32>(x)), w);
        if (z_write) m_.put(s_.zsw, s_.zsw.at(z_row, static_cast<u32>(x)), z);
    }
    stats_.pixels += static_cast<u64>(x1 - x0 + 1);
}

/// Alpha test onwards.
void Pipe::tail(u32 ux, u32 uy, s64 cr, s64 cg, s64 cb, u32 ca, u32 fz) {
    // Alpha test.
    bool fb_write = s_.fbits != 0, z_write = s_.zvalid && !s_.zmsk, rgb_only = false;
    if (s_.ate && !atest(ca)) {
        switch (s_.afail) {
            case 0: return;
            case 1: z_write = false; break;
            case 2: fb_write = false; break;
            default: z_write = false; rgb_only = true; break;
        }
    }

    // Destination alpha test.
    // (Frame pixel: fbits != 0 here, Rasterizer::draw drops invalid frames.)
    GsMemory::Where fw{};
    u32 old = 0;
    if (s_.need_old) {
        fw = s_.fsw.at(ux, uy);
        old = m_.get(s_.fsw, fw);
    }
    if (s_.date && s_.fbits != 24) {
        const u32 bit = s_.fbits == 16 ? (old >> 15) & 1u : (old >> 31) & 1u;
        if (bit != s_.datm) return;
    }

    // Depth test.
    const u32 z = fz > s_.zmax ? s_.zmax : fz;
    GsMemory::Where zw{};
    bool have_zw = false;
    if (s_.zvalid && s_.zte) {
        if (s_.ztst == 0) return;  // NEVER
        if (s_.ztst >= 2) {        // GEQUAL / GREATER (ALWAYS needs no read)
            zw = s_.zsw.at(ux, uy);
            have_zw = true;
            const u32 zold = m_.get(s_.zsw, zw);
            if (s_.ztst == 2 ? z < zold : z <= zold) return;
        }
    }
    if (!fb_write && !z_write) return;

    if (fb_write) {
        // Destination colour as ABGR8888.
        u32 d32;
        if (s_.fbits == 16) {
            d32 = ((old & 31u) << 3) | (((old >> 5) & 31u) << 11) | (((old >> 10) & 31u) << 19) |
                  ((old & 0x8000u) ? 0x80000000u : 0u);
        } else if (s_.fbits == 24) {
            d32 = (old & 0xFFFFFFu) | 0x80000000u;
        } else {
            d32 = old;
        }

        if (s_.blend && (!s_.pabe || (ca & 0x80u))) {
            const s64 cs[3] = {cr, cg, cb};
            const s64 cd[3] = {d32 & 0xFFu, (d32 >> 8) & 0xFFu, (d32 >> 16) & 0xFFu};
            const s64 cc = s_.bc == 0 ? s64{ca} : (s_.bc == 1 ? s64{d32 >> 24} : s64{s_.bfix});
            s64 out[3];
            for (unsigned i = 0; i < 3; ++i) {
                const s64 a = s_.ba == 0 ? cs[i] : (s_.ba == 1 ? cd[i] : 0);
                const s64 b = s_.bb == 0 ? cs[i] : (s_.bb == 1 ? cd[i] : 0);
                const s64 d = s_.bd == 0 ? cs[i] : (s_.bd == 1 ? cd[i] : 0);
                out[i] = (((a - b) * cc) >> 7) + d;
            }
            cr = out[0];
            cg = out[1];
            cb = out[2];
        }
        if (s_.dthe && s_.fbits == 16) {
            const unsigned sh = (uy & 3u) * 16u + (ux & 3u) * 4u;
            s64 dv = static_cast<s64>((s_.dimx >> sh) & 7u);
            if (dv & 4) dv -= 8;
            cr += dv;
            cg += dv;
            cb += dv;
        }
        if (s_.colclamp) {
            cr = clamp64(cr, 0, 255);
            cg = clamp64(cg, 0, 255);
            cb = clamp64(cb, 0, 255);
        } else {
            cr &= 0xFF;
            cg &= 0xFF;
            cb &= 0xFF;
        }
        u32 a_out = ca & 0xFFu;
        if (s_.fba) a_out |= 0x80u;
        const u32 n32 = static_cast<u32>(cr) | (static_cast<u32>(cg) << 8) | (static_cast<u32>(cb) << 16) |
                        (a_out << 24);
        const u32 mask = s_.fbmsk | (rgb_only ? 0xFF000000u : 0u);
        const u32 m32 = (n32 & ~mask) | (d32 & mask);
        u32 w;
        if (s_.fbits == 16) {
            w = ((m32 >> 3) & 31u) | (((m32 >> 11) & 31u) << 5) | (((m32 >> 19) & 31u) << 10) |
                ((m32 >> 31) << 15);
        } else {
            w = m32;  // CT24: GsMemory keeps bits 31..24
        }
        m_.put(s_.fsw, s_.need_old ? fw : s_.fsw.at(ux, uy), w);
    }
    if (z_write) m_.put(s_.zsw, have_zw ? zw : s_.zsw.at(ux, uy), z);
    ++stats_.pixels;
}

// ---- the span path (M9) -------------------------------------------------------------------
//
// pixel_t() and tail() for a row segment, four pixels at a time in SSE4.1
// vectors (GCC vector extensions; the host check is span_isa()): the same
// integer formulas, in 32 bits (colours and alpha stay within 0..255 before
// the blend, blend terms within +-2^16, texel indices within +-2^22, u and
// v within +-2^30). Memory is read and written a pixel at a time: each
// group of four reads its texels, old frame pixels and Z values, then
// writes in pixel order, and Pipe::begin() only allows the path when no
// write can reach a read of the same prim, so the order of the reads does
// not matter. Cross-format texel reads are noted in pixel_t()'s order
// (pixel by pixel, the bilinear texels in fetch order).

template <TexMode TM, TexKind TK>
GS_SSE41_INL v4u Pipe::tex4(const Span& sp, unsigned g, unsigned na, bool notes) {
    if constexpr (TK == TexKind::None) {
        return splatu(0);
    } else if constexpr (TM == TexMode::Nearest) {
        v4s u, v;
        uv4(sp, g, na, u, v);
        const v4s tx = wrap4(wu_, u >> 8), ty = wrap4(wv_, v >> 8);
        u32 word[4];
        u8 was[4];
        const v4u t = fetch4<TK>(tx, ty, na, word, was);
        const u8 cls = s_.tsw.cls;
        bool cross = false;
        if (notes)
            for (unsigned k = 0; k < na; ++k) cross |= was[k] != 0 && was[k] != cls;
        if (cross) [[unlikely]]
            for (unsigned k = 0; k < na; ++k) m_.note_tex(s_.tsw, word[k], was[k], xlog_);
        return t;
    } else {
        v4s u, v;
        uv4(sp, g, na, u, v);
        const v4s uu = u - 128, vv = v - 128;
        const v4s i0 = uu >> 8, j0 = vv >> 8;
        const v4s fu = uu & 255, fv = vv & 255;
        const v4s tx0 = wrap4(wu_, i0), tx1 = wrap4(wu_, i0 + 1);
        const v4s ty0 = wrap4(wv_, j0), ty1 = wrap4(wv_, j0 + 1);
        u32 word[4][4];
        u8 was[4][4];
        const v4u t0 = fetch4<TK>(tx0, ty0, na, word[0], was[0]);
        const v4u t1 = fetch4<TK>(tx1, ty0, na, word[1], was[1]);
        const v4u t2 = fetch4<TK>(tx0, ty1, na, word[2], was[2]);
        const v4u t3 = fetch4<TK>(tx1, ty1, na, word[3], was[3]);
        const u8 cls = s_.tsw.cls;
        bool cross = false;
        if (notes)
            for (unsigned k = 0; k < na; ++k)
                for (unsigned j = 0; j < 4; ++j) cross |= was[j][k] != 0 && was[j][k] != cls;
        if (cross) [[unlikely]]
            for (unsigned k = 0; k < na; ++k)
                for (unsigned j = 0; j < 4; ++j) m_.note_tex(s_.tsw, word[j][k], was[j][k], xlog_);
        // sum c * wx * wy >> 16 as (h0 * (256 - fv) + h1 * fv) >> 16 with
        // h = c0 * (256 - fu) + c1 * fu: the same integer (< 2^24).
        const v4u ufu = __builtin_convertvector(fu, v4u), ufv = __builtin_convertvector(fv, v4u);
        const v4u gu = 256u - ufu, gv = 256u - ufv;
        v4u t = splatu(0);
        for (unsigned c = 0; c < 32; c += 8) {
            const v4u h0 = ((t0 >> c) & 255u) * gu + ((t1 >> c) & 255u) * ufu;
            const v4u h1 = ((t2 >> c) & 255u) * gu + ((t3 >> c) & 255u) * ufu;
            t |= ((h0 * gv + h1 * ufv) >> 16) << c;
        }
        return t;
    }
}

template <TexMode TM, TexKind TK>
GS_SSE41 void Pipe::span4(const Span& sp) {
    const unsigned n = sp.n;
    const u32 uy = static_cast<u32>(sp.y), ux0 = static_cast<u32>(sp.x0);
    const u32* words = m_.words();
    if constexpr (TM != TexMode::Off) {
        stats_.texels += u64{n} * (TM == TexMode::Bilinear ? 4u : 1u);
        if (xlog_) xlog_->y = sp.y;
    }
    const GsMemory::Swz& fs = s_.fsw;
    const GsMemory::Swz& zs = s_.zsw;
    const GsMemory::Swz::Row frow = fs.row(uy);
    const bool z_on = s_.zvalid && !s_.zmsk;
    const bool ztest = s_.zvalid && s_.zte;
    const bool znever = ztest && s_.ztst == 0;
    const bool zread = ztest && s_.ztst >= 2;
    const GsMemory::Swz::Row zrow = (zread || z_on) ? zs.row(uy) : GsMemory::Swz::Row{0, 0};
    const unsigned fbits = s_.fbits;
    s32 dv4[4]{};
    if (s_.dthe && fbits == 16) {
        for (u32 k = 0; k < 4; ++k) {
            s32 dv = static_cast<s32>((s_.dimx >> ((uy & 3u) * 16u + k * 4u)) & 7u);
            if (dv & 4) dv -= 8;
            dv4[k] = dv;
        }
    }
    constexpr unsigned NT = TM == TexMode::Bilinear ? 4u : 1u;
    u64 px = 0;
    for (unsigned g = 0; g < n; g += 4) {
        const unsigned na = n - g < 4 ? n - g : 4u;  // active lanes
        // The texel reads of this group need no notes when none can be
        // cross-format, or all are of one pair already noted (counted here).
        bool bulk = true;
        if constexpr (TM != TexMode::Off && TK != TexKind::None) {
            if (!nocross_) {
                bulk = ucross_ != 0 && m_.cross_noted(ucross_, s_.tsw.cls, xlog_);
                if (bulk) m_.count_cross(u64{na} * NT, xlog_);
            }
        }
        if (znever) {  // ZTST NEVER: nothing is written; only the texel reads count
            if constexpr (TM != TexMode::Off)
                if (!bulk) (void)tex4<TM, TK>(sp, g, na, true);
            continue;
        }

        // Destination alpha test and depth test first (they read no texel):
        // a group they kill needs no texture unless its reads may be
        // cross-format (then they are counted as pixel_t() counts them).
        v4s live = splat(-1);
        GsMemory::Where fw[4], zwh[4];
        v4u old = splatu(0), zold = splatu(0);
        // Only the active lanes read memory: the others lie past the span,
        // perhaps past the buffer's width, i.e. in rows another GS lane may
        // be drawing (their values were never used; M9 wave 7, TSan).
        for (unsigned k = 0; k < 4; ++k) {
            fw[k] = fs.at(frow, ux0 + g + k);
            if (s_.need_old && k < na) old[k] = (words[fw[k].word] >> fw[k].shift) & fs.mask;
        }
        if (s_.date && fbits != 24) {
            const unsigned bsh = fbits == 16 ? 15u : 31u;
            live &= ((old >> bsh) & 1u) == s_.datm;
        }
        const v4u zmax = splatu(s_.zmax);
        v4u z = load4(sp.z + g);
        z = z > zmax ? zmax : z;
        if (zread || z_on)
            for (unsigned k = 0; k < 4; ++k) {
                zwh[k] = zs.at(zrow, ux0 + g + k);
                if (zread && k < na) zold[k] = (words[zwh[k].word] >> zwh[k].shift) & zs.mask;
            }
        if (zread) live &= s_.ztst == 2 ? z >= zold : z > zold;
        if (bulk) {
            bool any = false;
            for (unsigned k = 0; k < na; ++k) any |= live[k] != 0;
            if (!any) continue;
        }

        v4s cr = __builtin_convertvector(load4(sp.r + g), v4s);
        v4s cg = __builtin_convertvector(load4(sp.g + g), v4s);
        v4s cb = __builtin_convertvector(load4(sp.b + g), v4s);
        v4s ca = __builtin_convertvector(load4(sp.a + g), v4s);

        // Texture + colour function.
        if constexpr (TM != TexMode::Off) {
            const v4u t = tex4<TM, TK>(sp, g, na, !bulk);
            const v4s tr = __builtin_convertvector(t & 0xFFu, v4s);
            const v4s tg = __builtin_convertvector((t >> 8) & 0xFFu, v4s);
            const v4s tb = __builtin_convertvector((t >> 16) & 0xFFu, v4s);
            const v4s ta = __builtin_convertvector(t >> 24, v4s);
            const v4s c255 = splat(255);
            switch (s_.tfx) {
                case 0:  // MODULATE
                    cr = vmin((cr * tr) >> 7, c255);
                    cg = vmin((cg * tg) >> 7, c255);
                    cb = vmin((cb * tb) >> 7, c255);
                    if (s_.tcc) ca = vmin((ca * ta) >> 7, c255);
                    break;
                case 1:  // DECAL
                    cr = tr;
                    cg = tg;
                    cb = tb;
                    if (s_.tcc) ca = ta;
                    break;
                default:  // HIGHLIGHT / HIGHLIGHT2
                    cr = vmin(((cr * tr) >> 7) + ca, c255);
                    cg = vmin(((cg * tg) >> 7) + ca, c255);
                    cb = vmin(((cb * tb) >> 7) + ca, c255);
                    if (s_.tcc) ca = s_.tfx == 2 ? vmin(ta + ca, c255) : ta;
                    break;
            }
        }
        // Fog.
        if (s_.fge) {
            const v4s fo = __builtin_convertvector(load4(sp.fog + g), v4s), nf = 255 - fo;
            cr = (fo * cr + nf * static_cast<s32>(s_.fogr)) >> 8;
            cg = (fo * cg + nf * static_cast<s32>(s_.fogg)) >> 8;
            cb = (fo * cb + nf * static_cast<s32>(s_.fogb)) >> 8;
        }

        // Alpha test: which pixels write the frame / Z (-1 or 0 per lane).
        v4s fbw = splat(-1), zw = splat(z_on ? -1 : 0), rgbo = splat(0);
        if (s_.ate) {
            const v4s ref = splat(static_cast<s32>(s_.aref));  // alpha and AREF are within 0..255
            v4s pass;
            switch (s_.atst) {
                case 0: pass = splat(0); break;
                case 1: pass = splat(-1); break;
                case 2: pass = ca < ref; break;
                case 3: pass = ca <= ref; break;
                case 4: pass = ca == ref; break;
                case 5: pass = ca >= ref; break;
                case 6: pass = ca > ref; break;
                default: pass = ca != ref; break;
            }
            switch (s_.afail) {
                case 0: live &= pass; break;
                case 1: zw &= pass; break;
                case 2: fbw = pass; break;
                default:
                    zw &= pass;
                    rgbo = ~pass;
                    break;
            }
        }
        live &= fbw | zw;

        // Colour: blend, dither, clamp, FBA, FBMSK, the frame format.
        v4u d32;
        if (fbits == 16) {
            d32 = ((old & 31u) << 3) | (((old >> 5) & 31u) << 11) | (((old >> 10) & 31u) << 19) | ((old & 0x8000u) << 16);
        } else if (fbits == 24) {
            d32 = (old & 0xFFFFFFu) | 0x80000000u;
        } else {
            d32 = old;
        }
        v4s orr = cr, og = cg, ob = cb;
        if (s_.blend) {
            const v4s dr = __builtin_convertvector(d32 & 0xFFu, v4s);
            const v4s dg = __builtin_convertvector((d32 >> 8) & 0xFFu, v4s);
            const v4s db = __builtin_convertvector((d32 >> 16) & 0xFFu, v4s);
            const v4s da = __builtin_convertvector(d32 >> 24, v4s);
            // Selectors: A/B/D take Cs (0), Cd (1) or 0; C takes As, Ad or FIX.
            const v4s cc = s_.bc == 0 ? ca : (s_.bc == 1 ? da : splat(static_cast<s32>(s_.bfix)));
            const v4s xr = (((pick3(s_.ba, cr, dr) - pick3(s_.bb, cr, dr)) * cc) >> 7) + pick3(s_.bd, cr, dr);
            const v4s xg = (((pick3(s_.ba, cg, dg) - pick3(s_.bb, cg, dg)) * cc) >> 7) + pick3(s_.bd, cg, dg);
            const v4s xb = (((pick3(s_.ba, cb, db) - pick3(s_.bb, cb, db)) * cc) >> 7) + pick3(s_.bd, cb, db);
            const v4s on = s_.pabe ? ((ca & 0x80) != 0) : splat(-1);
            orr = on ? xr : cr;
            og = on ? xg : cg;
            ob = on ? xb : cb;
        }
        if (s_.dthe && fbits == 16) {
            const unsigned x = ux0 + g;
            const v4s dv = {dv4[x & 3u], dv4[(x + 1) & 3u], dv4[(x + 2) & 3u], dv4[(x + 3) & 3u]};
            orr += dv;
            og += dv;
            ob += dv;
        }
        if (s_.colclamp) {
            const v4s c0 = splat(0), c255 = splat(255);
            orr = vmin(vmax(orr, c0), c255);
            og = vmin(vmax(og, c0), c255);
            ob = vmin(vmax(ob, c0), c255);
        } else {
            orr &= 0xFF;
            og &= 0xFF;
            ob &= 0xFF;
        }
        const v4u a_out = (__builtin_convertvector(ca, v4u) & 0xFFu) | (s_.fba ? 0x80u : 0u);
        const v4u n32 = __builtin_convertvector(orr, v4u) | (__builtin_convertvector(og, v4u) << 8) |
                        (__builtin_convertvector(ob, v4u) << 16) | (a_out << 24);
        const v4u mask = splatu(s_.fbmsk) | (__builtin_convertvector(rgbo, v4u) & 0xFF000000u);
        const v4u m32 = (n32 & ~mask) | (d32 & mask);
        const v4u w = fbits == 16 ? (((m32 >> 3) & 31u) | (((m32 >> 11) & 31u) << 5) | (((m32 >> 19) & 31u) << 10) |
                                     ((m32 >> 31) << 15))
                                  : m32;

        // Writes, in pixel order.
        for (unsigned k = 0; k < na; ++k) {
            if (!live[k]) continue;
            if (fbw[k]) m_.put(fs, fw[k], w[k]);
            if (zw[k]) m_.put(zs, zwh[k], z[k]);
            ++px;
        }
    }
    stats_.pixels += px;
}

// ---- coverage -----------------------------------------------------------------------------

struct V {
    s64 x, y;  ///< 12.4 window coordinates (XYOFFSET removed)
};

/// Texture coordinate numerators for one vertex (see the file header).
struct TexIn {
    bool stq = false;
    s64 s[3]{}, t[3]{}, q[3]{};  ///< aligned S/T/Q (stq) or U/V << 4 (uv, .8)
};

TexIn tex_inputs(const Prim& p, const State& st) {
    TexIn ti;
    if (!st.tme) return ti;
    const unsigned n = p.nverts > 3 ? 3u : p.nverts;
    if (st.fst) {
        for (unsigned i = 0; i < n; ++i) {
            ti.s[i] = s64{p.v[i].u} << 4;
            ti.t[i] = s64{p.v[i].v} << 4;
        }
        return ti;
    }
    ti.stq = true;
    FParts fs[3], ft[3], fq[3];
    s32 emax = 0;
    for (unsigned i = 0; i < n; ++i) {
        fs[i] = decode(p.v[i].s & ~0xFFu);
        ft[i] = decode(p.v[i].t & ~0xFFu);
        fq[i] = decode(p.v[i].q);
        for (const FParts* fp : {&fs[i], &ft[i], &fq[i]})
            if (fp->mant && fp->exp > emax) emax = fp->exp;
    }
    for (unsigned i = 0; i < n; ++i) {
        ti.s[i] = align(fs[i], emax);
        ti.t[i] = align(ft[i], emax);
        ti.q[i] = align(fq[i], emax);
    }
    return ti;
}

/// u,v (.8) of vertex i: a sprite's corners, a point (Drawer::corner_uv).
void corner_uv(const TexIn& ti, const State& st, unsigned i, s64& u, s64& v) {
    if (!ti.stq) {
        u = ti.s[i];
        v = ti.t[i];
    } else {
        u = div_sat(static_cast<s128>(ti.s[i]) << (st.tw + 8), ti.q[i]);
        v = div_sat(static_cast<s128>(ti.t[i]) << (st.th + 8), ti.q[i]);
    }
}

class Drawer {
public:
    Drawer(const Prim& p, const State& st, Pipe& pipe) : p_(p), s_(st), pipe_(pipe), ti_(tex_inputs(p, st)) {
        for (unsigned i = 0; i < 3; ++i) v_[i] = V{0, 0};
    }
    void set_vertices(s64 ofx, s64 ofy) {
        for (unsigned i = 0; i < p_.nverts && i < 3; ++i)
            v_[i] = V{static_cast<s64>(p_.v[i].x) - ofx, static_cast<s64>(p_.v[i].y) - ofy};
    }
    void point();
    void line();
    void triangle();
    void sprite();

private:
    const Vertex& last() const { return p_.v[p_.nverts - 1]; }
    void flat_colour(Frag& fr) const {
        const Vertex& l = last();
        fr.r = l.r;
        fr.g = l.g;
        fr.b = l.b;
        fr.a = l.a;
    }
    /// u,v (.8) for a vertex, sprite corners.
    void corner_uv(unsigned i, s64& u, s64& v) const { ::ps2::gs::corner_uv(ti_, s_, i, u, v); }
    bool clip_box(s64& x0, s64& x1, s64& y0, s64& y1) const {
        if (x0 < s_.sx0) x0 = s_.sx0;
        if (x1 > s_.sx1) x1 = s_.sx1;
        if (y0 < s_.sy0) y0 = s_.sy0;
        if (y1 > s_.sy1) y1 = s_.sy1;
        return x0 <= x1 && y0 <= y1;
    }

    const Prim& p_;
    const State& s_;
    Pipe& pipe_;
    TexIn ti_;
    V v_[3];
};

void Drawer::point() {
    const s64 px = ceil_div(v_[0].x, 16), py = ceil_div(v_[0].y, 16);
    s64 x0 = px, x1 = px, y0 = py, y1 = py;
    if (!clip_box(x0, x1, y0, y1)) return;
    Frag fr;
    flat_colour(fr);
    fr.z = p_.v[0].z;
    fr.fog = p_.v[0].fog;
    corner_uv(0, fr.u, fr.v);
    pipe_.pixel_checked(static_cast<s32>(px), static_cast<s32>(py), fr);
}

void Drawer::sprite() {
    const V& a = v_[0];
    const V& b = v_[1];
    const s64 lx = a.x < b.x ? a.x : b.x, hx = a.x < b.x ? b.x : a.x;
    const s64 ly = a.y < b.y ? a.y : b.y, hy = a.y < b.y ? b.y : a.y;
    s64 x0 = ceil_div(lx, 16), x1 = ceil_div(hx, 16) - 1;
    s64 y0 = ceil_div(ly, 16), y1 = ceil_div(hy, 16) - 1;
    if (!clip_box(x0, x1, y0, y1)) return;

    Frag fr;
    flat_colour(fr);
    fr.z = last().z;
    fr.fog = last().fog;
    s64 u0 = 0, v0 = 0, u1 = 0, v1 = 0;
    if (s_.tme) {
        corner_uv(0, u0, v0);
        corner_uv(1, u1, v1);
    }
    const s64 dx = b.x - a.x, dy = b.y - a.y;  // nonzero here (the box is non-empty)
    // u = u0 + (x*16 - a.x) * (u1 - u0) / dx (truncating) at every x, stepped.
    const s64 dsg = dx < 0 ? -1 : 1;
    FloorStep su;
    if (s_.tme) su.init(static_cast<s128>((x0 * 16 - a.x) * (u1 - u0) * dsg), 16 * (u1 - u0) * dsg, dx * dsg);
    const bool fill = pipe_.fill_ok();
    u32 tbox[4] = {0, 0, 0, 0};
    const bool own = s_.tme && g_span_diag.on.load(std::memory_order_relaxed) &&
                     Rasterizer::sprite_texels(p_, s_, tbox[0], tbox[1], tbox[2], tbox[3]);
    pipe_.begin(x0, x1, y0, y1, 1, own ? tbox : nullptr);
    const bool vec = pipe_.vec();
    Span sp;
    const RowSel& rows = pipe_.rows();
    for (s64 y = y0; y <= y1; ++y) {
        if (!rows.owns(y)) {
            y = rows.next_owned(y) - 1;
            continue;
        }
        if (pipe_.row_masked(y)) continue;
        if (!s_.tme && fill) {
            pipe_.fill_row(static_cast<s32>(y), static_cast<s32>(x0), static_cast<s32>(x1), fr);
            continue;
        }
        if (s_.tme) fr.v = v0 + (y * 16 - a.y) * (v1 - v0) / dy;
        FloorStep u = su;
        sp.y = static_cast<s32>(y);
        sp.x0 = static_cast<s32>(x0);
        sp.n = 0;
        for (s64 x = x0; x <= x1; ++x) {
            if (s_.tme) {
                fr.u = u0 + u.trunc();
                u.next();
            }
            if (vec) {
                sp.add(fr);
                if (sp.n == Span::kMax) {
                    pipe_.span(sp);
                    sp.n = 0;
                    sp.x0 = static_cast<s32>(x + 1);
                }
            } else {
                pipe_.pixel(static_cast<s32>(x), static_cast<s32>(y), fr);
            }
        }
        if (sp.n) pipe_.span(sp);
    }
}

void Drawer::line() {
    const V& a = v_[0];
    const V& b = v_[1];
    const s64 dx = b.x - a.x, dy = b.y - a.y;
    const s64 adx = dx < 0 ? -dx : dx, ady = dy < 0 ? -dy : dy;
    if (adx == 0 && ady == 0) return;
    const bool xmajor = adx >= ady;
    const s64 ma = xmajor ? a.x : a.y, mb = xmajor ? b.x : b.y;
    const s64 na = xmajor ? a.y : a.x;
    const s64 dmaj = mb - ma, dmin = xmajor ? dy : dx;
    // Integer major coordinates m with m*16 in [ma, mb) (or (mb, ma]).
    s64 m0, m1, step;
    if (dmaj > 0) {
        m0 = ceil_div(ma, 16);
        m1 = ceil_div(mb, 16) - 1;
        step = 1;
    } else {
        m0 = floor_div(ma, 16);
        m1 = floor_div(mb, 16) + 1;
        step = -1;
    }
    // Clip the major range to the scissor (bounds the loop).
    const s64 lo = xmajor ? s_.sx0 : s_.sy0, hi = xmajor ? s_.sx1 : s_.sy1;
    if (step > 0) {
        if (m0 < lo) m0 = lo;
        if (m1 > hi) m1 = hi;
        if (m0 > m1) return;
    } else {
        if (m0 > hi) m0 = hi;
        if (m1 < lo) m1 = lo;
        if (m0 < m1) return;
    }
    const Vertex& va = p_.v[0];
    const Vertex& vb = p_.v[1];
    Frag fr;
    if (!s_.iip) flat_colour(fr);
    const s64 den = dmaj < 0 ? -dmaj : dmaj;
    for (s64 m = m0;; m += step) {
        const s64 n = (m * 16 - ma) * (dmaj < 0 ? -1 : 1);  // 0 <= n < den
        const s64 minor = na + floor_div(n * dmin, den);
        const s64 mn = floor_div(minor + 8, 16);
        auto lerp = [&](s64 p0, s64 p1) { return p0 + (p1 - p0) * n / den; };
        if (s_.iip) {
            fr.r = static_cast<u32>(lerp(va.r, vb.r));
            fr.g = static_cast<u32>(lerp(va.g, vb.g));
            fr.b = static_cast<u32>(lerp(va.b, vb.b));
            fr.a = static_cast<u32>(lerp(va.a, vb.a));
        }
        fr.z = static_cast<u32>(lerp(va.z, vb.z));
        fr.fog = static_cast<u32>(lerp(va.fog, vb.fog));
        if (s_.tme) {
            if (!ti_.stq) {
                fr.u = lerp(ti_.s[0], ti_.s[1]);
                fr.v = lerp(ti_.t[0], ti_.t[1]);
            } else {
                const s128 wa = den - n, wb = n;
                const s128 ns = wa * ti_.s[0] + wb * ti_.s[1];
                const s128 nt = wa * ti_.t[0] + wb * ti_.t[1];
                const s128 nq = wa * ti_.q[0] + wb * ti_.q[1];
                fr.u = div_sat(ns << (s_.tw + 8), nq);
                fr.v = div_sat(nt << (s_.th + 8), nq);
            }
        }
        const s64 px = xmajor ? m : mn, py = xmajor ? mn : m;
        pipe_.pixel_checked(static_cast<s32>(clamp64(px, -1, 4096)), static_cast<s32>(clamp64(py, -1, 4096)), fr);
        if (m == m1) break;
    }
}

void Drawer::triangle() {
    const V a = v_[0], b = v_[1], c = v_[2];
    // E(p, q, r) = (q - p) x (r - p); w0 = E(b,c,P), w1 = E(c,a,P), w2 = E(a,b,P).
    auto E = [](const V& p0, const V& p1, s64 px, s64 py) {
        return (p1.x - p0.x) * (py - p0.y) - (p1.y - p0.y) * (px - p0.x);
    };
    s64 area = E(a, b, c.x, c.y);
    if (area == 0) return;
    const s64 sign = area < 0 ? -1 : 1;
    area *= sign;
    // Top-left classification of each edge in the normalized (positive) orientation.
    auto topleft = [&](const V& p0, const V& p1) {
        const s64 ex = (p1.x - p0.x) * sign, ey = (p1.y - p0.y) * sign;
        return ey < 0 || (ey == 0 && ex > 0);
    };
    const s64 bias0 = topleft(b, c) ? 0 : 1, bias1 = topleft(c, a) ? 0 : 1, bias2 = topleft(a, b) ? 0 : 1;

    const s64 lx = a.x < b.x ? (a.x < c.x ? a.x : c.x) : (b.x < c.x ? b.x : c.x);
    const s64 hx = a.x > b.x ? (a.x > c.x ? a.x : c.x) : (b.x > c.x ? b.x : c.x);
    const s64 ly = a.y < b.y ? (a.y < c.y ? a.y : c.y) : (b.y < c.y ? b.y : c.y);
    const s64 hy = a.y > b.y ? (a.y > c.y ? a.y : c.y) : (b.y > c.y ? b.y : c.y);
    s64 x0 = ceil_div(lx, 16), x1 = floor_div(hx, 16), y0 = ceil_div(ly, 16), y1 = floor_div(hy, 16);
    if (!clip_box(x0, x1, y0, y1)) return;

    // Per row, the covered pixels are one span: each edge function is linear
    // in x (w_i(x) = W_i + B_i * (x - x0)), so "w_i >= bias_i" bounds x from
    // one side. Inside the span the interpolants (sum w_i * a_i) / area step
    // by quotient and remainder - the same integers as a per-pixel divide.
    const V* ep[3][2] = {{&b, &c}, {&c, &a}, {&a, &b}};  // edge opposite vertex i
    const s64 bias[3] = {bias0, bias1, bias2};
    s64 bx[3];
    for (unsigned i = 0; i < 3; ++i) bx[i] = -(ep[i][1]->y - ep[i][0]->y) * 16 * sign;

    const Vertex* vv[3] = {&p_.v[0], &p_.v[1], &p_.v[2]};
    auto dot = [&](const s64 w[3], auto get) {
        s128 acc = 0;
        for (unsigned i = 0; i < 3; ++i) acc += static_cast<s128>(w[i]) * static_cast<s64>(get(*vv[i]));
        return acc;
    };
    auto dstep = [&](auto get) {
        s64 acc = 0;
        for (unsigned i = 0; i < 3; ++i) acc += bx[i] * static_cast<s64>(get(*vv[i]));
        return acc;
    };
    auto gr = [](const Vertex& v) { return v.r; };
    auto gg = [](const Vertex& v) { return v.g; };
    auto gb = [](const Vertex& v) { return v.b; };
    auto ga = [](const Vertex& v) { return v.a; };
    auto gf = [](const Vertex& v) { return v.fog; };
    auto gz = [](const Vertex& v) { return v.z; };
    const s64 d_r = dstep(gr), d_g = dstep(gg), d_b = dstep(gb), d_a = dstep(ga), d_f = dstep(gf), d_z = dstep(gz);
    s64 d_s = 0, d_t = 0, d_q = 0;
    for (unsigned i = 0; i < 3; ++i) {
        d_s += bx[i] * ti_.s[i];
        d_t += bx[i] * ti_.t[i];
        d_q += bx[i] * ti_.q[i];
    }
    const bool zused = s_.zvalid;  // Z only reaches the depth test / Z write
    const unsigned ush = s_.tw + 8, vsh = s_.th + 8;

    // Every row steps by the same quotient and remainder.
    FloorStep sr, sg, sb, sa, sf, sz, su, sv;
    sr.step(d_r, area);
    sg.step(d_g, area);
    sb.step(d_b, area);
    sa.step(d_a, area);
    sf.step(d_f, area);
    sz.step(d_z, area);
    su.step(d_s, area);
    sv.step(d_t, area);

    Frag fr;
    if (!s_.iip) flat_colour(fr);
    pipe_.begin(x0, x1, y0, y1);
    const bool vec = pipe_.vec();
    Span sp;
    sp.stq = s_.tme && ti_.stq;
    sp.ush = ush;
    sp.vsh = vsh;
    sp.dns = d_s;
    sp.dnt = d_t;
    sp.dnq = d_q;
    const RowSel& rows = pipe_.rows();
    for (s64 y = y0; y <= y1; ++y) {
        if (!rows.owns(y)) {
            y = rows.next_owned(y) - 1;
            continue;
        }
        if (pipe_.row_masked(y)) continue;
        const s64 sy = y * 16;
        s64 lo = x0, hi = x1;
        s64 w[3];
        bool empty = false;
        for (unsigned i = 0; i < 3; ++i) {
            w[i] = E(*ep[i][0], *ep[i][1], x0 * 16, sy) * sign;
            if (bx[i] > 0) {
                const s64 k = ceil_div(bias[i] - w[i], bx[i]);
                if (x0 + k > lo) lo = x0 + k;
            } else if (bx[i] < 0) {
                const s64 k = floor_div(w[i] - bias[i], -bx[i]);
                if (x0 + k < hi) hi = x0 + k;
            } else if (w[i] < bias[i]) {
                empty = true;
            }
        }
        if (empty || lo > hi) continue;
        for (unsigned i = 0; i < 3; ++i) w[i] += bx[i] * (lo - x0);

        if (s_.iip) {
            sr.start(dot(w, gr));
            sg.start(dot(w, gg));
            sb.start(dot(w, gb));
            sa.start(dot(w, ga));
        }
        if (s_.fge) sf.start(dot(w, gf));
        if (zused) sz.start(dot(w, gz));
        s64 ns = 0, nt = 0, nq = 0;
        if (s_.tme) {
            s128 as = 0, at = 0, aq = 0;
            for (unsigned i = 0; i < 3; ++i) {
                as += static_cast<s128>(w[i]) * ti_.s[i];
                at += static_cast<s128>(w[i]) * ti_.t[i];
                aq += static_cast<s128>(w[i]) * ti_.q[i];
            }
            if (!ti_.stq) {
                // UV: non-negative weights and coordinates, the quotient never
                // reaches div_sat's saturation.
                su.start(as);
                sv.start(at);
            } else {
                // |w_i| <= area < 2^36 and |s|,|t|,|q| < 2^24: fits 64 bits.
                ns = static_cast<s64>(as);
                nt = static_cast<s64>(at);
                nq = static_cast<s64>(aq);
            }
        }
        sp.y = static_cast<s32>(y);
        sp.x0 = static_cast<s32>(lo);
        sp.n = 0;
        for (s64 x = lo; x <= hi; ++x) {
            if (s_.iip) {
                fr.r = static_cast<u32>(sr.q);
                fr.g = static_cast<u32>(sg.q);
                fr.b = static_cast<u32>(sb.q);
                fr.a = static_cast<u32>(sa.q);
                sr.next();
                sg.next();
                sb.next();
                sa.next();
            }
            if (s_.fge) {
                fr.fog = static_cast<u32>(sf.q);
                sf.next();
            }
            if (zused) {
                fr.z = static_cast<u32>(sz.q);
                sz.next();
            }
            if (s_.tme) {
                if (!ti_.stq) {
                    fr.u = su.q;
                    fr.v = sv.q;
                    su.next();
                    sv.next();
                } else {
                    if (vec) {
                        if (sp.n == 0) {
                            sp.ns0 = ns;
                            sp.nt0 = nt;
                            sp.nq0 = nq;
                        }
                    } else {
                        fr.u = div_sat_shl(ns, ush, nq);
                        fr.v = div_sat_shl(nt, vsh, nq);
                    }
                    ns += d_s;
                    nt += d_t;
                    nq += d_q;
                }
            }
            if (vec) {
                sp.add(fr);
                if (sp.n == Span::kMax) {
                    pipe_.span(sp);
                    sp.n = 0;
                    sp.x0 = static_cast<s32>(x + 1);
                }
            } else {
                pipe_.pixel(static_cast<s32>(x), static_cast<s32>(y), fr);
            }
        }
        if (sp.n) pipe_.span(sp);
    }
}

}  // namespace

bool Rasterizer::precheck(const Prim& p, const GsRegs& regs) {
    const GsRegs::Ctx c = regs.ctx(p.ctx());
    const u32 fpsm = f::frame_psm(c.frame);
    if (color_bits(fpsm) == 0) {
        LOG_ONCE(gs, "GS raster: FRAME.PSM %02x is not a colour/Z format: prim dropped", fpsm);
        g_counters.bump(Cat::gs_reg, kIdBadFrame, "gs.raster: invalid FRAME.PSM");
        return false;
    }
    const u32 tpsm = f::tex0_psm(c.tex0);
    if ((p.attr & f::TME) && !psm::valid(tpsm)) {
        LOG_ONCE(gs, "GS raster: TEX0.PSM %02x invalid: texels read as 0", tpsm);
        g_counters.bump(Cat::gs_reg, kIdBadTex, "gs.raster: invalid TEX0.PSM");
    }
    return true;
}

detail::ClutKey detail::clut_key(const State& st) {
    // The entries this prim can index: 16 for T4* (CSA applied), 256 for T8*.
    ClutKey k;
    const bool t4 = is_t4(st.tpsm);
    k.csa = t4 ? st.csa : 0u;
    k.n = t4 ? 16u : 256u;
    k.key = st.cpsm | (k.csa << 4) | (k.n << 9);
    k.texa = st.ta0 | (st.ta1 << 8) | (st.aem << 16);
    return k;
}

void detail::decode_clut(const State& st, const ClutKey& k, const GsMemory& mem, u32* rgba) {
    const bool c16 = st.cpsm == psm::CT16 || st.cpsm == psm::CT16S;
    for (u32 i = 0; i < k.n; ++i) {
        const u32 e = mem.clut_entry(st.cpsm, k.csa, i);
        rgba[i] = c16 ? expand16(st, e & 0xFFFFu) : e;
    }
}

void Rasterizer::draw(const Prim& p, const GsRegs& regs, GsMemory& mem) {
    if (p.type < 7) ++stats.prims[p.type];
    if (!precheck(p, regs)) return;
    draw_checked(p, regs, mem);
}

void Rasterizer::draw_checked(const Prim& p, const GsRegs& regs, GsMemory& mem) {
    const State st = detail::decode_state(p, regs);
    if (st.tme && st.tkind == TexKind::Clut) {
        // Decode the entries this prim can index unless the cache already
        // holds exactly them.
        const detail::ClutKey k = detail::clut_key(st);
        if (clut_.gen != mem.clut_generation() || clut_.key != k.key || clut_.texa != k.texa) {
            detail::decode_clut(st, k, mem, clut_.rgba);
            clut_.gen = mem.clut_generation();
            clut_.key = k.key;
            clut_.texa = k.texa;
        }
    }
    const GsRegs::Ctx c = regs.ctx(p.ctx());
    draw_rows(p, st, f::xyoffset_x(c.xyoffset), f::xyoffset_y(c.xyoffset), clut_.rgba, mem, RowSel{}, stats, nullptr);
}

void Rasterizer::draw_rows(const Prim& p, const detail::State& st, s64 ofx, s64 ofy, const u32* clut, GsMemory& mem,
                           const RowSel& rows, RasterStats& stats, GsMemory::CrossLog* xlog) {
    Pipe pipe(st, mem, stats, clut, rows, xlog);
    Drawer d(p, st, pipe);
    d.set_vertices(ofx, ofy);
    switch (p.type) {
        case prim_type::POINT: if (p.nverts >= 1) d.point(); break;
        case prim_type::LINE: if (p.nverts >= 2) d.line(); break;
        case prim_type::TRIANGLE: if (p.nverts >= 3) d.triangle(); break;
        case prim_type::SPRITE: if (p.nverts >= 2) d.sprite(); break;
        default: break;
    }
}

void Rasterizer::set_span_path(bool on) { g_span_path.store(on, std::memory_order_relaxed); }
bool Rasterizer::span_path() { return g_span_path.load(std::memory_order_relaxed); }

bool Rasterizer::sprite_setup(const Prim& p, const State& st, s64 ofx, s64 ofy, SpriteSetup& o) {
    if (p.type != prim_type::SPRITE || p.nverts < 2) return false;
    // Drawer::set_vertices and Drawer::sprite, up to the row loop.
    const s64 ax = static_cast<s64>(p.v[0].x) - ofx, ay = static_cast<s64>(p.v[0].y) - ofy;
    const s64 bx = static_cast<s64>(p.v[1].x) - ofx, by = static_cast<s64>(p.v[1].y) - ofy;
    const s64 lx = ax < bx ? ax : bx, hx = ax < bx ? bx : ax;
    const s64 ly = ay < by ? ay : by, hy = ay < by ? by : ay;
    o.x0 = std::max<s64>(ceil_div(lx, 16), st.sx0);
    o.x1 = std::min<s64>(ceil_div(hx, 16) - 1, st.sx1);
    o.y0 = std::max<s64>(ceil_div(ly, 16), st.sy0);
    o.y1 = std::min<s64>(ceil_div(hy, 16) - 1, st.sy1);
    if (o.x0 > o.x1 || o.y0 > o.y1) return false;
    const Vertex& l = p.v[p.nverts - 1];
    o.r = l.r;
    o.g = l.g;
    o.b = l.b;
    o.a = l.a;
    o.z = l.z;
    o.fog = l.fog;
    if (st.tme) {
        const TexIn ti = tex_inputs(p, st);
        s64 u1 = 0, v1 = 0;
        corner_uv(ti, st, 0, o.u0, o.v0);
        corner_uv(ti, st, 1, u1, v1);
        const s64 dx = bx - ax, dsg = dx < 0 ? -1 : 1;  // dx, dy nonzero: the box is not empty
        o.ax = ax;
        o.du = (u1 - o.u0) * dsg;
        o.den = dx * dsg;
        o.ay = ay;
        o.dv = v1 - o.v0;
        o.dy = by - ay;
    }
    return true;
}

bool Rasterizer::triangle_setup(const Prim& p, const State& st, s64 ofx, s64 ofy, TriSetup& o) {
    if (p.type != prim_type::TRIANGLE || p.nverts < 3) return false;
    // Drawer::set_vertices and Drawer::triangle, up to the row loop.
    V v[3];
    for (unsigned i = 0; i < 3; ++i) {
        v[i] = V{static_cast<s64>(p.v[i].x) - ofx, static_cast<s64>(p.v[i].y) - ofy};
        o.vx[i] = v[i].x;
        o.vy[i] = v[i].y;
    }
    const V &a = v[0], &b = v[1], &c = v[2];
    auto E = [](const V& p0, const V& p1, s64 px, s64 py) {
        return (p1.x - p0.x) * (py - p0.y) - (p1.y - p0.y) * (px - p0.x);
    };
    s64 area = E(a, b, c.x, c.y);
    if (area == 0) return false;
    o.sign = area < 0 ? -1 : 1;
    o.area = area * o.sign;
    auto topleft = [&](const V& p0, const V& p1) {
        const s64 ex = (p1.x - p0.x) * o.sign, ey = (p1.y - p0.y) * o.sign;
        return ey < 0 || (ey == 0 && ex > 0);
    };
    o.bias[0] = topleft(b, c) ? 0 : 1;
    o.bias[1] = topleft(c, a) ? 0 : 1;
    o.bias[2] = topleft(a, b) ? 0 : 1;
    const s64 lx = std::min({a.x, b.x, c.x}), hx = std::max({a.x, b.x, c.x});
    const s64 ly = std::min({a.y, b.y, c.y}), hy = std::max({a.y, b.y, c.y});
    o.x0 = std::max<s64>(ceil_div(lx, 16), st.sx0);
    o.x1 = std::min<s64>(floor_div(hx, 16), st.sx1);
    o.y0 = std::max<s64>(ceil_div(ly, 16), st.sy0);
    o.y1 = std::min<s64>(floor_div(hy, 16), st.sy1);
    if (o.x0 > o.x1 || o.y0 > o.y1) return false;
    const TexIn ti = tex_inputs(p, st);
    o.stq = ti.stq;
    for (unsigned i = 0; i < 3; ++i) {
        o.s[i] = ti.s[i];
        o.t[i] = ti.t[i];
        o.q[i] = ti.q[i];
    }
    return true;
}

bool Rasterizer::line_setup(const Prim& p, const State& st, s64 ofx, s64 ofy, LineSetup& o) {
    if (p.type != prim_type::LINE || p.nverts < 2) return false;
    // Drawer::set_vertices and Drawer::line, up to the pixel loop.
    const V a{static_cast<s64>(p.v[0].x) - ofx, static_cast<s64>(p.v[0].y) - ofy};
    const V b{static_cast<s64>(p.v[1].x) - ofx, static_cast<s64>(p.v[1].y) - ofy};
    const s64 dx = b.x - a.x, dy = b.y - a.y;
    const s64 adx = dx < 0 ? -dx : dx, ady = dy < 0 ? -dy : dy;
    if (adx == 0 && ady == 0) return false;
    o.xmajor = adx >= ady;
    o.ma = o.xmajor ? a.x : a.y;
    const s64 mb = o.xmajor ? b.x : b.y;
    o.na = o.xmajor ? a.y : a.x;
    o.dmaj = mb - o.ma;
    o.dmin = o.xmajor ? dy : dx;
    s64 m0, m1;
    if (o.dmaj > 0) {
        m0 = ceil_div(o.ma, 16);
        m1 = ceil_div(mb, 16) - 1;
        o.step = 1;
    } else {
        m0 = floor_div(o.ma, 16);
        m1 = floor_div(mb, 16) + 1;
        o.step = -1;
    }
    const s64 lo = o.xmajor ? st.sx0 : st.sy0, hi = o.xmajor ? st.sx1 : st.sy1;
    if (o.step > 0) {
        if (m0 < lo) m0 = lo;
        if (m1 > hi) m1 = hi;
        if (m0 > m1) return false;
    } else {
        if (m0 > hi) m0 = hi;
        if (m1 < lo) m1 = lo;
        if (m0 < m1) return false;
    }
    o.m0 = m0;
    o.count = static_cast<u32>((m1 - m0) * o.step + 1);
    o.den = o.dmaj < 0 ? -o.dmaj : o.dmaj;
    const TexIn ti = tex_inputs(p, st);
    o.stq = ti.stq;
    for (unsigned i = 0; i < 2; ++i) {
        o.s[i] = ti.s[i];
        o.t[i] = ti.t[i];
        o.q[i] = ti.q[i];
    }
    return true;
}

bool Rasterizer::point_setup(const Prim& p, const State& st, s64 ofx, s64 ofy, s64& x, s64& y, s64& u, s64& v) {
    if (p.type != prim_type::POINT || p.nverts < 1) return false;
    x = ceil_div(static_cast<s64>(p.v[0].x) - ofx, 16);
    y = ceil_div(static_cast<s64>(p.v[0].y) - ofy, 16);
    if (x < st.sx0 || x > st.sx1 || y < st.sy0 || y > st.sy1) return false;
    u = v = 0;
    if (st.tme) corner_uv(tex_inputs(p, st), st, 0, u, v);
    return true;
}

bool Rasterizer::sprite_texels(const Prim& p, const detail::State& st, u32& u0, u32& u1, u32& v0, u32& v1) {
    if (p.type != prim_type::SPRITE || p.nverts < 2 || !st.tme) return false;
    // Drawer::sprite interpolates u (and v) between the corners with a
    // fraction in [0, 1], so every sample lies between corner_uv(0) and
    // corner_uv(1); sample() then reads texel u >> 8 (nearest) or
    // (u - 128) >> 8 and the one after it (bilinear).
    const TexIn ti = tex_inputs(p, st);
    s64 cu[2], cv[2];
    for (unsigned i = 0; i < 2; ++i) {
        if (!ti.stq) {
            cu[i] = ti.s[i];
            cv[i] = ti.t[i];
        } else {
            cu[i] = div_sat(static_cast<s128>(ti.s[i]) << (st.tw + 8), ti.q[i]);
            cv[i] = div_sat(static_cast<s128>(ti.t[i]) << (st.th + 8), ti.q[i]);
        }
    }
    const s64 ulo = std::min(cu[0], cu[1]), uhi = std::max(cu[0], cu[1]);
    const s64 vlo = std::min(cv[0], cv[1]), vhi = std::max(cv[0], cv[1]);
    const s64 d = st.bilinear ? 128 : 0, e = st.bilinear ? 1 : 0;
    st.wu.range((ulo - d) >> 8, ((uhi - d) >> 8) + e, u0, u1);
    st.wv.range((vlo - d) >> 8, ((vhi - d) >> 8) + e, v0, v1);
    return true;
}

}  // namespace ps2::gs
