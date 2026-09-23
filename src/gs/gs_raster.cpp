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
#include "gs/gs_raster.h"

#include <initializer_list>

#include "common/counters.h"
#include "common/log.h"
#include "gs/gs_mem.h"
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
constexpr s64 clamp64(s64 v, s64 lo, s64 hi) { return v < lo ? lo : (v > hi ? hi : v); }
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
};

/// Per-pixel inputs produced by the coverage stage.
struct Frag {
    u32 r = 0, g = 0, b = 0, a = 0;
    u32 z = 0;
    u32 fog = 0;
    s64 u = 0, v = 0;  ///< texel coordinates, 8 fractional bits
};

unsigned color_bits(u32 p) {
    switch (p) {
        case psm::CT32: case psm::Z32: return 32;
        case psm::CT24: case psm::Z24: return 24;
        case psm::CT16: case psm::CT16S: case psm::Z16: case psm::Z16S: return 16;
        default: return 0;
    }
}

State decode_state(const Prim& p, const GsRegs& regs) {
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
        const s32 log2inv = q.mant ? 127 - q.exp : 0;  // floor(log2(1/|Q|)) approx.
        lod16 = log2inv * (1 << l) * 16 + k;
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
    return s;
}

// ---- the per-pixel pipeline ----------------------------------------------------------------

class Pipe {
public:
    Pipe(const State& st, GsMemory& mem, RasterStats& stats) : s_(st), m_(mem), stats_(stats) {}

    void pixel(s32 x, s32 y, const Frag& fr);

private:
    u32 expand16(u32 c) const {
        const u32 r5 = c & 31u, g5 = (c >> 5) & 31u, b5 = (c >> 10) & 31u;
        u32 a;
        if (c & 0x8000u) a = s_.ta1;
        else a = (s_.aem && (r5 | g5 | b5) == 0) ? 0u : s_.ta0;
        return (r5 << 3) | (g5 << 11) | (b5 << 19) | (a << 24);
    }
    u32 wrap(s64 i, u32 mode, u32 size_log2, u32 mn, u32 mx) const {
        const s64 w = s64{1} << size_log2;
        switch (mode) {
            case 0: return static_cast<u32>(i & (w - 1));
            case 1: return static_cast<u32>(clamp64(i, 0, w - 1));
            case 2: return static_cast<u32>(clamp64(i, mn, mx < mn ? mn : mx));
            default: return static_cast<u32>((i & static_cast<s64>(mn)) | static_cast<s64>(mx));
        }
    }
    /// One texel (already wrapped coordinates) as ABGR8888.
    u32 texel(u32 tx, u32 ty) const {
        ++stats_.texels;
        const u32 raw = m_.read_tex(s_.tpsm, s_.tbp, s_.tbw, tx, ty);
        switch (s_.tpsm) {
            case psm::CT32: case psm::Z32: return raw;
            case psm::CT24: case psm::Z24: {
                const u32 rgb = raw & 0xFFFFFFu;
                const u32 a = (s_.aem && rgb == 0) ? 0u : s_.ta0;
                return rgb | (a << 24);
            }
            case psm::CT16: case psm::CT16S: case psm::Z16: case psm::Z16S: return expand16(raw);
            case psm::T8: case psm::T8H: case psm::T4: case psm::T4HL: case psm::T4HH: {
                const bool t4 = s_.tpsm == psm::T4 || s_.tpsm == psm::T4HL || s_.tpsm == psm::T4HH;
                const u32 e = m_.clut_entry(s_.cpsm, t4 ? s_.csa : 0u, raw);
                if (s_.cpsm == psm::CT16 || s_.cpsm == psm::CT16S) return expand16(e & 0xFFFFu);
                return e;
            }
            default: return 0;
        }
    }
    u32 sample(s64 u, s64 v) const {
        if (!s_.bilinear) {
            const u32 tx = wrap(u >> 8, s_.wms, s_.tw, s_.minu, s_.maxu);
            const u32 ty = wrap(v >> 8, s_.wmt, s_.th, s_.minv, s_.maxv);
            return texel(tx, ty);
        }
        const s64 uu = u - 128, vv = v - 128;
        const s64 i0 = uu >> 8, j0 = vv >> 8;
        const u32 fu = static_cast<u32>(uu & 255), fv = static_cast<u32>(vv & 255);
        const u32 x0 = wrap(i0, s_.wms, s_.tw, s_.minu, s_.maxu), x1 = wrap(i0 + 1, s_.wms, s_.tw, s_.minu, s_.maxu);
        const u32 y0 = wrap(j0, s_.wmt, s_.th, s_.minv, s_.maxv), y1 = wrap(j0 + 1, s_.wmt, s_.th, s_.minv, s_.maxv);
        const u32 t[4] = {texel(x0, y0), texel(x1, y0), texel(x0, y1), texel(x1, y1)};
        const u32 w[4] = {(256 - fu) * (256 - fv), fu * (256 - fv), (256 - fu) * fv, fu * fv};
        u32 out = 0;
        for (unsigned ch = 0; ch < 4; ++ch) {
            u32 acc = 0;
            for (unsigned k = 0; k < 4; ++k) acc += ((t[k] >> (ch * 8)) & 0xFFu) * w[k];
            out |= ((acc >> 16) & 0xFFu) << (ch * 8);
        }
        return out;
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
};

void Pipe::pixel(s32 x, s32 y, const Frag& fr) {
    if (x < s_.sx0 || x > s_.sx1 || y < s_.sy0 || y > s_.sy1) return;
    if (s_.scanmsk == 2 && (y & 1) == 0) return;
    if (s_.scanmsk == 3 && (y & 1) == 1) return;
    const u32 ux = static_cast<u32>(x), uy = static_cast<u32>(y);

    s64 cr = fr.r, cg = fr.g, cb = fr.b;
    u32 ca = fr.a;

    // Texture + colour function.
    if (s_.tme) {
        const u32 t = sample(fr.u, fr.v);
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
    const u32 old = s_.fbits ? m_.read(s_.fpsm, s_.fbp, s_.fbw, ux, uy) : 0u;
    if (s_.date && s_.fbits != 24 && s_.fbits != 0) {
        const u32 bit = s_.fbits == 16 ? (old >> 15) & 1u : (old >> 31) & 1u;
        if (bit != s_.datm) return;
    }

    // Depth test.
    const u32 z = fr.z > s_.zmax ? s_.zmax : fr.z;
    if (s_.zvalid && s_.zte) {
        const u32 zold = m_.read(s_.zpsm, s_.zbp, s_.fbw, ux, uy);
        bool pass;
        switch (s_.ztst) {
            case 0: pass = false; break;
            case 1: pass = true; break;
            case 2: pass = z >= zold; break;
            default: pass = z > zold; break;
        }
        if (!pass) return;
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
        m_.write(s_.fpsm, s_.fbp, s_.fbw, ux, uy, w);
    }
    if (z_write) m_.write(s_.zpsm, s_.zbp, s_.fbw, ux, uy, z);
    ++stats_.pixels;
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
    void corner_uv(unsigned i, s64& u, s64& v) const {
        if (!ti_.stq) {
            u = ti_.s[i];
            v = ti_.t[i];
        } else {
            u = div_sat(static_cast<s128>(ti_.s[i]) << (s_.tw + 8), ti_.q[i]);
            v = div_sat(static_cast<s128>(ti_.t[i]) << (s_.th + 8), ti_.q[i]);
        }
    }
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
    pipe_.pixel(static_cast<s32>(px), static_cast<s32>(py), fr);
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
    for (s64 y = y0; y <= y1; ++y) {
        if (s_.tme) fr.v = v0 + (y * 16 - a.y) * (v1 - v0) / dy;
        for (s64 x = x0; x <= x1; ++x) {
            if (s_.tme) fr.u = u0 + (x * 16 - a.x) * (u1 - u0) / dx;
            pipe_.pixel(static_cast<s32>(x), static_cast<s32>(y), fr);
        }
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
        pipe_.pixel(static_cast<s32>(clamp64(px, -1, 4096)), static_cast<s32>(clamp64(py, -1, 4096)), fr);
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

    const Vertex* vv[3] = {&p_.v[0], &p_.v[1], &p_.v[2]};
    Frag fr;
    if (!s_.iip) flat_colour(fr);
    for (s64 y = y0; y <= y1; ++y) {
        const s64 sy = y * 16;
        for (s64 x = x0; x <= x1; ++x) {
            const s64 sx = x * 16;
            const s64 w0 = E(b, c, sx, sy) * sign, w1 = E(c, a, sx, sy) * sign, w2 = E(a, b, sx, sy) * sign;
            if (w0 - bias0 < 0 || w1 - bias1 < 0 || w2 - bias2 < 0) continue;
            const s64 w[3] = {w0, w1, w2};
            auto interp = [&](auto get) {
                s64 acc = 0;
                for (unsigned i = 0; i < 3; ++i) acc += w[i] * static_cast<s64>(get(*vv[i]));
                return static_cast<u32>(acc / area);
            };
            if (s_.iip) {
                fr.r = interp([](const Vertex& v) { return v.r; });
                fr.g = interp([](const Vertex& v) { return v.g; });
                fr.b = interp([](const Vertex& v) { return v.b; });
                fr.a = interp([](const Vertex& v) { return v.a; });
            }
            fr.fog = interp([](const Vertex& v) { return v.fog; });
            {
                s128 acc = 0;
                for (unsigned i = 0; i < 3; ++i) acc += static_cast<s128>(w[i]) * vv[i]->z;
                fr.z = static_cast<u32>(acc / area);
            }
            if (s_.tme) {
                s128 ns = 0, nt = 0, nq = 0;
                for (unsigned i = 0; i < 3; ++i) {
                    ns += static_cast<s128>(w[i]) * ti_.s[i];
                    nt += static_cast<s128>(w[i]) * ti_.t[i];
                    nq += static_cast<s128>(w[i]) * ti_.q[i];
                }
                if (!ti_.stq) {
                    fr.u = div_sat(ns, area);
                    fr.v = div_sat(nt, area);
                } else {
                    fr.u = div_sat(ns << (s_.tw + 8), nq);
                    fr.v = div_sat(nt << (s_.th + 8), nq);
                }
            }
            pipe_.pixel(static_cast<s32>(x), static_cast<s32>(y), fr);
        }
    }
}

}  // namespace

void Rasterizer::draw(const Prim& p, const GsRegs& regs, GsMemory& mem) {
    if (p.type < 7) ++stats.prims[p.type];
    const State st = decode_state(p, regs);
    if (st.fbits == 0) {
        LOG_ONCE(gs, "GS raster: FRAME.PSM %02x is not a colour/Z format: prim dropped", st.fpsm);
        g_counters.bump(Cat::gs_reg, kIdBadFrame, "gs.raster: invalid FRAME.PSM");
        return;
    }
    if (st.tme && !psm::valid(st.tpsm)) {
        LOG_ONCE(gs, "GS raster: TEX0.PSM %02x invalid: texels read as 0", st.tpsm);
        g_counters.bump(Cat::gs_reg, kIdBadTex, "gs.raster: invalid TEX0.PSM");
    }
    Pipe pipe(st, mem, stats);
    Drawer d(p, st, pipe);
    const GsRegs::Ctx c = regs.ctx(p.ctx());
    d.set_vertices(f::xyoffset_x(c.xyoffset), f::xyoffset_y(c.xyoffset));
    switch (p.type) {
        case prim_type::POINT: if (p.nverts >= 1) d.point(); break;
        case prim_type::LINE: if (p.nverts >= 2) d.line(); break;
        case prim_type::TRIANGLE: if (p.nverts >= 3) d.triangle(); break;
        case prim_type::SPRITE: if (p.nverts >= 2) d.sprite(); break;
        default: break;
    }
}

}  // namespace ps2::gs
