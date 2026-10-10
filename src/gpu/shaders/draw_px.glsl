// The per-pixel half of draw.comp (M12 G3): gs_raster.cpp's Drawer and
// Pipe for one prim at one pixel (draw_prim), with the bindings and the
// workgroup counters it uses. draw.comp (tiles) and draw_wave.comp (one
// prim along its levels, DECISIONS #124) include it after their
// local_size; the includer declares its own push constants.

#include "gs_mem.glsl"
#include "draw_rec.h"

layout(std430, set = 0, binding = 3) readonly buffer Recs { uint rec[]; };
layout(std430, set = 0, binding = 4) buffer Stats { uint stats[]; };
// The batch's bins: per tile (x, y, first, count), then the record bases of
// each tile's prims in kick order from `first`.
layout(std430, set = 0, binding = 5) readonly buffer Bins { uint bins[]; };
// The batch's snapshot (DR_SNAP): GS memory's words at their own indices
// (only the pages snapshot prims read are current), then every page class.
layout(std430, set = 0, binding = 6) readonly buffer Snap { uint snap[]; };
const uint kSnapClasses = 1u << 20;
// CLUT versions (clut.comp's layout, DR_CLUT_AT).
layout(std430, set = 0, binding = 7) readonly buffer Cluts { uint cluts[]; };

uint g_base;  // the current prim's record
uint R(uint i) { return rec[g_base + i]; }
int RI(uint i) { return int(R(i)); }
int64_t R64(uint i) { return int64_t(uint64_t(R(i)) | (uint64_t(R(i + 1u)) << 32)); }
Swz RSWZ(uint o) { return Swz(R(o), R(o + 1u), R(o + 2u), R(o + 3u), R(o + 4u), R(o + 5u), R(o + 6u), R(o + 7u)); }

// ---- integer helpers (gs_raster.cpp) ------------------------------------------------------

// floor(n / d) for 0 < d, n < 2^62, exact. A 64-bit divide is a long
// software routine on GPUs, so: a float estimate refined against the exact
// remainder (each step shrinks the error by ~2^-22; once for 32-bit n,
// three times above), then a last correction by whole d's - the integer
// quotient, not an approximation of it. No integer divide at all: with
// 32-bit n this used to be uint(n) / uint(d), which NVIDIA's driver (RTX
// 5060 Ti, Vulkan 1.4.351) got wrong - 314690144 / 18511185 gave 249 - while
// a plain 32-bit divide there is right (DECISIONS #139).
uint64_t udiv(uint64_t n, uint64_t d) {
    if (n < d) return 0ul;
    const float inv = 1.0 / float(d);
    int64_t q = int64_t(float(n) * inv);
    const int steps = n <= 0xFFFFFFFFul ? 1 : 3;
    for (int i = 0; i < steps; ++i) q += int64_t(float(int64_t(n - uint64_t(q) * d)) * inv);
    int64_t r = int64_t(n - uint64_t(q) * d);
    while (r < 0) {
        --q;
        r += int64_t(d);
    }
    while (r >= int64_t(d)) {
        ++q;
        r -= int64_t(d);
    }
    return uint64_t(q);
}
// C++ s64 a / b: truncated toward zero (b != 0).
int64_t sdiv(int64_t a, int64_t b) {
    const uint64_t ua = uint64_t(a < 0 ? -a : a), ub = uint64_t(b < 0 ? -b : b);
    const int64_t q = int64_t(udiv(ua, ub));
    return (a < 0) != (b < 0) ? -q : q;
}
// floor(n / d) for d > 0 (gs_raster.cpp floor_div; FloorStep's quotient).
int64_t floor_div(int64_t n, int64_t d) {
    if (n >= 0) return int64_t(udiv(uint64_t(n), uint64_t(d)));
    return -int64_t(udiv(uint64_t(-n) + uint64_t(d) - 1ul, uint64_t(d)));
}
int64_t clamp64(int64_t v, int64_t lo, int64_t hi) { return v < lo ? lo : (v > hi ? hi : v); }

// (hi, lo) >= (bh, bl) as unsigned 128-bit values.
bool ge128(uint64_t hi, uint64_t lo, uint64_t bh, uint64_t bl) { return hi != bh ? hi > bh : lo >= bl; }

// gs_raster.cpp div_sat_shl: (a << sh) / b truncated toward zero, saturated
// to +-2^30 (b == 0: +-2^30 by a's sign), sh <= 18. The shifted numerator
// can exceed 64 bits (the CPU's 128-bit div_sat), so the quotient's
// magnitude is found by long division over 128 bits, bit 30 down - only
// whether it exceeds 2^30 matters above that.
int64_t div_sat_shl(int64_t a, uint sh, int64_t b) {
    const int64_t lim = 1l << 30;
    if (b == 0) return a < 0 ? -lim : lim;
    const bool neg = (a < 0) != (b < 0);
    const uint64_t ua = uint64_t(a < 0 ? -a : a), d = uint64_t(b < 0 ? -b : b);
    uint64_t hi = sh == 0u ? 0ul : ua >> (64u - sh), lo = ua << sh;
    uint64_t q;
    if (hi == 0ul && lo < (1ul << 62) && d < (1ul << 62)) {
        q = udiv(lo, d);  // the CPU's 64-bit fast path
    } else if (ge128(hi, lo, d >> 33, d << 31)) {
        q = 1ul << 31;  // >= 2^31: saturated
    } else {
        q = 0ul;
        for (int k = 30; k >= 0; --k) {
            const uint64_t bh = k == 0 ? 0ul : d >> (64 - k), bl = d << k;
            if (ge128(hi, lo, bh, bl)) {
                const uint64_t nlo = lo - bl;
                hi = hi - bh - (lo < bl ? 1ul : 0ul);
                lo = nlo;
                q |= 1ul << k;
            }
        }
    }
    if (q > uint64_t(lim)) return neg ? -lim : lim;
    return neg ? -int64_t(q) : int64_t(q);
}
uint min255(int64_t v) { return uint(clamp64(v, 0, 255)); }

// A 64-bit stats counter as two words (each carry out of the low word is
// seen by exactly one adder).
void add64(uint i, uint v) {
    if (v == 0u) return;
    const uint old = atomicAdd(stats[i], v);
    if (old + v < old) atomicAdd(stats[i + 1u], 1u);
}

// ---- the prim's state ---------------------------------------------------------------------

Swz fsw, zsw, tsw;
uint s_tkind;
bool s_bilinear;
bool s_snap;   // DR_SNAP 1: texels and classes from the snapshot
bool s_snapc;  // DR_SNAP 1 or 2: classes from the snapshot (2: texels live, draw_wave.comp)
bool s_nocross;  // DR_NOCROSS
uint s_tab;  // DR_SNAP_TAB
uint g_k;    // the pixel's order in the prim (snapshot prims)

// detail::Wrap::operator(): clamp((i & andm) | orm, lo, hi).
uint wrap(uint o, int64_t i) {
    const int64_t andm = int64_t(RI(o)), orm = int64_t(RI(o + 1u));
    return uint(clamp64((i & andm) | orm, int64_t(RI(o + 2u)), int64_t(RI(o + 3u))));
}

uint g_texels = 0u;  // this invocation's texel count
uint g_cross = 0u;   // and cross-format reads
uint g_cross_bit = 0xFFFFFFFFu;  // the class pair being gathered (none: ~0u)
uint g_cross_min = 0u;           // and the lowest page it was seen on

// The workgroup's first page per class pair (~0u: none), folded into
// stats at the end of main.
shared uint wg_page[64];

// The pair being gathered into the workgroup's minimum (wg_page).
void cross_flush() {
    if (g_cross_bit != 0xFFFFFFFFu) atomicMin(wg_page[g_cross_bit], g_cross_min);
    g_cross_bit = 0xFFFFFFFFu;
}

// GsMemory::read_tex: a texel word, noting a cross-format read (the page's
// last writer had another layout class). A texture can cross on every
// texel, and atomics per texel on the same few words serialize, so the
// notes gather: counts add per invocation and workgroup (main folds them
// in), and the first page per class pair is a min - kept in registers for
// the pair this invocation is seeing, folded into wg_page when the pair
// changes (cross_flush). DR_NOCROSS: GpuGs proved no page the prim reads
// can have a class that notes anything, so the check is skipped.
uint read_tex(uvec2 w) {
    if (!s_nocross) {
        const uint page = w.x >> 11;
        uint was = s_snapc ? snap[kSnapClasses + page] : page_class[page];
        if (s_tab != 0u) {
            const uint e = bins[s_tab - 1u + page];
            if ((e & 0x0FFFFFFFu) < g_k) was = e >> 28;
        }
        if (was != 0u && was != tsw.cls) {
            ++g_cross;
            const uint bit = (was - 1u) * 8u + (tsw.cls - 1u);
            if (bit == g_cross_bit) {
                g_cross_min = min(g_cross_min, page);
            } else {
                cross_flush();
                g_cross_bit = bit;
                g_cross_min = page;
            }
        }
    }
    return s_snap ? (snap[w.x] >> w.y) & tsw.mask : swz_get(tsw, w);
}

// gs_raster.cpp expand16: an ABGR1555 texel / CLUT entry with TEXA.
uint expand16(uint c) {
    const uint r5 = c & 31u, g5 = (c >> 5) & 31u, b5 = (c >> 10) & 31u;
    uint a;
    if ((c & 0x8000u) != 0u)
        a = R(DR_TA1);
    else
        a = (R(DR_AEM) != 0u && (r5 | g5 | b5) == 0u) ? 0u : R(DR_TA0);
    return (r5 << 3) | (g5 << 11) | (b5 << 19) | (a << 24);
}

// Pipe::texel: one texel at wrapped coordinates as ABGR8888.
uint texel(uint tx, uint ty) {
    const uint raw = read_tex(swz_at(tsw, tx, ty));
    switch (s_tkind) {
        case TK_C32: return raw;
        case TK_C24: {
            const uint rgb = raw & 0xFFFFFFu;
            const uint a = (R(DR_AEM) != 0u && rgb == 0u) ? 0u : R(DR_TA0);
            return rgb | (a << 24);
        }
        case TK_C16: return expand16(raw);
        default: {  // raw < 256 (T8*) / 16 (T4*): detail::decode_clut's entry
            const uint e = cluts[R(DR_CLUT_AT) + ((R(DR_CLUT_IDX) + raw) & R(DR_CLUT_MASK))];
            return R(DR_CLUT_C16) != 0u ? expand16(e) : e;
        }
    }
}

// Pipe::sample (a GLSL keyword: tex_sample).
uint tex_sample(int64_t u, int64_t v) {
    if (s_tkind == TK_NONE) {
        g_texels += s_bilinear ? 4u : 1u;
        return 0u;
    }
    if (!s_bilinear) {
        ++g_texels;
        return texel(wrap(DR_WU, u >> 8), wrap(DR_WV, v >> 8));
    }
    const int64_t uu = u - 128, vv = v - 128;
    const int64_t i0 = uu >> 8, j0 = vv >> 8;
    const uint fu = uint(uu & 255), fv = uint(vv & 255);
    g_texels += 4u;
    const uint y0 = wrap(DR_WV, j0), y1 = wrap(DR_WV, j0 + 1), x0 = wrap(DR_WU, i0), x1 = wrap(DR_WU, i0 + 1);
    const uint t0 = texel(x0, y0), t1 = texel(x1, y0), t2 = texel(x0, y1), t3 = texel(x1, y1);
    const uint w0 = (256u - fu) * (256u - fv), w1 = fu * (256u - fv), w2 = (256u - fu) * fv, w3 = fu * fv;
    // Per channel sum c * w >> 16 (each sum < 2^24: the CPU's packed lanes
    // never carry, so channel by channel is the same).
    uint outv = 0u;
    for (uint sh = 0u; sh < 32u; sh += 8u) {
        const uint s = ((t0 >> sh) & 0xFFu) * w0 + ((t1 >> sh) & 0xFFu) * w1 + ((t2 >> sh) & 0xFFu) * w2 +
                       ((t3 >> sh) & 0xFFu) * w3;
        outv |= ((s >> 16) & 0xFFu) << sh;
    }
    return outv;
}

bool atest(uint a) {
    const uint aref = R(DR_AREF);
    switch (R(DR_ATST)) {
        case 0u: return false;
        case 1u: return true;
        case 2u: return a < aref;
        case 3u: return a <= aref;
        case 4u: return a == aref;
        case 5u: return a >= aref;
        case 6u: return a > aref;
        default: return a != aref;
    }
}

// Pipe::tail: alpha test onwards; true if the pixel counts (++pixels).
bool tail(uint ux, uint uy, int64_t cr, int64_t cg, int64_t cb, uint ca, uint fz) {
    const uint fbits = R(DR_FBITS);
    bool fb_write = fbits != 0u, z_write = R(DR_ZVALID) != 0u && R(DR_ZMSK) == 0u, rgb_only = false;
    if (R(DR_ATE) != 0u && !atest(ca)) {
        switch (R(DR_AFAIL)) {
            case 0u: return false;
            case 1u: z_write = false; break;
            case 2u: fb_write = false; break;
            default: z_write = false; rgb_only = true; break;
        }
    }

    uvec2 fw = uvec2(0u);
    uint old = 0u;
    const bool need_old = R(DR_NEED_OLD) != 0u;
    if (need_old) {
        fw = swz_at(fsw, ux, uy);
        old = swz_get(fsw, fw);
    }
    if (R(DR_DATE) != 0u && fbits != 24u) {
        const uint bit = fbits == 16u ? (old >> 15) & 1u : (old >> 31) & 1u;
        if (bit != R(DR_DATM)) return false;
    }

    const uint zmax = R(DR_ZMAX);
    const uint z = fz > zmax ? zmax : fz;
    uvec2 zw = uvec2(0u);
    bool have_zw = false;
    if (R(DR_ZVALID) != 0u && R(DR_ZTE) != 0u) {
        const uint ztst = R(DR_ZTST);
        if (ztst == 0u) return false;
        if (ztst >= 2u) {
            zw = swz_at(zsw, ux, uy);
            have_zw = true;
            const uint zold = swz_get(zsw, zw);
            if (ztst == 2u ? z < zold : z <= zold) return false;
        }
    }
    if (!fb_write && !z_write) return false;

    if (fb_write) {
        uint d32;
        if (fbits == 16u) {
            d32 = ((old & 31u) << 3) | (((old >> 5) & 31u) << 11) | (((old >> 10) & 31u) << 19) |
                  ((old & 0x8000u) != 0u ? 0x80000000u : 0u);
        } else if (fbits == 24u) {
            d32 = (old & 0xFFFFFFu) | 0x80000000u;
        } else {
            d32 = old;
        }

        if (R(DR_BLEND) != 0u && (R(DR_PABE) == 0u || (ca & 0x80u) != 0u)) {
            const uint ba = R(DR_BA), bb = R(DR_BB), bc = R(DR_BC), bd = R(DR_BD);
            const int64_t cs[3] = int64_t[3](cr, cg, cb);
            const int64_t cd[3] = int64_t[3](int64_t(d32 & 0xFFu), int64_t((d32 >> 8) & 0xFFu),
                                             int64_t((d32 >> 16) & 0xFFu));
            const int64_t cc = bc == 0u ? int64_t(ca) : (bc == 1u ? int64_t(d32 >> 24) : int64_t(R(DR_BFIX)));
            int64_t o[3];
            for (int i = 0; i < 3; ++i) {
                const int64_t a = ba == 0u ? cs[i] : (ba == 1u ? cd[i] : 0);
                const int64_t b = bb == 0u ? cs[i] : (bb == 1u ? cd[i] : 0);
                const int64_t d = bd == 0u ? cs[i] : (bd == 1u ? cd[i] : 0);
                o[i] = (((a - b) * cc) >> 7) + d;
            }
            cr = o[0];
            cg = o[1];
            cb = o[2];
        }
        if (R(DR_DTHE) != 0u && fbits == 16u) {
            const uint sh = (uy & 3u) * 16u + (ux & 3u) * 4u;
            int64_t dv = int64_t((uint64_t(R64(DR_DIMX)) >> sh) & 7u);
            if ((dv & 4) != 0) dv -= 8;
            cr += dv;
            cg += dv;
            cb += dv;
        }
        if (R(DR_COLCLAMP) != 0u) {
            cr = clamp64(cr, 0, 255);
            cg = clamp64(cg, 0, 255);
            cb = clamp64(cb, 0, 255);
        } else {
            cr &= 0xFF;
            cg &= 0xFF;
            cb &= 0xFF;
        }
        uint a_out = ca & 0xFFu;
        if (R(DR_FBA) != 0u) a_out |= 0x80u;
        const uint n32 = uint(cr) | (uint(cg) << 8) | (uint(cb) << 16) | (a_out << 24);
        const uint mask = R(DR_FBMSK) | (rgb_only ? 0xFF000000u : 0u);
        const uint m32 = (n32 & ~mask) | (d32 & mask);
        uint w;
        if (fbits == 16u) {
            w = ((m32 >> 3) & 31u) | (((m32 >> 11) & 31u) << 5) | (((m32 >> 19) & 31u) << 10) | ((m32 >> 31) << 15);
        } else {
            w = m32;
        }
        swz_put(fsw, need_old ? fw : swz_at(fsw, ux, uy), w);
    }
    if (z_write) swz_put(zsw, have_zw ? zw : swz_at(zsw, ux, uy), z);
    return true;
}

// Pipe::pixel_t: texture, colour function, fog, then tail.
bool pixel(uint ux, uint uy, uint r, uint g, uint b, uint a, uint z, uint fog, int64_t u, int64_t v) {
    int64_t cr = int64_t(r), cg = int64_t(g), cb = int64_t(b);
    uint ca = a;
    if (R(DR_TME) != 0u) {
        const uint t = tex_sample(u, v);
        const uint tr = t & 0xFFu, tg = (t >> 8) & 0xFFu, tb = (t >> 16) & 0xFFu, ta = t >> 24;
        const uint av = ca;
        const bool tcc = R(DR_TCC) != 0u;
        switch (R(DR_TFX)) {
            case 0u:  // MODULATE
                cr = int64_t(min255((cr * int64_t(tr)) >> 7));
                cg = int64_t(min255((cg * int64_t(tg)) >> 7));
                cb = int64_t(min255((cb * int64_t(tb)) >> 7));
                if (tcc) ca = min255((int64_t(av) * int64_t(ta)) >> 7);
                break;
            case 1u:  // DECAL
                cr = int64_t(tr);
                cg = int64_t(tg);
                cb = int64_t(tb);
                if (tcc) ca = ta;
                break;
            default: {  // HIGHLIGHT / HIGHLIGHT2
                cr = int64_t(min255(((cr * int64_t(tr)) >> 7) + int64_t(av)));
                cg = int64_t(min255(((cg * int64_t(tg)) >> 7) + int64_t(av)));
                cb = int64_t(min255(((cb * int64_t(tb)) >> 7) + int64_t(av)));
                if (tcc) ca = R(DR_TFX) == 2u ? min255(int64_t(ta) + int64_t(av)) : ta;
                break;
            }
        }
    }
    if (R(DR_FGE) != 0u) {
        const int64_t fo = int64_t(fog), nf = 255 - fo;
        cr = (fo * cr + nf * int64_t(R(DR_FOGR))) >> 8;
        cg = (fo * cg + nf * int64_t(R(DR_FOGG))) >> 8;
        cb = (fo * cb + nf * int64_t(R(DR_FOGB))) >> 8;
    }
    return tail(ux, uy, cr, cg, cb, ca, z);
}


const uint PRIM_POINT = 0u;  // gs prim_type
const uint PRIM_LINE = 1u;
const uint PRIM_TRIANGLE = 3u;
const uint PRIM_SPRITE = 6u;

// A triangle interpolant (FloorStep's quotient): a_0 + floor(sum w_i *
// (a_i - a_0) / area), the three a_i at rec words o, o + 1, o + 2.
uint interp(uint o, int64_t w[3], int64_t area) {
    const int64_t a0 = int64_t(R(o));
    const int64_t n = w[1] * (int64_t(R(o + 1u)) - a0) + w[2] * (int64_t(R(o + 2u)) - a0);
    return uint(a0 + floor_div(n, area));
}

// A line attribute (Drawer::line's lerp): p0 + (p1 - p0) * n / den,
// truncating; p0, p1 at rec words o, o + 1 (unsigned) or the 64-bit pairs
// at o, o + 2 (wide).
int64_t lerp(int64_t p0, int64_t p1, int64_t n, int64_t den) { return p0 + sdiv((p1 - p0) * n, den); }
uint lerp_u(uint o, int64_t n, int64_t den) {
    return uint(lerp(int64_t(R(o)), int64_t(R(o + 1u)), n, den));
}

// One prim at pixel (x, y): the fragment the CPU's coverage loop makes
// there, if any, through pixel(); true if it counts.
bool draw_prim(int x, int y) {
    const uint type = R(DR_TYPE);
    const bool tme = R(DR_TME) != 0u;
    const uint scanmsk = R(DR_SCANMSK);
    if ((scanmsk == 2u && (y & 1) == 0) || (scanmsk == 3u && (y & 1) == 1)) return false;
    uint r = R(DR_R), g = R(DR_G), b = R(DR_B), a = R(DR_A), z = 0u, fog = 0u;
    int64_t u = 0, v = 0;
    if (type == PRIM_SPRITE) {
        // Drawer::sprite: flat colour, Z and fog; u stepped along x
        // (FloorStep::trunc), v per row.
        if (x < RI(DR_X0) || x > RI(DR_X1) || y < RI(DR_Y0) || y > RI(DR_Y1)) return false;
        z = R(DR_Z);
        fog = R(DR_FOG);
        if (tme) {
            u = R64(DR_SP_U0) + sdiv((int64_t(x) * 16 - R64(DR_SP_AX)) * R64(DR_SP_DU), R64(DR_SP_DEN));
            v = R64(DR_SP_V0) + sdiv((int64_t(y) * 16 - R64(DR_SP_AY)) * R64(DR_SP_DV), R64(DR_SP_DY));
        }
    } else if (type == PRIM_TRIANGLE) {
        // Drawer::triangle. w_i = E_i(P) * sign over the edges opposite
        // a, b, c; the pixel is inside when every w_i >= bias_i.
        if (x < RI(DR_X0) || x > RI(DR_X1) || y < RI(DR_Y0) || y > RI(DR_Y1)) return false;
        const int64_t px = int64_t(x) * 16, py = int64_t(y) * 16, sg = int64_t(RI(DR_TR_SIGN));
        int64_t vx[3], vy[3];
        for (uint i = 0u; i < 3u; ++i) {
            vx[i] = int64_t(RI(DR_TR_X + i));
            vy[i] = int64_t(RI(DR_TR_Y + i));
        }
        int64_t w[3];
        for (uint i = 0u; i < 3u; ++i) {
            const uint e0 = (i + 1u) % 3u, e1 = (i + 2u) % 3u;  // edges b-c, c-a, a-b
            w[i] = ((vx[e1] - vx[e0]) * (py - vy[e0]) - (vy[e1] - vy[e0]) * (px - vx[e0])) * sg;
            if (w[i] < int64_t(R(DR_TR_BIAS + i))) return false;
        }
        const int64_t area = R64(DR_TR_AREA);
        // floor(sum w_i * a_i / area), rebased on a_0: the weights sum to
        // area, so the same floor with smaller products (GpuGs checks Z's
        // fit in 64 bits).
        if (R(DR_TR_IIP) != 0u) {
            r = interp(DR_TR_R, w, area);
            g = interp(DR_TR_G, w, area);
            b = interp(DR_TR_B, w, area);
            a = interp(DR_TR_A, w, area);
        }
        if (R(DR_FGE) != 0u) fog = interp(DR_TR_F, w, area);
        if (R(DR_ZVALID) != 0u) z = interp(DR_TR_Z, w, area);
        if (tme) {
            int64_t ns = 0, nt = 0, nq = 0;
            if (R(DR_TR_STQ) != 0u) {
                for (uint i = 0u; i < 3u; ++i) {
                    ns += w[i] * R64(DR_TR_S + 2u * i);
                    nt += w[i] * R64(DR_TR_T + 2u * i);
                    nq += w[i] * R64(DR_TR_Q + 2u * i);
                }
                u = div_sat_shl(ns, R(DR_TR_USH), nq);
                v = div_sat_shl(nt, R(DR_TR_VSH), nq);
            } else {
                const int64_t s0 = R64(DR_TR_S), t0 = R64(DR_TR_T);
                for (uint i = 1u; i < 3u; ++i) {
                    ns += w[i] * (R64(DR_TR_S + 2u * i) - s0);
                    nt += w[i] * (R64(DR_TR_T + 2u * i) - t0);
                }
                u = s0 + floor_div(ns, area);
                v = t0 + floor_div(nt, area);
            }
        }
    } else if (type == PRIM_POINT) {
        if (x != RI(DR_X0) || y != RI(DR_Y0)) return false;
        z = R(DR_Z);
        fog = R(DR_FOG);
        u = R64(DR_SP_U0);
        v = R64(DR_SP_V0);
    } else {
        // Drawer::line: the pixel of major coordinate m (x or y) is (m, mn)
        // or its transpose; pixel_checked's scissor is DR_X0 .. DR_Y1 here.
        if (x < RI(DR_X0) || x > RI(DR_X1) || y < RI(DR_Y0) || y > RI(DR_Y1)) return false;
        const bool xmajor = R(DR_LN_XMAJOR) != 0u;
        const int64_t m = xmajor ? int64_t(x) : int64_t(y);
        const int64_t k = (m - R64(DR_LN_M0)) * int64_t(RI(DR_LN_STEP));
        if (k < 0 || k >= int64_t(R(DR_LN_COUNT))) return false;
        const int64_t dmaj = R64(DR_LN_DMAJ), den = R64(DR_LN_DEN);
        const int64_t n = (m * 16 - R64(DR_LN_MA)) * (dmaj < 0 ? -1l : 1l);  // 0 <= n < den
        const int64_t minor = R64(DR_LN_NA) + floor_div(n * R64(DR_LN_DMIN), den);
        const int64_t mn = clamp64(floor_div(minor + 8, 16), -1, 4096);
        if (mn != (xmajor ? int64_t(y) : int64_t(x))) return false;
        if (R(DR_TR_IIP) != 0u) {
            r = lerp_u(DR_TR_R, n, den);
            g = lerp_u(DR_TR_G, n, den);
            b = lerp_u(DR_TR_B, n, den);
            a = lerp_u(DR_TR_A, n, den);
        }
        z = lerp_u(DR_TR_Z, n, den);
        fog = lerp_u(DR_TR_F, n, den);
        if (tme) {
            const int64_t s0 = R64(DR_TR_S), s1 = R64(DR_TR_S + 2u), t0 = R64(DR_TR_T), t1 = R64(DR_TR_T + 2u);
            if (R(DR_TR_STQ) == 0u) {
                u = lerp(s0, s1, n, den);
                v = lerp(t0, t1, n, den);
            } else {
                const int64_t wa = den - n, wb = n;
                const int64_t nq = wa * R64(DR_TR_Q) + wb * R64(DR_TR_Q + 2u);
                u = div_sat_shl(wa * s0 + wb * s1, R(DR_TR_USH), nq);
                v = div_sat_shl(wa * t0 + wb * t1, R(DR_TR_VSH), nq);
            }
        }
    }
    fsw = RSWZ(DR_FSW);
    zsw = RSWZ(DR_ZSW);
    tsw = RSWZ(DR_TSW);
    s_tkind = R(DR_TKIND);
    s_bilinear = R(DR_BILINEAR) != 0u;
    s_snap = R(DR_SNAP) == 1u;
    s_snapc = R(DR_SNAP) != 0u;
    s_nocross = R(DR_NOCROSS) != 0u;
    s_tab = R(DR_SNAP_TAB);
    g_k = R(DR_KBASE) + uint(y - RI(DR_Y0)) * uint(RI(DR_X1) - RI(DR_X0) + 1) + uint(x - RI(DR_X0)) + 1u;
    return pixel(uint(x), uint(y), r, g, b, a, z, fog, u, v);
}

shared uint wg_pixels, wg_texels, wg_cross;
