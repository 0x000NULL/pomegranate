// GS memory page sets and the pages GS work touches (M7 lanes T and G,
// moved here from gs_thread.cpp for M12, DECISIONS #111): both the GS thread
// (dependencies between jobs) and the GPU GS (which side, CPU or GPU, holds
// each page's newest data) need them. Every function returns a superset of
// the pages touched - never fewer.
#pragma once
#include <bit>

#include "common/types.h"
#include "ee/ee_regs.h"
#include "gs/gs_mem.h"
#include "gs/gs_state.h"

namespace ps2::gs {

/// 8 KB pages in the 4 MB.
inline constexpr u32 kGsPages = 512;

/// A set of 8 KB pages of GS memory.
struct PageSet {
    u64 w[kGsPages / 64]{};
    void set(u32 p) {
        p &= kGsPages - 1u;
        w[p >> 6] |= u64{1} << (p & 63u);
    }
    void all() {
        for (u64& x : w) x = ~u64{0};
    }
    bool meets(const PageSet& o) const {
        for (unsigned i = 0; i < kGsPages / 64; ++i)
            if (w[i] & o.w[i]) return true;
        return false;
    }
    template <class F>
    void each(F fn) const {
        for (unsigned i = 0; i < kGsPages / 64; ++i)
            for (u64 x = w[i]; x != 0; x &= x - 1) fn(i * 64u + static_cast<u32>(std::countr_zero(x)));
    }
    // M12 (the GPU GS's page ownership).
    bool has(u32 p) const { return (w[(p & (kGsPages - 1u)) >> 6] >> (p & 63u)) & 1u; }
    bool empty() const {
        for (u64 x : w)
            if (x) return false;
        return true;
    }
    void clear() {
        for (u64& x : w) x = 0;
    }
    PageSet& operator|=(const PageSet& o) {
        for (unsigned i = 0; i < kGsPages / 64; ++i) w[i] |= o.w[i];
        return *this;
    }
    /// Removes the pages of `o`.
    void remove(const PageSet& o) {
        for (unsigned i = 0; i < kGsPages / 64; ++i) w[i] &= ~o.w[i];
    }
    /// The pages in both.
    PageSet operator&(const PageSet& o) const {
        PageSet r;
        for (unsigned i = 0; i < kGsPages / 64; ++i) r.w[i] = w[i] & o.w[i];
        return r;
    }
};

namespace pages {

constexpr s64 floor_div(s64 a, s64 b) {  // b > 0
    const s64 q = a / b;
    return (a % b != 0 && a < 0) ? q - 1 : q;
}
constexpr s64 ceil_div(s64 a, s64 b) { return -floor_div(-a, b); }

/// The pages holding pixels (x, y), x0 <= x <= x1, y0 <= y <= y1, of the
/// buffer `sw` (block pointer `bp`): page = bp / 32 + (y >> ph) * ppr +
/// (x >> pw), plus the next page when bp is not page aligned (GsMemory::Swz).
template <class Set>
void add_rect(Set& ps, const GsMemory::Swz& sw, u32 bp, u32 x0, u32 x1, u32 y0, u32 y1) {
    if (!sw.valid() || x0 > x1 || y0 > y1) return;
    const u32 pr0 = y0 >> sw.ph_log, pr1 = y1 >> sw.ph_log, pc0 = x0 >> sw.pw_log, pc1 = x1 >> sw.pw_log;
    if (u64{pr1 - pr0 + 1u} * u64{pc1 - pc0 + 1u} >= kGsPages) {
        ps.all();
        return;
    }
    const u32 base = bp >> 5;
    const bool spill = (bp & 31u) != 0;
    for (u32 pr = pr0; pr <= pr1; ++pr)
        for (u32 pc = pc0; pc <= pc1; ++pc) {
            const u32 pg = base + pr * sw.ppr + pc;
            ps.set(pg);
            if (spill) ps.set(pg + 1u);
        }
}

/// add_rect for a transfer region: w x h pixels from (x, y), wrapping at
/// 2048 (ps2tek "GS Transfers").
template <class Set>
void add_rect_wrap(Set& ps, const GsMemory::Swz& sw, u32 bp, u32 x, u32 w, u32 y, u32 h) {
    if (w == 0 || h == 0) return;
    u32 xs[2][2], ys[2][2];
    unsigned nx = 0, ny = 0;
    auto split = [](u32 a, u32 n, u32 (&out)[2][2], unsigned& k) {
        a %= 2048u;
        if (n >= 2048u) {
            out[k][0] = 0;
            out[k++][1] = 2047u;
        } else if (a + n > 2048u) {
            out[k][0] = a;
            out[k++][1] = 2047u;
            out[k][0] = 0;
            out[k++][1] = a + n - 1u - 2048u;
        } else {
            out[k][0] = a;
            out[k++][1] = a + n - 1u;
        }
    };
    split(x, w, xs, nx);
    split(y, h, ys, ny);
    for (unsigned i = 0; i < nx; ++i)
        for (unsigned j = 0; j < ny; ++j) add_rect(ps, sw, bp, xs[i][0], xs[i][1], ys[j][0], ys[j][1]);
}

/// True if the rows of buffer `sw` in page rows [pr_lo, pr_hi] can never
/// share a memory word: a non-zero width and a row span that does not wrap
/// the 512 pages (x inside the width is checked per prim). Then pixel ->
/// word is one to one over the rows, so workers drawing different rows
/// touch different words.
inline bool span_disjoint(const GsMemory::Swz& sw, u32 pr_lo, u32 pr_hi) {
    return sw.ppr >= 1 && u64{pr_hi - pr_lo + 1u} * sw.ppr <= kGsPages;
}
inline bool rows_disjoint(const GsMemory::Swz& sw, u32 x1, u32 pr_lo, u32 pr_hi) {
    return (x1 >> sw.pw_log) < sw.ppr && span_disjoint(sw, pr_lo, pr_hi);
}

/// A superset of the pixels a prim can draw (inclusive, inside the scissor
/// sx0..sx1 / sy0..sy1); false if there are none (then drawing it has no
/// effect).
inline bool prim_box(const Prim& p, s64 sx0, s64 sx1, s64 sy0, s64 sy1, s64 ofx, s64 ofy, s64& x0, s64& x1, s64& y0,
              s64& y1) {
    unsigned need = 0;
    switch (p.type) {
        case prim_type::POINT: need = 1; break;
        case prim_type::LINE: case prim_type::SPRITE: need = 2; break;
        case prim_type::TRIANGLE: need = 3; break;
        default: return false;
    }
    if (p.nverts < need) return false;
    s64 lx = 0, hx = 0, ly = 0, hy = 0;
    for (unsigned i = 0; i < need; ++i) {
        const s64 x = static_cast<s64>(p.v[i].x) - ofx, y = static_cast<s64>(p.v[i].y) - ofy;
        if (i == 0 || x < lx) lx = x;
        if (i == 0 || x > hx) hx = x;
        if (i == 0 || y < ly) ly = y;
        if (i == 0 || y > hy) hy = y;
    }
    switch (p.type) {
        case prim_type::POINT:
            x0 = x1 = ceil_div(lx, 16);
            y0 = y1 = ceil_div(ly, 16);
            break;
        case prim_type::SPRITE:
            x0 = ceil_div(lx, 16);
            x1 = ceil_div(hx, 16) - 1;
            y0 = ceil_div(ly, 16);
            y1 = ceil_div(hy, 16) - 1;
            break;
        case prim_type::TRIANGLE:
            x0 = ceil_div(lx, 16);
            x1 = floor_div(hx, 16);
            y0 = ceil_div(ly, 16);
            y1 = floor_div(hy, 16);
            break;
        default:  // LINE: major pixels at ceil(m/16), minor ones rounded to nearest
            x0 = floor_div(lx, 16) - 1;
            x1 = floor_div(hx, 16) + 1;
            y0 = floor_div(ly, 16) - 1;
            y1 = floor_div(hy, 16) + 1;
            break;
    }
    if (x0 < sx0) x0 = sx0;
    if (x1 > sx1) x1 = sx1;
    if (y0 < sy0) y0 = sy0;
    if (y1 > sy1) y1 = sy1;
    return x0 <= x1 && y0 <= y1;
}

/// The pages a TEX0/TEX2 write's CLUT load reads (false: it loads nothing).
/// Conservative: CLD 4/5 count as loading.
template <class Set>
bool clut_src_pages(u64 tex0, u64 texclut, Set& ps) {
    const u32 tp = f::tex0_psm(tex0);
    const bool t8 = tp == psm::T8 || tp == psm::T8H;
    const bool t4 = tp == psm::T4 || tp == psm::T4HL || tp == psm::T4HH;
    const u32 cld = f::tex0_cld(tex0);
    if ((!t8 && !t4) || cld == 0 || cld > 5) return false;
    const u32 cbp = f::tex0_cbp(tex0), cpsm = f::tex0_cpsm(tex0);
    const u32 n = t8 ? 256u : 16u;
    if (f::tex0_csm(tex0) != 0) {
        const u32 x0 = f::texclut_cou(texclut) * 16u, y0 = f::texclut_cov(texclut);
        add_rect(ps, GsMemory::swz(psm::CT16, cbp, f::texclut_cbw(texclut)), cbp, x0, x0 + n - 1u, y0, y0);
        return true;
    }
    const bool c16 = cpsm == psm::CT16 || cpsm == psm::CT16S;
    add_rect(ps, GsMemory::swz(c16 ? cpsm : psm::CT32, cbp, 1), cbp, 0, t8 ? 15u : 7u, 0, t8 ? 15u : 1u);
    return true;
}

/// A superset of the pages Crtc::readback reads for `priv`: each enabled
/// circuit's picture, (DBX, DBY) + (DW + 1) / (MAGH + 1) x (DH + 1) /
/// (MAGV + 1) pixels of DISPFB (gs_crtc.cpp).
template <class Set>
void capture_pages(const GsPriv& priv, Set& ps) {
    namespace EG = ::ps2::ee::gs;
    for (unsigned i = 0; i < 2; ++i) {
        if (!(priv.pmode & (i == 0 ? EG::pmode::EN1 : EG::pmode::EN2))) continue;
        const u64 fb = priv.dispfb[i], d = priv.display[i];
        const u32 w = (EG::display::dw(d) + 1u) / (EG::display::magh(d) + 1u);
        const u32 h = (EG::display::dh(d) + 1u) / (EG::display::magv(d) + 1u);
        if (w == 0 || h == 0) continue;
        const u32 bp = EG::dispfb::fbp(fb) * 32u, x = EG::dispfb::dbx(fb), y = EG::dispfb::dby(fb);
        add_rect(ps, GsMemory::swz(EG::dispfb::psm(fb), bp, EG::dispfb::fbw(fb)), bp, x, x + w - 1u, y, y + h - 1u);
    }
}


}  // namespace pages

}  // namespace ps2::gs
