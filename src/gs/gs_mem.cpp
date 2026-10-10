// GS local memory (lane M): the per-format address swizzles, the BITBLT
// transfer packers and the CLUT buffer.
//
// Sources. ps2tek ("GS Transfers": BITBLTBUF/TRXPOS/TRXREG/TRXDIR, the
// 2048 wrap of transfer X/Y, HWREG/IMAGE packing; "GS Textures": TEX0/TEX2
// CLUT fields and CLD 0..5) for everything register-level. The memory
// layout (page / block / pixel arrangement per format, the CLUT storage
// order) is data in gs/gs_swizzle_tables.h, each table with its citation
// or its open verification marker (DECISIONS #47 as settled in M8).
//
// CLUT buffer layout (clut_, 512 halfwords) - lane M's choice:
//   CT32 entry e (0..255): bits 15..0 at clut_[e], bits 31..16 at
//   clut_[256 + e]. CT16/CT16S entry e (0..511): clut_[e]. A T4 load with
//   CSA puts its 16 entries at e = CSA*16 + i (CSA & 15 for CT32 since a
//   32-bit entry uses both halves; CSA & 31 for CT16).
#include "gs/gs_mem.h"

#include <algorithm>
#include <atomic>
#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "gs/gs_swizzle_tables.h"

namespace ps2::gs {

namespace {

constexpr u32 kBlockMask = 16383;  // 4 MB / 256 bytes - 1

/// Bytes one pixel takes in a transfer stream (0 for the 4-bit formats).
u32 stream_bytes(u32 p) { return psm::bpp(p) / 8u; }

}  // namespace

GsMemory::GsMemory() : words_(new u32[kWords]()) { bump_clut_gen(); }

GsMemory::~GsMemory() { delete[] words_; }

void GsMemory::reset() {
    std::memset(words_, 0, kBytes);
    std::memset(clut_, 0, sizeof clut_);
    cbp0_ = cbp1_ = 0;
    std::memset(page_class_, 0, sizeof page_class_);
    cross_reads_ = 0;
    cross_seen_ = 0;
    bump_clut_gen();
}

void GsMemory::bump_clut_gen() {
    // One sequence for every instance; atomic because the GS threads of
    // different machines (tests run several) may load CLUTs at once.
    static std::atomic<u64> next{0};
    clut_gen_ = next.fetch_add(1, std::memory_order_relaxed) + 1;
}

GsMemory::Loc GsMemory::locate(u32 p, u32 bp, u32 bw, u32 x, u32 y) {
    const int li = swz::layout_index(p);
    if (li < 0) return {};
    const swz::Layout& L = swz::kLayouts[li];
    const u32 pw = 1u << L.page_w_log, ph = 1u << L.page_h_log;
    const u32 ppr = swz::pages_per_row(L.page_w_log, bw);
    // 64-bit page arithmetic; only the low 9 bits of the page survive.
    const u64 page = static_cast<u64>(y >> L.page_h_log) * ppr + (x >> L.page_w_log);
    const u32 px = x & (pw - 1u), py = y & (ph - 1u);
    const u32 bcols = pw >> L.block_w_log;
    const u32 blk = L.block[(py >> L.block_h_log) * bcols + (px >> L.block_w_log)];
    const u32 block = static_cast<u32>((static_cast<u64>(bp) + (page & 511u) * 32u + blk) & kBlockMask);
    const u32 bx = px & ((1u << L.block_w_log) - 1u), by = py & ((1u << L.block_h_log) - 1u);
    const u32 unit = L.pixel[(by << L.block_w_log) | bx];
    const u32 per_word = 32u / L.bits;

    Loc l{};
    l.word = block * 64u + unit / per_word;
    l.shift = static_cast<u8>((unit % per_word) * L.bits);
    l.bits = L.bits;
    const swz::Field fd = swz::field_of(p);
    if (L.bits == 32) {
        l.shift = fd.shift;
        l.bits = fd.bits;
    }
    return l;
}

namespace {

/// Memory layout classes for the cross-format counter: formats in one class
/// share a page/block/column organisation.
u8 layout_class(u32 p) {
    switch (p) {
        case psm::CT32: case psm::CT24: case psm::T8H: case psm::T4HL: case psm::T4HH: return 1;
        case psm::CT16: return 2;
        case psm::CT16S: return 3;
        case psm::T8: return 4;
        case psm::T4: return 5;
        case psm::Z32: case psm::Z24: return 6;
        case psm::Z16: return 7;
        case psm::Z16S: return 8;
        default: return 0;
    }
}

}  // namespace

namespace {
/// One bit per (from, to) layout-class pair: 8 x 8 = 64 (classes 1..8).
unsigned cross_bit(u8 was, u8 now) { return (was - 1u) * 8u + (now - 1u); }

/// The saved form of the pair mask ("GSMM" v2, unchanged so that state hashes
/// do not move for a diagnostic): the pre-M8 32-bit mask, whose bit for
/// (was, now) was (was - 1) * 4 % 32 + (now - 1) % 4, so several pairs share
/// one saved bit. fold() maps the 64 pair bits onto it; unfold() marks every
/// pair of each set saved bit (never re-logs a pair the saved state had logged).
u32 cross_bit_v2(unsigned bit64) { return (bit64 / 8u) * 4u % 32u + (bit64 % 8u) % 4u; }
u32 cross_fold(u64 m) {
    u32 v = 0;
    for (unsigned b = 0; b < GsMemory::kCrossPairs; ++b)
        if (m & (u64{1} << b)) v |= 1u << cross_bit_v2(b);
    return v;
}
u64 cross_unfold(u32 v) {
    u64 m = 0;
    for (unsigned b = 0; b < GsMemory::kCrossPairs; ++b)
        if (v & (1u << cross_bit_v2(b))) m |= u64{1} << b;
    return m;
}
}  // namespace

void GsMemory::log_cross(const CrossNote& c) {
    LOG(gs, "cross-format texture read: page %u last written as layout class %u, sampled as psm %02x (class %u; layouts gs_swizzle_tables.h, DECISIONS #47)",
        c.page, c.was, c.psm, layout_class(c.psm));
}

void GsMemory::note_cross(u32 page, u8 was, u8 now, u32 p) {
    ++cross_reads_;
    const u64 bit = u64{1} << cross_bit(was, now);
    if (!(cross_seen_ & bit)) {
        cross_seen_ |= bit;
        CrossNote c;
        c.page = page;
        c.was = was;
        c.psm = p;
        log_cross(c);
    }
}

void GsMemory::note_cross_log(CrossLog& log, u32 page, u8 was, u8 now, u32 p) {
    ++log.reads;
    const unsigned b = cross_bit(was, now);
    const u32 seq = log.seq++;
    if (log.seen & (u64{1} << b)) return;
    log.seen |= u64{1} << b;
    CrossNote& c = log.first[b];
    c.job = log.job;
    c.y = log.y;
    c.seq = seq;
    c.page = page;
    c.was = was;
    c.psm = p;
}

void GsMemory::merge_cross(CrossLog* const* logs, unsigned n, std::vector<CrossNote>* out) {
    auto before = [](const CrossNote& a, const CrossNote& b) {
        if (a.job != b.job) return a.job < b.job;
        if (a.y != b.y) return a.y < b.y;
        return a.seq < b.seq;
    };
    struct Cand {
        unsigned bit;
        CrossNote note;
    };
    Cand cand[kCrossPairs];
    unsigned nc = 0;
    for (unsigned b = 0; b < kCrossPairs; ++b) {
        const CrossNote* best = nullptr;
        for (unsigned i = 0; i < n; ++i) {
            if (!(logs[i]->seen & (u64{1} << b))) continue;
            if (!best || before(logs[i]->first[b], *best)) best = &logs[i]->first[b];
        }
        if (best && !(cross_seen_ & (u64{1} << b))) cand[nc++] = Cand{b, *best};
    }
    std::sort(cand, cand + nc, [&](const Cand& a, const Cand& b) { return before(a.note, b.note); });
    for (unsigned i = 0; i < nc; ++i) {
        cross_seen_ |= u64{1} << cand[i].bit;
        if (out)
            out->push_back(cand[i].note);
        else
            log_cross(cand[i].note);
    }
    for (unsigned i = 0; i < n; ++i) {
        cross_reads_ += logs[i]->reads;
        logs[i]->reads = 0;
        logs[i]->seen = 0;
    }
}

u32 GsMemory::read_tex(u32 p, u32 bp, u32 bw, u32 x, u32 y) {
    const Loc l = locate(p, bp, bw, x, y);
    if (l.bits == 0) return 0;
    const u32 page = (l.word & (kWords - 1u)) >> 11;
    const u8 was = page_class_[page], now = layout_class(p);
    if (was != 0 && was != now) note_cross(page, was, now, p);
    const u32 w = words_[l.word & (kWords - 1u)];
    if (l.bits == 32) return w;
    return (w >> l.shift) & ((1u << l.bits) - 1u);
}

u32 GsMemory::read(u32 p, u32 bp, u32 bw, u32 x, u32 y) const {
    const Loc l = locate(p, bp, bw, x, y);
    if (l.bits == 0) return 0;
    const u32 w = words_[l.word & (kWords - 1u)];
    if (l.bits == 32) return w;
    return (w >> l.shift) & ((1u << l.bits) - 1u);
}

void GsMemory::write(u32 p, u32 bp, u32 bw, u32 x, u32 y, u32 v) {
    const Loc l = locate(p, bp, bw, x, y);
    if (l.bits == 0) return;
    std::atomic_ref<u8>(page_class_[(l.word & (kWords - 1u)) >> 11]).store(layout_class(p), std::memory_order_relaxed);
    u32& w = words_[l.word & (kWords - 1u)];
    if (l.bits == 32) {
        w = v;
        return;
    }
    const u32 m = ((1u << l.bits) - 1u) << l.shift;
    w = (w & ~m) | ((v << l.shift) & m);
}

// --- precomputed addressing ------------------------------------------------------------------

namespace {

/// One in-page table per storage layout (swz::kLayouts order), generated
/// from locate() itself (at bp 0 every in-page pixel is in page 0, so the
/// word is block*64 + unit word and fits 11 bits; the shift fits 5).
struct SwzTables {
    /// A psm stored with each layout.
    static constexpr u32 kReps[8] = {psm::CT32, psm::Z32, psm::CT16, psm::CT16S,
                                     psm::Z16,  psm::Z16S, psm::T8,  psm::T4};
    u16* lut[8]{};
    SwzTables() {
        for (unsigned i = 0; i < 8; ++i) {
            const swz::Layout& L = swz::kLayouts[i];
            const u32 pw = 1u << L.page_w_log, ph = 1u << L.page_h_log;
            lut[i] = new u16[pw * ph];
            for (u32 y = 0; y < ph; ++y)
                for (u32 x = 0; x < pw; ++x) {
                    const GsMemory::Loc l = GsMemory::locate(kReps[i], 0, 2, x, y);
                    lut[i][y * pw + x] = static_cast<u16>(l.word | (u32{l.shift} << 11));
                }
        }
    }
    ~SwzTables() {
        for (u16* t : lut) delete[] t;
    }
};

const SwzTables& swz_tables() {
    static const SwzTables t;
    return t;
}

}  // namespace

GsMemory::Swz GsMemory::swz(u32 p, u32 bp, u32 bw) {
    Swz s;
    const int li = swz::layout_index(p);
    if (li < 0) return s;
    const swz::Layout& L = swz::kLayouts[li];
    s.lut = swz_tables().lut[li];
    s.pw_log = L.page_w_log;
    s.ph_log = L.page_h_log;
    s.ppr = swz::pages_per_row(L.page_w_log, bw);  // as locate()
    s.base = bp * 64u;
    s.psm = p;
    s.cls = layout_class(p);
    // The table shift is the unit's; a field of a 32-bit unit adds its own.
    const swz::Field fd = swz::field_of(p);
    s.mask = fd.bits == 32 ? 0xFFFFFFFFu : (1u << fd.bits) - 1u;
    s.xshift = L.bits == 32 ? fd.shift : 0u;
    return s;
}

// --- transmission -------------------------------------------------------------------------

bool GsMemory::trx_begin(Trx& t, u32 dir, u64 bitbltbuf, u64 trxpos, u64 trxreg) {
    t = Trx{};
    if (dir > 1) return false;
    const u32 p = dir == 0 ? f::bitblt_dpsm(bitbltbuf) : f::bitblt_spsm(bitbltbuf);
    const u32 w = f::trxreg_rrw(trxreg), h = f::trxreg_rrh(trxreg);
    if (!psm::valid(p) || w == 0 || h == 0) return false;
    t.dir = dir;
    t.psm = p;
    if (dir == 0) {
        t.bp = f::bitblt_dbp(bitbltbuf);
        t.bw = f::bitblt_dbw(bitbltbuf);
        t.x0 = f::trxpos_dsax(trxpos);
        t.y0 = f::trxpos_dsay(trxpos);
    } else {
        t.bp = f::bitblt_sbp(bitbltbuf);
        t.bw = f::bitblt_sbw(bitbltbuf);
        t.x0 = f::trxpos_ssax(trxpos);
        t.y0 = f::trxpos_ssay(trxpos);
    }
    t.w = w;
    t.h = h;
    t.active = true;
    return true;
}

namespace {
/// Moves the cursor one pixel on; false once the region is complete.
bool trx_advance(GsMemory::Trx& t) {
    if (++t.x >= t.w) {
        t.x = 0;
        if (++t.y >= t.h) {
            t.active = false;
            return false;
        }
    }
    return true;
}
// ps2tek "GS Transfers": X and Y wrap at 2048 during a transfer.
u32 trx_px(const GsMemory::Trx& t) { return (t.x0 + t.x) % 2048u; }
u32 trx_py(const GsMemory::Trx& t) { return (t.y0 + t.y) % 2048u; }
}  // namespace

size_t GsMemory::trx_write(Trx& t, std::span<const u8> data, bool store) {
    if (!t.active || t.dir != 0 || !psm::valid(t.psm)) {
        t.active = false;
        return 0;
    }
    if (t.carry_n > sizeof t.carry) t.carry_n = 0;
    const u32 nb = stream_bytes(t.psm);
    const Swz sw = store ? swz(t.psm, t.bp, t.bw) : Swz{};  // only stores use it
    size_t i = 0;
    if (!store && nb != 0 && t.carry_n == 0 && t.active && data.size() >= nb) {
        // M12 S1: the cursor of a run of whole pixels in closed form - what
        // the per-pixel loop below leaves, including carry[] holding the
        // last pixel's bytes and x = 0, y = h, active = false at the end.
        const u64 left = static_cast<u64>(t.h - t.y) * t.w - t.x;
        const u64 p = std::min<u64>(data.size() / nb, left);
        const u64 at = static_cast<u64>(t.y) * t.w + t.x + p;
        t.y = static_cast<u32>(at / t.w);
        t.x = static_cast<u32>(at % t.w);
        if (p == left) t.active = false;
        i = static_cast<size_t>(p) * nb;
        for (u32 k = 0; k < nb; ++k) t.carry[k] = data[i - nb + k];
    }
    while (i < data.size() && t.active) {
        if (nb != 0 && t.carry_n == 0 && data.size() - i >= nb) {
            // A whole pixel in this chunk: assembled directly. The carry
            // bytes are still stored - they are part of the saved state.
            u32 v = 0;
            for (u32 k = 0; k < nb; ++k) {
                t.carry[k] = data[i + k];
                v |= static_cast<u32>(data[i + k]) << (8u * k);
            }
            i += nb;
            if (store) write(sw, trx_px(t), trx_py(t), v);
            trx_advance(t);
            continue;
        }
        const u8 b = data[i++];
        if (nb == 0) {
            // Two 4-bit pixels per byte, low nibble first.
            if (store) write(sw, trx_px(t), trx_py(t), b & 0xFu);
            if (!trx_advance(t)) break;
            if (store) write(sw, trx_px(t), trx_py(t), b >> 4);
            trx_advance(t);
            continue;
        }
        t.carry[t.carry_n++] = b;
        if (t.carry_n < nb) continue;
        u32 v = 0;
        for (u32 k = 0; k < nb; ++k) v |= static_cast<u32>(t.carry[k]) << (8u * k);
        t.carry_n = 0;
        if (store) write(sw, trx_px(t), trx_py(t), v);
        trx_advance(t);
    }
    return i;
}

size_t GsMemory::trx_read(Trx& t, std::span<u8> out) const {
    if (t.dir != 1 || !psm::valid(t.psm)) {
        t.active = false;
        return 0;
    }
    if (t.carry_n > sizeof t.carry) t.carry_n = 0;
    const u32 nb = stream_bytes(t.psm);
    const Swz sw = swz(t.psm, t.bp, t.bw);
    size_t o = 0;
    while (o < out.size()) {
        if (t.carry_n > 0) {
            out[o++] = t.carry[0];
            std::memmove(t.carry, t.carry + 1, sizeof t.carry - 1);
            --t.carry_n;
            continue;
        }
        if (!t.active) break;
        if (nb == 0) {
            u32 lo = read(sw, trx_px(t), trx_py(t)) & 0xFu;
            u32 hi = 0;
            if (trx_advance(t)) {
                hi = read(sw, trx_px(t), trx_py(t)) & 0xFu;
                trx_advance(t);
            }
            out[o++] = static_cast<u8>(lo | (hi << 4));
            continue;
        }
        const u32 v = read(sw, trx_px(t), trx_py(t));
        trx_advance(t);
        for (u32 k = 0; k < nb; ++k) t.carry[k] = static_cast<u8>(v >> (8u * k));
        t.carry_n = nb;
    }
    return o;
}

u64 GsMemory::trx_left(const Trx& t) {
    u64 n = t.carry_n;
    if (t.active && t.y < t.h) {
        const u64 px = static_cast<u64>(t.h - t.y) * t.w - t.x;
        const u32 nb = stream_bytes(t.psm);
        n += nb == 0 ? (px + 1) / 2 : px * nb;  // T4: two pixels per byte
    }
    return n;
}

void GsMemory::copy_local(u64 bitbltbuf, u64 trxpos, u64 trxreg) {
    const u32 sp = f::bitblt_spsm(bitbltbuf), dp = f::bitblt_dpsm(bitbltbuf);
    const u32 w = f::trxreg_rrw(trxreg), h = f::trxreg_rrh(trxreg);
    if (!psm::valid(sp) || !psm::valid(dp) || w == 0 || h == 0) return;
    const u32 sbp = f::bitblt_sbp(bitbltbuf), sbw = f::bitblt_sbw(bitbltbuf);
    const u32 dbp = f::bitblt_dbp(bitbltbuf), dbw = f::bitblt_dbw(bitbltbuf);
    const u32 sx = f::trxpos_ssax(trxpos), sy = f::trxpos_ssay(trxpos);
    const u32 dx = f::trxpos_dsax(trxpos), dy = f::trxpos_dsay(trxpos);
    const u32 dir = f::trxpos_dir(trxpos);
    const bool flip_y = dir == 1 || dir == 3, flip_x = dir == 2 || dir == 3;
    const Swz ss = swz(sp, sbp, sbw), ds = swz(dp, dbp, dbw);
    for (u32 j = 0; j < h; ++j) {
        const u32 y = flip_y ? h - 1u - j : j;
        for (u32 i = 0; i < w; ++i) {
            const u32 x = flip_x ? w - 1u - i : i;
            const u32 v = read(ss, (sx + x) % 2048u, (sy + y) % 2048u);
            write(ds, (dx + x) % 2048u, (dy + y) % 2048u, v);
        }
    }
}

// --- CLUT -------------------------------------------------------------------------------------

bool GsMemory::clut_maybe_load(u64 tex0, u64 texclut) {
    if (!clut_decide(tex0)) return false;
    clut_fill(tex0, texclut);
    return true;
}

bool GsMemory::clut_decide(u64 tex0) {
    const u32 tp = f::tex0_psm(tex0);
    const bool t8 = tp == psm::T8 || tp == psm::T8H;
    const bool t4 = tp == psm::T4 || tp == psm::T4HL || tp == psm::T4HH;
    if (!t8 && !t4) return false;
    const u32 cbp = f::tex0_cbp(tex0);
    bool load = false;
    switch (f::tex0_cld(tex0)) {
        case 1: load = true; break;
        case 2: load = true; cbp0_ = cbp; break;
        case 3: load = true; cbp1_ = cbp; break;
        case 4: load = cbp != cbp0_; cbp0_ = cbp; break;
        case 5: load = cbp != cbp1_; cbp1_ = cbp; break;
        default: break;  // 0 no load; 6/7 reserved, treated as 0 (TODO(verify))
    }
    if (load) bump_clut_gen();
    return load;
}

void GsMemory::set_clut(const u16* halfwords) {
    std::memcpy(clut_, halfwords, sizeof clut_);
    bump_clut_gen();
}

void GsMemory::clut_fill(u64 tex0, u64 texclut) {
    const u32 tp = f::tex0_psm(tex0);
    const bool t8 = tp == psm::T8 || tp == psm::T8H;
    const u32 cbp = f::tex0_cbp(tex0);
    const u32 cpsm = f::tex0_cpsm(tex0);
    const bool c16 = cpsm == psm::CT16 || cpsm == psm::CT16S;  // anything else: CT32 (TODO(verify))
    const u32 n = t8 ? 256u : 16u;

    if (f::tex0_csm(tex0) != 0) {
        // CSM2: a 1-line CT16 strip at (COU*16, COV) of a CBW-wide buffer.
        const u32 cbw = f::texclut_cbw(texclut);
        const u32 x0 = f::texclut_cou(texclut) * 16u, y0 = f::texclut_cov(texclut);
        const Swz sw = swz(psm::CT16, cbp, cbw);
        for (u32 i = 0; i < n; ++i) clut_[i] = static_cast<u16>(read(sw, x0 + i, y0));
        return;
    }

    // CSM1: a 16x16 (T8) or 8x2 (T4) image at CBP, buffer width 64.
    const u32 base = t8 ? 0u : f::tex0_csa(tex0) * 16u;
    const Swz sw = swz(c16 ? cpsm : psm::CT32, cbp, 1);
    for (u32 e = 0; e < n; ++e) {
        u32 x, y;
        if (t8) {
            const u32 p = swz::kClutCsm1T8[e];
            x = p & 15u;
            y = p >> 4;
        } else {
            const u32 p = swz::kClutCsm1T4[e];
            x = p & 7u;
            y = p >> 3;
        }
        if (c16) {
            clut_[(base + e) & 511u] = static_cast<u16>(read(sw, x, y));
        } else {
            const u32 v = read(sw, x, y);
            const u32 slot = (base + e) & 255u;
            clut_[slot] = static_cast<u16>(v);
            clut_[256u + slot] = static_cast<u16>(v >> 16);
        }
    }
}

u32 GsMemory::clut_entry(u32 cpsm, u32 csa, u32 index) const {
    const u32 e = csa * 16u + index;
    if (cpsm == psm::CT16 || cpsm == psm::CT16S) return clut_[e & 511u];
    const u32 slot = e & 255u;
    return static_cast<u32>(clut_[slot]) | (static_cast<u32>(clut_[256u + slot]) << 16);
}

// --- save state ----------------------------------------------------------------------------

void GsMemory::Trx::serialize(Stream& s) {
    if (!s.section_begin("GSTX", 1)) return;
    u8 a = active ? 1 : 0;
    s.value(a);
    s.value(dir);
    s.value(psm);
    s.value(bp);
    s.value(bw);
    s.value(x0);
    s.value(y0);
    s.value(w);
    s.value(h);
    s.value(x);
    s.value(y);
    s.bytes(carry, sizeof carry);
    s.value(carry_n);
    if (s.loading()) {
        active = a != 0;
        if (carry_n > sizeof carry) carry_n = 0;
        if (active && (w == 0 || h == 0 || dir > 1 || !psm::valid(psm))) s.fail("GSTX: invalid active transfer");
    }
    s.section_end();
}

void GsMemory::serialize(Stream& s) {
    // v2. cross_seen_ (64 pair bits) is saved folded to the v2 32-bit mask
    // (cross_fold), so the stream and every state hash stay as before.
    if (!s.section_begin("GSMM", 2)) return;
    s.blob(words_, kBytes);
    s.bytes(clut_, sizeof clut_);
    s.value(cbp0_);
    s.value(cbp1_);
    s.array(page_class_);
    s.value(cross_reads_);
    u32 seen_v2 = cross_fold(cross_seen_);
    s.value(seen_v2);
    if (s.loading()) {
        cross_seen_ = cross_unfold(seen_v2);
        bump_clut_gen();
    }
    s.section_end();
}

}  // namespace ps2::gs
