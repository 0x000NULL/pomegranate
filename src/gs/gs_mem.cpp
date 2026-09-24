// GS local memory (lane M): the per-format address swizzles, the BITBLT
// transfer packers and the CLUT buffer.
//
// Sources. ps2tek ("GS Transfers": BITBLTBUF/TRXPOS/TRXREG/TRXDIR, the
// 2048 wrap of transfer X/Y, HWREG/IMAGE packing; "GS Textures": TEX0/TEX2
// CLUT fields and CLD 0..5) for everything register-level. ps2tek has no
// section with the page/block/column arrangement tables and psdevwiki/
// ps2sdk do not carry them either, so the swizzle tables below are the
// documented GS local-memory organisation (512 pages of 32 blocks of 4
// columns) written down as bit-interleave formulas; every one of them is a
// TODO(verify) against hardware captures (DECISIONS.md).
//
// Addressing model (all formats):
//   page      = (y / page_h) * pages_per_row + x / page_w
//               pages_per_row = bw for 64-wide pages, bw / 2 for the
//               128-wide T8/T4 pages (bw == 1 -> 1 page; TODO(verify))
//   block     = (bp + page * 32 + block_table(bx, by)) mod 16384
//               (bx, by = block coordinates inside the page; a bp that is
//               not page aligned is simply added, TODO(verify))
//   word      = block * 64 + column * 16 + column_word
//   shift     = the pixel's position inside that word.
//
// Block tables (block number at block column bx, block row by):
//   CT32/CT24/T8 (8 x 4 blocks):   b = bx0 | by0<<1 | bx1<<2 | by1<<3 | bx2<<4
//        0  1  4  5 16 17 20 21
//        2  3  6  7 18 19 22 23
//        8  9 12 13 24 25 28 29
//       10 11 14 15 26 27 30 31
//   CT16/T4 (4 x 8 blocks):        b = by0 | bx0<<1 | by1<<2 | bx1<<3 | by2<<4
//        0  2  8 10 / 1  3  9 11 / 4  6 12 14 / 5  7 13 15 /
//       16 18 24 26 / 17 19 25 27 / 20 22 28 30 / 21 23 29 31
//   CT16S (4 x 8 blocks):          b = by0 | bx0<<1 | by2<<2 | by1<<3 | bx1<<4
//        0  2 16 18 / 1  3 17 19 / 8 10 24 26 / 9 11 25 27 /
//        4  6 20 22 / 5  7 21 23 / 12 14 28 30 / 13 15 29 31
//   Z32/Z24 = CT32 table XOR 24, Z16 = CT16 table XOR 24, Z16S = CT16S
//   table XOR 24 (the Z buffer formats start their page at the opposite
//   corner so colour and depth of the same pixel sit in different banks).
//
// Column arrangement (a block is 4 columns of 16 words; the CT32 column
// is 8 x 2 pixels):
//   ct32col(cx, cy) = cx0 | cy<<1 | cx1<<2 | cx2<<3
//        0  1  4  5  8  9 12 13
//        2  3  6  7 10 11 14 15
//   CT32 block 8x8:   column = y/2, word = ct32col(x, y%2), 32 bits.
//   CT16 block 16x8:  column = y/2, word = ct32col(x%8, y%2), halfword x/8
//                     (so a column row reads 0 2 8 10 .. 1 3 9 11 .. in
//                     halfword units).
//   T8 block 16x16:   column = y/4 (16 x 4 pixels), yy = y%4,
//                     s = (yy/2) XOR (column & 1),
//                     word = ct32col((x + 4s) % 8, yy%2),
//                     byte = 2*(x/8) + yy/2.
//   T4 block 32x16:   column = y/4 (32 x 4 pixels), same s and word,
//                     nibble = 2*(x/8) + yy/2.
//   (Even and odd T8/T4 columns swap which row pair is rotated by 4.)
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

namespace ps2::gs {

namespace {

constexpr u32 kBlockMask = 16383;  // 4 MB / 256 bytes - 1

constexpr u32 ct32col(u32 cx, u32 cy) {
    return (cx & 1u) | ((cy & 1u) << 1) | (((cx >> 1) & 3u) << 2);
}

constexpr u32 blk_ct32(u32 bx, u32 by) {
    return (bx & 1u) | ((by & 1u) << 1) | (((bx >> 1) & 1u) << 2) | (((by >> 1) & 1u) << 3) |
           (((bx >> 2) & 1u) << 4);
}
constexpr u32 blk_ct16(u32 bx, u32 by) {
    return (by & 1u) | ((bx & 1u) << 1) | (((by >> 1) & 1u) << 2) | (((bx >> 1) & 1u) << 3) |
           (((by >> 2) & 1u) << 4);
}
constexpr u32 blk_ct16s(u32 bx, u32 by) {
    return (by & 1u) | ((bx & 1u) << 1) | (((by >> 2) & 1u) << 2) | (((by >> 1) & 1u) << 3) |
           (((bx >> 1) & 1u) << 4);
}

enum class Kind { W32, W16, B8, N4 };

struct Fmt {
    u32 page_w, page_h;    // pixels
    u32 block_w, block_h;  // pixels
    Kind kind;
    u32 (*blk)(u32, u32);
    u32 blk_xor;
};

/// The layout a psm is stored with (T8H/T4HL/T4HH/CT24/Z24 use the 32-bit
/// layouts). False for an invalid psm.
bool fmt_of(u32 p, Fmt& f) {
    switch (p) {
        case psm::CT32: case psm::CT24: case psm::T8H: case psm::T4HL: case psm::T4HH:
            f = {64, 32, 8, 8, Kind::W32, blk_ct32, 0};
            return true;
        case psm::Z32: case psm::Z24:
            f = {64, 32, 8, 8, Kind::W32, blk_ct32, 24};
            return true;
        case psm::CT16:
            f = {64, 64, 16, 8, Kind::W16, blk_ct16, 0};
            return true;
        case psm::CT16S:
            f = {64, 64, 16, 8, Kind::W16, blk_ct16s, 0};
            return true;
        case psm::Z16:
            f = {64, 64, 16, 8, Kind::W16, blk_ct16, 24};
            return true;
        case psm::Z16S:
            f = {64, 64, 16, 8, Kind::W16, blk_ct16s, 24};
            return true;
        case psm::T8:
            f = {128, 64, 16, 16, Kind::B8, blk_ct32, 0};
            return true;
        case psm::T4:
            f = {128, 128, 32, 16, Kind::N4, blk_ct16, 0};
            return true;
        default:
            return false;
    }
}

u32 swap_bits34(u32 i) { return (i & ~0x18u) | ((i & 0x08u) << 1) | ((i & 0x10u) >> 1); }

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
    Fmt f{};
    if (!fmt_of(p, f)) return {};
    u32 ppr = bw;
    if (f.page_w == 128) ppr = bw == 1 ? 1u : bw / 2u;  // TODO(verify) odd TBW for T8/T4
    // 64-bit page arithmetic; only the low 9 bits of the page survive.
    const u64 page = static_cast<u64>(y / f.page_h) * ppr + (x / f.page_w);
    const u32 px = x % f.page_w, py = y % f.page_h;
    const u32 blk = f.blk(px / f.block_w, py / f.block_h) ^ f.blk_xor;
    const u32 block = static_cast<u32>((static_cast<u64>(bp) + (page & 511u) * 32u + blk) & kBlockMask);
    const u32 bx = px % f.block_w, by = py % f.block_h;

    Loc l{};
    switch (f.kind) {
        case Kind::W32:
            l.word = block * 64u + (by / 2u) * 16u + ct32col(bx, by & 1u);
            l.shift = 0;
            l.bits = 32;
            break;
        case Kind::W16:
            l.word = block * 64u + (by / 2u) * 16u + ct32col(bx & 7u, by & 1u);
            l.shift = static_cast<u8>((bx >> 3) * 16u);
            l.bits = 16;
            break;
        case Kind::B8:
        case Kind::N4: {
            const u32 col = by / 4u, yy = by & 3u;
            const u32 s = ((yy >> 1) ^ col) & 1u;
            l.word = block * 64u + col * 16u + ct32col(((bx & 7u) + 4u * s) & 7u, yy & 1u);
            const u32 sub = 2u * (bx >> 3) + (yy >> 1);
            if (f.kind == Kind::B8) {
                l.shift = static_cast<u8>(sub * 8u);
                l.bits = 8;
            } else {
                l.shift = static_cast<u8>(sub * 4u);
                l.bits = 4;
            }
            break;
        }
    }
    switch (p) {
        case psm::CT24: case psm::Z24: l.bits = 24; break;
        case psm::T8H: l.shift = 24; l.bits = 8; break;
        case psm::T4HL: l.shift = 24; l.bits = 4; break;
        case psm::T4HH: l.shift = 28; l.bits = 4; break;
        default: break;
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
unsigned cross_bit(u8 was, u8 now) { return (was - 1u) * 4u % 32u + (now - 1u) % 4u; }
}  // namespace

void GsMemory::log_cross(const CrossNote& c) {
    LOG(gs, "cross-format texture read: page %u last written as layout class %u, sampled as psm %02x (TODO(verify) swizzle, DECISIONS #47)",
        c.page, c.was, c.psm);
}

void GsMemory::note_cross(u32 page, u8 was, u8 now, u32 p) {
    ++cross_reads_;
    const u32 bit = 1u << cross_bit(was, now);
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
    if (log.seen & (1u << b)) return;
    log.seen |= 1u << b;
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
    Cand cand[32];
    unsigned nc = 0;
    for (unsigned b = 0; b < 32; ++b) {
        const CrossNote* best = nullptr;
        for (unsigned i = 0; i < n; ++i) {
            if (!(logs[i]->seen & (1u << b))) continue;
            if (!best || before(logs[i]->first[b], *best)) best = &logs[i]->first[b];
        }
        if (best && !(cross_seen_ & (1u << b))) cand[nc++] = Cand{b, *best};
    }
    std::sort(cand, cand + nc, [&](const Cand& a, const Cand& b) { return before(a.note, b.note); });
    for (unsigned i = 0; i < nc; ++i) {
        cross_seen_ |= 1u << cand[i].bit;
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

/// One in-page table per storage layout, generated from locate() itself (at
/// bp 0 every in-page pixel is in page 0, so the word is block*64 + column
/// word and fits 11 bits; the shift fits 5).
struct SwzTables {
    static constexpr u32 kLayouts[8] = {psm::CT32, psm::Z32, psm::CT16, psm::CT16S,
                                        psm::Z16,  psm::Z16S, psm::T8,  psm::T4};
    u16* lut[8]{};
    SwzTables() {
        for (unsigned i = 0; i < 8; ++i) {
            Fmt f{};
            fmt_of(kLayouts[i], f);
            lut[i] = new u16[f.page_w * f.page_h];
            for (u32 y = 0; y < f.page_h; ++y)
                for (u32 x = 0; x < f.page_w; ++x) {
                    const GsMemory::Loc l = GsMemory::locate(kLayouts[i], 0, 2, x, y);
                    lut[i][y * f.page_w + x] = static_cast<u16>(l.word | (u32{l.shift} << 11));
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

constexpr u32 log2_of(u32 v) { return v == 128 ? 7u : v == 64 ? 6u : 5u; }

}  // namespace

GsMemory::Swz GsMemory::swz(u32 p, u32 bp, u32 bw) {
    Swz s;
    Fmt f{};
    if (!fmt_of(p, f)) return s;
    unsigned t = 0;
    switch (p) {
        case psm::Z32: case psm::Z24: t = 1; break;
        case psm::CT16: t = 2; break;
        case psm::CT16S: t = 3; break;
        case psm::Z16: t = 4; break;
        case psm::Z16S: t = 5; break;
        case psm::T8: t = 6; break;
        case psm::T4: t = 7; break;
        default: t = 0; break;  // CT32 layout: CT32/CT24/T8H/T4HL/T4HH
    }
    s.lut = swz_tables().lut[t];
    s.pw_log = log2_of(f.page_w);
    s.ph_log = log2_of(f.page_h);
    s.ppr = f.page_w == 128 ? (bw == 1 ? 1u : bw / 2u) : bw;  // as locate()
    s.base = bp * 64u;
    s.psm = p;
    s.cls = layout_class(p);
    switch (p) {
        case psm::CT24: case psm::Z24: s.mask = 0xFFFFFFu; break;
        case psm::T8H: s.mask = 0xFFu; s.xshift = 24; break;
        case psm::T4HL: s.mask = 0xFu; s.xshift = 24; break;
        case psm::T4HH: s.mask = 0xFu; s.xshift = 28; break;
        default: {
            const unsigned b = psm::bpp(p);
            s.mask = b == 32 ? 0xFFFFFFFFu : (1u << b) - 1u;
            break;
        }
    }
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
    if (!load) return false;
    bump_clut_gen();

    const u32 cpsm = f::tex0_cpsm(tex0);
    const bool c16 = cpsm == psm::CT16 || cpsm == psm::CT16S;  // anything else: CT32 (TODO(verify))
    const u32 n = t8 ? 256u : 16u;

    if (f::tex0_csm(tex0) != 0) {
        // CSM2: a 1-line CT16 strip at (COU*16, COV) of a CBW-wide buffer.
        const u32 cbw = f::texclut_cbw(texclut);
        const u32 x0 = f::texclut_cou(texclut) * 16u, y0 = f::texclut_cov(texclut);
        const Swz sw = swz(psm::CT16, cbp, cbw);
        for (u32 i = 0; i < n; ++i) clut_[i] = static_cast<u16>(read(sw, x0 + i, y0));
        return true;
    }

    // CSM1: a 16x16 (T8) or 8x2 (T4) image at CBP, buffer width 64.
    const u32 base = t8 ? 0u : f::tex0_csa(tex0) * 16u;
    const Swz sw = swz(c16 ? cpsm : psm::CT32, cbp, 1);
    for (u32 e = 0; e < n; ++e) {
        u32 x, y;
        if (t8) {
            const u32 p = swap_bits34(e);
            x = p & 15u;
            y = p >> 4;
        } else {
            x = e & 7u;
            y = e >> 3;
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
    return true;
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
    }
    s.section_end();
}

void GsMemory::serialize(Stream& s) {
    if (!s.section_begin("GSMM", 2)) return;
    s.blob(words_, kBytes);
    s.bytes(clut_, sizeof clut_);
    s.value(cbp0_);
    s.value(cbp1_);
    s.array(page_class_);
    s.value(cross_reads_);
    s.value(cross_seen_);
    if (s.loading()) bump_clut_gen();
    s.section_end();
}

}  // namespace ps2::gs
