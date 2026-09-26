// Cross-format tests for GS local memory (M8, DECISIONS #47): data written
// in one pixel format and read back in another.
//
// Two kinds of oracle, neither of which calls GsMemory::locate() / swz():
//  - ref(): an address function written here directly from the data tables
//    in gs/gs_swizzle_tables.h (its own page arithmetic, divisions instead of
//    shifts, its own psm switch), so every (write format, read format) pair
//    is checked against the tables through the real transfer paths.
//  - known-answer relations restated from the homebrew sources the tables
//    cite (librw's RenderWare swizzle, OpenKh's KH2 IMGD decode). These do
//    not use the tables at all: they are the evidence, as tests.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <algorithm>
#include <span>
#include <vector>

#include "common/savestate.h"
#include "gs/gs_mem.h"
#include "gs/gs_swizzle_tables.h"

using namespace ps2;
using namespace ps2::gs;

namespace {

constexpr u32 kAll[] = {psm::CT32, psm::CT24, psm::CT16, psm::CT16S, psm::T8,  psm::T4,  psm::T8H,
                        psm::T4HL, psm::T4HH, psm::Z32,  psm::Z24,   psm::Z16, psm::Z16S};

// --- the reference address function -------------------------------------------------

struct Geo {
    u32 page_w, page_h, block_w, block_h;
    const u8* block;   // [page_h / block_h][page_w / block_w]
    const u16* pixel;  // [block_h][block_w]
    u32 unit_bits;     // width the pixel table counts in
    u32 shift, bits;   // the value's field inside the unit
};
Geo geo(u32 p) {
    switch (p) {
        case psm::CT32: return {64, 32, 8, 8, &swz::kBlockCT32[0][0], &swz::kPixel32[0][0], 32, 0, 32};
        case psm::CT24: return {64, 32, 8, 8, &swz::kBlockCT32[0][0], &swz::kPixel32[0][0], 32, 0, 24};
        case psm::T8H: return {64, 32, 8, 8, &swz::kBlockCT32[0][0], &swz::kPixel32[0][0], 32, 24, 8};
        case psm::T4HL: return {64, 32, 8, 8, &swz::kBlockCT32[0][0], &swz::kPixel32[0][0], 32, 24, 4};
        case psm::T4HH: return {64, 32, 8, 8, &swz::kBlockCT32[0][0], &swz::kPixel32[0][0], 32, 28, 4};
        case psm::Z32: return {64, 32, 8, 8, &swz::kBlockZ32[0][0], &swz::kPixel32[0][0], 32, 0, 32};
        case psm::Z24: return {64, 32, 8, 8, &swz::kBlockZ32[0][0], &swz::kPixel32[0][0], 32, 0, 24};
        case psm::CT16: return {64, 64, 16, 8, &swz::kBlockCT16[0][0], &swz::kPixel16[0][0], 16, 0, 16};
        case psm::CT16S: return {64, 64, 16, 8, &swz::kBlockCT16S[0][0], &swz::kPixel16[0][0], 16, 0, 16};
        case psm::Z16: return {64, 64, 16, 8, &swz::kBlockZ16[0][0], &swz::kPixel16[0][0], 16, 0, 16};
        case psm::Z16S: return {64, 64, 16, 8, &swz::kBlockZ16S[0][0], &swz::kPixel16[0][0], 16, 0, 16};
        case psm::T8: return {128, 64, 16, 16, &swz::kBlockT8[0][0], &swz::kPixel8[0][0], 8, 0, 8};
        case psm::T4: return {128, 128, 32, 16, &swz::kBlockT4[0][0], &swz::kPixel4[0][0], 4, 0, 4};
        default: return {};
    }
}

struct Ref {
    u32 word, shift, bits;
};
/// Pixel (x, y) of a (p, bp, bw) buffer, x/y small (no wrap handling needed).
Ref ref(u32 p, u32 bp, u32 bw, u32 x, u32 y) {
    const Geo g = geo(p);
    const u32 ppr = g.page_w == 128 ? (bw == 1 ? 1u : bw / 2u) : bw;  // the documented rule
    const u32 page = (y / g.page_h) * ppr + x / g.page_w;
    const u32 xp = x % g.page_w, yp = y % g.page_h;
    const u32 blk = g.block[(yp / g.block_h) * (g.page_w / g.block_w) + xp / g.block_w];
    const u32 block = (bp + page * 32u + blk) % 16384u;
    const u32 unit = g.pixel[(yp % g.block_h) * g.block_w + xp % g.block_w];
    const u32 per_word = 32u / g.unit_bits;
    return {block * 64u + unit / per_word, (unit % per_word) * g.unit_bits + g.shift, g.bits};
}
u32 mask_of(u32 bits) { return bits == 32 ? 0xFFFFFFFFu : (1u << bits) - 1u; }
void ref_put(std::vector<u32>& raw, Ref r, u32 v) {
    const u32 m = mask_of(r.bits) << r.shift;
    raw[r.word] = (raw[r.word] & ~m) | ((v << r.shift) & m);
}
u32 ref_get(const std::vector<u32>& raw, Ref r) { return (raw[r.word] >> r.shift) & mask_of(r.bits); }

// --- register helpers (as gs_mem_test.cpp) -----------------------------------------

u64 bitblt(u32 sbp, u32 sbw, u32 spsm, u32 dbp, u32 dbw, u32 dpsm) {
    return u64{sbp} | (u64{sbw} << 16) | (u64{spsm} << 24) | (u64{dbp} << 32) | (u64{dbw} << 48) |
           (u64{dpsm} << 56);
}
u64 trxpos(u32 sx, u32 sy, u32 dx, u32 dy) { return u64{sx} | (u64{sy} << 16) | (u64{dx} << 32) | (u64{dy} << 48); }
u64 trxreg(u32 w, u32 h) { return u64{w} | (u64{h} << 32); }
u64 tex0(u32 tpsm, u32 cbp, u32 cpsm, u32 csm, u32 csa, u32 cld) {
    return (u64{tpsm} << 20) | (u64{cbp} << 37) | (u64{cpsm} << 51) | (u64{csm} << 55) | (u64{csa} << 56) |
           (u64{cld} << 61);
}

struct Rng {
    u32 s;
    u32 next() {
        s = s * 1664525u + 1013904223u;
        return s ^ (s >> 13);
    }
};

/// A host<->local transfer stream: pixels row-major, little-endian, 3 bytes
/// for the 24-bit formats, two 4-bit pixels per byte (low nibble first).
std::vector<u8> pack(u32 p, const std::vector<u32>& px) {
    const unsigned b = psm::bpp(p);
    std::vector<u8> out;
    if (b == 4) {
        for (size_t i = 0; i < px.size(); i += 2)
            out.push_back(static_cast<u8>((px[i] & 15u) | ((i + 1 < px.size() ? px[i + 1] & 15u : 0u) << 4)));
        return out;
    }
    for (u32 v : px)
        for (unsigned k = 0; k < b / 8u; ++k) out.push_back(static_cast<u8>(v >> (8u * k)));
    return out;
}

void upload(GsMemory& m, u32 p, u32 bp, u32 bw, u32 w, u32 h, const std::vector<u32>& px) {
    GsMemory::Trx t;
    REQUIRE(GsMemory::trx_begin(t, 0, bitblt(0, 0, 0, bp, bw, p), trxpos(0, 0, 0, 0), trxreg(w, h)));
    const std::vector<u8> s = pack(p, px);
    CHECK(m.trx_write(t, s) == s.size());
    CHECK_FALSE(t.active);
}
std::vector<u8> download(GsMemory& m, u32 p, u32 bp, u32 bw, u32 w, u32 h) {
    GsMemory::Trx t;
    REQUIRE(GsMemory::trx_begin(t, 1, bitblt(bp, bw, p, 0, 0, 0), trxpos(0, 0, 0, 0), trxreg(w, h)));
    std::vector<u8> out((size_t{w} * h * psm::bpp(p) + 7u) / 8u);
    CHECK(m.trx_read(t, out) == out.size());
    return out;
}

/// Height of the region that exactly covers 4 pages at buffer width 2 (128
/// pixels wide) in format p.
u32 four_page_h(u32 p) {
    const Geo g = geo(p);
    return g.page_h * 4u * g.page_w / 128u;
}

}  // namespace

TEST_CASE("GS mem xformat: every format written by a transfer, read back in every format") {
    const u32 bp = 64, bw = 2;  // pages 2..5
    for (u32 a : kAll) {
        GsMemory m;
        std::vector<u32> raw(GsMemory::kWords, 0);
        // Bits the write format does not own start as a known pattern, so
        // the partial formats (CT24, T8H, T4HL, T4HH, Z24) are seen keeping them.
        for (u32 i = bp * 64u; i < (bp + 128u) * 64u; ++i) raw[i] = m.words()[i] = i * 0x9E3779B9u;
        const u32 h = four_page_h(a);
        Rng r{a * 977u + 1u};
        std::vector<u32> px(128u * h);
        for (u32 y = 0; y < h; ++y)
            for (u32 x = 0; x < 128; ++x) {
                const Ref rf = ref(a, bp, bw, x, y);
                px[y * 128u + x] = r.next() & mask_of(rf.bits);
                ref_put(raw, rf, px[y * 128u + x]);
            }
        upload(m, a, bp, bw, 128, h, px);
        CAPTURE(a);
        CHECK(std::equal(raw.begin(), raw.end(), m.words()));
        for (u32 b : kAll) {
            CAPTURE(b);
            const u32 hb = four_page_h(b);
            std::vector<u32> want(128u * hb);
            bool ok = true;
            for (u32 y = 0; y < hb; ++y)
                for (u32 x = 0; x < 128; ++x) {
                    want[y * 128u + x] = ref_get(raw, ref(b, bp, bw, x, y));
                    ok = ok && m.read(b, bp, bw, x, y) == want[y * 128u + x];
                }
            CHECK(ok);
            CHECK(download(m, b, bp, bw, 128, hb) == pack(b, want));
        }
    }
}

TEST_CASE("GS mem xformat: odd widths and a non-page-aligned base follow the documented rules") {
    // TODO(verify) rules (gs_swizzle_tables.h): T8/T4 pages per row = bw / 2
    // (bw 1 -> 1) and bp added to the block number. Pinned here so a change
    // is deliberate.
    for (u32 bw : {1u, 3u}) {
        for (u32 bp : {32u, 37u}) {
            for (u32 a : {psm::CT32, psm::T8, psm::T4, psm::CT16}) {
                GsMemory m;
                std::vector<u32> raw(GsMemory::kWords, 0);
                const u32 w = 192, h = 96;
                Rng r{bw * 31u + bp + a};
                std::vector<u32> px(w * h);
                for (u32 y = 0; y < h; ++y)
                    for (u32 x = 0; x < w; ++x) {
                        const Ref rf = ref(a, bp, bw, x, y);
                        px[y * w + x] = r.next() & mask_of(rf.bits);
                    }
                // Later pixels overwrite earlier ones where a narrow width
                // folds rows together, exactly as in the transfer.
                for (u32 y = 0; y < h; ++y)
                    for (u32 x = 0; x < w; ++x) ref_put(raw, ref(a, bp, bw, x, y), px[y * w + x]);
                upload(m, a, bp, bw, w, h, px);
                CAPTURE(bw);
                CAPTURE(bp);
                CAPTURE(a);
                CHECK(std::equal(raw.begin(), raw.end(), m.words()));
                for (u32 b : {psm::CT32, psm::T8, psm::T4, psm::Z16S}) {
                    bool ok = true;
                    for (u32 y = 0; y < h; ++y)
                        for (u32 x = 0; x < w; ++x)
                            ok = ok && m.read(b, bp, bw, x, y) == ref_get(raw, ref(b, bp, bw, x, y));
                    CAPTURE(b);
                    CHECK(ok);
                }
            }
        }
    }
}

// --- the evidence, restated without the tables -------------------------------------

namespace {
u32 bit(u32 v, unsigned n) { return (v >> n) & 1u; }
/// Drops bit n of v (the bits above move down one).
u32 drop_bit(u32 v, unsigned n) { return (v & ((1u << n) - 1u)) | ((v >> (n + 1u)) << n); }
}  // namespace

TEST_CASE("GS mem xformat: T8 uploaded as PSMCT32 at half size (RenderWare SWIZZLED8, KH2 IMGD)") {
    // librw ps2raster.cpp swizzle() / OpenKh Decode8(Encode32()): T8 texel
    // (x, y) of a W-wide texture (TBW W/64) is byte n = y1 | x3 << 1 of pixel
    // (cx, cy) of a (W/2)-wide PSMCT32 image (BW W/128) at the same base,
    // where x' = x ^ ((y1 ^ y2) << 2), cx = x' without bit 3, cy = y without bit 1.
    for (u32 W : {128u, 256u}) {
        const u32 H = 128, bp = 96;
        GsMemory m;
        std::vector<u32> img32((W / 2u) * (H / 2u), 0);
        auto texel = [](u32 x, u32 y) { return (x * 7u + y * 13u + (x >> 4) * (y >> 3)) & 0xFFu; };
        for (u32 y = 0; y < H; ++y)
            for (u32 x = 0; x < W; ++x) {
                const u32 xs = x ^ ((bit(y, 1) ^ bit(y, 2)) << 2);
                const u32 cx = drop_bit(xs, 3), cy = drop_bit(y, 1);
                const u32 n = bit(y, 1) | (bit(x, 3) << 1);
                img32[cy * (W / 2u) + cx] |= texel(x, y) << (8u * n);
            }
        upload(m, psm::CT32, bp, W / 128u, W / 2u, H / 2u, img32);
        bool ok = true;
        for (u32 y = 0; y < H; ++y)
            for (u32 x = 0; x < W; ++x) ok = ok && m.read(psm::T8, bp, W / 64u, x, y) == texel(x, y);
        CAPTURE(W);
        CHECK(ok);
    }
}

TEST_CASE("GS mem xformat: T4 uploaded as PSMCT16 at half size (RenderWare SWIZZLED4)") {
    // librw swizzle() in nibbles: T4 texel (x, y) is nibble n = y1 | x3 << 1
    // of pixel (cx, cy) of a (W/2)-wide PSMCT16 image, cx / cy as for T8.
    const u32 W = 256, H = 256, bp = 128;
    GsMemory m;
    std::vector<u32> img16((W / 2u) * (H / 2u), 0);
    auto texel = [](u32 x, u32 y) { return (x * 5u + y * 3u + (x >> 5)) & 0xFu; };
    for (u32 y = 0; y < H; ++y)
        for (u32 x = 0; x < W; ++x) {
            const u32 xs = x ^ ((bit(y, 1) ^ bit(y, 2)) << 2);
            const u32 cx = drop_bit(xs, 3), cy = drop_bit(y, 1);
            const u32 n = bit(y, 1) | (bit(x, 3) << 1);
            img16[cy * (W / 2u) + cx] |= texel(x, y) << (4u * n);
        }
    upload(m, psm::CT16, bp, W / 128u, W / 2u, H / 2u, img16);
    bool ok = true;
    for (u32 y = 0; y < H; ++y)
        for (u32 x = 0; x < W; ++x) ok = ok && m.read(psm::T4, bp, W / 64u, x, y) == texel(x, y);
    CHECK(ok);
}

TEST_CASE("GS mem xformat: T4 uploaded as PSMCT32 (KH2 IMGD)") {
    // OpenKh Decode4(Encode32(data, W/128, H/128)): a W x H T4 texture is a
    // (W/2) x (H/4) PSMCT32 image. The same relation in closed form (equal to
    // OpenKh's tables at every pixel of a page): with x' as above,
    //   cx = (x / 128) * 64 + ((y / 16) % 8) * 8 + x' % 8
    //   cy = (y / 128) * 32 + ((x / 32) % 4) * 8 + y0 + ((y / 4) % 4) * 2
    //   nibble = y1 | x3 << 1 | x4 << 2 of the 32-bit word.
    const u32 W = 256, H = 256, bp = 256;
    GsMemory m;
    std::vector<u32> img32((W / 2u) * (H / 4u), 0);
    auto texel = [](u32 x, u32 y) { return (x * 11u + y * 7u + (y >> 4)) & 0xFu; };
    for (u32 y = 0; y < H; ++y)
        for (u32 x = 0; x < W; ++x) {
            const u32 xs = x ^ ((bit(y, 1) ^ bit(y, 2)) << 2);
            const u32 cx = (x / 128u) * 64u + ((y / 16u) % 8u) * 8u + xs % 8u;
            const u32 cy = (y / 128u) * 32u + ((x / 32u) % 4u) * 8u + bit(y, 0) + ((y / 4u) % 4u) * 2u;
            const u32 n = bit(y, 1) | (bit(x, 3) << 1) | (bit(x, 4) << 2);
            img32[cy * (W / 2u) + cx] |= texel(x, y) << (4u * n);
        }
    upload(m, psm::CT32, bp, W / 128u, W / 2u, H / 4u, img32);
    bool ok = true;
    for (u32 y = 0; y < H; ++y)
        for (u32 x = 0; x < W; ++x) ok = ok && m.read(psm::T4, bp, W / 64u, x, y) == texel(x, y);
    CHECK(ok);
}

TEST_CASE("GS mem xformat: PSMCT16 against PSMCT32 (derived from the two T4 relations)") {
    // The T4-as-CT16 (librw) and T4-as-CT32 (OpenKh) relations together fix
    // CT16 against CT32: CT16 pixel (x, y) is halfword x3 of CT32 pixel
    //   cx = ((y / 8) % 8) * 8 + x % 8,  cy = (y / 64) * 32 + ((x / 16) % 4) * 8 + y % 8
    // (one page per 64 pixels of width in both formats).
    const u32 bp = 32, bw = 1;
    GsMemory m;
    for (u32 y = 0; y < 128; ++y)
        for (u32 x = 0; x < 64; ++x) m.write(psm::CT16, bp, bw, x, y, (x * 131u + y * 7u) & 0xFFFFu);
    bool ok = true;
    for (u32 y = 0; y < 128; ++y)
        for (u32 x = 0; x < 64; ++x) {
            const u32 cx = ((y / 8u) % 8u) * 8u + x % 8u;
            const u32 cy = (y / 64u) * 32u + ((x / 16u) % 4u) * 8u + y % 8u;
            const u32 v = (m.read(psm::CT32, bp, bw, cx, cy) >> (16u * bit(x, 3))) & 0xFFFFu;
            ok = ok && v == ((x * 131u + y * 7u) & 0xFFFFu);
        }
    CHECK(ok);
}

TEST_CASE("GS mem xformat: PSMZ32 is PSMCT32 with the page's quadrants swapped (librw blockmap_PSMZ32)") {
    // blockmap_PSMZ32 = blockmap_PSMCT32 with block bits 3 and 4 inverted, i.e.
    // Z32 pixel (x, y) is CT32 pixel ((x + 32) % 64, (y + 16) % 32) of the page.
    // (KH2 samples a Z32 buffer as T8H: its top byte through the CT32 layout.)
    GsMemory m;
    auto v = [](u32 x, u32 y) { return (y * 1000u + x) | (((x * 3u) ^ y) << 24); };
    for (u32 y = 0; y < 64; ++y)
        for (u32 x = 0; x < 128; ++x) m.write(psm::Z32, 0, 2, x, y, v(x, y));
    bool ok = true;
    for (u32 y = 0; y < 64; ++y)
        for (u32 x = 0; x < 128; ++x) {
            const u32 cx = (x / 64u) * 64u + (x % 64u + 32u) % 64u, cy = (y / 32u) * 32u + (y % 32u + 16u) % 32u;
            ok = ok && m.read(psm::CT32, 0, 2, cx, cy) == v(x, y);
            ok = ok && m.read(psm::T8H, 0, 2, cx, cy) == (v(x, y) >> 24);
        }
    CHECK(ok);
}

// --- local->local, CLUT, high-bit formats -------------------------------------------

TEST_CASE("GS mem xformat: copy_local across formats copies raw values of the destination width") {
    // TODO(verify) (DECISIONS #47): the value read in the source format is
    // written in the destination format, truncated to its width.
    const u32 pairs[][2] = {{psm::CT32, psm::CT16}, {psm::CT16, psm::CT32}, {psm::T8, psm::CT32},
                            {psm::CT32, psm::T4},   {psm::Z32, psm::CT24},  {psm::CT16S, psm::Z16},
                            {psm::T4, psm::T8H},    {psm::CT24, psm::T4HH}};
    for (const auto& pr : pairs) {
        const u32 sp = pr[0], dp = pr[1], sbp = 0, dbp = 320, bw = 2, w = 40, h = 24;
        GsMemory m;
        std::vector<u32> raw(GsMemory::kWords, 0);
        Rng r{sp * 64u + dp};
        for (u32 i = 0; i < GsMemory::kWords; ++i) raw[i] = m.words()[i] = r.next();
        m.copy_local(bitblt(sbp, bw, sp, dbp, bw, dp), trxpos(3, 5, 7, 2), trxreg(w, h));
        for (u32 y = 0; y < h; ++y)
            for (u32 x = 0; x < w; ++x)
                ref_put(raw, ref(dp, dbp, bw, 7 + x, 2 + y), ref_get(raw, ref(sp, sbp, bw, 3 + x, 5 + y)));
        CAPTURE(sp);
        CAPTURE(dp);
        CHECK(std::equal(raw.begin(), raw.end(), m.words()));
    }
}

namespace {
/// CSM1 T8 entry -> position in the 16x16 CLUT image: bits 3 and 4 swapped
/// (gsKit clutcsm.c / gsToolkit.c, "(i & 0x18) == 8" swaps i and i + 8).
u32 csm1_pos(u32 e) { return (e & ~0x18u) | (bit(e, 3) << 4) | (bit(e, 4) << 3); }
}  // namespace

TEST_CASE("GS mem xformat: CSM1 CLUT from a PSMCT32 transfer and from a PSMT8 transfer") {
    const u32 cbp = 512;
    // (a) The usual path: a 16x16 PSMCT32 image, TBW 1, row-major colours.
    {
        GsMemory m;
        std::vector<u32> img(256);
        for (u32 p = 0; p < 256; ++p) img[p] = 0x80000000u | (p * 0x010203u);
        upload(m, psm::CT32, cbp, 1, 16, 16, img);
        CHECK(m.clut_maybe_load(tex0(psm::T8, cbp, psm::CT32, 0, 0, 1), 0));
        bool ok = true;
        for (u32 e = 0; e < 256; ++e) ok = ok && m.clut_entry(psm::CT32, 0, e) == img[csm1_pos(e)];
        CHECK(ok);
    }
    // (b) The same 1 KB of memory written as PSMT8 (a CLUT uploaded through
    // a byte transfer, as a CT32 read of the T8 layout): each entry is the
    // CT32 word at its CSM1 position, assembled from four T8 texels.
    {
        GsMemory m;
        std::vector<u32> raw(GsMemory::kWords, 0);
        std::vector<u32> img8(32u * 32u);
        for (u32 y = 0; y < 32; ++y)
            for (u32 x = 0; x < 32; ++x) {
                img8[y * 32u + x] = (x * 37u + y * 11u) & 0xFFu;
                ref_put(raw, ref(psm::T8, cbp, 2, x, y), img8[y * 32u + x]);
            }
        upload(m, psm::T8, cbp, 2, 32, 32, img8);
        CHECK(m.clut_maybe_load(tex0(psm::T8, cbp, psm::CT32, 0, 0, 1), 0));
        bool ok = true;
        for (u32 e = 0; e < 256; ++e) {
            const u32 p = csm1_pos(e);
            ok = ok && m.clut_entry(psm::CT32, 0, e) == ref_get(raw, ref(psm::CT32, cbp, 1, p % 16u, p / 16u));
        }
        CHECK(ok);
    }
    // (c) T4 CSM1 from a CT16 transfer: 8x2, no swap.
    {
        GsMemory m;
        std::vector<u32> img(16);
        for (u32 p = 0; p < 16; ++p) img[p] = 0x8000u | (p * 0x421u);
        upload(m, psm::CT16, cbp, 1, 8, 2, img);
        CHECK(m.clut_maybe_load(tex0(psm::T4, cbp, psm::CT16, 0, 0, 1), 0));
        for (u32 e = 0; e < 16; ++e) CHECK(m.clut_entry(psm::CT16, 0, e) == img[e]);
    }
}

TEST_CASE("GS mem xformat: every (written, sampled) layout pair is logged on its own") {
    // One page per ordered pair of the 8 storage layouts (56 pairs): written
    // in A, sampled in B. Each pair must count and log once, with no two
    // pairs sharing a note (the 32-bit mask before GSMM v3 aliased them).
    constexpr u32 kRep[] = {psm::CT32, psm::CT16, psm::CT16S, psm::T8, psm::T4, psm::Z32, psm::Z16, psm::Z16S};
    GsMemory m;
    GsMemory::CrossLog log;
    u32 want_psm[GsMemory::kCrossPairs]{};
    u32 page = 0;
    for (u32 a : kRep)
        for (u32 b : kRep) {
            if (a == b) continue;
            m.write(a, page * 32u, 1, 0, 0, 1);
            const GsMemory::Swz s = GsMemory::swz(b, page * 32u, 1);
            m.read_tex(s, s.at(0, 0), &log);
            want_psm[page++] = b;
        }
    REQUIRE(page == 56);
    std::vector<GsMemory::CrossNote> out;
    GsMemory::CrossLog* logs[] = {&log};
    m.merge_cross(logs, 1, &out);
    CHECK(m.cross_format_reads() == 56);
    REQUIRE(out.size() == 56);
    bool ok = true;
    for (size_t i = 0; i < out.size(); ++i) {
        ok = ok && out[i].page == i && out[i].psm == want_psm[i];  // drawing order = page order
        for (size_t j = 0; j < i; ++j) ok = ok && !(out[j].was == out[i].was && out[j].psm == out[i].psm);
    }
    CHECK(ok);
    // The same reads again count but log nothing new.
    for (u32 p = 0; p < 56; ++p) {
        const GsMemory::Swz s = GsMemory::swz(want_psm[p], p * 32u, 1);
        m.read_tex(s, s.at(0, 0), &log);
    }
    out.clear();
    m.merge_cross(logs, 1, &out);
    CHECK(m.cross_format_reads() == 112);
    CHECK(out.empty());
}

TEST_CASE("GS mem xformat: the pair mask saves as the v2 32-bit mask and loads conservatively") {
    // Saved bit of (was, now) = (was - 1) * 4 % 32 + (now - 1) % 4 (GSMM v2):
    // CT32 -> T8 (classes 1 -> 4) shares its saved bit with CT32 -> Z16S
    // (1 -> 8), but not with CT32 -> CT16 (1 -> 2).
    auto note = [](GsMemory& m, u32 a, u32 b, u32 page) {
        m.write(a, page * 32u, 1, 0, 0, 1);
        const GsMemory::Swz s = GsMemory::swz(b, page * 32u, 1);
        GsMemory::CrossLog log;
        m.read_tex(s, s.at(0, 0), &log);
        GsMemory::CrossLog* logs[] = {&log};
        std::vector<GsMemory::CrossNote> out;
        m.merge_cross(logs, 1, &out);
        return out.size();
    };
    GsMemory a;
    CHECK(note(a, psm::CT32, psm::T8, 0) == 1);
    MemoryStream save;
    a.serialize(save);
    GsMemory b;
    MemoryStream load(save.data());
    b.serialize(load);
    CHECK(load.ok());
    CHECK(b.cross_format_reads() == 1);
    CHECK(note(b, psm::CT32, psm::T8, 1) == 0);    // logged before the save
    CHECK(note(b, psm::CT32, psm::Z16S, 2) == 0);  // same saved bit: not re-logged
    CHECK(note(b, psm::CT32, psm::CT16, 3) == 1);  // a different saved bit
    CHECK(note(a, psm::CT32, psm::Z16S, 2) == 1);  // in memory the pairs stay distinct
}

TEST_CASE("GS mem xformat: the high-bit formats compose inside the CT32 word") {
    const u32 bp = 160, bw = 2;
    GsMemory m;
    std::vector<u32> raw(GsMemory::kWords, 0);
    Rng r{99};
    // CT24 colour, then T4HL and T4HH indices over it, then T8H over half.
    for (u32 p : {psm::CT24, psm::T4HL, psm::T4HH, psm::T8H}) {
        const u32 h = p == psm::T8H ? 32u : 64u;
        std::vector<u32> px(128u * h);
        for (u32 y = 0; y < h; ++y)
            for (u32 x = 0; x < 128; ++x) {
                const Ref rf = ref(p, bp, bw, x, y);
                px[y * 128u + x] = r.next() & mask_of(rf.bits);
                ref_put(raw, rf, px[y * 128u + x]);
            }
        upload(m, p, bp, bw, 128, h, px);
    }
    CHECK(std::equal(raw.begin(), raw.end(), m.words()));
    bool ok = true;
    for (u32 y = 0; y < 64; ++y)
        for (u32 x = 0; x < 128; ++x) {
            const u32 w = m.read(psm::CT32, bp, bw, x, y);
            ok = ok && m.read(psm::CT24, bp, bw, x, y) == (w & 0xFFFFFFu);
            ok = ok && m.read(psm::T8H, bp, bw, x, y) == (w >> 24);
            ok = ok && m.read(psm::T4HL, bp, bw, x, y) == ((w >> 24) & 15u);
            ok = ok && m.read(psm::T4HH, bp, bw, x, y) == (w >> 28);
        }
    CHECK(ok);
}
