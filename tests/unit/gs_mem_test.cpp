#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <algorithm>
#include <span>
#include <vector>

#include "gs/gs_mem.h"
#include "gs/gs_swizzle_tables.h"

using namespace ps2;
using namespace ps2::gs;

namespace {

constexpr u32 kAll[] = {psm::CT32, psm::CT24, psm::CT16, psm::CT16S, psm::T8,  psm::T4,  psm::T8H,
                        psm::T4HL, psm::T4HH, psm::Z32,  psm::Z24,   psm::Z16, psm::Z16S};
/// The formats that own the whole word (or a disjoint part of it) in their
/// own layout - T8H/T4HL/T4HH/CT24/Z24 are covered by the aliasing tests.
constexpr u32 kFull[] = {psm::CT32, psm::CT16, psm::CT16S, psm::T8, psm::T4,
                         psm::Z32,  psm::Z16,  psm::Z16S};

u32 page_w(u32 p) { return (p == psm::T8 || p == psm::T4) ? 128u : 64u; }
u32 page_h(u32 p) {
    switch (p) {
        case psm::CT16: case psm::CT16S: case psm::Z16: case psm::Z16S: case psm::T8: return 64;
        case psm::T4: return 128;
        default: return 32;
    }
}
u32 mask_of(u32 p) {
    const unsigned b = psm::bpp(p);
    return b >= 32 ? 0xFFFFFFFFu : ((1u << b) - 1u);
}

struct Rng {
    u32 s;
    u32 next() {
        s = s * 1664525u + 1013904223u;
        return s ^ (s >> 13);
    }
};

u64 bitblt(u32 sbp, u32 sbw, u32 spsm, u32 dbp, u32 dbw, u32 dpsm) {
    return u64{sbp} | (u64{sbw} << 16) | (u64{spsm} << 24) | (u64{dbp} << 32) | (u64{dbw} << 48) |
           (u64{dpsm} << 56);
}
u64 trxpos(u32 sx, u32 sy, u32 dx, u32 dy, u32 dir = 0) {
    return u64{sx} | (u64{sy} << 16) | (u64{dx} << 32) | (u64{dy} << 48) | (u64{dir} << 59);
}
u64 trxreg(u32 w, u32 h) { return u64{w} | (u64{h} << 32); }
u64 tex0(u32 tpsm, u32 cbp, u32 cpsm, u32 csm, u32 csa, u32 cld) {
    return (u64{tpsm} << 20) | (u64{cbp} << 37) | (u64{cpsm} << 51) | (u64{csm} << 55) | (u64{csa} << 56) |
           (u64{cld} << 61);
}
u64 texclut(u32 cbw, u32 cou, u32 cov) { return u64{cbw} | (u64{cou} << 6) | (u64{cov} << 12); }

}  // namespace

TEST_CASE("GS mem: locate against the layout tables") {
    // Every expected address below is read off gs/gs_swizzle_tables.h by hand:
    // block = page * 32 + kBlock<fmt>[block row][block column], then the
    // pixel's unit kPixel<bits>[y % block_h][x % block_w] inside the block.
    using L = GsMemory::Loc;
    auto chk = [](L l, u32 word, u32 shift, u32 bits) {
        CHECK(l.word == word);
        CHECK(l.shift == shift);
        CHECK(l.bits == bits);
    };
    // Word and shift of a unit of a block: 32-bit words, 16-bit halfwords,
    // bytes, nibbles.
    auto w32 = [](u32 block, u32 unit) { return block * 64u + unit; };
    auto w16 = [](u32 block, u32 unit) { return block * 64u + unit / 2u; };
    auto s16 = [](u32 unit) { return (unit % 2u) * 16u; };
    auto w8 = [](u32 block, u32 unit) { return block * 64u + unit / 4u; };
    auto s8 = [](u32 unit) { return (unit % 4u) * 8u; };
    auto w4 = [](u32 block, u32 unit) { return block * 64u + unit / 8u; };
    auto s4 = [](u32 unit) { return (unit % 8u) * 4u; };
    // CT32: block 8x8, the column order of kPixel32 (0 1 4 5 8 9 12 13 / 2 3 6 7 ...).
    chk(GsMemory::locate(psm::CT32, 0, 1, 0, 0), w32(swz::kBlockCT32[0][0], swz::kPixel32[0][0]), 0, 32);
    chk(GsMemory::locate(psm::CT32, 0, 1, 1, 0), w32(swz::kBlockCT32[0][0], swz::kPixel32[0][1]), 0, 32);
    chk(GsMemory::locate(psm::CT32, 0, 1, 0, 1), w32(swz::kBlockCT32[0][0], swz::kPixel32[1][0]), 0, 32);
    chk(GsMemory::locate(psm::CT32, 0, 1, 2, 0), w32(swz::kBlockCT32[0][0], swz::kPixel32[0][2]), 0, 32);
    chk(GsMemory::locate(psm::CT32, 0, 1, 7, 7), w32(swz::kBlockCT32[0][0], swz::kPixel32[7][7]), 0, 32);
    CHECK(swz::kPixel32[7][7] == 63);  // the last word of the block
    // Blocks: (8,0) block column 1, (0,8) block row 1, (16,0), (32,0), (56,24).
    chk(GsMemory::locate(psm::CT32, 0, 1, 8, 0), w32(swz::kBlockCT32[0][1], 0), 0, 32);
    chk(GsMemory::locate(psm::CT32, 0, 1, 0, 8), w32(swz::kBlockCT32[1][0], 0), 0, 32);
    chk(GsMemory::locate(psm::CT32, 0, 1, 16, 0), w32(swz::kBlockCT32[0][2], 0), 0, 32);
    chk(GsMemory::locate(psm::CT32, 0, 1, 32, 0), w32(swz::kBlockCT32[0][4], 0), 0, 32);
    chk(GsMemory::locate(psm::CT32, 0, 1, 56, 24), w32(swz::kBlockCT32[3][7], 0), 0, 32);
    // Pages: bw=1 -> (64,0) is page 1; bw=2 -> (0,32) is page 2.
    chk(GsMemory::locate(psm::CT32, 0, 1, 64, 0), w32(32 + swz::kBlockCT32[0][0], 0), 0, 32);
    chk(GsMemory::locate(psm::CT32, 0, 2, 0, 32), w32(64 + swz::kBlockCT32[0][0], 0), 0, 32);
    // bp is added to the block number: block 5 of the base.
    chk(GsMemory::locate(psm::CT32, 5, 1, 0, 0), w32(5 + swz::kBlockCT32[0][0], 0), 0, 32);
    // CT24 same place, 24 bits.
    chk(GsMemory::locate(psm::CT24, 0, 1, 1, 0), w32(0, swz::kPixel32[0][1]), 0, 24);
    // Z32: its own block table; (32,16) is block row 2, column 4.
    chk(GsMemory::locate(psm::Z32, 0, 1, 0, 0), w32(swz::kBlockZ32[0][0], 0), 0, 32);
    chk(GsMemory::locate(psm::Z32, 0, 1, 32, 16), w32(swz::kBlockZ32[2][4], 0), 0, 32);
    CHECK(swz::kBlockZ32[2][4] == 0);
    // CT16: block 16x8 in halfwords; (8,0) and (1,0).
    chk(GsMemory::locate(psm::CT16, 0, 1, 8, 0), w16(0, swz::kPixel16[0][8]), s16(swz::kPixel16[0][8]), 16);
    chk(GsMemory::locate(psm::CT16, 0, 1, 1, 0), w16(0, swz::kPixel16[0][1]), s16(swz::kPixel16[0][1]), 16);
    // CT16 blocks: (0,8), (16,0), (32,0), (0,32).
    chk(GsMemory::locate(psm::CT16, 0, 1, 0, 8), w16(swz::kBlockCT16[1][0], 0), 0, 16);
    chk(GsMemory::locate(psm::CT16, 0, 1, 16, 0), w16(swz::kBlockCT16[0][1], 0), 0, 16);
    chk(GsMemory::locate(psm::CT16, 0, 1, 32, 0), w16(swz::kBlockCT16[0][2], 0), 0, 16);
    chk(GsMemory::locate(psm::CT16, 0, 1, 0, 32), w16(swz::kBlockCT16[4][0], 0), 0, 16);
    // CT16S: (32,0), (0,16), (0,32).
    chk(GsMemory::locate(psm::CT16S, 0, 1, 32, 0), w16(swz::kBlockCT16S[0][2], 0), 0, 16);
    chk(GsMemory::locate(psm::CT16S, 0, 1, 0, 16), w16(swz::kBlockCT16S[2][0], 0), 0, 16);
    chk(GsMemory::locate(psm::CT16S, 0, 1, 0, 32), w16(swz::kBlockCT16S[4][0], 0), 0, 16);
    // Z16 / Z16S: their own block tables.
    chk(GsMemory::locate(psm::Z16, 0, 1, 0, 0), w16(swz::kBlockZ16[0][0], 0), 0, 16);
    chk(GsMemory::locate(psm::Z16S, 0, 1, 32, 0), w16(swz::kBlockZ16S[0][2], 0), 0, 16);
    // T8: block 16x16 in bytes; even and odd columns (y 0..3 / 4..7) differ.
    for (u32 y : {0u, 2u, 4u, 6u, 15u})
        for (u32 x : {0u, 4u, 8u, 15u}) {
            const u32 u = swz::kPixel8[y][x];
            CAPTURE(x);
            CAPTURE(y);
            chk(GsMemory::locate(psm::T8, 0, 2, x, y), w8(0, u), s8(u), 8);
        }
    // T8 blocks: (16,0), (0,16); pages 128 wide: bw=2 -> (128,0) page 1, bw=4 -> (0,64) page 2.
    chk(GsMemory::locate(psm::T8, 0, 2, 16, 0), w8(swz::kBlockT8[0][1], 0), 0, 8);
    chk(GsMemory::locate(psm::T8, 0, 2, 0, 16), w8(swz::kBlockT8[1][0], 0), 0, 8);
    chk(GsMemory::locate(psm::T8, 0, 2, 128, 0), w8(32 + swz::kBlockT8[0][0], 0), 0, 8);
    chk(GsMemory::locate(psm::T8, 0, 4, 0, 64), w8(64 + swz::kBlockT8[0][0], 0), 0, 8);
    // T4: block 32x16 in nibbles.
    for (u32 y : {0u, 2u, 3u, 5u, 15u})
        for (u32 x : {0u, 7u, 24u, 31u}) {
            const u32 u = swz::kPixel4[y][x];
            CAPTURE(x);
            CAPTURE(y);
            chk(GsMemory::locate(psm::T4, 0, 2, x, y), w4(0, u), s4(u), 4);
        }
    // T4 blocks: (32,0), (0,16).
    chk(GsMemory::locate(psm::T4, 0, 2, 32, 0), w4(swz::kBlockT4[0][1], 0), 0, 4);
    chk(GsMemory::locate(psm::T4, 0, 2, 0, 16), w4(swz::kBlockT4[1][0], 0), 0, 4);
    // High-bit formats sit in the CT32 word.
    chk(GsMemory::locate(psm::T8H, 0, 1, 1, 1), w32(0, swz::kPixel32[1][1]), 24, 8);
    chk(GsMemory::locate(psm::T4HL, 0, 1, 1, 1), w32(0, swz::kPixel32[1][1]), 24, 4);
    chk(GsMemory::locate(psm::T4HH, 0, 1, 1, 1), w32(0, swz::kPixel32[1][1]), 28, 4);
    // Invalid psm.
    chk(GsMemory::locate(0x05, 0, 1, 0, 0), 0, 0, 0);
}

TEST_CASE("GS mem: locate never leaves the 4 MB") {
    Rng r{7};
    for (u32 p : kAll) {
        for (int i = 0; i < 2000; ++i) {
            const auto l = GsMemory::locate(p, r.next(), r.next(), r.next(), r.next());
            CHECK(l.word < GsMemory::kWords);
            CHECK(l.bits != 0);
            CHECK(l.shift + l.bits <= 32);
        }
        // Largest page-aligned bp: the last page wraps into page 0.
        const auto l = GsMemory::locate(p, 16383, 63, 0xFFFFFFFFu, 0xFFFFFFFFu);
        CHECK(l.word < GsMemory::kWords);
    }
    GsMemory m;
    m.write(0x07, 0, 1, 0, 0, 0xFFFFFFFFu);  // invalid psm: no-op
    CHECK(m.words()[0] == 0);
    CHECK(m.read(0x07, 0, 1, 0, 0) == 0);
    m.write(psm::CT32, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 1);
}

TEST_CASE("GS mem: every format tiles page p exactly") {
    for (u32 p : kFull) {
        const u32 pw = page_w(p), ph = page_h(p);
        const u32 bits = psm::bpp(p);
        for (u32 page : {0u, 1u, 77u, 511u}) {
            std::vector<u8> hit(2048u * 32u, 0);
            bool collide = false, outside = false;
            for (u32 y = 0; y < ph; ++y) {
                for (u32 x = 0; x < pw; ++x) {
                    const auto l = GsMemory::locate(p, page * 32u, pw / 64u, x, y);
                    if (l.word / 2048u != page) {
                        outside = true;
                        continue;
                    }
                    for (u32 b = 0; b < bits; ++b) {
                        u8& h = hit[(l.word % 2048u) * 32u + l.shift + b];
                        if (h) collide = true;
                        h = 1;
                    }
                }
            }
            CAPTURE(p);
            CAPTURE(page);
            CHECK_FALSE(collide);
            CHECK_FALSE(outside);
            // pw*ph*bits == 8 KB for every format: the page is filled completely.
            CHECK(pw * ph * bits == 2048u * 32u);
            bool full = true;
            for (u8 h : hit) full = full && h;
            CHECK(full);
        }
    }
    // A CT32 page is exactly the 2048 words 0..2047.
    std::vector<u8> seen(2048, 0);
    for (u32 y = 0; y < 32; ++y)
        for (u32 x = 0; x < 64; ++x) seen[GsMemory::locate(psm::CT32, 0, 1, x, y).word] = 1;
    u32 n = 0;
    for (u8 s : seen) n += s;
    CHECK(n == 2048);
}

TEST_CASE("GS mem: round trip for every format across pages and widths") {
    for (u32 p : kAll) {
        for (u32 bw : {1u, 2u, 3u, 4u, 6u, 10u}) {
            if (page_w(p) == 128 && (bw & 1u)) continue;  // T8/T4 need an even width
            GsMemory m;
            const u32 w = bw * 64u;
            const u32 h = page_h(p) * 2u + 5u;  // crosses page rows, ends mid-page
            const u32 bp = 64;                   // page-aligned, not zero
            Rng r{p * 131u + bw};
            std::vector<u32> ref(w * h);
            for (u32 y = 0; y < h; ++y)
                for (u32 x = 0; x < w; ++x) {
                    ref[y * w + x] = r.next() & mask_of(p);
                    m.write(p, bp, bw, x, y, ref[y * w + x]);
                }
            bool ok = true;
            for (u32 y = 0; y < h; ++y)
                for (u32 x = 0; x < w; ++x) ok = ok && m.read(p, bp, bw, x, y) == ref[y * w + x];
            CAPTURE(p);
            CAPTURE(bw);
            CHECK(ok);
            // Nothing below bp was touched.
            bool clean = true;
            for (u32 i = 0; i < bp * 64u; ++i) clean = clean && m.words()[i] == 0;
            CHECK(clean);
        }
    }
}

TEST_CASE("GS mem: distinct pixels inside one page never collide") {
    for (u32 p : kAll) {
        GsMemory m;
        const u32 pw = page_w(p), ph = page_h(p);
        // Write a unique value per pixel (formats narrower than the pixel count
        // use value = counter mod 2^bits and compare at the end per pixel).
        std::vector<u32> ref(pw * ph);
        Rng r{p + 1};
        for (u32 y = 0; y < ph; ++y)
            for (u32 x = 0; x < pw; ++x) {
                ref[y * pw + x] = r.next() & mask_of(p);
                m.write(p, 0, pw / 64u, x, y, ref[y * pw + x]);
            }
        bool ok = true;
        for (u32 y = 0; y < ph; ++y)
            for (u32 x = 0; x < pw; ++x) ok = ok && m.read(p, 0, pw / 64u, x, y) == ref[y * pw + x];
        CAPTURE(p);
        CHECK(ok);
    }
}

TEST_CASE("GS mem: high-bit formats alias the CT32 word") {
    GsMemory m;
    m.write(psm::CT32, 0, 1, 5, 3, 0x11223344u);
    m.write(psm::T8H, 0, 1, 5, 3, 0xABu);
    CHECK(m.read(psm::CT32, 0, 1, 5, 3) == 0xAB223344u);
    m.write(psm::T4HL, 0, 1, 5, 3, 0x5u);
    CHECK(m.read(psm::CT32, 0, 1, 5, 3) == 0xA5223344u);
    m.write(psm::T4HH, 0, 1, 5, 3, 0xCu);
    CHECK(m.read(psm::CT32, 0, 1, 5, 3) == 0xC5223344u);
    CHECK(m.read(psm::T4HL, 0, 1, 5, 3) == 0x5u);
    CHECK(m.read(psm::T4HH, 0, 1, 5, 3) == 0xCu);
    CHECK(m.read(psm::T8H, 0, 1, 5, 3) == 0xC5u);
    // CT24 leaves bits 31..24 alone and reads 24 bits.
    m.write(psm::CT24, 0, 1, 5, 3, 0xFFFFFFFFu);
    CHECK(m.read(psm::CT32, 0, 1, 5, 3) == 0xC5FFFFFFu);
    CHECK(m.read(psm::CT24, 0, 1, 5, 3) == 0x00FFFFFFu);
    // A CT24 image and a T8H image coexist in the same page.
    for (u32 y = 0; y < 32; ++y)
        for (u32 x = 0; x < 64; ++x) {
            m.write(psm::CT24, 32, 1, x, y, (x * 977u + y * 131u) & 0xFFFFFFu);
            m.write(psm::T8H, 32, 1, x, y, (x ^ y) & 0xFFu);
        }
    bool ok = true;
    for (u32 y = 0; y < 32; ++y)
        for (u32 x = 0; x < 64; ++x) {
            ok = ok && m.read(psm::CT24, 32, 1, x, y) == ((x * 977u + y * 131u) & 0xFFFFFFu);
            ok = ok && m.read(psm::T8H, 32, 1, x, y) == ((x ^ y) & 0xFFu);
        }
    CHECK(ok);
    // Z24 likewise.
    m.write(psm::Z32, 0, 1, 0, 0, 0x80000000u);
    m.write(psm::Z24, 0, 1, 0, 0, 0x123456u);
    CHECK(m.read(psm::Z32, 0, 1, 0, 0) == 0x80123456u);
}

TEST_CASE("GS mem: trx_begin decodes and validates") {
    GsMemory::Trx t;
    const u64 bb = bitblt(10, 2, psm::CT16, 96, 4, psm::T8);
    const u64 pos = trxpos(3, 4, 5, 6);
    CHECK(GsMemory::trx_begin(t, 0, bb, pos, trxreg(7, 8)));
    CHECK(t.active);
    CHECK(t.psm == psm::T8);
    CHECK(t.bp == 96);
    CHECK(t.bw == 4);
    CHECK(t.x0 == 5);
    CHECK(t.y0 == 6);
    CHECK(t.w == 7);
    CHECK(t.h == 8);
    CHECK(GsMemory::trx_begin(t, 1, bb, pos, trxreg(7, 8)));
    CHECK(t.psm == psm::CT16);
    CHECK(t.bp == 10);
    CHECK(t.bw == 2);
    CHECK(t.x0 == 3);
    CHECK(t.y0 == 4);
    CHECK_FALSE(GsMemory::trx_begin(t, 0, bb, pos, trxreg(0, 8)));
    CHECK_FALSE(t.active);
    CHECK_FALSE(GsMemory::trx_begin(t, 0, bb, pos, trxreg(8, 0)));
    CHECK_FALSE(GsMemory::trx_begin(t, 0, bitblt(0, 1, 0, 0, 1, 0x05), pos, trxreg(8, 8)));
    CHECK_FALSE(t.active);
}

TEST_CASE("GS mem: transfer round trip per format in odd-sized chunks") {
    for (u32 p : kAll) {
        for (u32 chunk : {1u, 3u, 5u, 7u, 16u, 1000u}) {
            GsMemory m;
            const u32 w = 37, h = 22;  // w*h even so T4 fills whole bytes
            const u32 bw = 4, bp = 32, x0 = 70, y0 = 9;
            const u32 bits = psm::bpp(p);
            const size_t total = (size_t{w} * h * bits + 7u) / 8u;
            std::vector<u8> in(total + 11);  // 11 bytes of padding after the region
            Rng r{p * 7u + chunk};
            for (auto& b : in) b = static_cast<u8>(r.next());

            GsMemory::Trx t;
            REQUIRE(GsMemory::trx_begin(t, 0, bitblt(0, 0, 0, bp, bw, p), trxpos(0, 0, x0, y0), trxreg(w, h)));
            size_t consumed = 0, off = 0;
            while (off < in.size() && t.active) {
                const size_t n = std::min<size_t>(chunk, in.size() - off);
                consumed += m.trx_write(t, std::span<const u8>(in.data() + off, n));
                off += n;
            }
            CAPTURE(p);
            CAPTURE(chunk);
            CHECK_FALSE(t.active);
            CHECK(consumed == total);

            // Pixel (0,0) and (1,0) decode per the packing rules.
            const u32 px0 = m.read(p, bp, bw, x0, y0), px1 = m.read(p, bp, bw, x0 + 1, y0);
            if (bits == 4) {
                CHECK(px0 == (in[0] & 0xFu));
                CHECK(px1 == (in[0] >> 4));
            } else {
                const u32 nb = bits / 8u;
                u32 e0 = 0, e1 = 0;
                for (u32 k = 0; k < nb; ++k) {
                    e0 |= u32{in[k]} << (8u * k);
                    e1 |= u32{in[nb + k]} << (8u * k);
                }
                CHECK(px0 == e0);
                CHECK(px1 == e1);
            }
            // The last pixel of the region.
            if (bits >= 8) {
                const u32 nb = bits / 8u;
                u32 e = 0;
                for (u32 k = 0; k < nb; ++k) e |= u32{in[total - nb + k]} << (8u * k);
                CHECK(m.read(p, bp, bw, x0 + w - 1, y0 + h - 1) == e);
            }

            // Read back through a local->host transfer.
            REQUIRE(GsMemory::trx_begin(t, 1, bitblt(bp, bw, p, 0, 0, 0), trxpos(x0, y0, 0, 0), trxreg(w, h)));
            std::vector<u8> out(total + 9, 0xEE);
            size_t got = 0;
            while (got < out.size()) {
                const size_t n = std::min<size_t>(chunk, out.size() - got);
                const size_t k = m.trx_read(t, std::span<u8>(out.data() + got, n));
                got += k;
                if (k < n) break;
            }
            CHECK(got == total);
            CHECK_FALSE(t.active);
            bool same = true;
            for (size_t i = 0; i < total; ++i) same = same && out[i] == in[i];
            CHECK(same);
            CHECK(out[total] == 0xEE);
        }
    }
}

TEST_CASE("GS mem: CT24 and T4 stream packing") {
    GsMemory m;
    GsMemory::Trx t;
    // CT24: 3 bytes per pixel, pixels 2 wide.
    REQUIRE(GsMemory::trx_begin(t, 0, bitblt(0, 0, 0, 0, 1, psm::CT24), trxpos(0, 0, 0, 0), trxreg(2, 1)));
    const u8 s24[] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77};
    CHECK(m.trx_write(t, s24) == 6);
    CHECK_FALSE(t.active);
    CHECK(m.read(psm::CT32, 0, 1, 0, 0) == 0x00332211u);
    CHECK(m.read(psm::CT32, 0, 1, 1, 0) == 0x00665544u);
    // T4: low nibble first; an odd pixel count consumes the last byte whole.
    REQUIRE(GsMemory::trx_begin(t, 0, bitblt(0, 0, 0, 64, 2, psm::T4), trxpos(0, 0, 0, 0), trxreg(3, 1)));
    const u8 s4[] = {0x21, 0x43, 0x65};
    CHECK(m.trx_write(t, s4) == 2);
    CHECK_FALSE(t.active);
    CHECK(m.read(psm::T4, 64, 2, 0, 0) == 1);
    CHECK(m.read(psm::T4, 64, 2, 1, 0) == 2);
    CHECK(m.read(psm::T4, 64, 2, 2, 0) == 3);
    CHECK(m.read(psm::T4, 64, 2, 3, 0) == 0);
    // Reading 3 T4 pixels gives 2 bytes, the unused high nibble zero.
    REQUIRE(GsMemory::trx_begin(t, 1, bitblt(64, 2, psm::T4, 0, 0, 0), trxpos(0, 0, 0, 0), trxreg(3, 1)));
    u8 o[4] = {};
    CHECK(m.trx_read(t, o) == 2);
    CHECK(o[0] == 0x21);
    CHECK(o[1] == 0x03);
    // A CT24 pixel split 1+2 across pushes.
    REQUIRE(GsMemory::trx_begin(t, 0, bitblt(0, 0, 0, 0, 1, psm::CT24), trxpos(0, 0, 4, 0), trxreg(1, 1)));
    CHECK(m.trx_write(t, std::span<const u8>(s24, 1)) == 1);
    CHECK(t.active);
    CHECK(t.carry_n == 1);
    CHECK(m.trx_write(t, std::span<const u8>(s24 + 1, 5)) == 2);
    CHECK_FALSE(t.active);
    CHECK(m.read(psm::CT24, 0, 1, 4, 0) == 0x332211u);
    // Transfers wrap X at 2048.
    REQUIRE(GsMemory::trx_begin(t, 0, bitblt(0, 0, 0, 0, 32, psm::CT32), trxpos(0, 0, 2047, 0), trxreg(2, 1)));
    const u8 s32[] = {1, 0, 0, 0, 2, 0, 0, 0};
    CHECK(m.trx_write(t, s32) == 8);
    CHECK(m.read(psm::CT32, 0, 32, 2047, 0) == 1);
    CHECK(m.read(psm::CT32, 0, 32, 0, 0) == 2);
    // An inactive transfer consumes nothing.
    CHECK(m.trx_write(t, s32) == 0);
}

TEST_CASE("GS mem: copy_local") {
    GsMemory m;
    for (u32 y = 0; y < 20; ++y)
        for (u32 x = 0; x < 30; ++x) m.write(psm::CT32, 0, 2, x + 3, y + 1, y * 1000u + x);
    // CT32 -> CT32 into another buffer at (40, 50).
    m.copy_local(bitblt(0, 2, psm::CT32, 320, 4, psm::CT32), trxpos(3, 1, 40, 50), trxreg(30, 20));
    bool ok = true;
    for (u32 y = 0; y < 20; ++y)
        for (u32 x = 0; x < 30; ++x) ok = ok && m.read(psm::CT32, 320, 4, x + 40, y + 50) == y * 1000u + x;
    CHECK(ok);
    CHECK(m.read(psm::CT32, 320, 4, 39, 50) == 0);
    CHECK(m.read(psm::CT32, 320, 4, 70, 50) == 0);

    // Overlapping shift right by one within a row: DIR 0 (left to right)
    // smears the first pixel, DIR 2 (right to left) shifts correctly.
    auto row = [&](u32 bp) {
        for (u32 x = 0; x < 8; ++x) m.write(psm::CT32, bp, 1, x, 0, 100 + x);
    };
    row(640);
    m.copy_local(bitblt(640, 1, psm::CT32, 640, 1, psm::CT32), trxpos(0, 0, 1, 0, 0), trxreg(7, 1));
    for (u32 x = 1; x < 8; ++x) CHECK(m.read(psm::CT32, 640, 1, x, 0) == 100);
    row(672);
    m.copy_local(bitblt(672, 1, psm::CT32, 672, 1, psm::CT32), trxpos(0, 0, 1, 0, 2), trxreg(7, 1));
    for (u32 x = 1; x < 8; ++x) CHECK(m.read(psm::CT32, 672, 1, x, 0) == 100 + x - 1);
    // Vertical: DIR 1 (bottom to top) shifts a column down correctly.
    for (u32 y = 0; y < 8; ++y) m.write(psm::CT32, 704, 1, 0, y, 200 + y);
    m.copy_local(bitblt(704, 1, psm::CT32, 704, 1, psm::CT32), trxpos(0, 0, 0, 1, 1), trxreg(1, 7));
    for (u32 y = 1; y < 8; ++y) CHECK(m.read(psm::CT32, 704, 1, 0, y) == 200 + y - 1);

    // T4 -> T4 copy between different buffers keeps the indices.
    for (u32 y = 0; y < 16; ++y)
        for (u32 x = 0; x < 32; ++x) m.write(psm::T4, 1024, 2, x, y, (x + y) & 15u);
    m.copy_local(bitblt(1024, 2, psm::T4, 2048, 2, psm::T4), trxpos(0, 0, 5, 7, 3), trxreg(32, 16));
    ok = true;
    for (u32 y = 0; y < 16; ++y)
        for (u32 x = 0; x < 32; ++x) ok = ok && m.read(psm::T4, 2048, 2, x + 5, y + 7) == ((x + y) & 15u);
    CHECK(ok);
    // Invalid psm / zero size: nothing happens.
    m.copy_local(bitblt(0, 2, 0x05, 3000, 1, psm::CT32), trxpos(0, 0, 0, 0), trxreg(4, 4));
    m.copy_local(bitblt(0, 2, psm::CT32, 3000, 1, psm::CT32), trxpos(0, 0, 0, 0), trxreg(0, 4));
    CHECK(m.read(psm::CT32, 3000, 1, 0, 0) == 0);
}

TEST_CASE("GS mem: CLUT CSM1 CT32 T8 with the bit 3/4 swap") {
    GsMemory m;
    const u32 cbp = 1000;
    for (u32 y = 0; y < 16; ++y)
        for (u32 x = 0; x < 16; ++x) m.write(psm::CT32, cbp, 1, x, y, 0xA0000000u | (y << 8) | x);
    CHECK(m.clut_maybe_load(tex0(psm::T8, cbp, psm::CT32, 0, 0, 1), 0));
    // Entry e comes from image position p = e with bits 3 and 4 swapped.
    CHECK(m.clut_entry(psm::CT32, 0, 0) == 0xA0000000u);
    CHECK(m.clut_entry(psm::CT32, 0, 7) == 0xA0000007u);
    CHECK(m.clut_entry(psm::CT32, 0, 8) == 0xA0000100u);   // p = 16 -> (0,1)
    CHECK(m.clut_entry(psm::CT32, 0, 16) == 0xA0000008u);  // p = 8 -> (8,0)
    CHECK(m.clut_entry(psm::CT32, 0, 24) == 0xA0000108u);  // p = 24 -> (8,1)
    CHECK(m.clut_entry(psm::CT32, 0, 255) == 0xA0000F0Fu);
    CHECK(m.clut_entry(psm::CT32, 0, 0x2B) == 0xA0000303u);  // 0b101011 -> p = 0b110011 = 0x33 -> (3,3)
    // Not a palettized texture: no load.
    CHECK_FALSE(m.clut_maybe_load(tex0(psm::CT32, cbp, psm::CT32, 0, 0, 1), 0));
    // T8H loads like T8.
    CHECK(m.clut_maybe_load(tex0(psm::T8H, cbp, psm::CT32, 0, 0, 1), 0));
}

TEST_CASE("GS mem: CLUT CSM1 CT16 T4 with CSA") {
    GsMemory m;
    const u32 cbp = 2000;
    for (u32 y = 0; y < 2; ++y)
        for (u32 x = 0; x < 8; ++x) m.write(psm::CT16, cbp, 1, x, y, 0x8000u | (y * 8u + x) * 3u);
    CHECK(m.clut_maybe_load(tex0(psm::T4, cbp, psm::CT16, 0, 3, 1), 0));
    for (u32 i = 0; i < 16; ++i) {
        CHECK(m.clut_entry(psm::CT16, 3, i) == (0x8000u | i * 3u));
        CHECK(m.clut_entry(psm::CT16, 0, i) == 0);
    }
    // CSA 31 -> the last 16 halfwords.
    CHECK(m.clut_maybe_load(tex0(psm::T4HH, cbp, psm::CT16, 0, 31, 1), 0));
    CHECK(m.clut_entry(psm::CT16, 31, 15) == (0x8000u | 45u));
    // CT32 T4 at CSA 2: entries 32..47 in both halves.
    for (u32 y = 0; y < 2; ++y)
        for (u32 x = 0; x < 8; ++x) m.write(psm::CT32, cbp + 32, 1, x, y, 0x12340000u | (y * 8u + x));
    CHECK(m.clut_maybe_load(tex0(psm::T4, cbp + 32, psm::CT32, 0, 2, 1), 0));
    CHECK(m.clut_entry(psm::CT32, 2, 9) == 0x12340009u);
    // CT16S image read with its own layout.
    for (u32 y = 0; y < 2; ++y)
        for (u32 x = 0; x < 8; ++x) m.write(psm::CT16S, cbp + 64, 1, x, y, 0x100u + y * 8u + x);
    CHECK(m.clut_maybe_load(tex0(psm::T4, cbp + 64, psm::CT16S, 0, 0, 1), 0));
    CHECK(m.clut_entry(psm::CT16S, 0, 10) == 0x10Au);
}

TEST_CASE("GS mem: CLUT CLD caching modes") {
    GsMemory m;
    m.write(psm::CT32, 100, 1, 0, 0, 0x11u);
    m.write(psm::CT32, 200, 1, 0, 0, 0x22u);
    m.write(psm::CT32, 300, 1, 0, 0, 0x33u);
    auto t = [](u32 cbp, u32 cld) { return tex0(psm::T8, cbp, psm::CT32, 0, 0, cld); };
    CHECK_FALSE(m.clut_maybe_load(t(100, 0), 0));
    CHECK(m.clut_entry(psm::CT32, 0, 0) == 0);
    // 2: load, CBP0 = 100.
    CHECK(m.clut_maybe_load(t(100, 2), 0));
    CHECK(m.clut_entry(psm::CT32, 0, 0) == 0x11u);
    // 4: CBP == CBP0 -> no load; after changing memory the old value stays.
    m.write(psm::CT32, 100, 1, 0, 0, 0x99u);
    CHECK_FALSE(m.clut_maybe_load(t(100, 4), 0));
    CHECK(m.clut_entry(psm::CT32, 0, 0) == 0x11u);
    // 4 with a different CBP: load and CBP0 = 200; again with 200: no load.
    CHECK(m.clut_maybe_load(t(200, 4), 0));
    CHECK(m.clut_entry(psm::CT32, 0, 0) == 0x22u);
    CHECK_FALSE(m.clut_maybe_load(t(200, 4), 0));
    // 3: load, CBP1 = 300. 5 with 300: no load; 5 with 100: load.
    CHECK(m.clut_maybe_load(t(300, 3), 0));
    CHECK(m.clut_entry(psm::CT32, 0, 0) == 0x33u);
    CHECK_FALSE(m.clut_maybe_load(t(300, 5), 0));
    CHECK(m.clut_maybe_load(t(100, 5), 0));
    CHECK(m.clut_entry(psm::CT32, 0, 0) == 0x99u);
    // CBP0 is still 200 (5 only touched CBP1).
    CHECK_FALSE(m.clut_maybe_load(t(200, 4), 0));
    // 1: always loads, registers untouched.
    CHECK(m.clut_maybe_load(t(300, 1), 0));
    CHECK_FALSE(m.clut_maybe_load(t(200, 4), 0));
    // reset clears CBP0/CBP1.
    m.reset();
    CHECK(m.clut_maybe_load(t(200, 4), 0));
    CHECK_FALSE(m.clut_maybe_load(t(0, 5), 0));
}

TEST_CASE("GS mem: CLUT CSM2") {
    GsMemory m;
    const u32 cbp = 512, cbw = 8, cou = 2, cov = 5;
    for (u32 i = 0; i < 256; ++i) m.write(psm::CT16, cbp, cbw, cou * 16u + i, cov, 0x4000u + i);
    CHECK(m.clut_maybe_load(tex0(psm::T8, cbp, psm::CT16, 1, 0, 1), texclut(cbw, cou, cov)));
    bool ok = true;
    for (u32 i = 0; i < 256; ++i) ok = ok && m.clut_entry(psm::CT16, 0, i) == 0x4000u + i;
    CHECK(ok);
    // T4 CSM2: 16 entries from the line.
    m.reset();
    for (u32 i = 0; i < 16; ++i) m.write(psm::CT16, cbp, cbw, 16u + i, 3, 0x7000u + i);
    CHECK(m.clut_maybe_load(tex0(psm::T4, cbp, psm::CT16, 1, 0, 1), texclut(cbw, 1, 3)));
    CHECK(m.clut_entry(psm::CT16, 0, 0) == 0x7000u);
    CHECK(m.clut_entry(psm::CT16, 0, 15) == 0x700Fu);
}

TEST_CASE("GS mem: Swz addressing matches locate() for every format") {
    Rng r{12345};
    for (u32 p : kAll) {
        for (unsigned i = 0; i < 20000; ++i) {
            const u32 bp = (r.next() & 1) ? r.next() % 16384u : (r.next() % 64u) * 32u;
            const u32 bw = (r.next() % 10 == 0) ? r.next() % 64u : r.next() % 12u;
            const u32 x = (r.next() % 10 == 0) ? r.next() : r.next() % 4096u;
            const u32 y = (r.next() % 10 == 0) ? r.next() : r.next() % 4096u;
            const GsMemory::Loc l = GsMemory::locate(p, bp, bw, x, y);
            const GsMemory::Swz s = GsMemory::swz(p, bp, bw);
            const GsMemory::Where w = s.at(x, y);
            INFO("psm " << p << " bp " << bp << " bw " << bw << " x " << x << " y " << y);
            REQUIRE(w.word == (l.word & (GsMemory::kWords - 1u)));
            REQUIRE(w.shift == l.shift);
            REQUIRE(s.mask == (l.bits == 32 ? 0xFFFFFFFFu : (1u << l.bits) - 1u));
        }
    }
    CHECK_FALSE(GsMemory::swz(0x05, 0, 1).valid());
    // The fast read/write/read_tex through a Swz match the generic ones.
    GsMemory a, b;
    for (unsigned i = 0; i < 4000; ++i) {
        const u32 p = kAll[r.next() % 13u], bp = r.next() % 16384u, bw = r.next() % 8u;
        const u32 x = r.next() % 2048u, y = r.next() % 2048u, v = r.next();
        a.write(p, bp, bw, x, y, v);
        b.write(GsMemory::swz(p, bp, bw), x, y, v);
        const u32 q = kAll[r.next() % 13u];
        CHECK(a.read_tex(q, bp, bw, y, x) == b.read_tex(GsMemory::swz(q, bp, bw), y, x));
        CHECK(a.read(q, bp, bw, x, y) == b.read(GsMemory::swz(q, bp, bw), x, y));
    }
    CHECK(std::equal(a.words(), a.words() + GsMemory::kWords, b.words()));
    CHECK(a.cross_format_reads() == b.cross_format_reads());
}

TEST_CASE("GS mem: host->local transfer in one chunk or byte by byte (memory and carry state)") {
    for (u32 p : {psm::CT32, psm::CT24, psm::CT16, psm::T8, psm::T4}) {
        GsMemory a, b;
        GsMemory::Trx ta, tb;
        const u64 bb = bitblt(0, 0, 0, 64, 2, p), pos = trxpos(0, 0, 5, 3), reg = trxreg(37, 5);
        REQUIRE(GsMemory::trx_begin(ta, 0, bb, pos, reg));
        REQUIRE(GsMemory::trx_begin(tb, 0, bb, pos, reg));
        std::vector<u8> data(37 * 5 * 4);
        Rng r{p + 1u};
        for (u8& v : data) v = static_cast<u8>(r.next());
        const size_t na = a.trx_write(ta, data);
        size_t nb = 0;
        for (size_t i = 0; i < data.size() && tb.active; ++i) nb += b.trx_write(tb, std::span<const u8>(&data[i], 1));
        CHECK(na == nb);
        CHECK(std::equal(a.words(), a.words() + GsMemory::kWords, b.words()));
        CHECK(std::equal(ta.carry, ta.carry + sizeof ta.carry, tb.carry));
        CHECK(ta.carry_n == tb.carry_n);
        CHECK(ta.active == tb.active);
    }
}

TEST_CASE("GS mem: a cursor-only host->local transfer (store = false) leaves the transfer as a storing one does") {
    // M12 S1: trx_write(store = false) advances whole pixels in closed form;
    // after every chunk, of random sizes, its byte count and the transfer
    // (cursor, carry bytes, active) must equal the storing per-pixel walk's.
    for (u32 p : {psm::CT32, psm::CT24, psm::CT16, psm::T8, psm::T4, psm::Z16}) {
        for (u32 seed = 1; seed <= 20; ++seed) {
            Rng r{p * 97u + seed};
            const u32 w = 1u + r.next() % 70u, h = 1u + r.next() % 9u;
            const u64 bb = bitblt(0, 0, 0, 64, 2, p), pos = trxpos(0, 0, r.next() % 64u, r.next() % 64u),
                      reg = trxreg(w, h);
            GsMemory mem;
            GsMemory::Trx ts, tc;
            REQUIRE(GsMemory::trx_begin(ts, 0, bb, pos, reg));
            REQUIRE(GsMemory::trx_begin(tc, 0, bb, pos, reg));
            std::vector<u8> data(w * h * 4u + 64u);
            for (u8& v : data) v = static_cast<u8>(r.next());
            size_t i = 0;
            while (i < data.size() && ts.active) {
                const size_t n = std::min<size_t>(data.size() - i, 1u + r.next() % 300u);
                const std::span<const u8> chunk(&data[i], n);
                const size_t ns = mem.trx_write(ts, chunk);
                const size_t nc = mem.trx_write(tc, chunk, false);
                REQUIRE(ns == nc);
                CHECK(ts.x == tc.x);
                CHECK(ts.y == tc.y);
                CHECK(ts.active == tc.active);
                CHECK(ts.carry_n == tc.carry_n);
                CHECK(std::equal(ts.carry, ts.carry + sizeof ts.carry, tc.carry));
                i += ns == 0 ? n : ns;
            }
            CHECK(!tc.active);
        }
    }
}
