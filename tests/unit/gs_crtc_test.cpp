// CRTC readback + PNG encoding tests (lane C). Pixels are written through
// GsMemory::write, the privileged registers are set directly on a GsPriv.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <memory>
#include <vector>

#include "ee/ee_regs.h"
#include "gs/gs_crtc.h"
#include "gs/gs_mem.h"

using namespace ps2;
using namespace ps2::gs;

namespace {

u64 dispfb(u32 fbp, u32 fbw, u32 psm, u32 dbx = 0, u32 dby = 0) {
    return u64{fbp} | (u64{fbw} << 9) | (u64{psm} << 15) | (u64{dbx} << 32) | (u64{dby} << 43);
}
u64 display(u32 dx, u32 dy, u32 magh, u32 magv, u32 dw, u32 dh) {
    return u64{dx} | (u64{dy} << 12) | (u64{magh} << 23) | (u64{magv} << 27) | (u64{dw} << 32) | (u64{dh} << 44);
}
u64 pmode(bool en1, bool en2, bool mmod, bool slbg, u32 alp) {
    return (en1 ? 1u : 0u) | (en2 ? 2u : 0u) | (1u << 2) | (mmod ? 0x20u : 0u) | (slbg ? 0x80u : 0u) |
           (u64{alp & 0xFFu} << 8);
}
constexpr u32 rgb(u32 r, u32 g, u32 b) { return r | (g << 8) | (b << 16); }
constexpr u32 opaque(u32 c) { return (c & 0xFFFFFFu) | 0xFF000000u; }
u32 px(const Frame& f, u32 x, u32 y) { return f.rgba[static_cast<size_t>(y) * f.width + x]; }

struct Fix {
    std::unique_ptr<GsMemory> mem = std::make_unique<GsMemory>();
    GsPriv priv;
    Crtc crtc;
    Frame frame;
    Fix() { mem->reset(); }
    void run(bool odd = false) { crtc.readback(priv, *mem, odd, frame); }
};

}  // namespace

TEST_CASE("GS crtc: Disgaea 640x224 circuit-2 configuration") {
    Fix f;
    f.priv.pmode = 0x66;
    f.priv.smode2 = 2;
    f.priv.dispfb[1] = dispfb(0, 10, psm::CT32);
    f.priv.display[1] = display(636, 50, 3, 0, 2559, 223);
    f.priv.bgcolor = rgb(1, 2, 3);
    f.mem->write(psm::CT32, 0, 10, 0, 0, 0x11223344u);
    f.mem->write(psm::CT32, 0, 10, 639, 0, 0x00AABBCCu);
    f.mem->write(psm::CT32, 0, 10, 0, 223, 0x80010203u);
    f.mem->write(psm::CT32, 0, 10, 639, 223, 0x00FFFFFFu);
    f.mem->write(psm::CT32, 0, 10, 320, 112, 0x00123456u);
    f.run();
    REQUIRE(f.frame.width == 640);
    REQUIRE(f.frame.height == 224);
    REQUIRE(f.frame.rgba.size() == 640u * 224u);
    CHECK(px(f.frame, 0, 0) == opaque(0x223344));
    CHECK(px(f.frame, 639, 0) == opaque(0xAABBCC));
    CHECK(px(f.frame, 0, 223) == opaque(0x010203));
    CHECK(px(f.frame, 639, 223) == opaque(0xFFFFFF));
    CHECK(px(f.frame, 320, 112) == opaque(0x123456));
    CHECK(px(f.frame, 1, 1) == opaque(0));  // memory is zero, not BGCOLOR
    CHECK(f.frame.nonblack());
}

TEST_CASE("GS crtc: 256x224 test-program configuration") {
    Fix f;
    f.priv.pmode = 0x66;
    f.priv.smode2 = 2;
    f.priv.dispfb[1] = dispfb(0, 4, psm::CT32);
    f.priv.display[1] = display(636, 50, 9, 0, 2559, 223);
    for (u32 y = 0; y < 224; ++y)
        for (u32 x = 0; x < 256; ++x) f.mem->write(psm::CT32, 0, 4, x, y, rgb(x, y, (x ^ y) & 0xFF));
    f.run();
    REQUIRE(f.frame.width == 256);
    REQUIRE(f.frame.height == 224);
    bool all = true;
    for (u32 y = 0; y < 224; ++y)
        for (u32 x = 0; x < 256; ++x)
            if (px(f.frame, x, y) != opaque(rgb(x, y, (x ^ y) & 0xFF))) all = false;
    CHECK(all);
}

TEST_CASE("GS crtc: FBP and DBX/DBY offsets") {
    Fix f;
    f.priv.pmode = pmode(false, true, true, false, 0);
    f.priv.dispfb[1] = dispfb(5, 2, psm::CT32, 17, 9);
    f.priv.display[1] = display(0, 0, 0, 0, 7, 3);  // 8x4
    f.mem->write(psm::CT32, 5 * 32, 2, 17, 9, rgb(9, 8, 7));
    f.mem->write(psm::CT32, 5 * 32, 2, 17 + 7, 9 + 3, rgb(1, 1, 1));
    f.mem->write(psm::CT32, 0, 2, 17, 9, rgb(0xFF, 0, 0));  // wrong base: must not show
    f.run();
    REQUIRE(f.frame.width == 8);
    REQUIRE(f.frame.height == 4);
    CHECK(px(f.frame, 0, 0) == opaque(rgb(9, 8, 7)));
    CHECK(px(f.frame, 7, 3) == opaque(rgb(1, 1, 1)));
}

TEST_CASE("GS crtc: MAGH/MAGV scaling") {
    Fix f;
    f.priv.pmode = pmode(false, true, true, false, 0);
    f.priv.dispfb[1] = dispfb(0, 10, psm::CT32);
    SUBCASE("MAGH 3 / MAGV 1 divides both dimensions") {
        f.priv.display[1] = display(0, 0, 3, 1, 2559, 447);
        f.mem->write(psm::CT32, 0, 10, 639, 223, rgb(5, 6, 7));
        f.run();
        CHECK(f.frame.width == 640);
        CHECK(f.frame.height == 224);
        CHECK(px(f.frame, 639, 223) == opaque(rgb(5, 6, 7)));
    }
    SUBCASE("partial magnified pixel is dropped") {
        f.priv.display[1] = display(0, 0, 2, 0, 9, 0);  // 10 VCK / 3 = 3 pixels
        f.run();
        CHECK(f.frame.width == 3);
        CHECK(f.frame.height == 1);
    }
    SUBCASE("two circuits with different MAGH sample on the finer grid") {
        // Circuit 1: MAGH 3 -> 640 px; circuit 2: MAGH 7 -> 320 px over the
        // same 2560 VCK, so each circuit-2 pixel spans two output pixels.
        f.priv.pmode = pmode(true, true, true, false, 0);  // ALP 0: circuit 2 shows
        f.priv.dispfb[0] = dispfb(0, 10, psm::CT32);
        f.priv.display[0] = display(0, 0, 3, 0, 2559, 0);
        f.priv.dispfb[1] = dispfb(100, 5, psm::CT32);
        f.priv.display[1] = display(0, 0, 7, 0, 2559, 0);
        f.mem->write(psm::CT32, 3200, 5, 0, 0, rgb(10, 0, 0));
        f.mem->write(psm::CT32, 3200, 5, 1, 0, rgb(20, 0, 0));
        f.mem->write(psm::CT32, 3200, 5, 319, 0, rgb(30, 0, 0));
        f.run();
        REQUIRE(f.frame.width == 640);
        CHECK(px(f.frame, 0, 0) == opaque(rgb(10, 0, 0)));
        CHECK(px(f.frame, 1, 0) == opaque(rgb(10, 0, 0)));
        CHECK(px(f.frame, 2, 0) == opaque(rgb(20, 0, 0)));
        CHECK(px(f.frame, 3, 0) == opaque(rgb(20, 0, 0)));
        CHECK(px(f.frame, 639, 0) == opaque(rgb(30, 0, 0)));
    }
}

TEST_CASE("GS crtc: CT16/CT16S/CT24 conversion") {
    Fix f;
    f.priv.pmode = pmode(false, true, true, false, 0);
    f.priv.display[1] = display(0, 0, 0, 0, 3, 0);  // 4x1
    SUBCASE("CT16") {
        f.priv.dispfb[1] = dispfb(0, 1, psm::CT16);
        f.mem->write(psm::CT16, 0, 1, 0, 0, 0x7FFFu);                           // white, A 0
        f.mem->write(psm::CT16, 0, 1, 1, 0, 0x001Fu | 0x8000u);                 // red
        f.mem->write(psm::CT16, 0, 1, 2, 0, (1u << 5) | (2u << 10));            // g 8, b 16
        f.mem->write(psm::CT16, 0, 1, 3, 0, 3u);                                // r 24
        f.run();
        CHECK(px(f.frame, 0, 0) == opaque(rgb(0xF8, 0xF8, 0xF8)));
        CHECK(px(f.frame, 1, 0) == opaque(rgb(0xF8, 0, 0)));
        CHECK(px(f.frame, 2, 0) == opaque(rgb(0, 8, 16)));
        CHECK(px(f.frame, 3, 0) == opaque(rgb(24, 0, 0)));
    }
    SUBCASE("CT16S") {
        f.priv.dispfb[1] = dispfb(0, 1, psm::CT16S);
        f.mem->write(psm::CT16S, 0, 1, 0, 0, 0x03E0u);
        f.run();
        CHECK(px(f.frame, 0, 0) == opaque(rgb(0, 0xF8, 0)));
    }
    SUBCASE("CT24") {
        f.priv.dispfb[1] = dispfb(0, 1, psm::CT24);
        f.mem->write(psm::CT24, 0, 1, 0, 0, 0x00ABCDEFu);
        f.run();
        CHECK(px(f.frame, 0, 0) == opaque(0xABCDEF));
    }
    SUBCASE("non-colour PSM reads black") {
        f.priv.dispfb[1] = dispfb(0, 1, psm::T8);
        f.mem->write(psm::CT32, 0, 1, 0, 0, 0xFFFFFFFFu);
        f.run();
        CHECK(f.frame.width == 4);
        CHECK_FALSE(f.frame.nonblack());
    }
}

TEST_CASE("GS crtc: interlaced FIELD mode reads one field and line-doubles") {
    Fix f;
    f.priv.pmode = pmode(false, true, true, false, 0);
    f.priv.dispfb[1] = dispfb(0, 1, psm::CT32);
    f.priv.display[1] = display(0, 0, 0, 0, 0, 7);  // 1x8
    for (u32 y = 0; y < 8; ++y) f.mem->write(psm::CT32, 0, 1, 0, y, rgb(y + 1, 0, 0));
    SUBCASE("even field") {
        f.priv.smode2 = 1;  // INT, FIELD
        f.run(false);
        REQUIRE(f.frame.height == 8);
        for (u32 y = 0; y < 8; ++y) CHECK(px(f.frame, 0, y) == opaque(rgb((y & ~1u) + 1, 0, 0)));
    }
    SUBCASE("odd field") {
        f.priv.smode2 = 1;
        f.run(true);
        REQUIRE(f.frame.height == 8);
        for (u32 y = 0; y < 8; ++y) CHECK(px(f.frame, 0, y) == opaque(rgb((y | 1u) + 1, 0, 0)));
    }
    SUBCASE("FRAME mode: each field scans (DH + 1) / 2 consecutive rows, line-doubled") {
        f.priv.smode2 = 3;  // INT, FFMD
        for (bool odd : {false, true}) {
            f.run(odd);
            REQUIRE(f.frame.height == 8);
            for (u32 y = 0; y < 8; ++y) CHECK(px(f.frame, 0, y) == opaque(rgb((y >> 1) + 1, 0, 0)));
        }
    }
    SUBCASE("odd height clamps the last odd-field row") {
        f.priv.smode2 = 1;
        f.priv.display[1] = display(0, 0, 0, 0, 0, 6);  // 1x7
        f.run(true);
        REQUIRE(f.frame.height == 7);
        CHECK(px(f.frame, 0, 6) == opaque(rgb(7, 0, 0)));
    }
}

TEST_CASE("GS crtc: two-circuit merge (ALP, MMOD, SLBG)") {
    Fix f;
    f.priv.dispfb[0] = dispfb(0, 1, psm::CT32);
    f.priv.display[0] = display(0, 0, 0, 0, 0, 0);
    f.priv.dispfb[1] = dispfb(10, 1, psm::CT32);
    f.priv.display[1] = display(0, 0, 0, 0, 0, 0);
    f.priv.bgcolor = rgb(0, 0, 50);
    f.mem->write(psm::CT32, 0, 1, 0, 0, rgb(200, 0, 0) | (0x40u << 24));
    f.mem->write(psm::CT32, 320, 1, 0, 0, rgb(100, 60, 0));
    SUBCASE("ALP 0xFF shows circuit 1") {
        f.priv.pmode = pmode(true, true, true, false, 0xFF);
        f.run();
        CHECK(px(f.frame, 0, 0) == opaque(rgb(200, 0, 0)));
    }
    SUBCASE("ALP 0 shows circuit 2") {
        f.priv.pmode = pmode(true, true, true, false, 0);
        f.run();
        CHECK(px(f.frame, 0, 0) == opaque(rgb(100, 60, 0)));
    }
    SUBCASE("ALP 0x80") {
        f.priv.pmode = pmode(true, true, true, false, 0x80);
        f.run();
        // (200*128 + 100*127 + 127) / 255 = 150; (60*127 + 127) / 255 = 30
        CHECK(px(f.frame, 0, 0) == opaque(rgb(150, 30, 0)));
    }
    SUBCASE("MMOD 0 uses circuit 1 alpha (0x40 -> half)") {
        f.priv.pmode = pmode(true, true, false, false, 0xFF);
        f.run();
        CHECK(px(f.frame, 0, 0) == opaque(rgb(150, 30, 0)));
    }
    SUBCASE("MMOD 0 alpha 0x80 and above is 1.0") {
        f.mem->write(psm::CT32, 0, 1, 0, 0, rgb(200, 0, 0) | (0xC0u << 24));
        f.priv.pmode = pmode(true, true, false, false, 0);
        f.run();
        CHECK(px(f.frame, 0, 0) == opaque(rgb(200, 0, 0)));
    }
    SUBCASE("SLBG blends against BGCOLOR") {
        f.priv.pmode = pmode(true, true, true, true, 0);
        f.run();
        CHECK(px(f.frame, 0, 0) == opaque(rgb(0, 0, 50)));
    }
    SUBCASE("circuit 1 only, ALP 0xFF") {
        f.priv.pmode = pmode(true, false, true, false, 0xFF);
        f.run();
        REQUIRE(f.frame.width == 1);
        CHECK(px(f.frame, 0, 0) == opaque(rgb(200, 0, 0)));
    }
}

TEST_CASE("GS crtc: union of circuits and BGCOLOR outside the display") {
    Fix f;
    f.priv.bgcolor = rgb(7, 7, 7);
    f.priv.pmode = pmode(true, true, true, false, 0xFF);
    // Circuit 2: 4x2 at VCK 100, line 10. Circuit 1: 2x2 at VCK 108, line 11
    // (MAGH 0 -> step 1). Union: VCK 100..110, lines 10..13 -> 10x3.
    f.priv.dispfb[1] = dispfb(0, 1, psm::CT32);
    f.priv.display[1] = display(100, 10, 0, 0, 3, 1);
    f.priv.dispfb[0] = dispfb(10, 1, psm::CT32);
    f.priv.display[0] = display(108, 11, 0, 0, 1, 1);
    f.mem->write(psm::CT32, 0, 1, 0, 0, rgb(1, 0, 0));
    f.mem->write(psm::CT32, 0, 1, 3, 1, rgb(2, 0, 0));
    f.mem->write(psm::CT32, 320, 1, 0, 0, rgb(3, 0, 0));
    f.mem->write(psm::CT32, 320, 1, 1, 1, rgb(4, 0, 0));
    f.run();
    REQUIRE(f.frame.width == 10);
    REQUIRE(f.frame.height == 3);
    CHECK(px(f.frame, 0, 0) == opaque(rgb(1, 0, 0)));
    CHECK(px(f.frame, 3, 1) == opaque(rgb(2, 0, 0)));
    CHECK(px(f.frame, 8, 1) == opaque(rgb(3, 0, 0)));
    CHECK(px(f.frame, 9, 2) == opaque(rgb(4, 0, 0)));
    CHECK(px(f.frame, 5, 0) == opaque(rgb(7, 7, 7)));  // gap between circuits
    CHECK(px(f.frame, 0, 2) == opaque(rgb(7, 7, 7)));  // below circuit 2
    CHECK(px(f.frame, 8, 0) == opaque(rgb(7, 7, 7)));  // above circuit 1
}

TEST_CASE("GS crtc: no circuit enabled gives 1x1 BGCOLOR") {
    Fix f;
    f.priv.pmode = 0x64;  // CRTMD etc. but no EN bits
    f.priv.bgcolor = 0xFFFFFFFF00123456ull;
    f.priv.display[1] = display(636, 50, 3, 0, 2559, 223);
    f.run();
    REQUIRE(f.frame.width == 1);
    REQUIRE(f.frame.height == 1);
    CHECK(f.frame.rgba[0] == opaque(0x123456));
}

TEST_CASE("GS crtc: absurd register values stay bounded") {
    Fix f;
    f.priv.pmode = ~u64{0};
    f.priv.smode2 = ~u64{0};
    f.priv.dispfb[0] = ~u64{0};
    f.priv.dispfb[1] = dispfb(0x1FF, 0, psm::CT32, 0x7FF, 0x7FF);  // FBW 0
    f.priv.display[0] = display(0xFFF, 0x7FF, 0, 0, 0xFFF, 0x7FF);
    f.priv.display[1] = display(0, 0, 0, 0, 0xFFF, 0x7FF);
    f.run(true);
    CHECK(f.frame.width == 2048);
    CHECK(f.frame.height == 2048);
    CHECK(f.frame.rgba.size() == 2048u * 2048u);
    f.priv.display[1] = display(0, 0, 0xF, 3, 0, 0);  // DW+1 < MAGH+1 -> empty
    f.priv.pmode = pmode(false, true, true, false, 0);
    f.run();
    CHECK(f.frame.width == 1);
    CHECK(f.frame.height == 1);
}

TEST_CASE("GS crtc: encode_png") {
    Fix f;
    f.priv.pmode = 0x66;
    f.priv.smode2 = 2;
    f.priv.dispfb[1] = dispfb(0, 4, psm::CT32);
    f.priv.display[1] = display(636, 50, 9, 0, 2559, 223);
    for (u32 x = 0; x < 256; ++x) f.mem->write(psm::CT32, 0, 4, x, x % 224, rgb(x, 255 - x, 3));
    f.run();
    std::vector<u8> a, b;
    REQUIRE(encode_png(f.frame, a));
    REQUIRE(encode_png(f.frame, b));
    REQUIRE(a.size() > 33);
    const u8 sig[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
    for (int i = 0; i < 8; ++i) CHECK(a[i] == sig[i]);
    // IHDR: length 13, "IHDR", width, height big-endian, depth 8, colour 6.
    CHECK(a[12] == 'I');
    CHECK(a[13] == 'H');
    CHECK(a[14] == 'D');
    CHECK(a[15] == 'R');
    const u32 w = (u32{a[16]} << 24) | (u32{a[17]} << 16) | (u32{a[18]} << 8) | a[19];
    const u32 h = (u32{a[20]} << 24) | (u32{a[21]} << 16) | (u32{a[22]} << 8) | a[23];
    CHECK(w == 256);
    CHECK(h == 224);
    CHECK(a[24] == 8);
    CHECK(a[25] == 6);
    CHECK(a == b);
    // IEND at the end.
    CHECK(a[a.size() - 8] == 'I');
    CHECK(a[a.size() - 7] == 'E');
    CHECK(a[a.size() - 6] == 'N');
    CHECK(a[a.size() - 5] == 'D');

    Frame empty;
    std::vector<u8> c{1, 2, 3};
    CHECK_FALSE(encode_png(empty, c));
    CHECK(c.empty());
}
