// Rasterizer unit tests (lane R). Every expected value is hand-computed
// from the conventions recorded at the top of src/gs/gs_raster.cpp; the
// comment in each test shows the arithmetic.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <initializer_list>

#include "common/counters.h"
#include "ee/ee_regs.h"
#include "gs/gs_mem.h"
#include "gs/gs_raster.h"

using namespace ps2;
using namespace ps2::gs;

namespace {

namespace R = ::ps2::ee::gs::reg;

constexpr u32 kTexBp = 1024;   // texture at block 1024 (page 32)
constexpr u32 kClutBp = 2048;  // CLUT image at block 2048
constexpr u32 kZbp = 8;        // Z buffer at page 8 (block 256)

u32 rgba(u32 r, u32 g, u32 b, u32 a) { return r | (g << 8) | (b << 16) | (a << 24); }

/// Float bit patterns used for S/T/Q.
constexpr u32 F0 = 0x00000000u, F05 = 0x3F000000u, F1 = 0x3F800000u, F2 = 0x40000000u;

Vertex vtx(u32 x16, u32 y16, u32 c = 0, u32 z = 0) {
    Vertex v;
    v.x = static_cast<u16>(x16);
    v.y = static_cast<u16>(y16);
    v.r = static_cast<u8>(c);
    v.g = static_cast<u8>(c >> 8);
    v.b = static_cast<u8>(c >> 16);
    v.a = static_cast<u8>(c >> 24);
    v.z = z;
    return v;
}
/// Pixel-unit vertex (x, y in whole pixels).
Vertex vp(u32 x, u32 y, u32 c = 0, u32 z = 0) { return vtx(x * 16, y * 16, c, z); }
Vertex uvv(Vertex v, u32 u_fix, u32 v_fix) {
    v.u = static_cast<u16>(u_fix);
    v.v = static_cast<u16>(v_fix);
    return v;
}
Vertex stq(Vertex v, u32 s, u32 t, u32 q) {
    v.s = s;
    v.t = t;
    v.q = q;
    return v;
}

Prim prim(u32 type, u32 attr, std::initializer_list<Vertex> vs) {
    Prim p;
    p.type = type;
    p.attr = attr;
    for (const Vertex& v : vs) p.v[p.nverts++] = v;
    return p;
}

u64 frame(u32 fbp, u32 fbw, u32 psm_, u32 fbmsk = 0) {
    return u64{fbp} | (u64{fbw} << 16) | (u64{psm_} << 24) | (u64{fbmsk} << 32);
}
u64 zbuf(u32 zbp, u32 zpsm, u32 zmsk) { return u64{zbp} | (u64{zpsm & 0xFu} << 24) | (u64{zmsk} << 32); }
u64 scissor(u32 x0, u32 x1, u32 y0, u32 y1) { return u64{x0} | (u64{x1} << 16) | (u64{y0} << 32) | (u64{y1} << 48); }
u64 test(u32 ate, u32 atst, u32 aref, u32 afail, u32 date, u32 datm, u32 zte, u32 ztst) {
    return u64{ate} | (u64{atst} << 1) | (u64{aref} << 4) | (u64{afail} << 12) | (u64{date} << 14) |
           (u64{datm} << 15) | (u64{zte} << 16) | (u64{ztst} << 17);
}
u64 alpha(u32 a, u32 b, u32 c, u32 d, u32 fix) {
    return u64{a} | (u64{b} << 2) | (u64{c} << 4) | (u64{d} << 6) | (u64{fix} << 32);
}
u64 tex0(u32 tbp, u32 tbw, u32 tpsm, u32 tw, u32 th, u32 tcc, u32 tfx, u32 cbp = 0, u32 cpsm = 0, u32 csa = 0,
         u32 cld = 0) {
    return u64{tbp} | (u64{tbw} << 14) | (u64{tpsm} << 20) | (u64{tw} << 26) | (u64{th} << 30) | (u64{tcc} << 34) |
           (u64{tfx} << 35) | (u64{cbp} << 37) | (u64{cpsm} << 51) | (u64{csa} << 56) | (u64{cld} << 61);
}
u64 clamp(u32 wms, u32 wmt, u32 minu = 0, u32 maxu = 0, u32 minv = 0, u32 maxv = 0) {
    return u64{wms} | (u64{wmt} << 2) | (u64{minu} << 4) | (u64{maxu} << 14) | (u64{minv} << 24) | (u64{maxv} << 34);
}

struct Fx {
    GsMemory mem;
    GsRegs regs;
    Rasterizer rz;
    u32 fpsm = psm::CT32;
    u32 zbp = kZbp;  ///< ZBP (pages) the Z helpers read/write

    Fx() {
        set_frame(psm::CT32);
        regs.r[R::ZBUF_1] = zbuf(kZbp, psm::Z32, 1);
        regs.r[R::SCISSOR_1] = scissor(0, 63, 0, 63);
        regs.r[R::TEST_1] = test(0, 1, 0, 0, 0, 0, 1, 1);  // ZTE=1, ZTST=ALWAYS
        regs.r[R::COLCLAMP] = 1;
        regs.r[R::CLAMP_1] = clamp(1, 1);
    }
    void set_frame(u32 p, u32 fbmsk = 0) {
        fpsm = p;
        regs.r[R::FRAME_1] = frame(0, 1, p, fbmsk);
    }
    void draw(const Prim& p) { rz.draw(p, regs, mem); }
    u32 px(u32 x, u32 y) const { return mem.read(fpsm, 0, 1, x, y); }
    void set_px(u32 x, u32 y, u32 v) { mem.write(fpsm, 0, 1, x, y, v); }
    u32 zpx(u32 zpsm, u32 x, u32 y) const { return mem.read(zpsm, zbp * 32, 1, x, y); }
    void set_z(u32 zpsm, u32 x, u32 y, u32 v) { mem.write(zpsm, zbp * 32, 1, x, y, v); }
    void tex(u32 tpsm, u32 tbw, u32 x, u32 y, u32 v) { mem.write(tpsm, kTexBp, tbw, x, y, v); }
    /// A 1x1 flat sprite at (x, y) with colour c (and Z z).
    void dot(u32 x, u32 y, u32 c, u32 z = 0, u32 attr = 0) {
        draw(prim(prim_type::SPRITE, attr, {vp(x, y, c, z), vp(x + 1, y + 1, c, z)}));
    }
};

}  // namespace

TEST_CASE("GS raster: sprite right/bottom edges exclusive, fractional corners") {
    Fx fx;
    const u32 red = rgba(255, 0, 0, 0x80);
    // Corners (2,3)-(6,5): pixels x in [2,6), y in [3,5) -> x 2..5, y 3..4.
    fx.draw(prim(prim_type::SPRITE, 0, {vp(2, 3, red), vp(6, 5, red)}));
    for (u32 y = 0; y < 8; ++y)
        for (u32 x = 0; x < 10; ++x) {
            const bool in = x >= 2 && x <= 5 && y >= 3 && y <= 4;
            CHECK(fx.px(x, y) == (in ? red : 0u));
        }
    // Corners reversed and fractional: (10.5, 1.25)-(8.0, 0) 12.4 -> x samples
    // 8,9,10 satisfy 8.0 <= x < 10.5, y samples 0,1 satisfy 0 <= y < 1.25.
    const u32 g = rgba(0, 255, 0, 0);
    fx.draw(prim(prim_type::SPRITE, 0, {vtx(168, 20, g), vtx(128, 0, g)}));
    CHECK(fx.px(8, 0) == g);
    CHECK(fx.px(10, 1) == g);
    CHECK(fx.px(11, 0) == 0u);
    CHECK(fx.px(8, 2) == 0u);
    CHECK(fx.px(7, 0) == 0u);
    CHECK(fx.rz.stats.prims[prim_type::SPRITE] == 2);
    CHECK(fx.rz.stats.pixels == 8 + 6);
}

TEST_CASE("GS raster: scissor is inclusive and clips") {
    Fx fx;
    fx.regs.r[R::SCISSOR_1] = scissor(3, 4, 1, 2);
    const u32 c = rgba(1, 2, 3, 4);
    fx.draw(prim(prim_type::SPRITE, 0, {vp(0, 0, c), vp(8, 8, c)}));
    // Only x 3..4, y 1..2 survive (4 pixels).
    for (u32 y = 0; y < 8; ++y)
        for (u32 x = 0; x < 8; ++x) CHECK(fx.px(x, y) == ((x >= 3 && x <= 4 && y >= 1 && y <= 2) ? c : 0u));
    CHECK(fx.rz.stats.pixels == 4);
    // A 4096x4096-pixel triangle is clipped to the scissor before iterating:
    // it redraws just the same 4 pixels.
    fx.draw(prim(prim_type::TRIANGLE, 0, {vtx(0, 0, c), vtx(65535, 0, c), vtx(0, 65535, c)}));
    CHECK(fx.rz.stats.pixels == 8);
}

TEST_CASE("GS raster: XYOFFSET is subtracted from the vertices") {
    Fx fx;
    fx.regs.r[R::XYOFFSET_1] = u64{100 * 16} | (u64{200 * 16} << 32);
    const u32 c = rgba(9, 9, 9, 9);
    // (101,202)-(103,203) minus (100,200) -> pixels x 1..2, y 2.
    fx.draw(prim(prim_type::SPRITE, 0, {vp(101, 202, c), vp(103, 203, c)}));
    CHECK(fx.px(1, 2) == c);
    CHECK(fx.px(2, 2) == c);
    CHECK(fx.px(3, 2) == 0u);
    CHECK(fx.px(1, 3) == 0u);
    CHECK(fx.rz.stats.pixels == 2);
}

TEST_CASE("GS raster: triangle top-left fill rule, shared edge drawn exactly once") {
    Fx fx;
    // Additive blend: A=Cs, B=0, C=FIX(128 = 1.0), D=Cd -> Cd + Cs, so a pixel
    // drawn twice reads 2 and a gap reads 0.
    fx.regs.r[R::ALPHA_1] = alpha(0, 2, 2, 1, 128);
    const u32 one = rgba(1, 0, 0, 0);
    // Square (0,0)-(8,8) split along the diagonal (8,0)-(0,8), both windings.
    fx.draw(prim(prim_type::TRIANGLE, f::ABE, {vp(0, 0, one), vp(8, 0, one), vp(0, 8, one)}));
    fx.draw(prim(prim_type::TRIANGLE, f::ABE, {vp(8, 8, one), vp(8, 0, one), vp(0, 8, one)}));
    // Samples at integer coordinates: x=0 / y=0 edges are left/top (drawn),
    // x=8 / y=8 are right/bottom (not drawn) -> exactly pixels [0,8)x[0,8).
    for (u32 y = 0; y < 10; ++y)
        for (u32 x = 0; x < 10; ++x) CHECK(fx.px(x, y) == ((x < 8 && y < 8) ? 1u : 0u));
    CHECK(fx.rz.stats.pixels == 64);
    // Zero-area triangle draws nothing.
    fx.draw(prim(prim_type::TRIANGLE, 0, {vp(0, 0, one), vp(4, 4, one), vp(8, 8, one)}));
    CHECK(fx.rz.stats.pixels == 64);
}

TEST_CASE("GS raster: Gouraud vs flat triangle colours") {
    Fx fx;
    // v0 (0,0) black, v1 (16,0) R=160, v2 (0,16) G=160, A=0 everywhere.
    // Barycentric weight of v1 at (x,y) is x/16, of v2 is y/16:
    // R = 160*x/16 = 10x, G = 10y. At (4,2): R=40, G=20.  At (7,5): 70, 50.
    const Prim g = prim(prim_type::TRIANGLE, f::IIP,
                        {vp(0, 0, rgba(0, 0, 0, 0)), vp(16, 0, rgba(160, 0, 0, 0)), vp(0, 16, rgba(0, 160, 0, 0))});
    fx.draw(g);
    CHECK(fx.px(4, 2) == rgba(40, 20, 0, 0));
    CHECK(fx.px(7, 5) == rgba(70, 50, 0, 0));
    CHECK(fx.px(0, 0) == rgba(0, 0, 0, 0));
    // Flat: every pixel takes the last vertex (v2) colour.
    Prim fl = g;
    fl.attr = 0;
    fl.v[2] = vp(0, 16, rgba(1, 2, 3, 4));
    fx.draw(fl);
    CHECK(fx.px(4, 2) == rgba(1, 2, 3, 4));
    CHECK(fx.px(10, 1) == rgba(1, 2, 3, 4));
}

TEST_CASE("GS raster: points and lines") {
    Fx fx;
    const u32 c = rgba(7, 7, 7, 7);
    // Point at (5.5, 3.0): the 1x1 sprite [5.5,6.5)x[3,4) covers pixel (6,3).
    fx.draw(prim(prim_type::POINT, 0, {vtx(88, 48, c)}));
    CHECK(fx.px(6, 3) == c);
    CHECK(fx.px(5, 3) == 0u);
    CHECK(fx.rz.stats.prims[prim_type::POINT] == 1);
    // Horizontal line (1,10)->(5,10): x in [1,5) -> 1..4, end exclusive.
    fx.draw(prim(prim_type::LINE, 0, {vp(1, 10, c), vp(5, 10, c)}));
    for (u32 x = 0; x < 7; ++x) CHECK(fx.px(x, 10) == ((x >= 1 && x <= 4) ? c : 0u));
    // Reversed direction (5,12)->(1,12): x in (1,5] -> 2..5.
    fx.draw(prim(prim_type::LINE, 0, {vp(5, 12, c), vp(1, 12, c)}));
    for (u32 x = 0; x < 7; ++x) CHECK(fx.px(x, 12) == ((x >= 2 && x <= 5) ? c : 0u));
    // Diagonal (0,20)->(4,22), x-major, Gouraud R 0->200:
    // x=0: y=20.0 -> 20; x=1: 20.5 -> 21 (ties up); x=2: 21 -> 21; x=3: 21.5 -> 22.
    // R = 200*x/4 = 50x.
    fx.draw(prim(prim_type::LINE, f::IIP, {vp(0, 20, rgba(0, 0, 0, 0)), vp(4, 22, rgba(200, 0, 0, 0))}));
    CHECK(fx.px(0, 20) == rgba(0, 0, 0, 0));
    CHECK(fx.px(1, 21) == rgba(50, 0, 0, 0));
    CHECK(fx.px(2, 21) == rgba(100, 0, 0, 0));
    CHECK(fx.px(3, 22) == rgba(150, 0, 0, 0));
    CHECK(fx.px(4, 22) == 0u);
    // Y-major vertical line (30,0)->(30,3): y 0..2.
    fx.draw(prim(prim_type::LINE, 0, {vp(30, 0, c), vp(30, 3, c)}));
    CHECK(fx.px(30, 0) == c);
    CHECK(fx.px(30, 2) == c);
    CHECK(fx.px(30, 3) == 0u);
    CHECK(fx.rz.stats.prims[prim_type::LINE] == 4);
}

TEST_CASE("GS raster: depth test modes, saturation and ZMSK on Z24 and Z16") {
    Fx fx;
    const u32 c = rgba(1, 1, 1, 1);
    // Z24, GEQUAL, writes enabled.
    fx.regs.r[R::ZBUF_1] = zbuf(kZbp, psm::Z24, 0);
    fx.regs.r[R::TEST_1] = test(0, 1, 0, 0, 0, 0, 1, 2);
    fx.set_z(psm::Z24, 0, 0, 0x100);
    fx.set_z(psm::Z24, 1, 0, 0x100);
    fx.dot(0, 0, c, 0x100);  // 0x100 >= 0x100 passes
    fx.dot(1, 0, c, 0xFF);   // 0xFF < 0x100 fails
    CHECK(fx.px(0, 0) == c);
    CHECK(fx.px(1, 0) == 0u);
    // GREATER: equal fails, bigger passes and is written.
    fx.regs.r[R::TEST_1] = test(0, 1, 0, 0, 0, 0, 1, 3);
    fx.dot(1, 0, c, 0x100);
    CHECK(fx.px(1, 0) == 0u);
    fx.dot(1, 0, c, 0x101);
    CHECK(fx.px(1, 0) == c);
    CHECK(fx.zpx(psm::Z24, 1, 0) == 0x101u);
    // A 32-bit Z above 24 bits saturates to 0xFFFFFF in a Z24 buffer.
    fx.dot(2, 0, c, 0x12345678u);
    CHECK(fx.zpx(psm::Z24, 2, 0) == 0xFFFFFFu);
    // ZMSK: the test still runs but Z is not written.
    fx.regs.r[R::ZBUF_1] = zbuf(kZbp, psm::Z24, 1);
    fx.dot(3, 0, c, 0x500);
    CHECK(fx.px(3, 0) == c);
    CHECK(fx.zpx(psm::Z24, 3, 0) == 0u);
    // NEVER / ALWAYS.
    fx.regs.r[R::ZBUF_1] = zbuf(kZbp, psm::Z24, 0);
    fx.regs.r[R::TEST_1] = test(0, 1, 0, 0, 0, 0, 1, 0);
    fx.dot(4, 0, c, 0x999);
    CHECK(fx.px(4, 0) == 0u);
    fx.regs.r[R::TEST_1] = test(0, 1, 0, 0, 0, 0, 1, 1);
    fx.set_z(psm::Z24, 4, 0, 0xFFFFFF);
    fx.dot(4, 0, c, 1);
    CHECK(fx.px(4, 0) == c);
    CHECK(fx.zpx(psm::Z24, 4, 0) == 1u);

    // Z16 (in its own page, so it cannot alias the Z24 pixels): 0x12345
    // saturates to 0xFFFF; GEQUAL against it.
    fx.zbp = kZbp + 4;
    fx.regs.r[R::ZBUF_1] = zbuf(fx.zbp, psm::Z16, 0);
    fx.regs.r[R::TEST_1] = test(0, 1, 0, 0, 0, 0, 1, 2);
    fx.dot(0, 10, c, 0x12345);
    CHECK(fx.zpx(psm::Z16, 0, 10) == 0xFFFFu);
    fx.dot(0, 10, rgba(2, 2, 2, 2), 0xFFFE);  // 0xFFFE < 0xFFFF fails
    CHECK(fx.px(0, 10) == c);
    fx.regs.r[R::ZBUF_1] = zbuf(fx.zbp, psm::Z16, 1);
    fx.dot(1, 10, c, 0x1234);
    CHECK(fx.px(1, 10) == c);
    CHECK(fx.zpx(psm::Z16, 1, 10) == 0u);

    // M8 (lane X): ZTE = 0 turns the depth unit off. The pixel is drawn
    // whatever ZTST says and Z is not written even with ZMSK = 0, on the
    // flat-fill path and the per-pixel path (Fantavision's movie scaler).
    fx.zbp = kZbp;
    fx.regs.r[R::ZBUF_1] = zbuf(kZbp, psm::Z32, 0);
    fx.regs.r[R::TEST_1] = test(0, 1, 0, 0, 0, 0, 0, 0);  // ZTE 0, ZTST NEVER
    fx.set_z(psm::Z32, 5, 0, 0x77);
    fx.dot(5, 0, c, 0x1234);
    CHECK(fx.px(5, 0) == c);
    CHECK(fx.zpx(psm::Z32, 5, 0) == 0x77u);
    fx.regs.r[R::ALPHA_1] = alpha(0, 1, 2, 1, 0x80);  // blend: the per-pixel path
    fx.dot(6, 0, c, 0x1234, f::ABE);
    CHECK(fx.zpx(psm::Z32, 6, 0) == 0u);
}

TEST_CASE("GS raster: alpha test methods and AFAIL modes") {
    // AREF = 0x40; draw alpha 0x3F / 0x40 / 0x41 at x = 0/1/2 of row ATST.
    const bool expect[8][3] = {
        {false, false, false},  // NEVER
        {true, true, true},     // ALWAYS
        {true, false, false},   // LESS
        {true, true, false},    // LEQUAL
        {false, true, false},   // EQUAL
        {false, true, true},    // GEQUAL
        {false, false, true},   // GREATER
        {true, false, true},    // NOTEQUAL
    };
    Fx fx;
    for (u32 m = 0; m < 8; ++m) {
        fx.regs.r[R::TEST_1] = test(1, m, 0x40, 0, 0, 0, 1, 1);
        for (u32 i = 0; i < 3; ++i) {
            const u32 c = rgba(10, 20, 30, 0x3F + i);
            fx.dot(i, m, c);
            CHECK(fx.px(i, m) == (expect[m][i] ? c : 0u));
        }
    }
    // AFAIL with ATST=NEVER, Z32 writes enabled, old frame 0x11223344.
    fx.regs.r[R::ZBUF_1] = zbuf(kZbp, psm::Z32, 0);
    const u32 old = 0x11223344u, c = rgba(0xAA, 0xBB, 0xCC, 0xDD);
    for (u32 mode = 0; mode < 4; ++mode) {
        fx.set_px(mode, 20, old);
        fx.regs.r[R::TEST_1] = test(1, 0, 0, mode, 0, 0, 1, 1);
        fx.dot(mode, 20, c, 0x77);
    }
    CHECK(fx.px(0, 20) == old);  // KEEP: nothing
    CHECK(fx.zpx(psm::Z32, 0, 20) == 0u);
    CHECK(fx.px(1, 20) == c);  // FB_ONLY: frame, no Z
    CHECK(fx.zpx(psm::Z32, 1, 20) == 0u);
    CHECK(fx.px(2, 20) == old);  // ZB_ONLY: Z, no frame
    CHECK(fx.zpx(psm::Z32, 2, 20) == 0x77u);
    CHECK(fx.px(3, 20) == ((c & 0xFFFFFFu) | (old & 0xFF000000u)));  // RGB_ONLY keeps A
    CHECK(fx.zpx(psm::Z32, 3, 20) == 0u);
}

TEST_CASE("GS raster: alpha blend equations, FIX, COLCLAMP wrap, PABE") {
    Fx fx;
    const u32 cd = rgba(100, 100, 100, 0x20);
    const u32 cs = rgba(200, 50, 0, 0x40);
    auto run = [&](u32 x, u64 alpha_reg, u32 src, u32 colclamp = 1) {
        fx.regs.r[R::ALPHA_1] = alpha_reg;
        fx.regs.r[R::COLCLAMP] = colclamp;
        fx.set_px(x, 0, cd);
        fx.dot(x, 0, src, 0, f::ABE);
        return fx.px(x, 0);
    };
    // (Cs - Cd) * As >> 7 + Cd, As = 0x40: R (100*64>>7)+100 = 150;
    // G ((-50)*64 >> 7) + 100 = -25 + 100 = 75; B (-100*64>>7)+100 = 50. A = As.
    CHECK(run(0, alpha(0, 1, 0, 1, 0), cs) == rgba(150, 75, 50, 0x40));
    // C = Ad (0x20): R (100*32>>7)+100 = 125; G (-50*32>>7)+100 = -13+100 = 87
    // (arithmetic shift floors -12.5 to -13); B (-100*32>>7)+100 = 75.
    CHECK(run(1, alpha(0, 1, 1, 1, 0), cs) == rgba(125, 87, 75, 0x40));
    // C = FIX 0x80 (1.0): result = Cs.
    CHECK(run(2, alpha(0, 1, 2, 1, 0x80), cs) == cs);
    // Cs + Cd (A=Cs, B=0, C=FIX 128, D=Cd): R 300, G 150, B 100.
    // COLCLAMP=1 -> 255; COLCLAMP=0 -> 300 & 0xFF = 44.
    CHECK(run(3, alpha(0, 2, 2, 1, 0x80), cs) == rgba(255, 150, 100, 0x40));
    CHECK(run(4, alpha(0, 2, 2, 1, 0x80), cs, 0) == rgba(44, 150, 100, 0x40));
    // 0 - Cs (A=0, B=Cs, C=FIX 128, D=0): R -200 -> clamp 0 / wrap 56;
    // G -50 -> 0 / 206; B 0.
    CHECK(run(5, alpha(2, 0, 2, 2, 0x80), cs) == rgba(0, 0, 0, 0x40));
    CHECK(run(6, alpha(2, 0, 2, 2, 0x80), cs, 0) == rgba(56, 206, 0, 0x40));
    // PABE: As bit 7 clear -> no blend (Cs written); set -> blended.
    fx.regs.r[R::PABE] = 1;
    const u64 half = alpha(0, 1, 2, 1, 0x40);  // (Cs-Cd)*0.5 + Cd
    CHECK(run(7, half, rgba(200, 0, 0, 0x7F)) == rgba(200, 0, 0, 0x7F));
    // As = 0x80: R (100*64>>7)+100 = 150; G (-100*64>>7)+100 = 50; B same 50.
    CHECK(run(8, half, rgba(200, 0, 0, 0x80)) == rgba(150, 50, 50, 0x80));
}

TEST_CASE("GS raster: FBMSK, FBA, CT16 frame write, dithering") {
    Fx fx;
    // FBMSK 0x0000FF00 keeps G: (0xAABBCCDD & ~0xFF00) | (0x11223344 & 0xFF00).
    fx.set_frame(psm::CT32, 0x0000FF00u);
    fx.set_px(0, 0, 0x11223344u);
    fx.dot(0, 0, 0xAABBCCDDu);
    CHECK(fx.px(0, 0) == 0xAABB33DDu);
    // FBA sets alpha bit 7: 0x10 -> 0x90.
    fx.set_frame(psm::CT32);
    fx.regs.r[R::FBA_1] = 1;
    fx.dot(1, 0, rgba(1, 2, 3, 0x10));
    CHECK(fx.px(1, 0) == rgba(1, 2, 3, 0x90));
    fx.regs.r[R::FBA_1] = 0;
    // CT16: (0xFF, 0x80, 0x08, 0x80) -> R5 31, G5 16, B5 1, A 1:
    // 0x8000 | 1<<10 | 16<<5 | 31 = 0x861F.
    fx.set_frame(psm::CT16);
    fx.dot(2, 2, rgba(0xFF, 0x80, 0x08, 0x80));
    CHECK(fx.px(2, 2) == 0x861Fu);
    // CT16 + FBMSK bit 31 (applied before conversion) keeps the alpha bit:
    // old 0x8000, new alpha 0 -> alpha bit stays 1, RGB (8,8,8) -> 1,1,1 = 0x8421.
    fx.set_frame(psm::CT16, 0x80000000u);
    fx.set_px(3, 2, 0x8000u);
    fx.dot(3, 2, rgba(8, 8, 8, 0));
    CHECK(fx.px(3, 2) == 0x8421u);
    // Dither on a 16-bit frame: DIMX entry (row 1, col 2) = -4 (0b100) at bit
    // 1*16 + 2*4 = 24. Pixel (2,1): 8 - 4 = 4 -> 4 >> 3 = 0; R=16 -> 12 -> 1.
    fx.set_frame(psm::CT16);
    fx.regs.r[R::DTHE] = 1;
    fx.regs.r[R::DIMX] = u64{4} << 24;
    fx.dot(2, 1, rgba(16, 8, 8, 0));
    CHECK(fx.px(2, 1) == 1u);
    // Same colour at (3,1) (DIMX entry 0): 16>>3=2, 8>>3=1 -> 2 | 1<<5 | 1<<10.
    fx.dot(3, 1, rgba(16, 8, 8, 0));
    CHECK(fx.px(3, 1) == (2u | (1u << 5) | (1u << 10)));
    // CT24: GsMemory keeps the top byte; the colour's alpha is not stored.
    fx.regs.r[R::DTHE] = 0;
    fx.set_frame(psm::CT24);
    fx.mem.write(psm::CT32, 0, 1, 5, 5, 0x7F000000u);
    fx.dot(5, 5, rgba(1, 2, 3, 0xEE));
    CHECK(fx.mem.read(psm::CT32, 0, 1, 5, 5) == 0x7F030201u);
}

TEST_CASE("GS raster: destination alpha test") {
    Fx fx;
    const u32 c = rgba(5, 6, 7, 8);
    fx.set_px(0, 0, 0x80000000u);  // alpha bit set
    fx.set_px(1, 0, 0x7F000000u);  // alpha bit clear
    fx.regs.r[R::TEST_1] = test(0, 1, 0, 0, 1, 0, 1, 1);  // DATE, DATM=0: bit==0 passes
    fx.dot(0, 0, c);
    fx.dot(1, 0, c);
    CHECK(fx.px(0, 0) == 0x80000000u);
    CHECK(fx.px(1, 0) == c);
    fx.set_px(0, 1, 0x80000000u);
    fx.set_px(1, 1, 0);
    fx.regs.r[R::TEST_1] = test(0, 1, 0, 0, 1, 1, 1, 1);  // DATM=1: bit==1 passes
    fx.dot(0, 1, c);
    fx.dot(1, 1, c);
    CHECK(fx.px(0, 1) == c);
    CHECK(fx.px(1, 1) == 0u);
    // CT16 tests bit 15.
    fx.set_frame(psm::CT16);
    fx.set_px(4, 4, 0x8000u);
    fx.set_px(5, 4, 0x0000u);
    fx.dot(4, 4, rgba(8, 0, 0, 0));
    fx.dot(5, 4, rgba(8, 0, 0, 0));
    CHECK(fx.px(4, 4) == 1u);  // passes: R 8>>3 = 1, A 0
    CHECK(fx.px(5, 4) == 0u);  // fails
}

namespace {
/// 8x8 CT32 texture, texel (i,j) = (i*16, j*16, 0x55, 0x80).
void make_tex32(Fx& fx) {
    for (u32 j = 0; j < 8; ++j)
        for (u32 i = 0; i < 8; ++i) fx.tex(psm::CT32, 1, i, j, rgba(i * 16, j * 16, 0x55, 0x80));
}
u32 texel32(u32 i, u32 j) { return rgba(i * 16, j * 16, 0x55, 0x80); }
}  // namespace

TEST_CASE("GS raster: textured sprites, nearest, UV and STQ (Q=1, Q=2)") {
    Fx fx;
    make_tex32(fx);
    // DECAL + TCC: the pixel is the texel. TW=TH=3 (8x8).
    fx.regs.r[R::TEX0_1] = tex0(kTexBp, 1, psm::CT32, 3, 3, 1, 1);
    // UV: (0,0)-(8,8) texels over pixels (0,0)-(8,8): pixel x samples u = x.
    fx.draw(prim(prim_type::SPRITE, f::TME | f::FST, {uvv(vp(0, 0), 0, 0), uvv(vp(8, 8), 8 * 16, 8 * 16)}));
    CHECK(fx.px(0, 0) == texel32(0, 0));
    CHECK(fx.px(3, 5) == texel32(3, 5));
    CHECK(fx.px(7, 7) == texel32(7, 7));
    CHECK(fx.rz.stats.texels == 64);
    // STQ, Q=1: S,T 0..1 -> u = S*8 = same mapping, drawn at x+16.
    fx.draw(prim(prim_type::SPRITE, f::TME, {stq(vp(16, 0), F0, F0, F1), stq(vp(24, 8), F1, F1, F1)}));
    CHECK(fx.px(16, 0) == texel32(0, 0));
    CHECK(fx.px(19, 5) == texel32(3, 5));
    CHECK(fx.px(23, 7) == texel32(7, 7));
    // STQ, Q=2: u = S/Q*8 = 0..4 over 8 pixels -> texel floor(x/2).
    fx.draw(prim(prim_type::SPRITE, f::TME, {stq(vp(32, 0), F0, F0, F2), stq(vp(40, 8), F1, F1, F2)}));
    CHECK(fx.px(32, 0) == texel32(0, 0));
    CHECK(fx.px(35, 5) == texel32(1, 2));
    CHECK(fx.px(39, 7) == texel32(3, 3));
    // Also S = 0.5 with Q = 1 at the far corner: u 0..4 -> same as Q=2.
    fx.draw(prim(prim_type::SPRITE, f::TME, {stq(vp(48, 0), F0, F0, F1), stq(vp(56, 8), F05, F05, F1)}));
    CHECK(fx.px(55, 7) == texel32(3, 3));
}

TEST_CASE("GS raster: STQ triangle is perspective-correct") {
    Fx fx;
    make_tex32(fx);
    fx.regs.r[R::TEX0_1] = tex0(kTexBp, 1, psm::CT32, 3, 3, 1, 1);
    // Q = 1 at x=0, Q = 2 at x=16 (both vertices there); S: 0 at x=0, S=1 at x=16
    // (so u = S/Q*8 = 4 at x=16). At pixel (8,0): weights 1/2, 1/2 ->
    // S = 0.5, Q = 1.5 -> u = 0.5/1.5*8 = 2.67 -> texel 2 (linear UV would give 2 too,
    // so check x=12: S=.75, Q=1.75 -> u = 3.43 -> 3; linear u would be 3.0 -> 3 as well;
    // x=4: S=.25 Q=1.25 -> u = 1.6 -> 1; linear u = 1.0 -> 1). Pick x=10:
    // S=.625 Q=1.625 -> u = 3.077 -> 3, whereas affine u = 2.5 -> 2.
    fx.draw(prim(prim_type::TRIANGLE, f::TME,
                 {stq(vp(0, 0), F0, F0, F1), stq(vp(16, 0), F1, F0, F2), stq(vp(16, 16), F1, F0, F2)}));
    CHECK(fx.px(10, 0) == texel32(3, 0));
    CHECK(fx.px(4, 0) == texel32(1, 0));
}

TEST_CASE("GS raster: CLAMP modes REPEAT / CLAMP / REGION_CLAMP / REGION_REPEAT") {
    Fx fx;
    // 4x4 texture (TW=TH=2), texel (i, j) R = 10 + i.
    for (u32 j = 0; j < 4; ++j)
        for (u32 i = 0; i < 4; ++i) fx.tex(psm::CT32, 1, i, j, rgba(10 + i, 0, 0, 0x80));
    fx.regs.r[R::TEX0_1] = tex0(kTexBp, 1, psm::CT32, 2, 2, 1, 1);
    // One row of 12 pixels with u = 0..12 texels -> pixel x samples texel x.
    auto row = [&](u32 y, u64 clamp_reg, const u32 (&want)[12]) {
        fx.regs.r[R::CLAMP_1] = clamp_reg;
        fx.draw(prim(prim_type::SPRITE, f::TME | f::FST, {uvv(vp(0, y), 0, 0), uvv(vp(12, y + 1), 12 * 16, 16)}));
        for (u32 x = 0; x < 12; ++x) CHECK(fx.px(x, y) == rgba(10 + want[x], 0, 0, 0x80));
    };
    // REPEAT: x & 3.
    row(0, clamp(0, 0), {0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3});
    // CLAMP: min(x, 3).
    row(1, clamp(1, 1), {0, 1, 2, 3, 3, 3, 3, 3, 3, 3, 3, 3});
    // REGION_CLAMP MINU=1 MAXU=2: clamp(x, 1, 2).
    row(2, clamp(2, 1, 1, 2, 0, 3), {1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2});
    // REGION_REPEAT MINU(mask)=1 MAXU(or)=2: (x & 1) | 2.
    row(3, clamp(3, 1, 1, 2, 0, 3), {2, 3, 2, 3, 2, 3, 2, 3, 2, 3, 2, 3});
}

TEST_CASE("GS raster: bilinear at a texel midpoint") {
    Fx fx;
    // 2x2 texture: column 0 R=0, column 1 R=200 (both rows).
    for (u32 j = 0; j < 2; ++j) {
        fx.tex(psm::CT32, 1, 0, j, rgba(0, 0, 0, 0x80));
        fx.tex(psm::CT32, 1, 1, j, rgba(200, 0, 0, 0x80));
    }
    fx.regs.r[R::TEX0_1] = tex0(kTexBp, 1, psm::CT32, 1, 1, 1, 1);
    fx.regs.r[R::TEX1_1] = u64{1} << 5;  // MMAG = linear
    // 1-pixel sprite sampling u = 1.0, v = 0.5 texels. Centres at i+0.5:
    // u' = 0.5 -> texels 0/1, weight 128/256 each; v' = 0.0 -> row 0 only.
    // R = (0*128*256 + 200*128*256) >> 16 = 100; A = 0x80.
    fx.draw(prim(prim_type::SPRITE, f::TME | f::FST, {uvv(vp(0, 0), 16, 8), uvv(vp(1, 1), 32, 24)}));
    CHECK(fx.px(0, 0) == rgba(100, 0, 0, 0x80));
    CHECK(fx.rz.stats.texels == 4);
    // u = 0.75 (12/16): u' = 0.25 -> weight 64/256 on texel 1: 200*64/256 = 50.
    fx.draw(prim(prim_type::SPRITE, f::TME | f::FST, {uvv(vp(1, 0), 12, 8), uvv(vp(2, 1), 28, 24)}));
    CHECK(fx.px(1, 0) == rgba(50, 0, 0, 0x80));
}

TEST_CASE("GS raster: CLUT T8 and T4 lookups") {
    Fx fx;
    // T8 palette, CT32, CSM1: entry e lives at image position p = e with bits
    // 3 and 4 swapped, (p & 15, p >> 4) of a 16x16 CT32 image at CBP.
    for (u32 e = 0; e < 256; ++e) {
        const u32 p = (e & 0xE7u) | ((e & 0x08u) << 1) | ((e & 0x10u) >> 1);
        fx.mem.write(psm::CT32, kClutBp, 1, p & 15u, p >> 4, rgba(e, 255 - e, 1, 0x80));
    }
    const u64 t8 = tex0(kTexBp, 2, psm::T8, 2, 2, 1, 1, kClutBp, psm::CT32, 0, 1);
    REQUIRE(fx.mem.clut_maybe_load(t8, 0));
    fx.regs.r[R::TEX0_1] = t8;
    // 4x4 T8 texture of indices: row 0 = 0x08, 0x10, 0x00, 0xFF.
    const u32 idx[4] = {0x08, 0x10, 0x00, 0xFF};
    for (u32 i = 0; i < 4; ++i) fx.tex(psm::T8, 2, i, 0, idx[i]);
    fx.draw(prim(prim_type::SPRITE, f::TME | f::FST, {uvv(vp(0, 0), 0, 0), uvv(vp(4, 1), 64, 16)}));
    for (u32 i = 0; i < 4; ++i) CHECK(fx.px(i, 0) == rgba(idx[i], 255 - idx[i], 1, 0x80));

    // T4 palette, CT16 entries, CSM1: 8x2 image, entry e at (e & 7, e >> 3).
    // Entry e = R5 e, G5 31-e, B5 0, A bit 1 for odd e. TEXA TA1 = 0xF0,
    // TA0 = 0x30 -> A = odd ? 0xF0 : 0x30. R = e<<3, G = (31-e)<<3.
    for (u32 e = 0; e < 16; ++e)
        fx.mem.write(psm::CT16, kClutBp + 64, 1, e & 7u, e >> 3, e | ((31 - e) << 5) | ((e & 1u) << 15));
    const u64 t4 = tex0(kTexBp + 64, 2, psm::T4, 2, 2, 1, 1, kClutBp + 64, psm::CT16, 0, 1);
    REQUIRE(fx.mem.clut_maybe_load(t4, 0));
    fx.regs.r[R::TEX0_1] = t4;
    fx.regs.r[R::TEXA] = u64{0x30} | (u64{0xF0} << 32);
    const u32 i4[4] = {0, 1, 9, 15};
    for (u32 i = 0; i < 4; ++i) fx.mem.write(psm::T4, kTexBp + 64, 2, i, 0, i4[i]);
    fx.draw(prim(prim_type::SPRITE, f::TME | f::FST, {uvv(vp(0, 4), 0, 0), uvv(vp(4, 5), 64, 16)}));
    for (u32 i = 0; i < 4; ++i) {
        const u32 e = i4[i];
        CHECK(fx.px(i, 4) == rgba(e << 3, (31 - e) << 3, 0, (e & 1u) ? 0xF0u : 0x30u));
    }
}

TEST_CASE("GS raster: TEXA expansion of CT16 and CT24 textures") {
    Fx fx;
    fx.regs.r[R::TEXA] = u64{0x30} | (u64{1} << 15) | (u64{0xF0} << 32);  // TA0 0x30, AEM, TA1 0xF0
    // CT16 texels: (R5=1, A=0) -> A TA0; (R5=1, A=1) -> TA1; black A=0 with
    // AEM -> 0; black A=1 -> TA1 (AEM only affects A=0 texels).
    const u32 t16[4] = {0x0001, 0x8001, 0x0000, 0x8000};
    for (u32 i = 0; i < 4; ++i) fx.tex(psm::CT16, 1, i, 0, t16[i]);
    fx.regs.r[R::TEX0_1] = tex0(kTexBp, 1, psm::CT16, 2, 2, 1, 1);
    fx.draw(prim(prim_type::SPRITE, f::TME | f::FST, {uvv(vp(0, 0), 0, 0), uvv(vp(4, 1), 64, 16)}));
    CHECK(fx.px(0, 0) == rgba(8, 0, 0, 0x30));
    CHECK(fx.px(1, 0) == rgba(8, 0, 0, 0xF0));
    CHECK(fx.px(2, 0) == rgba(0, 0, 0, 0x00));
    CHECK(fx.px(3, 0) == rgba(0, 0, 0, 0xF0));
    // CT24: A = TA0 unless RGB == 0 and AEM.
    fx.tex(psm::CT32, 1, 0, 0, 0xFF010203u);
    fx.tex(psm::CT32, 1, 1, 0, 0xFF000000u);
    fx.regs.r[R::TEX0_1] = tex0(kTexBp, 1, psm::CT24, 2, 2, 1, 1);
    fx.draw(prim(prim_type::SPRITE, f::TME | f::FST, {uvv(vp(0, 1), 0, 0), uvv(vp(2, 2), 32, 16)}));
    CHECK(fx.px(0, 1) == 0x30010203u);
    CHECK(fx.px(1, 1) == 0x00000000u);
}

TEST_CASE("GS raster: TFX colour functions with TCC") {
    // Vertex (0x80, 0x40, 0x20, A 0x80); texel (0x80, 0xFF, 0x40, A 0x40).
    const u32 vc = rgba(0x80, 0x40, 0x20, 0x80);
    auto run = [&](u32 tfx, u32 tcc) {
        Fx fx;
        fx.tex(psm::CT32, 1, 0, 0, rgba(0x80, 0xFF, 0x40, 0x40));
        fx.regs.r[R::TEX0_1] = tex0(kTexBp, 1, psm::CT32, 0, 0, tcc, tfx);
        fx.draw(prim(prim_type::SPRITE, f::TME | f::FST, {uvv(vp(0, 0, vc), 0, 0), uvv(vp(1, 1, vc), 16, 16)}));
        return fx.px(0, 0);
    };
    // MODULATE: R 0x80*0x80>>7 = 0x80; G 0x40*0xFF>>7 = 127; B 0x20*0x40>>7 = 16.
    // A: TCC=1 -> 0x80*0x40>>7 = 0x40; TCC=0 -> Av 0x80.
    CHECK(run(0, 1) == rgba(0x80, 127, 16, 0x40));
    CHECK(run(0, 0) == rgba(0x80, 127, 16, 0x80));
    // DECAL: texel RGB; A = TCC ? At : Av.
    CHECK(run(1, 1) == rgba(0x80, 0xFF, 0x40, 0x40));
    CHECK(run(1, 0) == rgba(0x80, 0xFF, 0x40, 0x80));
    // HIGHLIGHT: RGB = modulate + Av: 0x80+0x80 -> 255, 127+128 = 255, 16+128 = 144.
    // A: TCC=1 -> At + Av = 0xC0; TCC=0 -> Av.
    CHECK(run(2, 1) == rgba(255, 255, 144, 0xC0));
    CHECK(run(2, 0) == rgba(255, 255, 144, 0x80));
    // HIGHLIGHT2: same RGB; A = TCC ? At : Av.
    CHECK(run(3, 1) == rgba(255, 255, 144, 0x40));
    CHECK(run(3, 0) == rgba(255, 255, 144, 0x80));
}

TEST_CASE("GS raster: fog") {
    Fx fx;
    fx.regs.r[R::FOGCOL] = u64{255} << 16;  // blue fog
    // F = 128: R (128*200 + 127*0) >> 8 = 100; G 12800 >> 8 = 50;
    // B (0 + 127*255) >> 8 = 32385 >> 8 = 126. Alpha untouched.
    Vertex a = vp(0, 0, rgba(200, 100, 0, 0x33)), b = vp(1, 1, rgba(200, 100, 0, 0x33));
    a.fog = b.fog = 128;
    fx.draw(prim(prim_type::SPRITE, f::FGE, {a, b}));
    CHECK(fx.px(0, 0) == rgba(100, 50, 126, 0x33));
    // Without FGE the colour is unchanged.
    fx.draw(prim(prim_type::SPRITE, 0, {vp(1, 0, rgba(200, 100, 0, 0x33)), vp(2, 1, rgba(200, 100, 0, 0x33))}));
    CHECK(fx.px(1, 0) == rgba(200, 100, 0, 0x33));
}

TEST_CASE("GS raster: context 2 registers and invalid FRAME format") {
    Fx fx;
    fx.regs.r[R::FRAME_1 + 1] = frame(0, 1, psm::CT32);
    fx.regs.r[R::SCISSOR_1 + 1] = scissor(0, 1, 0, 1);
    fx.regs.r[R::TEST_1 + 1] = test(0, 1, 0, 0, 0, 0, 1, 1);
    fx.regs.r[R::ZBUF_1 + 1] = zbuf(kZbp, psm::Z32, 1);
    const u32 c = rgba(3, 3, 3, 3);
    fx.draw(prim(prim_type::SPRITE, f::CTXT, {vp(0, 0, c), vp(4, 4, c)}));
    CHECK(fx.px(1, 1) == c);
    CHECK(fx.px(2, 2) == 0u);  // context 2 scissor 0..1
    // A T8 FRAME format draws nothing.
    fx.regs.r[R::FRAME_1] = frame(0, 1, psm::T8);
    fx.draw(prim(prim_type::SPRITE, 0, {vp(4, 4, c), vp(6, 6, c)}));
    CHECK(fx.px(4, 4) == 0u);
    CHECK(g_counters.get(Cat::gs_reg, 0x1100u) == 1);
    g_counters.clear();  // leave no "unimplemented" entry behind for other tests
}
