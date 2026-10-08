// GIF parser / arbitration / register tests (lane G). Hand-built GIFtags
// and quadwords (ps2tek "GIF") against a real Gs + GsMemory + Intc and a
// recording rasterizer. M5 (lane D): deferred path-free notifications,
// PATH1 > PATH2 > PATH3 at packet boundaries, PATH3 masking at packet
// boundaries, path_busy / path3_image_active, per-path primitive counters.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <vector>

#include "common/counters.h"
#include "common/savestate.h"
#include "ee/ee_intc.h"
#include "ee/ee_regs.h"
#include "gs/gif.h"
#include "gs/gs.h"
#include "gs/gs_mem.h"
#include "gs/gs_raster.h"

using namespace ps2;
using namespace ps2::gs;

namespace {

namespace GI = ::ps2::ee::gif;
namespace GT = ::ps2::ee::giftag;
namespace R = ::ps2::ee::gs::reg;

struct RecRaster final : public Rasterizer {
    std::vector<Prim> prims;
    void draw(const Prim& p, const GsRegs&, GsMemory&) override { prims.push_back(p); }
};

struct Fix {
    GsMemory mem;
    RecRaster rast;
    ee::Intc intc{ee::IrqLine{}};
    Gs gs{mem, rast, intc};
    Gif gif{gs};
    Fix() {
        gs.reset();
        gif.reset();
    }
    size_t push(unsigned path, const std::vector<u128>& q) { return gif.push(path, std::span<const u128>(q)); }
    u32 stat() { return gif.read32(GI::STAT); }
};

u128 qw(u32 a, u32 b, u32 c, u32 d) {
    u128 q;
    q.w[0] = a;
    q.w[1] = b;
    q.w[2] = c;
    q.w[3] = d;
    return q;
}
u128 qd(u64 lo, u64 hi) {
    u128 q;
    q.d[0] = lo;
    q.d[1] = hi;
    return q;
}

u128 tag(u32 nloop, bool eop, u32 flg, u32 nreg, u64 regs, bool pre = false, u32 prim = 0) {
    u64 lo = u64{nloop & 0x7FFFu} | (eop ? GT::EOP : 0) | (pre ? GT::PRE : 0) | (u64{prim & 0x7FFu} << GT::PRIM_SHIFT) |
             (u64{flg} << GT::FLG_SHIFT) | (u64{nreg & 0xFu} << GT::NREG_SHIFT);
    return qd(lo, regs);
}

constexpr u32 kOne = 0x3F800000u;

}  // namespace

TEST_CASE("GIF: PACKED descriptors decode to GS registers") {
    Fix f;
    // PRIM, RGBAQ, ST, UV, TEX0_1, TEX0_2, CLAMP_1, CLAMP_2, FOG (9 regs).
    const u64 regs = 0xA98763210ull;
    std::vector<u128> v = {
        tag(1, true, GT::FLG_PACKED, 9, regs),
        qw(0xFFFFF803u, 0, 0, 0),                      // PRIM: bits 10..0 only
        qw(0x112u, 0x234u, 0x356u, 0x478u),            // RGBAQ: low bytes
        qw(0x40000000u, 0x40400000u, 0x3F000000u, 7),  // S=2.0 T=3.0 Q=0.5
        qw(0xFFFF1234u, 0xFFFF2345u, 0, 0),            // UV: 14 bits each
        qd(0x1111222233334444ull, 0xDEADBEEFull),      // TEX0_1 low half
        qd(0x5555666677778888ull, 0xDEADBEEFull),      // TEX0_2
        qd(0x0000000012345678ull, 0xDEADBEEFull),      // CLAMP_1
        qd(0x00000000789ABCDEull, 0xDEADBEEFull),      // CLAMP_2
        qw(0, 0, 0, 0xFFFFFAB0u),                      // FOG: w3[11..4]
    };
    CHECK(f.push(3, v) == v.size());
    const GsRegs& r = f.gs.regs();
    CHECK(r.r[R::PRIM] == 0x003u);
    CHECK((r.r[R::RGBAQ] & 0xFFFFFFFFu) == 0x78563412ull);
    CHECK(f::rgbaq_q(r.r[R::RGBAQ]) == kOne);
    CHECK(r.r[R::ST] == 0x4040000040000000ull);
    CHECK(r.q == 0x3F000000u);  // ST's Q
    CHECK(r.r[R::UV] == (0x1234ull | (0x2345ull << 16)));
    CHECK(r.r[R::TEX0_1] == 0x1111222233334444ull);
    CHECK(r.r[R::TEX0_2] == 0x5555666677778888ull);
    CHECK(r.r[R::CLAMP_1] == 0x12345678ull);
    CHECK(r.r[R::CLAMP_2] == 0x789ABCDEull);
    CHECK(r.r[R::FOG] == (0xABull << 56));
    CHECK(f.stat() == 0);
}

TEST_CASE("GIF: PACKED RGBAQ takes the internal Q set by ST") {
    Fix f;
    const u64 regs = 0x2 | 0x1 << 4;  // ST, RGBAQ
    std::vector<u128> v = {tag(1, true, GT::FLG_PACKED, 2, regs), qw(0, 0, 0x40800000u, 0), qw(1, 2, 3, 4)};
    CHECK(f.push(3, v) == 3);
    CHECK(f.gs.regs().r[R::RGBAQ] == (0x04030201ull | (0x40800000ull << 32)));
}

TEST_CASE("GIF: PACKED XYZF2/XYZ2 decode, ADC and XYZF3/XYZ3 descriptors") {
    Fix f;
    // PRIM (point), XYZF2, XYZ2, XYZF2+ADC, XYZ2+ADC, XYZF3, XYZ3.
    const u64 regs = 0xDC54540ull;
    std::vector<u128> v = {
        tag(1, true, GT::FLG_PACKED, 7, regs),
        qw(prim_type::POINT, 0, 0, 0),
        qw(0xAAAA1230u, 0xBBBB4560u, 0xF1234567u, 0x00000AB0u),  // XYZF2: Z = w2[27..4], F = w3[11..4]
        qw(0x00001110u, 0x00002220u, 0x89ABCDEFu, 0),            // XYZ2: Z = w2
        qw(0x10u, 0x20u, 0x30u, 0x8000u | 0x120u),               // XYZF2 + ADC -> XYZF3
        qw(0x40u, 0x50u, 0x60u, 0x8000u),                        // XYZ2 + ADC -> XYZ3
        qw(0x70u, 0x80u, 0x90u, 0),                              // XYZF3
        qw(0xA0u, 0xB0u, 0xC0u, 0),                              // XYZ3
    };
    CHECK(f.push(3, v) == v.size());
    const GsRegs& r = f.gs.regs();
    CHECK(r.r[R::XYZF2] == (0x1230ull | 0x4560ull << 16 | 0x0123456ull << 32 | 0xABull << 56));
    CHECK(r.r[R::XYZ2] == (0x1110ull | 0x2220ull << 16 | 0x89ABCDEFull << 32));
    CHECK(r.r[R::XYZF3] == (0x70ull | 0x80ull << 16 | 0x9ull << 32));
    CHECK(r.r[R::XYZ3] == (0xA0ull | 0xB0ull << 16 | 0xC0ull << 32));
    // Only the two non-ADC vertices kicked points.
    REQUIRE(f.rast.prims.size() == 2);
    CHECK(f.rast.prims[0].v[0].x == 0x1230);
    CHECK(f.rast.prims[0].v[0].y == 0x4560);
    CHECK(f.rast.prims[0].v[0].z == 0x123456u);
    CHECK(f.rast.prims[0].v[0].fog == 0xAB);
    CHECK(f.rast.prims[1].v[0].z == 0x89ABCDEFu);
}

TEST_CASE("GIF: A+D writes any register, NOP writes nothing") {
    Fix f;
    const u64 regs = 0xE | 0xF << 4 | 0xE << 8;
    std::vector<u128> v = {
        tag(1, true, GT::FLG_PACKED, 3, regs),
        qd(0x0123456789ABCDEFull, R::SCISSOR_1),
        qd(0xFFFFFFFFFFFFFFFFull, 0xFFFFFFFFFFFFFFFFull),  // NOP
        qd(0x42ull, 0xFFFFFF00ull | R::TEXA),               // only bits 71..64 select the register
    };
    CHECK(f.push(3, v) == 4);
    CHECK(f.gs.regs().r[R::SCISSOR_1] == 0x0123456789ABCDEFull);
    CHECK(f.gs.regs().r[R::TEXA] == 0x42ull);
    CHECK(f.gs.regs().r[R::PRIM] == 0);
}

TEST_CASE("GIF: NREG 0 means 16 descriptors") {
    Fix f;
    std::vector<u128> v = {tag(1, true, GT::FLG_PACKED, 0, 0xFFFFFFFFFFFFFFFFull)};
    for (int i = 0; i < 15; ++i) v.push_back(qw(0, 0, 0, 0));
    CHECK(f.push(3, v) == 16);
    CHECK((f.gif.read32(GI::STAT) & GI::stat::OPH) != 0);  // one NOP still owed
    std::vector<u128> last = {qw(0, 0, 0, 0)};
    CHECK(f.push(3, last) == 1);
    CHECK(f.stat() == 0);
}

TEST_CASE("GIF: REGLIST even and odd counts") {
    Fix f;
    // NREG 3 (UV, FOG, CLAMP_1), NLOOP 1: 3 doublewords, the 4th is padding.
    const u64 regs = 0x3 | 0xA << 4 | 0x8 << 8;
    std::vector<u128> v = {
        tag(1, false, GT::FLG_REGLIST, 3, regs),
        qd(0x11ull, 0x22ull),
        qd(0x33ull, 0xBADBADull),  // upper half is padding
        // NREG 2, NLOOP 2: 4 doublewords, even; A+D and NOP write nothing.
        tag(2, true, GT::FLG_REGLIST, 2, 0x1 | 0xE << 4),
        qd(0x44ull, 0x55ull),
        qd(0x66ull, 0x77ull),
    };
    CHECK(f.push(3, v) == v.size());
    const GsRegs& r = f.gs.regs();
    CHECK(r.r[R::UV] == 0x11ull);
    CHECK(r.r[R::FOG] == 0x22ull);
    CHECK(r.r[R::CLAMP_1] == 0x33ull);
    CHECK(r.r[R::RGBAQ] == 0x66ull);
    CHECK(f.stat() == 0);
}

TEST_CASE("GIF: PRE writes PRIM before the data; NLOOP 0 transfers nothing") {
    Fix f;
    std::vector<u128> v = {
        tag(0, false, GT::FLG_PACKED, 1, 0x5, true, prim_type::SPRITE | f::IIP),  // NLOOP 0, PRE honoured
        tag(2, true, GT::FLG_PACKED, 1, 0x5),
        qw(0x10, 0x20, 0, 0),
        qw(0x30, 0x40, 0, 0),
    };
    CHECK(f.push(3, v) == 4);
    CHECK(f.gs.regs().r[R::PRIM] == (prim_type::SPRITE | f::IIP));
    REQUIRE(f.rast.prims.size() == 1);
    CHECK(f.rast.prims[0].type == prim_type::SPRITE);
    CHECK(f.stat() == 0);

    // NLOOP 0 with EOP ends the packet at once.
    std::vector<u128> e = {tag(0, true, GT::FLG_PACKED, 1, 0)};
    CHECK(f.push(2, e) == 1);
    CHECK(f.stat() == 0);
}

TEST_CASE("GIF: multi-tag packet keeps ownership until the EOP tag") {
    Fix f;
    std::vector<u128> a = {tag(1, false, GT::FLG_PACKED, 1, 0xE), qd(0x1, R::TEXA)};
    CHECK(f.push(3, a) == 2);
    CHECK((f.stat() & (GI::stat::OPH | GI::stat::APATH_MASK)) == (GI::stat::OPH | (3u << GI::stat::APATH_SHIFT)));
    std::vector<u128> b = {tag(1, true, GT::FLG_PACKED, 1, 0xE), qd(0x2, R::TEXA), tag(0, true, GT::FLG_PACKED, 1, 0)};
    CHECK(f.push(3, b) == 3);  // the second packet in the same push is fine
    CHECK(f.gs.regs().r[R::TEXA] == 2);
    CHECK(f.stat() == 0);
    CHECK(f.gif.idle());
}

TEST_CASE("GIF: internal Q resets to 1.0 at every GIFtag") {
    Fix f;
    std::vector<u128> v = {
        tag(1, false, GT::FLG_PACKED, 3, 0x0 | 0x2 << 4 | 0x5 << 8),
        qw(prim_type::POINT, 0, 0, 0),
        qw(0, 0, 0x40000000u, 0),  // ST Q = 2.0
        qw(0, 0, 0, 0),            // XYZ2 -> vertex with Q 2.0
        tag(1, true, GT::FLG_PACKED, 1, 0x5),
        qw(0, 0, 0, 0),  // XYZ2 -> Q back to 1.0
    };
    CHECK(f.push(3, v) == v.size());
    REQUIRE(f.rast.prims.size() == 2);
    CHECK(f.rast.prims[0].v[0].q == 0x40000000u);
    CHECK(f.rast.prims[1].v[0].q == kOne);
}

TEST_CASE("GIF: IMAGE data goes to the GS transfer or is dropped and counted") {
    Fix f;
    const u32 kDrop = fnv1a32("gif: IMAGE data past the end of the transfer discarded");
    const u64 before = g_counters.get(Cat::stub, kDrop);
    std::vector<u128> v = {tag(2, true, GT::FLG_IMAGE, 0, 0), qw(1, 2, 3, 4), qw(5, 6, 7, 8)};
    CHECK(f.push(3, v) == 3);  // no transfer active: consumed and dropped
    CHECK(g_counters.get(Cat::stub, kDrop) == before + 2);
    CHECK(f.stat() == 0);

    // A 4x2 CT32 host->local transfer at (0,0), DBP 0, DBW 1.
    const u64 bitblt = (u64{1} << 48) | (u64{psm::CT32} << 56);
    const u64 trxreg = 4ull | (2ull << 32);
    GsMemory::Trx probe;
    if (!GsMemory::trx_begin(probe, 0, bitblt, 0, trxreg)) {
        MESSAGE("GsMemory transfers not implemented yet (lane M); IMAGE content check skipped");
        return;
    }
    f.gs.write_reg(R::BITBLTBUF, bitblt);
    f.gs.write_reg(R::TRXPOS, 0);
    f.gs.write_reg(R::TRXREG, trxreg);
    f.gs.write_reg(R::TRXDIR, 0);
    CHECK(f.gs.trx_active());
    std::vector<u128> img = {tag(2, true, GT::FLG_IMAGE2, 0, 0), qw(0x11, 0x22, 0x33, 0x44), qw(0x55, 0x66, 0x77, 0x88)};
    CHECK(f.push(3, img) == 3);
    CHECK_FALSE(f.gs.trx_active());
    CHECK(f.mem.read(psm::CT32, 0, 1, 0, 0) == 0x11u);
    CHECK(f.mem.read(psm::CT32, 0, 1, 3, 0) == 0x44u);
    CHECK(f.mem.read(psm::CT32, 0, 1, 0, 1) == 0x55u);
    CHECK(f.mem.read(psm::CT32, 0, 1, 3, 1) == 0x88u);
    CHECK(g_counters.get(Cat::stub, kDrop) == before + 2);
}

TEST_CASE("GIF: a path mid-packet owns the GIF; others wait until its EOP") {
    Fix f;
    std::vector<u128> p3a = {tag(2, true, GT::FLG_PACKED, 1, 0xE), qd(0x1, R::TEXA)};
    CHECK(f.push(3, p3a) == 2);
    CHECK((f.stat() & GI::stat::APATH_MASK) == (3u << GI::stat::APATH_SHIFT));

    std::vector<u128> p2 = {tag(1, true, GT::FLG_PACKED, 1, 0xE), qd(0x7, R::FOGCOL)};
    CHECK(f.push(2, p2) == 0);
    CHECK((f.stat() & GI::stat::P2Q) != 0);
    CHECK_FALSE(f.gif.idle());
    CHECK(f.gs.regs().r[R::FOGCOL] == 0);

    std::vector<u128> p3b = {qd(0x2, R::TEXA)};
    CHECK(f.push(3, p3b) == 1);
    CHECK((f.stat() & (GI::stat::OPH | GI::stat::APATH_MASK)) == 0);
    CHECK((f.stat() & GI::stat::P2Q) != 0);  // still waiting until it retries

    CHECK(f.push(2, p2) == 2);
    CHECK(f.gs.regs().r[R::FOGCOL] == 7);
    CHECK(f.stat() == 0);
    CHECK(f.gif.idle());
}

TEST_CASE("GIF: a waiting higher-priority path is served at a packet boundary") {
    Fix f;
    std::vector<u128> p3 = {tag(1, false, GT::FLG_PACKED, 1, 0xF), qw(0, 0, 0, 0)};
    CHECK(f.push(3, p3) == 2);
    std::vector<u128> p1 = {tag(0, true, GT::FLG_PACKED, 1, 0)};
    CHECK(f.push(1, p1) == 0);
    CHECK((f.stat() & GI::stat::P1Q) != 0);
    // PATH3 ends its packet and would chain another: it yields after the EOP.
    std::vector<u128> p3b = {tag(0, true, GT::FLG_PACKED, 1, 0), tag(0, true, GT::FLG_PACKED, 1, 0)};
    CHECK(f.push(3, p3b) == 1);
    CHECK((f.stat() & GI::stat::P3Q) != 0);
    CHECK(f.push(1, p1) == 1);
    CHECK(f.push(3, std::vector<u128>(p3b.begin() + 1, p3b.end())) == 1);
    CHECK(f.stat() == 0);
}

TEST_CASE("GIF: PATH3 masking by GIF_MODE.M3R and VIF MSKPATH3") {
    Fix f;
    std::vector<u128> pk = {tag(1, true, GT::FLG_PACKED, 1, 0xE), qd(0x5, R::TEXA)};
    f.gif.write32(GI::MODE, GI::mode::M3R);
    CHECK((f.stat() & GI::stat::M3R) != 0);
    CHECK(f.push(3, pk) == 0);
    CHECK((f.stat() & GI::stat::P3Q) != 0);
    CHECK(f.push(2, pk) == 2);  // other paths are unaffected
    f.gif.write32(GI::MODE, 0);
    CHECK(f.push(3, pk) == 2);
    CHECK((f.stat() & GI::stat::P3Q) == 0);

    // MSKPATH3 set mid-packet takes effect at the packet end.
    std::vector<u128> start = {tag(1, false, GT::FLG_PACKED, 1, 0xE)};
    CHECK(f.push(3, start) == 1);
    f.gif.set_path3_vif_mask(true);
    CHECK((f.stat() & GI::stat::M3P) != 0);
    std::vector<u128> rest = {qd(0x6, R::TEXA), tag(0, true, GT::FLG_PACKED, 1, 0), tag(0, true, GT::FLG_PACKED, 1, 0)};
    CHECK(f.push(3, rest) == 2);  // finishes the packet, refuses the next one
    CHECK(f.gs.regs().r[R::TEXA] == 6);
    CHECK((f.stat() & GI::stat::P3Q) != 0);
    CHECK((f.stat() & GI::stat::APATH_MASK) == 0);
    f.gif.set_path3_vif_mask(false);
    CHECK(f.push(3, std::vector<u128>(rest.begin() + 2, rest.end())) == 1);
    CHECK(f.stat() == 0);
}

TEST_CASE("GIF: CTRL PSE pauses every path; RST drops the packet in progress") {
    Fix f;
    std::vector<u128> pk = {tag(1, true, GT::FLG_PACKED, 1, 0xE), qd(0x5, R::TEXA)};
    f.gif.write32(GI::CTRL, GI::ctrl::PSE);
    CHECK((f.stat() & GI::stat::PSE) != 0);
    CHECK(f.push(3, pk) == 0);
    CHECK(f.push(2, pk) == 0);
    f.gif.write32(GI::CTRL, 0);
    CHECK(f.push(3, pk) == 2);
    CHECK(f.gs.regs().r[R::TEXA] == 5);

    std::vector<u128> start = {tag(3, true, GT::FLG_PACKED, 1, 0xE), qd(0x7, R::TEXA)};
    CHECK(f.push(3, start) == 2);
    CHECK((f.stat() & GI::stat::OPH) != 0);
    f.gif.write32(GI::CTRL, GI::ctrl::RST);
    CHECK(f.stat() == 0);
    // The next quadword is a GIFtag again.
    CHECK(f.push(2, pk) == 2);
    CHECK(f.stat() == 0);
    CHECK(f.gs.regs().r[R::TEXA] == 5);
}

TEST_CASE("GIF: TAG0-3, CNT, P3CNT, P3TAG read back the parser state") {
    Fix f;
    const u128 t = tag(3, true, GT::FLG_PACKED, 2, 0xFE);
    std::vector<u128> v = {t, qd(0x1, R::TEXA)};
    CHECK(f.push(3, v) == 2);
    CHECK(f.gif.read32(GI::TAG0) == t.w[0]);
    CHECK(f.gif.read32(GI::TAG1) == t.w[1]);
    CHECK(f.gif.read32(GI::TAG2) == t.w[2]);
    CHECK(f.gif.read32(GI::TAG3) == t.w[3]);
    CHECK(f.gif.read32(GI::CNT) == (3u | (1u << 16)));  // 3 loops left, descriptor 1 next
    CHECK(f.gif.read32(GI::P3CNT) == 3u);
    CHECK(f.gif.read32(GI::P3TAG) == t.w[0]);
    std::vector<u128> more = {qw(0, 0, 0, 0)};
    CHECK(f.push(3, more) == 1);
    CHECK(f.gif.read32(GI::CNT) == 2u);
}

TEST_CASE("GIF: FIFO writes feed PATH3") {
    Fix f;
    f.gif.write128(GI::FIFO, tag(1, true, GT::FLG_PACKED, 1, 0xE));
    CHECK((f.stat() & GI::stat::OPH) != 0);
    f.gif.write128(GI::FIFO, qd(0x9, R::TEXA));
    CHECK(f.gs.regs().r[R::TEXA] == 9);
    CHECK(f.stat() == 0);
    // DMAC channel 2 lands on the same path.
    std::vector<u128> pk = {tag(1, true, GT::FLG_PACKED, 1, 0xE), qd(0xA, R::TEXA)};
    CHECK(f.gif.path3_sink().push(std::span<const u128>(pk)) == 2);
    CHECK(f.gs.regs().r[R::TEXA] == 0xA);
}

TEST_CASE("GIF: save state round trip mid-packet") {
    Fix f;
    std::vector<u128> v = {tag(2, true, GT::FLG_PACKED, 1, 0xE), qd(0x1, R::TEXA)};
    CHECK(f.push(3, v) == 2);
    MemoryStream out;
    f.gif.serialize(out);
    REQUIRE(out.ok());
    Fix g;
    MemoryStream in(out.data());
    g.gif.serialize(in);
    REQUIRE(in.ok());
    CHECK((g.stat() & GI::stat::APATH_MASK) == (3u << GI::stat::APATH_SHIFT));
    std::vector<u128> last = {qd(0x2, R::TEXA)};
    CHECK(g.push(3, last) == 1);
    CHECK(g.gs.regs().r[R::TEXA] == 2);
    CHECK(g.stat() == 0);
}

// --- M5 (lane D): path-free notifications, arbitration, image-active, masking -------

namespace {

/// Records every notify_free delivery; `retry[path]` is pushed on that path
/// from inside the hook (what Machine's VU1 / VIF1 / DMAC do), once.
struct HookFix : Fix {
    std::vector<unsigned> calls;
    std::vector<u128> retry[4];
    size_t accepted[4]{};
    HookFix() { gif.set_path_free_hook(this, &HookFix::on_free); }
    static void on_free(void* self, unsigned path) {
        auto* h = static_cast<HookFix*>(self);
        h->calls.push_back(path);
        if (path < 4 && !h->retry[path].empty()) {
            std::vector<u128> v;
            v.swap(h->retry[path]);
            const size_t n = h->gif.push(path, std::span<const u128>(v));
            h->accepted[path] += n;
            if (n < v.size()) h->retry[path].assign(v.begin() + static_cast<std::ptrdiff_t>(n), v.end());
        }
    }
};

std::vector<u128> texa_packet(u32 v, bool eop = true) { return {tag(1, eop, GT::FLG_PACKED, 1, 0xE), qd(v, R::TEXA)}; }

}  // namespace

TEST_CASE("GIF: a refused path is notified after the owner's EOP, outside push, and may push from the hook") {
    HookFix f;
    CHECK(f.push(3, {tag(1, true, GT::FLG_PACKED, 1, 0xE)}) == 1);  // PATH3 mid-packet
    CHECK(f.push(2, texa_packet(7)) == 0);
    CHECK(f.calls.empty());
    f.retry[2] = texa_packet(7);
    // PATH3's last quadword releases the GIF; the hook runs after push(3)
    // has returned its own count and its nested push(2) is accepted.
    CHECK(f.push(3, {qd(1, R::TEXA)}) == 1);
    REQUIRE(f.calls.size() == 1);
    CHECK(f.calls[0] == 2);
    CHECK(f.accepted[2] == 2);
    CHECK(f.gs.regs().r[R::TEXA] == 7);
    CHECK(f.stat() == 0);
    // No refusal, no notification.
    CHECK(f.push(3, texa_packet(8)) == 2);
    CHECK(f.calls.size() == 1);
}

TEST_CASE("GIF: notifications go PATH1 first; a path refused again is notified at the next release") {
    HookFix f;
    CHECK(f.push(3, {tag(1, true, GT::FLG_PACKED, 1, 0xE)}) == 1);
    CHECK(f.push(2, texa_packet(2)) == 0);
    CHECK(f.push(1, texa_packet(1)) == 0);
    CHECK((f.stat() & (GI::stat::P1Q | GI::stat::P2Q)) == (GI::stat::P1Q | GI::stat::P2Q));
    // PATH1's hook sends only the tag of its packet: it keeps the GIF, so
    // PATH2's retry (notified second) is refused again.
    f.retry[1] = {tag(1, true, GT::FLG_PACKED, 1, 0xE)};
    f.retry[2] = texa_packet(2);
    CHECK(f.push(3, {qd(3, R::TEXA)}) == 1);
    REQUIRE(f.calls.size() == 2);
    CHECK(f.calls[0] == 1);
    CHECK(f.calls[1] == 2);
    CHECK(f.accepted[2] == 0);
    CHECK((f.stat() & GI::stat::APATH_MASK) == (1u << GI::stat::APATH_SHIFT));
    CHECK((f.stat() & GI::stat::P2Q) != 0);
    // PATH1 finishes: PATH2 is told again and gets through.
    CHECK(f.push(1, {qd(1, R::TEXA)}) == 1);
    REQUIRE(f.calls.size() == 3);
    CHECK(f.calls[2] == 2);
    CHECK(f.accepted[2] == 2);
    CHECK(f.gs.regs().r[R::TEXA] == 2);
    CHECK(f.gif.idle());
}

TEST_CASE("GIF: a path held at a packet boundary for a higher-priority waiter is notified after it") {
    HookFix f;
    CHECK(f.push(3, {tag(1, true, GT::FLG_PACKED, 1, 0xE)}) == 1);
    CHECK(f.push(1, texa_packet(1)) == 0);
    f.retry[1] = texa_packet(1);
    // PATH3 finishes its packet and would chain another: held; PATH1 is
    // served from the hook, then PATH3 is told to retry.
    std::vector<u128> p3 = {qd(3, R::TEXA), tag(1, true, GT::FLG_PACKED, 1, 0xE), qd(4, R::TEXA)};
    CHECK(f.push(3, p3) == 1);
    REQUIRE(f.calls.size() == 2);
    CHECK(f.calls[0] == 1);
    CHECK(f.calls[1] == 3);
    CHECK(f.accepted[1] == 2);
    CHECK(f.gs.regs().r[R::TEXA] == 1);
    CHECK(f.push(3, std::vector<u128>(p3.begin() + 1, p3.end())) == 2);
    CHECK(f.gs.regs().r[R::TEXA] == 4);
    CHECK(f.gif.idle());
}

TEST_CASE("GIF: PSE clear, RST, M3R lift and MSKPATH3 lift notify the refused paths") {
    HookFix f;
    f.gif.write32(GI::CTRL, GI::ctrl::PSE);
    CHECK(f.push(2, texa_packet(1)) == 0);
    CHECK(f.push(3, texa_packet(1)) == 0);
    f.retry[2] = texa_packet(2);
    f.retry[3] = texa_packet(3);
    f.gif.write32(GI::CTRL, 0);
    REQUIRE(f.calls.size() == 2);
    CHECK(f.calls[0] == 2);
    CHECK(f.calls[1] == 3);
    CHECK(f.accepted[2] == 2);
    CHECK(f.accepted[3] == 2);
    CHECK(f.gs.regs().r[R::TEXA] == 3);

    // RST: the refused path is woken even though its waiting flag is reset.
    f.calls.clear();
    CHECK(f.push(3, {tag(2, true, GT::FLG_PACKED, 1, 0xE)}) == 1);
    CHECK(f.push(1, texa_packet(1)) == 0);
    f.gif.write32(GI::CTRL, GI::ctrl::RST);
    REQUIRE(f.calls.size() == 1);
    CHECK(f.calls[0] == 1);
    CHECK(f.stat() == 0);

    // M3R: PATH3 refused while set, notified when it clears.
    f.calls.clear();
    f.gif.write32(GI::MODE, GI::mode::M3R);
    CHECK(f.push(3, texa_packet(5)) == 0);
    f.gif.write32(GI::MODE, GI::mode::IMT);  // still refused paths only get told on the lift
    REQUIRE(f.calls.size() == 1);
    CHECK(f.calls[0] == 3);
    // MSKPATH3: the same, but not while GIF_MODE.M3R still masks it.
    f.calls.clear();
    f.gif.set_path3_vif_mask(true);
    CHECK(f.push(3, texa_packet(5)) == 0);
    f.gif.write32(GI::MODE, GI::mode::M3R);
    f.gif.set_path3_vif_mask(false);
    CHECK(f.calls.empty());
    f.gif.write32(GI::MODE, 0);
    REQUIRE(f.calls.size() == 1);
    CHECK(f.calls[0] == 3);
    // A PATH3 refused because of the mask is not woken at another path's EOP.
    f.calls.clear();
    f.gif.set_path3_vif_mask(true);
    CHECK(f.push(3, texa_packet(6)) == 0);
    CHECK(f.push(2, texa_packet(6)) == 2);
    CHECK(f.calls.empty());
    f.gif.set_path3_vif_mask(false);
    REQUIRE(f.calls.size() == 1);
    CHECK(f.calls[0] == 3);
}

TEST_CASE("GIF: MSKPATH3 only stops PATH3 at a packet boundary; a mid-packet PATH3 keeps its packet") {
    HookFix f;
    CHECK(f.push(3, {tag(2, false, GT::FLG_PACKED, 1, 0xE), qd(1, R::TEXA)}) == 2);
    f.gif.set_path3_vif_mask(true);
    CHECK(f.gif.path_busy(3));
    // The rest of this tag and the EOP tag of the same packet still go
    // through; the next packet does not.
    std::vector<u128> rest = {qd(2, R::TEXA), tag(1, true, GT::FLG_PACKED, 1, 0xE), qd(3, R::TEXA),
                              tag(1, true, GT::FLG_PACKED, 1, 0xE), qd(4, R::TEXA)};
    CHECK(f.push(3, rest) == 3);
    CHECK(f.gs.regs().r[R::TEXA] == 3);
    CHECK(!f.gif.path_busy(3));
    CHECK((f.stat() & (GI::stat::P3Q | GI::stat::M3P)) == (GI::stat::P3Q | GI::stat::M3P));
    CHECK(f.calls.empty());
    f.gif.set_path3_vif_mask(false);
    REQUIRE(f.calls.size() == 1);
    CHECK(f.push(3, std::vector<u128>(rest.begin() + 3, rest.end())) == 2);
    CHECK(f.gs.regs().r[R::TEXA] == 4);
}

TEST_CASE("GIF: path_busy and path3_image_active follow the packet state") {
    Fix f;
    CHECK(!f.gif.path_busy(1));
    CHECK(!f.gif.path_busy(3));
    CHECK(!f.gif.path_busy(0));
    CHECK(!f.gif.path_busy(7));
    CHECK(!f.gif.path3_image_active());
    // PACKED on PATH3 mid-packet: busy, not IMAGE.
    CHECK(f.push(3, {tag(1, false, GT::FLG_PACKED, 1, 0xE)}) == 1);
    CHECK(f.gif.path_busy(3));
    CHECK(!f.gif.path_busy(2));
    CHECK(!f.gif.path3_image_active());
    CHECK(f.push(3, {qd(1, R::TEXA)}) == 1);  // tag done, packet (no EOP) goes on
    CHECK(f.gif.path_busy(3));
    CHECK(!f.gif.path3_image_active());
    // An IMAGE tag of 2 quadwords (data dropped: no transfer active).
    FILE* old = g_log.sink();
    g_log.set_sink(nullptr);
    CHECK(f.push(3, {tag(2, true, GT::FLG_IMAGE, 0, 0)}) == 1);
    CHECK(f.gif.path3_image_active());
    CHECK(f.push(3, {qw(1, 2, 3, 4)}) == 1);
    CHECK(f.gif.path3_image_active());
    CHECK(f.push(3, {qw(5, 6, 7, 8)}) == 1);
    g_log.set_sink(old);
    CHECK(!f.gif.path3_image_active());
    CHECK(!f.gif.path_busy(3));
    // IMAGE2 (FLG 3) counts too; IMAGE on another path does not.
    CHECK(f.push(3, {tag(1, true, GT::FLG_IMAGE2, 0, 0)}) == 1);
    CHECK(f.gif.path3_image_active());
    g_log.set_sink(nullptr);
    CHECK(f.push(3, {qw(0, 0, 0, 0)}) == 1);
    CHECK(f.push(2, {tag(1, true, GT::FLG_IMAGE, 0, 0)}) == 1);
    CHECK(!f.gif.path3_image_active());
    CHECK(f.gif.path_busy(2));
    CHECK(f.push(2, {qw(0, 0, 0, 0)}) == 1);
    g_log.set_sink(old);
    CHECK(!f.gif.path_busy(2));
}

// M12 S4 (DECISIONS #125): VIF1's FLUSH / FLUSHA / DIRECTHL waits hear of a
// packet end or a PATH3 IMAGE tag's end through the state hook, even when no
// GIF path was refused (no path notification at all).
TEST_CASE("GIF: the state hook fires at a PATH3 IMAGE tag's end and at a packet end") {
    Fix f;
    unsigned fired = 0;
    f.gif.set_state_hook(&fired, [](void* self) { ++*static_cast<unsigned*>(self); });
    FILE* old = g_log.sink();
    g_log.set_sink(nullptr);
    // A PATH3 packet: an IMAGE tag (no EOP) of 1 quadword, then a PACKED tag with EOP.
    CHECK(f.push(3, {tag(1, false, GT::FLG_IMAGE, 0, 0)}) == 1);
    CHECK(fired == 0);
    CHECK(f.push(3, {qw(1, 2, 3, 4)}) == 1);  // the IMAGE data ends; the packet goes on
    g_log.set_sink(old);
    CHECK(!f.gif.path3_image_active());
    CHECK(f.gif.path_busy(3));
    CHECK(fired == 1);
    CHECK(f.push(3, texa_packet(5)) == 2);  // EOP
    CHECK(fired == 2);
    CHECK(!f.gif.path_busy(3));
    // A PACKED tag without EOP on PATH2 ends no packet: nothing.
    CHECK(f.push(2, texa_packet(6, false)) == 2);
    CHECK(fired == 2);
}

TEST_CASE("GIF: per-path primitive counters") {
    Fix f;
    const u64 regs = 0x0 | 0x5 << 4;  // PRIM, XYZ2
    std::vector<u128> pts = {tag(2, true, GT::FLG_PACKED, 2, regs), qw(prim_type::POINT, 0, 0, 0), qw(0, 0, 0, 0),
                             qw(prim_type::POINT, 0, 0, 0), qw(0x10, 0x10, 0, 0)};
    CHECK(f.push(2, pts) == pts.size());
    CHECK(f.gif.prims_by_path(2) == 2);
    CHECK(f.push(3, pts) == pts.size());
    CHECK(f.gif.prims_by_path(3) == 2);
    CHECK(f.gif.prims_by_path(1) == 0);
    CHECK(f.gif.prims_by_path(9) == 0);
}

TEST_CASE("GIF: save state v2 round trip keeps waiting paths notifiable") {
    Fix f;
    CHECK(f.push(3, {tag(1, true, GT::FLG_PACKED, 1, 0xE)}) == 1);
    CHECK(f.push(2, texa_packet(9)) == 0);
    MemoryStream out;
    f.gif.serialize(out);
    REQUIRE(out.ok());
    HookFix g;
    MemoryStream in(out.data());
    g.gif.serialize(in);
    REQUIRE(in.ok());
    g.retry[2] = texa_packet(9);
    CHECK(g.push(3, {qd(1, R::TEXA)}) == 1);
    REQUIRE(g.calls.size() == 1);
    CHECK(g.calls[0] == 2);
    CHECK(g.gs.regs().r[R::TEXA] == 9);
}

// --- M8 (lane T): the PATH3 FIFO ---------------------------------------------------

namespace {
std::vector<u128> texa_run(u32 n) {  // one PACKED A+D packet: n TEXA writes 1..n
    std::vector<u128> v = {tag(n, true, GT::FLG_PACKED, 1, 0xE)};
    for (u32 i = 1; i <= n; ++i) v.push_back(qd(i, R::TEXA));
    return v;
}
u32 fqc(u32 stat) { return (stat & GI::stat::FQC_MASK) >> GI::stat::FQC_SHIFT; }
}  // namespace

TEST_CASE("GIF FIFO: PATH3 input queues up to 16 quadwords while masked (FQC, P3Q); the lift drains it before the hook") {
    HookFix f;
    f.gif.set_path3_vif_mask(true);
    const std::vector<u128> pk = texa_run(19);
    CHECK(f.gif.path3_in(pk) == 16u);
    CHECK(fqc(f.stat()) == 16u);
    CHECK((f.stat() & GI::stat::P3Q) != 0);
    CHECK(f.gs.regs().r[R::TEXA] == 0u);
    CHECK(f.gif.path3_in(std::span<const u128>(pk).subspan(16)) == 0u);  // full
    CHECK(f.calls.empty());
    f.retry[3] = std::vector<u128>(pk.begin() + 16, pk.end());  // the DMAC's refill
    f.gif.set_path3_vif_mask(false);
    REQUIRE(f.calls.size() == 1u);
    CHECK(f.calls[0] == 3u);
    CHECK(f.accepted[3] == 4u);
    CHECK(f.gs.regs().r[R::TEXA] == 19u);
    CHECK(fqc(f.stat()) == 0u);
    CHECK(f.stat() == 0u);
}

TEST_CASE("GIF FIFO: PATH3 data queues behind another path's packet and drains at its EOP, in order") {
    HookFix f;
    CHECK(f.push(2, {tag(1, true, GT::FLG_PACKED, 1, 0xE)}) == 1);  // PATH2 owns the GIF
    CHECK(f.gif.path3_in(texa_run(2)) == 3u);
    CHECK(fqc(f.stat()) == 3u);
    CHECK(f.gif.path_busy(3));
    CHECK_FALSE(f.gif.idle());
    // More PATH3 input goes behind the queue, never around it.
    CHECK(f.gif.path3_in(texa_run(1)) == 2u);
    CHECK(fqc(f.stat()) == 5u);
    CHECK(f.push(2, {qd(0x77, R::FOGCOL)}) == 1);  // PATH2's EOP
    CHECK(f.gs.regs().r[R::FOGCOL] == 0x77u);
    CHECK(f.gs.regs().r[R::TEXA] == 1u);  // the second packet (TEXA 1) ran last
    CHECK(fqc(f.stat()) == 0u);
    CHECK(f.gif.idle());
}

TEST_CASE("GIF FIFO: register writes queue while masked, are dropped only when full; RST empties it; save/load keeps it") {
    Fix f;
    g_counters.clear();
    f.gif.set_path3_vif_mask(true);
    const std::vector<u128> pk = texa_run(16);  // 17 quadwords
    for (const u128& q : pk) f.gif.write128(GI::FIFO, q);
    CHECK(fqc(f.stat()) == 16u);
    CHECK(g_counters.get(Cat::gs_reg, 0x2001u) == 1u);  // the 17th was dropped

    MemoryStream out;
    f.gif.serialize(out);
    REQUIRE(out.ok());
    Fix g;
    MemoryStream in(out.data());
    g.gif.serialize(in);
    REQUIRE(in.ok());
    CHECK(fqc(g.stat()) == 16u);
    g.gif.set_path3_vif_mask(false);
    CHECK(g.gs.regs().r[R::TEXA] == 15u);
    CHECK(fqc(g.stat()) == 0u);

    f.gif.write32(GI::CTRL, GI::ctrl::RST);
    CHECK(fqc(f.stat()) == 0u);
    f.gif.set_path3_vif_mask(false);
    CHECK(f.gs.regs().r[R::TEXA] == 0u);
}
