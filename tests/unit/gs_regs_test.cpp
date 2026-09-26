// GS front end tests (lane G): vertex queue + drawing kick for every
// primitive type, attribute selection, register side effects, and the
// privileged register block (CSR events, IMR, the INTC GS line).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <vector>

#include "common/counters.h"
#include "common/savestate.h"
#include "ee/ee_intc.h"
#include "ee/ee_regs.h"
#include "gs/gs.h"
#include "gs/gs_mem.h"
#include "gs/gs_raster.h"

using namespace ps2;
using namespace ps2::gs;

namespace {

namespace G = ::ps2::ee::gs;
namespace R = ::ps2::ee::gs::reg;
namespace IC = ::ps2::ee::intc;

struct RecRaster final : public Rasterizer {
    std::vector<Prim> prims;
    void draw(const Prim& p, const GsRegs&, GsMemory&) override { prims.push_back(p); }
};

struct Fix {
    GsMemory mem;
    RecRaster rast;
    ee::Intc intc{ee::IrqLine{}};
    Gs gs{mem, rast, intc};
    Fix() {
        intc.reset();
        gs.reset();
    }
    /// XYZ2 at (x, y) in whole pixels (12.4), z as given.
    void xyz2(u32 x, u32 y, u32 z = 0) { gs.write_reg(R::XYZ2, u64{x << 4} | u64{y << 4} << 16 | u64{z} << 32); }
    void xyz3(u32 x, u32 y) { gs.write_reg(R::XYZ3, u64{x << 4} | u64{y << 4} << 16); }
    void prim(u32 v) { gs.write_reg(R::PRIM, v); }
    std::vector<Prim>& p() { return rast.prims; }
    u64 csr() { return gs.read(G::CSR, 8); }
};

u32 px(const Vertex& v) { return v.x >> 4; }

}  // namespace

TEST_CASE("GS regs: point, line, triangle and sprite kick after 1/2/3/2 vertices") {
    Fix f;
    f.prim(prim_type::POINT);
    f.xyz2(1, 1);
    REQUIRE(f.p().size() == 1);
    CHECK(f.p()[0].type == prim_type::POINT);
    CHECK(f.p()[0].nverts == 1);

    f.prim(prim_type::LINE);
    f.xyz2(1, 0);
    CHECK(f.p().size() == 1);
    f.xyz2(2, 0);
    REQUIRE(f.p().size() == 2);
    CHECK(f.p()[1].type == prim_type::LINE);
    CHECK(px(f.p()[1].v[0]) == 1);
    CHECK(px(f.p()[1].v[1]) == 2);
    f.xyz2(3, 0);
    CHECK(f.p().size() == 2);  // a new line needs two fresh vertices

    f.prim(prim_type::TRIANGLE);
    f.xyz2(1, 0);
    f.xyz2(2, 0);
    CHECK(f.p().size() == 2);
    f.xyz2(3, 0);
    REQUIRE(f.p().size() == 3);
    CHECK(f.p()[2].type == prim_type::TRIANGLE);
    CHECK(f.p()[2].nverts == 3);
    CHECK(px(f.p()[2].v[2]) == 3);
    f.xyz2(4, 0);
    f.xyz2(5, 0);
    f.xyz2(6, 0);
    REQUIRE(f.p().size() == 4);
    CHECK(px(f.p()[3].v[0]) == 4);

    f.prim(prim_type::SPRITE);
    f.xyz2(0, 0);
    f.xyz2(8, 8);
    REQUIRE(f.p().size() == 5);
    CHECK(f.p()[4].type == prim_type::SPRITE);
    CHECK(f.p()[4].nverts == 2);
    CHECK(px(f.p()[4].v[1]) == 8);
}

TEST_CASE("GS regs: line strips, triangle strips and fans split in kick order") {
    Fix f;
    f.prim(prim_type::LINE_STRIP);
    for (u32 i = 1; i <= 4; ++i) f.xyz2(i, 0);
    REQUIRE(f.p().size() == 3);
    for (unsigned i = 0; i < 3; ++i) {
        CHECK(f.p()[i].type == prim_type::LINE);
        CHECK(px(f.p()[i].v[0]) == i + 1);
        CHECK(px(f.p()[i].v[1]) == i + 2);
    }
    f.p().clear();

    f.prim(prim_type::TRIANGLE_STRIP);
    for (u32 i = 1; i <= 5; ++i) f.xyz2(i, 0);
    REQUIRE(f.p().size() == 3);
    for (unsigned i = 0; i < 3; ++i) {
        CHECK(f.p()[i].type == prim_type::TRIANGLE);
        CHECK(px(f.p()[i].v[0]) == i + 1);
        CHECK(px(f.p()[i].v[1]) == i + 2);
        CHECK(px(f.p()[i].v[2]) == i + 3);
    }
    f.p().clear();

    f.prim(prim_type::TRIANGLE_FAN);
    for (u32 i = 1; i <= 5; ++i) f.xyz2(i, 0);
    REQUIRE(f.p().size() == 3);
    for (unsigned i = 0; i < 3; ++i) {
        CHECK(f.p()[i].type == prim_type::TRIANGLE);
        CHECK(px(f.p()[i].v[0]) == 1);  // the centre stays
        CHECK(px(f.p()[i].v[1]) == i + 2);
        CHECK(px(f.p()[i].v[2]) == i + 3);
    }
}

TEST_CASE("GS regs: XYZ3 latches without a kick; PRIM resets the queue") {
    Fix f;
    f.prim(prim_type::TRIANGLE_STRIP);
    f.xyz2(1, 0);
    f.xyz2(2, 0);
    f.xyz3(3, 0);  // would complete a triangle: queue advances, nothing drawn
    CHECK(f.p().empty());
    f.xyz2(4, 0);
    REQUIRE(f.p().size() == 1);
    CHECK(px(f.p()[0].v[0]) == 2);
    CHECK(px(f.p()[0].v[1]) == 3);
    CHECK(px(f.p()[0].v[2]) == 4);

    f.prim(prim_type::TRIANGLE);
    f.xyz2(1, 0);
    f.xyz2(2, 0);
    f.prim(prim_type::TRIANGLE);  // drops the two queued vertices
    f.xyz2(3, 0);
    f.xyz2(4, 0);
    CHECK(f.p().size() == 1);
    f.xyz2(5, 0);
    REQUIRE(f.p().size() == 2);
    CHECK(px(f.p()[1].v[0]) == 3);

    // XYZF3 in a point list: nothing drawn.
    f.prim(prim_type::POINT);
    f.gs.write_reg(R::XYZF3, 0x10);
    CHECK(f.p().size() == 2);
}

TEST_CASE("GS regs: vertices latch RGBAQ, Q, ST, UV and FOG; XYZF2's F overrides FOG") {
    Fix f;
    f.prim(prim_type::POINT);
    f.gs.write_reg(R::RGBAQ, 0x40000000'44332211ull);
    f.gs.write_reg(R::ST, 0x3F000000'3E800000ull);
    f.gs.write_reg(R::UV, 0x1234ull | 0x0567ull << 16);
    f.gs.write_reg(R::FOG, 0x77ull << 56);
    f.xyz2(5, 6, 0xCAFEBABE);
    REQUIRE(f.p().size() == 1);
    const Vertex& v = f.p()[0].v[0];
    CHECK(v.r == 0x11);
    CHECK(v.g == 0x22);
    CHECK(v.b == 0x33);
    CHECK(v.a == 0x44);
    CHECK(v.q == 0x40000000u);  // RGBAQ.Q
    CHECK(v.s == 0x3E800000u);
    CHECK(v.t == 0x3F000000u);
    CHECK(v.u == 0x1234);
    CHECK(v.v == 0x0567);
    CHECK(v.fog == 0x77);
    CHECK(v.z == 0xCAFEBABEu);
    CHECK(v.x == 5 << 4);
    CHECK(v.y == 6 << 4);

    f.gs.set_q(0x3FC00000u);  // PACKED ST's Q
    f.gs.write_reg(R::XYZF2, 0x10ull | 0x20ull << 16 | 0xABCDEFull << 32 | 0x99ull << 56);
    REQUIRE(f.p().size() == 2);
    CHECK(f.p()[1].v[0].q == 0x3FC00000u);
    CHECK(f.p()[1].v[0].fog == 0x99);
    CHECK(f.p()[1].v[0].z == 0xABCDEFu);
    CHECK(f.gs.regs().r[R::FOG] == 0x99ull << 56);
}

TEST_CASE("GS regs: attributes come from PRIM or PRMODE per PRMODECONT; flat vs Gouraud pass through") {
    Fix f;
    f.gs.write_reg(R::PRMODECONT, 1);
    f.prim(prim_type::LINE | f::IIP | f::TME | f::CTXT);
    f.gs.write_reg(R::RGBAQ, 0x000000FF);
    f.xyz2(0, 0);
    f.gs.write_reg(R::RGBAQ, 0x0000FF00);
    f.xyz2(1, 0);
    REQUIRE(f.p().size() == 1);
    CHECK(f.p()[0].attr == (f::IIP | f::TME | f::CTXT));
    CHECK(f.p()[0].ctx() == 1);
    CHECK(f.p()[0].v[0].r == 0xFF);  // per-vertex colours reach the rasterizer
    CHECK(f.p()[0].v[1].g == 0xFF);

    f.gs.write_reg(R::PRMODE, f::ABE | f::FST | 0x7);  // PRMODE's type bits are ignored
    f.gs.write_reg(R::PRMODECONT, 0);
    f.prim(prim_type::SPRITE | f::IIP);
    f.xyz2(0, 0);
    f.xyz2(1, 1);
    REQUIRE(f.p().size() == 2);
    CHECK(f.p()[1].type == prim_type::SPRITE);
    CHECK(f.p()[1].attr == (f::ABE | f::FST));
    CHECK(f.p()[1].ctx() == 0);
}

TEST_CASE("GS regs: PRIM type 7 is counted and draws nothing") {
    Fix f;
    const u64 before = g_counters.get(Cat::gs_reg, 0x1000u);
    f.prim(prim_type::PROHIBITED);
    f.xyz2(0, 0);
    f.xyz2(1, 0);
    f.xyz2(2, 0);
    CHECK(f.p().empty());
    CHECK(g_counters.get(Cat::gs_reg, 0x1000u) == before + 3);
}

TEST_CASE("GS regs: registers store raw; holes and out-of-range ids are counted and ignored") {
    Fix f;
    f.gs.write_reg(R::SCANMSK, 2);
    f.gs.write_reg(R::DIMX, 0x1234567812345678ull);
    f.gs.write_reg(R::MIPTBP1_2, 0xABCull);
    CHECK(f.gs.regs().r[R::SCANMSK] == 2);
    CHECK(f.gs.regs().r[R::DIMX] == 0x1234567812345678ull);
    CHECK(f.gs.regs().r[R::MIPTBP1_2] == 0xABCull);

    // Undefined addresses (a hole, above the map, the 0x7F padding NOP) are
    // hardware no-ops: counted as information, never as unimplemented.
    g_counters.clear();
    const u64 before = f.gs.prims_drawn();
    f.gs.write_reg(0x0B, 5);
    f.gs.write_reg(0x0B, 5);
    f.gs.write_reg(0x70, 5);
    f.gs.write_reg(0x7F, 0xFFFF'FFFF'FFFF'FFFFull);
    CHECK(f.gs.regs().r[0x0B] == 0);
    CHECK(f.gs.prims_drawn() == before);
    CHECK(g_counters.get(Cat::gs_undef, 0x0B) == 2);
    CHECK(g_counters.get(Cat::gs_undef, 0x70) == 1);
    CHECK(g_counters.get(Cat::gs_undef, 0x7F) == 1);
    CHECK(g_counters.total(Cat::gs_reg) == 0);
    CHECK(!g_counters.any_unimpl());

    // RGBAQ sets the internal Q.
    f.gs.write_reg(R::RGBAQ, 0x41000000'00000000ull);
    CHECK(f.gs.regs().q == 0x41000000u);
}

TEST_CASE("GS regs: TEX2 merges PSM and CLUT fields into the context's TEX0") {
    Fix f;
    const u64 tex0 = 0x0000000F'FFFFFFFFull;  // TBP0/TBW/PSM/TW/TH/TCC... bits 35..0 set
    f.gs.write_reg(R::TEX0_2, tex0);
    const u64 tex2 = (u64{psm::T8} << 20) | (u64{0x1ABC} << 37) | (u64{2} << 61) | 0x3FFFull;  // TBP0 ignored
    f.gs.write_reg(R::TEX2_2, tex2);
    const u64 t = f.gs.regs().r[R::TEX0_2];
    CHECK(f::tex0_psm(t) == psm::T8);
    CHECK(f::tex0_cbp(t) == 0x1ABCu);
    CHECK(f::tex0_cld(t) == 2u);
    CHECK(f::tex0_tbp0(t) == 0x3FFFu);  // from TEX0
    CHECK(f::tex0_tbw(t) == 0x3Fu);
    CHECK(f.gs.regs().r[R::TEX2_2] == tex2);
    CHECK(f.gs.regs().r[R::TEX0_1] == 0);
}

TEST_CASE("GS regs: TRXDIR starts, completes and cancels transfers") {
    Fix f;
    // An invalid PSM cannot start a host->local transfer; it is counted.
    const u64 before = g_counters.get(Cat::gs_reg, 0x1001u);
    f.gs.write_reg(R::BITBLTBUF, u64{0x3F} << 56);
    f.gs.write_reg(R::TRXREG, 4ull | 4ull << 32);
    f.gs.write_reg(R::TRXDIR, 0);
    CHECK_FALSE(f.gs.trx_active());
    CHECK(g_counters.get(Cat::gs_reg, 0x1001u) == before + 1);
    CHECK(f.gs.image_write(std::span<const u8>()) == 0);
    // HWREG outside a transfer is dropped (counted).
    const u64 hw = g_counters.get(Cat::gs_reg, 0x1002u);
    f.gs.write_reg(R::HWREG, 0x1122334455667788ull);
    CHECK(g_counters.get(Cat::gs_reg, 0x1002u) == hw + 1);

    const u64 bitblt = (u64{1} << 48) | (u64{psm::CT32} << 56);
    GsMemory::Trx probe;
    if (!GsMemory::trx_begin(probe, 0, bitblt, 0, 2ull | 1ull << 32)) {
        MESSAGE("GsMemory transfers not implemented yet (lane M); HWREG content check skipped");
        return;
    }
    f.gs.write_reg(R::BITBLTBUF, bitblt);
    f.gs.write_reg(R::TRXPOS, 0);
    f.gs.write_reg(R::TRXREG, 2ull | 1ull << 32);
    f.gs.write_reg(R::TRXDIR, 0);
    CHECK(f.gs.trx_active());
    f.gs.write_reg(R::HWREG, 0x00000022'00000011ull);  // two CT32 pixels
    CHECK_FALSE(f.gs.trx_active());
    CHECK(f.mem.read(psm::CT32, 0, 1, 0, 0) == 0x11u);
    CHECK(f.mem.read(psm::CT32, 0, 1, 1, 0) == 0x22u);

    f.gs.write_reg(R::TRXDIR, 0);
    CHECK(f.gs.trx_active());
    f.gs.write_reg(R::TRXDIR, 3);  // cancel
    CHECK_FALSE(f.gs.trx_active());
}

TEST_CASE("GS regs: SIGNAL, LABEL and FINISH") {
    Fix f;
    f.gs.write_reg(R::SIGNAL, 0x0000FFFF'12345678ull);  // IDMSK low 16 bits
    CHECK((f.gs.read(G::SIGLBLID, 8) & 0xFFFFFFFFu) == 0x5678u);
    CHECK((f.csr() & G::csr::SIGNAL) != 0);
    f.gs.write_reg(R::SIGNAL, 0xFFFF0000'ABCD9999ull);
    CHECK((f.gs.read(G::SIGLBLID, 8) & 0xFFFFFFFFu) == 0xABCD5678u);

    f.gs.write_reg(R::LABEL, 0xFFFFFFFF'CAFEF00Dull);
    CHECK(f.gs.read(G::SIGLBLID, 8) == 0xCAFEF00D'ABCD5678ull);
    f.gs.write_reg(R::LABEL, 0x000000FF'00000011ull);
    CHECK(f.gs.read(G::SIGLBLID + 4, 4) == 0xCAFEF011u);
    CHECK((f.csr() & G::csr::FINISH) == 0);  // LABEL raises no event

    f.gs.write_reg(R::FINISH, 0);
    CHECK((f.csr() & G::csr::FINISH) != 0);
}

TEST_CASE("GS regs: CSR events clear by writing 1; IMR masking and the INTC GS line") {
    Fix f;
    f.gs.put_imr(G::imr::MASK_ALL | G::imr::RESERVED_ONES);
    f.gs.write_reg(R::FINISH, 0);
    CHECK((f.csr() & G::csr::FINISH) != 0);
    CHECK_FALSE(f.intc.pending(IC::GS));  // masked

    // Unmasking an already-set event raises the line.
    f.gs.write(G::IMR, 8, (G::imr::MASK_ALL & ~G::imr::FINISHMSK) | G::imr::RESERVED_ONES);
    CHECK(f.intc.pending(IC::GS));
    CHECK(f.gs.read(G::IMR, 8) == ((G::imr::MASK_ALL & ~G::imr::FINISHMSK) | G::imr::RESERVED_ONES));
    f.intc.ack(IC::GS);

    // Setting an already-set event is not a new edge.
    f.gs.write_reg(R::FINISH, 0);
    CHECK_FALSE(f.intc.pending(IC::GS));

    // Write 1 clears only that event.
    f.gs.write_reg(R::SIGNAL, 0);
    f.gs.write(G::CSR, 8, G::csr::FINISH);
    CHECK((f.csr() & G::csr::FINISH) == 0);
    CHECK((f.csr() & G::csr::SIGNAL) != 0);
    f.gs.write(G::CSR, 8, G::csr::SIGNAL);
    CHECK((f.csr() & G::csr::EVENT_MASK) == 0);

    // A fresh unmasked event raises the line.
    f.gs.write_reg(R::FINISH, 0);
    CHECK(f.intc.pending(IC::GS));
}

TEST_CASE("GS regs: VSINT on vblank, FIELD/NFIELD follow the field parity") {
    Fix f;
    f.gs.put_imr(G::imr::MASK_ALL);
    f.gs.on_vblank_start(1);
    CHECK((f.csr() & G::csr::VSINT) != 0);
    CHECK((f.csr() & G::csr::FIELD) != 0);
    CHECK((f.csr() & G::csr::NFIELD) != 0);
    CHECK_FALSE(f.intc.pending(IC::GS));
    f.gs.write(G::CSR, 4, G::csr::VSINT);
    f.gs.put_imr(G::imr::MASK_ALL & ~G::imr::VSMSK);
    CHECK_FALSE(f.intc.pending(IC::GS));  // nothing pending to unmask
    f.gs.on_vblank_start(2);
    CHECK((f.csr() & (G::csr::FIELD | G::csr::NFIELD)) == 0);
    CHECK(f.intc.pending(IC::GS));
    f.gs.on_vblank_end(2);
    CHECK((f.csr() & G::csr::VSINT) != 0);
}

TEST_CASE("GS regs: CSR reads FIFO empty, REV/ID != 1, FLUSH accepted") {
    Fix f;
    const u64 c = f.csr();
    CHECK((c & G::csr::FIFO_MASK) == G::csr::FIFO_EMPTY);
    CHECK(((c & G::csr::REV_MASK) >> G::csr::REV_SHIFT) != 1u);
    CHECK((c & (G::csr::REV_MASK | G::csr::ID_MASK)) == Gs::kCsrRevId);
    CHECK(f.gs.read(G::CSR, 4) == static_cast<u32>(c));
    CHECK(f.gs.read(G::CSR + 2, 2) == ((c >> 16) & 0xFFFFu));
    f.gs.write(G::CSR, 8, G::csr::FLUSH | G::csr::REV_MASK | G::csr::FIELD);  // read-only bits ignored
    CHECK(f.csr() == c);
}

TEST_CASE("GS regs: CSR RESET clears the drawing state only") {
    Fix f;
    f.gs.write(G::DISPFB1, 8, 0x1234);
    f.gs.write_reg(R::FRAME_1, 0x55);
    f.gs.write_reg(R::FINISH, 0);
    f.prim(prim_type::TRIANGLE);
    f.xyz2(1, 0);
    f.xyz2(2, 0);
    f.gs.write(G::CSR, 8, G::csr::RESET);
    CHECK(f.gs.regs().r[R::FRAME_1] == 0);
    CHECK(f.gs.regs().r[R::PRIM] == 0);
    CHECK(f.gs.read(G::DISPFB1, 8) == 0x1234u);
    CHECK((f.csr() & G::csr::FINISH) != 0);
    // The queue is empty: the two vertices queued before the reset are gone.
    f.prim(prim_type::TRIANGLE);
    f.xyz2(3, 0);
    f.xyz2(4, 0);
    CHECK(f.p().empty());
    f.xyz2(5, 0);
    REQUIRE(f.p().size() == 1);
    CHECK(px(f.p()[0].v[0]) == 3);
}

TEST_CASE("GS regs: privileged registers read back, including 32-bit halves") {
    Fix f;
    const u32 regs[] = {G::PMODE,  G::SMODE1, G::SMODE2, G::SRFSH,   G::SYNCH1, G::SYNCH2,   G::SYNCV,
                        G::DISPFB1, G::DISPLAY1, G::DISPFB2, G::DISPLAY2, G::EXTBUF, G::EXTDATA, G::BGCOLOR,
                        G::BUSDIR, G::SIGLBLID};
    u64 val = 0x0102030405060708ull;
    for (u32 a : regs) {
        f.gs.write(a, 8, val);
        CHECK(f.gs.read(a, 8) == val);
        CHECK(f.gs.read(a, 4) == static_cast<u32>(val));
        CHECK(f.gs.read(a + 4, 4) == static_cast<u32>(val >> 32));
        // A 32-bit write to the upper half leaves the lower half alone.
        f.gs.write(a + 4, 4, 0xA5A5A5A5u);
        CHECK(f.gs.read(a, 8) == ((u64{0xA5A5A5A5u} << 32) | (val & 0xFFFFFFFFu)));
        val += 0x1111111111111111ull;
    }
    // Every EE alias reaches the same register.
    f.gs.write(0xB2000070u, 8, 0x77);
    CHECK(f.gs.read(0x92000070u, 8) == 0x77u);
    // Unknown offsets read 0.
    CHECK(f.gs.read(0x12000400u, 8) == 0);
}

TEST_CASE("GS regs: save state round trip keeps the vertex queue") {
    Fix f;
    f.prim(prim_type::TRIANGLE_FAN);
    f.xyz2(1, 0);
    f.xyz2(2, 0);
    f.gs.write(G::PMODE, 8, 0x66);
    MemoryStream out;
    f.gs.serialize(out);
    REQUIRE(out.ok());
    Fix g;
    MemoryStream in(out.data());
    g.gs.serialize(in);
    REQUIRE(in.ok());
    CHECK(g.gs.read(G::PMODE, 8) == 0x66u);
    g.xyz2(3, 0);
    REQUIRE(g.p().size() == 1);
    CHECK(px(g.p()[0].v[0]) == 1);
    CHECK(px(g.p()[0].v[1]) == 2);
    CHECK(px(g.p()[0].v[2]) == 3);
}
