// VU micro-mode core tests (lane V): the pair loop, E/I/D/T bits, branch
// delay slots, the stall model (FMAC hazards, Q latency, WAITQ, flag
// latency), XGKICK into a real Gif, the VU0 -> VU1 register window, FBRST /
// VPU_STAT, save states and the run_to_idle cap. Programs are hand-assembled
// pairs; encodings from ps2tek "VU instruction set" and ps2autotests
// tests/vu/assemble/{encoding.h,ops.cpp}. Timing expectations mirror the
// hardware-recorded vu/lower/fdivdelay.expected and vu/upper/clip.expected.
//
// Tests that need an instruction's semantics (ADD, DIV, B, CLIP, XGKICK...)
// exercise vu_ops (lane O) through the core; the pure-core ones use only
// NOP pairs and I-bit immediates.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <memory>
#include <vector>

#include "common/counters.h"
#include "common/savestate.h"
#include "ee/ee_intc.h"
#include "ee/ee_regs.h"
#include "gs/gif.h"
#include "gs/gs.h"
#include "gs/gs_mem.h"
#include "gs/gs_raster.h"
#include "vu/vu.h"
#include "vu/vu_regs.h"

using namespace ps2;
using namespace ps2::vu;

namespace {

// --- encodings ---------------------------------------------------------------------

constexpr u32 NOPU = 0x2FF;             // upper NOP
constexpr u32 NOPL = 0x8000033C;        // lower MOVE with dest 0 (the assembler's NOP)
constexpr u32 EB = 1u << 30, IB = 1u << 31, DB = 1u << 28, TB = 1u << 27;

constexpr u32 F1 = 0x3F800000, F2 = 0x40000000, F4 = 0x40800000, F16 = 0x41800000;
constexpr u32 FQUARTER = 0x3E800000, FHALF = 0x3F000000, F1_16 = 0x3D800000;

enum : unsigned { FX = 0, FY = 1, FZ = 2, FW = 3 };

constexpr u32 up1(u32 op, unsigned dest, unsigned d, unsigned s, unsigned t) {
    return (dest << 21) | (t << 16) | (s << 11) | (d << 6) | op;
}
constexpr u32 ADD(unsigned dest, unsigned d, unsigned s, unsigned t) { return up1(0x28, dest, d, s, t); }
constexpr u32 MULq(unsigned dest, unsigned d, unsigned s) { return up1(0x1C, dest, d, s, 0); }
constexpr u32 CLIP(unsigned s, unsigned t) { return (0xEu << 21) | (t << 16) | (s << 11) | 0x1FF; }

constexpr u32 t7(u32 op, unsigned dest, unsigned s, unsigned t, u32 imm11) {
    return (op << 25) | (dest << 21) | (t << 16) | (s << 11) | (imm11 & 0x7FF);
}
constexpr u32 LQ(unsigned dest, unsigned vf, unsigned vi, u32 imm) { return t7(0x00, dest, vi, vf, imm); }
constexpr u32 B(s32 off) { return t7(0x20, 0, 0, 0, static_cast<u32>(off)); }
constexpr u32 IADDIU(unsigned t, unsigned s, u32 imm) {
    return (0x08u << 25) | (t << 16) | (s << 11) | (imm & 0x7FF) | ((imm & 0x7800) << 10);
}
constexpr u32 t4(u32 op, unsigned fsf, unsigned s, unsigned ftf, unsigned t) {
    return 0x80000000u | (ftf << 23) | (fsf << 21) | (t << 16) | (s << 11) | op;
}
constexpr u32 DIV(unsigned fsf, unsigned s, unsigned ftf, unsigned t) { return t4(0x3BC, fsf, s, ftf, t); }
constexpr u32 RSQRT(unsigned fsf, unsigned s, unsigned ftf, unsigned t) { return t4(0x3BE, fsf, s, ftf, t); }
constexpr u32 WAITQ = 0x800003BF;
constexpr u32 FCGET(unsigned t) { return (0x1Cu << 25) | (t << 16); }
constexpr u32 XGKICK(unsigned s) { return 0x80000000u | (s << 11) | 0x6FC; }

// --- fixture ---------------------------------------------------------------------------

struct RecRaster final : public gs::Rasterizer {
    unsigned prims = 0;
    void draw(const gs::Prim&, const gs::GsRegs&, gs::GsMemory&) override { ++prims; }
};

struct Mem {
    alignas(16) u8 micro0[0x1000]{};
    alignas(16) u8 data0[0x1000]{};
    alignas(16) u8 micro1[0x4000]{};
    alignas(16) u8 data1[0x4000]{};
};

struct Fix {
    std::unique_ptr<Mem> m = std::make_unique<Mem>();
    std::unique_ptr<gs::GsMemory> gmem = std::make_unique<gs::GsMemory>();
    RecRaster rast;
    ee::Intc intc{ee::IrqLine{}};
    gs::Gs gs{*gmem, rast, intc};
    gs::Gif gif{gs};
    VuRegs r0, r1;
    Vu vu0{0, r0, m->micro0, m->data0, intc, nullptr};
    Vu vu1{1, r1, m->micro1, m->data1, intc, &gif};
    unsigned ends[2]{};

    Fix() {
        gs.reset();
        gif.reset();
        intc.reset();
        vu0.reset();
        vu1.reset();
        vu0.set_peer(&vu1);
        auto hook = [](void* self, unsigned n) { ++static_cast<Fix*>(self)->ends[n & 1]; };
        vu0.set_end_hook(this, hook);
        vu1.set_end_hook(this, hook);
        gif.set_path_free_hook(this, [](void* self, unsigned path) {
            if (path == 1) static_cast<Fix*>(self)->vu1.gif_path_free();
        });
        vu0.set_clock(100);
        vu1.set_clock(100);
    }

    static void put(u8* micro, u32 pc, u32 upper, u32 lower) {
        std::memcpy(micro + pc * 8, &lower, 4);
        std::memcpy(micro + pc * 8 + 4, &upper, 4);
    }
    void p0(u32 pc, u32 upper, u32 lower = NOPL) {
        put(m->micro0, pc, upper, lower);
        vu0.micro_written();  // M12 S6
    }
    void p1(u32 pc, u32 upper, u32 lower = NOPL) {
        put(m->micro1, pc, upper, lower);
        vu1.micro_written();
    }
    void q1(u32 qaddr, u64 lo, u64 hi) {
        std::memcpy(m->data1 + qaddr * 16, &lo, 8);
        std::memcpy(m->data1 + qaddr * 16 + 8, &hi, 8);
    }
};

u128 qw(u32 x, u32 y, u32 z, u32 w) {
    u128 q;
    q.w[0] = x;
    q.w[1] = y;
    q.w[2] = z;
    q.w[3] = w;
    return q;
}

}  // namespace

// --- pure core -------------------------------------------------------------------------

TEST_CASE("VU core: E bit ends after the delay slot, TPC, VPU_STAT, end hook") {
    Fix f;
    f.p0(0, NOPU);
    f.p0(1, NOPU | EB);
    f.p0(2, NOPU | IB, 0x12345678);  // delay slot executes
    f.p0(3, NOPU | IB, 0x0BADBAD0);  // not reached
    f.vu0.start(0);
    CHECK(f.vu0.busy());
    CHECK((f.vu0.vpu_stat() & vpu::RUNNING) != 0);
    CHECK(f.vu0.run_to_idle());
    CHECK_FALSE(f.vu0.busy());
    CHECK(f.vu0.pairs() == 3);
    CHECK(f.vu0.clock() == 103);
    CHECK(f.r0.tpc == 3);
    CHECK(f.r0.i == 0x12345678u);
    CHECK(f.vu0.vpu_stat() == 0);
    CHECK(f.ends[0] == 1);
    CHECK(f.ends[1] == 0);
}

TEST_CASE("VU core: TPC after the transfer.expected program is 0x1f") {
    // cpu/vu0_macro/transfer: zeroed micro memory with the E bit in the upper
    // word of pair 0x1D (word (0x100 - 0x14) / 4).
    Fix f;
    const u32 e = EB;
    std::memcpy(f.m->micro0 + (0x100 - 0x14), &e, 4);
    f.vu0.micro_written();
    f.vu0.start(0);
    CHECK(f.vu0.run_to_idle());
    CHECK(f.r0.tpc == 0x1F);
}

TEST_CASE("VU core: I bit loads I after the pair, lower not executed, pc masked") {
    Fix f;
    f.p0(0, NOPU | IB, IADDIU(1, 0, 0x55));  // an immediate, never an IADDIU
    f.p0(1, NOPU | EB);
    f.p0(2, NOPU);
    f.vu0.start(512);  // 4 KB micro = 512 pairs: masked to 0
    CHECK(f.vu0.run_to_idle());
    CHECK(f.r0.i == IADDIU(1, 0, 0x55));
    CHECK(f.r0.vi[1] == 0);
    CHECK(f.vu0.pairs() == 3);
}

TEST_CASE("VU core: run_to advances the clock; idle units follow the target") {
    Fix f;
    f.vu0.run_to(150);
    CHECK(f.vu0.clock() == 150);
    CHECK(f.vu0.pairs() == 0);
    // No E bit anywhere: the program runs (wrapping) until broken.
    for (u32 pc = 0; pc < 512; ++pc) f.p0(pc, NOPU);
    f.vu0.start(10);
    f.vu0.run_to(250);
    CHECK(f.vu0.busy());
    CHECK(f.vu0.clock() == 250);
    CHECK(f.vu0.pairs() == 100);
    CHECK(f.vu0.pc() == 110);
    f.vu0.run_to(250 + 512);  // wraps past the end of micro memory
    CHECK(f.vu0.pc() == 110);
}

// M12 S4 (DECISIONS #125): with the machine's scheduler, an idle unit keeps
// the clock its program ended at, and start() moves it up to the starter's
// time; INTC raises deferred by Intc::set_defer land at the raiser's clock.
TEST_CASE("VU core: with a scheduler, a start moves an idle unit's clock to the starter's time") {
    Fix f;
    Scheduler sched;
    f.vu0.set_scheduler(&sched);
    f.p0(0, NOPU | EB);
    f.p0(1, NOPU);
    f.vu0.start(0);  // clock 100, sched now 0
    CHECK(f.vu0.clock() == 100);
    f.vu0.run_to(500);
    CHECK_FALSE(f.vu0.busy());
    CHECK(f.vu0.clock() == 102);  // stays where the program ended
    sched.advance_to(300);
    f.vu0.start(0);
    CHECK(f.vu0.clock() == 300);
    f.vu0.run_to(1000);
    CHECK(f.vu0.clock() == 302);
}

TEST_CASE("VU core: an INTC raise deferred by set_defer lands at the raiser's clock") {
    Fix f;
    Scheduler sched;
    unsigned seen = 0;
    Cycles at = 0;
    struct Ctx {
        ee::Intc* intc;
        unsigned* seen;
        Cycles* at;
    } ctx{&f.intc, &seen, &at};
    sched.bind(EventKind::IntcRaise, &ctx, [](void* self, u64 line, Cycles now) {
        Ctx& c = *static_cast<Ctx*>(self);
        c.intc->raise(static_cast<unsigned>(line));
        ++*c.seen;
        *c.at = now;
    });
    Cycles clk = 250;
    sched.set_clock(&clk);
    f.intc.set_defer(&sched);
    f.intc.raise(ee::intc::VU1);
    f.intc.set_defer(nullptr);
    sched.set_clock(nullptr);
    CHECK_FALSE(f.intc.pending(ee::intc::VU1));
    sched.advance_to(249);
    CHECK(seen == 0);
    sched.advance_to(400);
    CHECK(seen == 1);
    CHECK(at == 250);
    CHECK(f.intc.pending(ee::intc::VU1));
}

TEST_CASE("VU core: force break, FBRST reset, run_to_idle cap, restart while running") {
    Fix f;
    for (u32 pc = 0; pc < 512; ++pc) f.p0(pc, NOPU);
    f.vu0.start(0);
    const u64 cap_before = g_counters.get(Cat::stub, fnv1a32("vu: run_to_idle cap reached"));
    CHECK_FALSE(f.vu0.run_to_idle(50));
    CHECK(f.vu0.pairs() == 50);
    CHECK(g_counters.get(Cat::stub, fnv1a32("vu: run_to_idle cap reached")) == cap_before + 1);
    CHECK(f.vu0.busy());

    f.vu0.write_fbrst(fbrst::FB);
    CHECK_FALSE(f.vu0.busy());
    CHECK(f.r0.tpc == 50);
    CHECK(f.ends[0] == 1);
    CHECK(f.vu0.vpu_stat() == 0);

    const u64 restart_before = g_counters.get(Cat::stub, fnv1a32("vu: start while running (restarted)"));
    f.vu0.start(0);
    f.vu0.start(7);
    CHECK(g_counters.get(Cat::stub, fnv1a32("vu: start while running (restarted)")) == restart_before + 1);
    CHECK(f.vu0.pc() == 7);

    // RS: stop, registers cleared (vf0 constant restored), DE/TE kept.
    f.r0.vi[3] = 0x1234;
    f.r0.vf[5].w[0] = F2;
    f.vu0.write_fbrst(fbrst::DE);
    f.vu0.write_fbrst(fbrst::RS | fbrst::DE);
    CHECK_FALSE(f.vu0.busy());
    CHECK(f.r0.vi[3] == 0);
    CHECK(f.r0.vf[5].w[0] == 0);
    CHECK(f.r0.vf[0].w[3] == F1);
    CHECK(f.vu0.vpu_stat() == 0);
    CHECK(f.ends[0] == 2);  // the reset ended a running program
    const Cycles c = f.vu0.clock();
    f.vu0.run_to(c + 20);
    CHECK(f.vu0.clock() == c + 20);
}

TEST_CASE("VU core: D and T bits stop and interrupt only when enabled") {
    Fix f;
    f.intc.enable(ee::intc::VU0);
    f.intc.enable(ee::intc::VU1);
    // D bit ignored with DE clear: the program ends at the E bit.
    f.p0(0, NOPU | DB);
    f.p0(1, NOPU);
    f.p0(2, NOPU | EB);
    f.p0(3, NOPU);
    f.vu0.start(0);
    CHECK(f.vu0.run_to_idle());
    CHECK(f.vu0.pairs() == 4);
    CHECK(f.r0.tpc == 4);
    CHECK_FALSE(f.intc.pending(ee::intc::VU0));

    // DE set: stop after the D pair's slot, VDS, INTC VU0.
    f.vu0.write_fbrst(fbrst::DE);
    f.vu0.start(0);
    CHECK(f.vu0.run_to_idle());
    CHECK(f.vu0.pairs() == 6);
    CHECK(f.r0.tpc == 2);
    CHECK(f.vu0.vpu_stat() == vpu::DSTOP);
    CHECK(f.intc.pending(ee::intc::VU0));
    CHECK_FALSE(f.intc.pending(ee::intc::VU1));
    // A new start clears the stop reason.
    f.vu0.start(2);
    CHECK(f.vu0.vpu_stat() == vpu::RUNNING);
    CHECK(f.vu0.run_to_idle());

    // VU1 T bit with TE: VTS and INTC VU1.
    f.p1(0, NOPU);
    f.p1(1, NOPU | TB);
    f.p1(2, NOPU);
    f.p1(3, NOPU | IB, 0x77);  // not reached
    f.vu1.write_fbrst(fbrst::TE);
    f.vu1.start(0);
    CHECK(f.vu1.run_to_idle());
    CHECK(f.vu1.vpu_stat() == vpu::TSTOP);
    CHECK(f.r1.tpc == 3);
    CHECK(f.r1.i == 0);
    CHECK(f.intc.pending(ee::intc::VU1));
    CHECK(f.ends[1] == 1);
}

TEST_CASE("VU core: VU0 window reads and writes VU1 registers") {
    Fix f;
    // VF: 0x400 + n, all lanes by dest; VF00 is read-only.
    f.vu0.store_q(0x405, qw(1, 2, 3, 4), DXYZW);
    CHECK(f.r1.vf[5].w[0] == 1);
    CHECK(f.r1.vf[5].w[3] == 4);
    f.vu0.store_q(0x405, qw(9, 9, 9, 9), DY);
    CHECK(f.r1.vf[5].w[0] == 1);
    CHECK(f.r1.vf[5].w[1] == 9);
    CHECK(f.vu0.load_q(0x405).w[2] == 3);
    f.vu0.store_q(0x400, qw(7, 7, 7, 7), DXYZW);
    CHECK(f.vu0.load_q(0x400).w[3] == F1);
    CHECK(f.vu0.load_q(0x400).w[0] == 0);
    // VI: 0x420 + n, low 16 bits of word x; VI00 read-only.
    f.vu0.store_q(0x425, qw(0xABCD1234, 5, 6, 7), DX);
    CHECK(f.r1.vi[5] == 0x1234);
    f.vu0.store_q(0x426, qw(0x1111, 0, 0, 0), DY);  // no x lane: ignored
    CHECK(f.r1.vi[6] == 0);
    CHECK(f.vu0.load_q(0x425).w[0] == 0x1234);
    CHECK(f.vu0.load_q(0x425).w[1] == 0);
    f.vu0.store_q(0x420, qw(1, 0, 0, 0), DX);
    CHECK(f.r1.vi[0] == 0);
    // Control registers in CFC2 order from 0x430.
    f.r1.mac = 0x1234;
    f.r1.clip = 0x456;
    f.r1.q = F4;
    f.r1.tpc = 0x99;
    CHECK(f.vu0.load_q(0x431).w[0] == 0x1234);
    CHECK(f.vu0.load_q(0x432).w[0] == 0x456);
    CHECK(f.vu0.load_q(0x436).w[0] == F4);
    CHECK(f.vu0.load_q(0x43A).w[0] == 0x99);
    f.vu1.start(0);  // (all-zero micro memory, never stepped)
    CHECK(f.vu0.load_q(0x43D).w[0] == vpu::RUNNING);
    f.vu0.store_q(0x435, qw(F2, 0, 0, 0), DX);
    CHECK(f.r1.i == F2);
    f.vu0.store_q(0x430, qw(0xFFF, 0, 0, 0), DX);  // STATUS: sticky bits only
    CHECK(f.r1.status == 0xFC0);
    // Mirror every 0x800 quadwords (TODO(verify)); other addresses wrap to 4 KB.
    CHECK(f.vu0.load_q(0xC05).w[1] == 9);
    f.vu0.store_q(0x445, qw(0xAA, 0xBB, 0xCC, 0xDD), DXYZW);
    CHECK(f.m->data0[0x450] == 0xAA);
    CHECK(f.vu0.load_q(0x45).w[3] == 0xDD);
    // VU1 has no window: 0x405 wraps into its 16 KB data memory.
    f.vu1.store_q(0x405, qw(5, 6, 7, 8), DXYZW);
    CHECK(f.m->data1[0x4050 & 0x3FFF] == 5);
    CHECK(f.vu1.load_q(0x405 + 0x400).w[1] == 6);
}

TEST_CASE("VU core: save state round trip mid-program") {
    Fix f;
    for (u32 pc = 0; pc < 512; ++pc) f.p0(pc, NOPU);
    f.p0(300, NOPU | EB);
    f.vu0.start(0);
    f.vu0.run_to(200);
    MemoryStream out;
    f.vu0.serialize(out);
    REQUIRE(out.ok());
    const Cycles clk = f.vu0.clock();
    const u32 pc = f.vu0.pc();
    f.vu0.run_to_idle();
    const u64 pairs_done = f.vu0.pairs();
    CHECK(f.r0.tpc == 302);

    MemoryStream in(out.data());
    f.vu0.serialize(in);
    REQUIRE(in.ok());
    CHECK(f.vu0.busy());
    CHECK(f.vu0.clock() == clk);
    CHECK(f.vu0.pc() == pc);
    f.vu0.run_to_idle();
    CHECK(f.vu0.pairs() == pairs_done);
    HashStream h1, h2;
    f.vu0.serialize(h1);
    f.vu0.serialize(h2);
    CHECK(h1.hash() == h2.hash());
}

// --- with instruction semantics (vu_ops, lane O) ----------------------------------

TEST_CASE("VU core: branch delay slot") {
    Fix f;
    f.p0(0, NOPU, B(2));             // -> pair 3
    f.p0(1, NOPU | IB, 0x11111111);  // delay slot runs
    f.p0(2, NOPU | IB, 0x22222222);  // skipped
    f.p0(3, NOPU | EB);
    f.p0(4, NOPU);
    f.vu0.start(0);
    CHECK(f.vu0.run_to_idle());
    CHECK(f.r0.i == 0x11111111u);
    CHECK(f.vu0.pairs() == 4);
    CHECK(f.r0.tpc == 5);
}

namespace {
constexpr u32 IADDI(unsigned t, unsigned s, s32 imm5) {
    return 0x80000000u | (t << 16) | (s << 11) | ((static_cast<u32>(imm5) & 0x1F) << 6) | 0x32;
}
constexpr u32 IBEQ(unsigned t, unsigned s, s32 off) { return t7(0x28, 0, s, t, static_cast<u32>(off)); }
constexpr u32 IBNE(unsigned t, unsigned s, s32 off) { return t7(0x29, 0, s, t, static_cast<u32>(off)); }
}  // namespace

TEST_CASE("VU core: a conditional branch right after an integer op reads the old VI value") {
    // IADDI vi1 -> 0, then IBEQ vi1, vi0 in the very next pair: the branch
    // still sees 1 and falls through; with one pair in between it sees 0.
    for (const bool gap : {false, true}) {
        Fix f;
        u32 pc = 0;
        f.p0(pc++, NOPU, IADDIU(1, 0, 1));
        f.p0(pc++, NOPU);
        f.p0(pc++, NOPU, IADDI(1, 1, -1));
        if (gap) f.p0(pc++, NOPU);
        f.p0(pc++, NOPU, IBEQ(0, 1, 2));  // -> the E pair
        f.p0(pc++, NOPU | IB, 0x11);      // delay slot
        f.p0(pc++, NOPU | IB, 0x22);      // skipped when taken
        f.p0(pc++, NOPU | EB);
        f.p0(pc++, NOPU);
        f.vu0.start(0);
        CHECK(f.vu0.run_to_idle());
        CHECK(f.r0.vi[1] == 0);
        CHECK(f.r0.i == (gap ? 0x11u : 0x22u));
    }
}

TEST_CASE("VU core: a conditional branch right after MTIR reads the old VI value") {
    // C2 (Going Commando's strip loop): MTIR moves a negative end marker
    // into vi1 and IBLTZ tests vi1 in the very next pair: it still sees the
    // old, positive value; with one pair in between it sees the marker.
    constexpr u32 MTIR = t4(0x3FC, FX, 1, 0, 1);  // vi1 = vf1.x
    constexpr u32 IBLTZ = t7(0x2C, 0, 1, 0, 2);   // -> the E pair
    for (const bool gap : {false, true}) {
        Fix f;
        u32 pc = 0;
        f.r0.vf[1].w[0] = 0xFFFF8010u;
        f.r0.vi[1] = 5;
        f.p0(pc++, NOPU, MTIR);
        if (gap) f.p0(pc++, NOPU);
        f.p0(pc++, NOPU, IBLTZ);
        f.p0(pc++, NOPU | IB, 0x11);  // delay slot
        f.p0(pc++, NOPU | IB, 0x22);  // skipped when taken
        f.p0(pc++, NOPU | EB);
        f.p0(pc++, NOPU);
        f.vu0.start(0);
        CHECK(f.vu0.run_to_idle());
        CHECK(f.r0.vi[1] == 0x8010);
        CHECK(f.r0.i == (gap ? 0x11u : 0x22u));
    }
}

TEST_CASE("VU core: KH2-shaped unrolled count loop runs exactly N times") {
    // The shape of Kingdom Hearts II's VU1 transform loop: the counter is
    // decremented and tested in the next pair, the work (vi2++) sits in the
    // delay slots. It emits N results only with the old-value branch read.
    for (u32 n = 1; n <= 6; ++n) {
        Fix f;
        f.p1(0, NOPU, IADDIU(1, 0, n));
        f.p1(1, NOPU, IADDI(1, 1, -1));
        f.p1(2, NOPU);                    // loop head
        f.p1(3, NOPU, IADDI(1, 1, -1));
        f.p1(4, NOPU, IBEQ(0, 1, 5));     // -> 10
        f.p1(5, NOPU, IADDI(2, 2, 1));    // "store"
        f.p1(6, NOPU);
        f.p1(7, NOPU, IADDI(1, 1, -1));
        f.p1(8, NOPU, IBNE(0, 1, -7));    // -> 2
        f.p1(9, NOPU, IADDI(2, 2, 1));    // "store"
        f.p1(10, NOPU | EB);
        f.p1(11, NOPU);
        f.vu1.start(0);
        CHECK(f.vu1.run_to_idle(1000));
        CHECK(f.r1.vi[2] == n);
    }
}

TEST_CASE("VU core: E bit on a branch pair - slot runs, TPC is the target") {
    Fix f;
    f.p0(0, NOPU | EB, B(5));  // -> pair 6
    f.p0(1, NOPU | IB, 0x33);
    f.vu0.start(0);
    CHECK(f.vu0.run_to_idle());
    CHECK(f.r0.i == 0x33u);
    CHECK(f.vu0.pairs() == 2);
    CHECK(f.r0.tpc == 6);
}

TEST_CASE("VU core: FMAC hazard stalls until the source is ready") {
    SUBCASE("dependent ADD stalls 3 cycles") {
        Fix f;
        f.r0.vf[2] = qw(F1, F1, F1, F1);
        f.r0.vf[3] = qw(F2, F2, F2, F2);
        f.p0(0, ADD(DXYZW, 1, 2, 3));
        f.p0(1, ADD(DXYZW, 4, 1, 0) | EB);
        f.p0(2, NOPU);
        f.vu0.start(0);
        CHECK(f.vu0.run_to_idle());
        CHECK(f.vu0.clock() == 100 + 6);
        CHECK(f.r0.vf[4].w[0] == 0x40400000u);  // 3.0
        CHECK(f.r0.vf[4].w[3] == 0x40800000u);  // 3.0 + 1.0
    }
    SUBCASE("one pair in between: stall 2") {
        Fix f;
        f.p0(0, ADD(DXYZW, 1, 2, 3));
        f.p0(1, NOPU);
        f.p0(2, ADD(DXYZW, 4, 1, 0) | EB);
        f.p0(3, NOPU);
        f.vu0.start(0);
        CHECK(f.vu0.run_to_idle());
        CHECK(f.vu0.clock() == 100 + 6);
    }
    SUBCASE("independent registers do not stall") {
        Fix f;
        f.p0(0, ADD(DXYZW, 1, 2, 3));
        f.p0(1, ADD(DXYZW, 4, 5, 0) | EB);
        f.p0(2, NOPU);
        f.vu0.start(0);
        CHECK(f.vu0.run_to_idle());
        CHECK(f.vu0.clock() == 100 + 3);
    }
    SUBCASE("LQ result read by the next upper") {
        Fix f;
        std::memcpy(f.m->data0 + 0x20, &F4, 4);
        f.p0(0, NOPU, LQ(DXYZW, 1, 0, 2));
        f.p0(1, ADD(DXYZW, 4, 1, 1) | EB);
        f.p0(2, NOPU);
        f.vu0.start(0);
        CHECK(f.vu0.run_to_idle());
        CHECK(f.vu0.clock() == 100 + 6);
        CHECK(f.r0.vf[4].w[0] == 0x41000000u);  // 8.0
    }
}

TEST_CASE("VU core: Q latency (fdivdelay single delayed / waitq / multiple)") {
    SUBCASE("DIV: Q visible 7 cycles after issue") {
        Fix f;
        f.r0.q = F1;
        f.r0.vf[16].w[3] = F4;
        f.p0(0, NOPU, DIV(FW, 0, FW, 16));
        for (u32 k = 1; k <= 8; ++k) f.p0(k, MULq(DW, k, 0) | (k == 8 ? EB : 0));
        f.p0(9, NOPU);
        f.vu0.start(0);
        CHECK(f.vu0.run_to_idle());
        for (u32 k = 1; k <= 6; ++k) CHECK(f.r0.vf[k].w[3] == F1);
        CHECK(f.r0.vf[7].w[3] == FQUARTER);
        CHECK(f.r0.vf[8].w[3] == FQUARTER);
        CHECK(f.r0.q == FQUARTER);
    }
    SUBCASE("RSQRT: 13 cycles") {
        Fix f;
        f.r0.q = F1;
        f.r0.vf[16].w[3] = F4;
        f.p0(0, NOPU, RSQRT(FW, 0, FW, 16));
        for (u32 k = 1; k <= 14; ++k) f.p0(k, MULq(DW, k, 0) | (k == 14 ? EB : 0));
        f.p0(15, NOPU);
        f.vu0.start(0);
        CHECK(f.vu0.run_to_idle());
        CHECK(f.r0.vf[12].w[3] == F1);
        CHECK(f.r0.vf[13].w[3] == FHALF);
    }
    SUBCASE("WAITQ stalls and its own upper sees the new Q") {
        Fix f;
        f.r0.q = F1;
        f.r0.vf[16].w[3] = F4;
        f.p0(0, MULq(DW, 1, 0), DIV(FW, 0, FW, 16));
        f.p0(1, MULq(DW, 2, 0), WAITQ);
        f.p0(2, MULq(DW, 3, 0) | EB);
        f.p0(3, NOPU);
        f.vu0.start(0);
        CHECK(f.vu0.run_to_idle());
        CHECK(f.r0.vf[1].w[3] == F1);
        CHECK(f.r0.vf[2].w[3] == FQUARTER);
        CHECK(f.r0.vf[3].w[3] == FQUARTER);
        CHECK(f.vu0.clock() == 100 + 10);  // pair 1 issues at +7
    }
    SUBCASE("second FDIV stalls until the first lands") {
        Fix f;
        f.r0.q = F1;
        f.r0.vf[16].w[3] = F4;
        f.r0.vf[17].w[3] = F16;
        f.p0(0, NOPU, DIV(FW, 0, FW, 16));
        f.p0(1, NOPU, DIV(FW, 0, FW, 17));
        for (u32 k = 1; k <= 8; ++k) f.p0(k + 1, MULq(DW, k, 0) | (k == 8 ? EB : 0));
        f.p0(10, NOPU);
        f.vu0.start(0);
        CHECK(f.vu0.run_to_idle());
        for (u32 k = 1; k <= 6; ++k) CHECK(f.r0.vf[k].w[3] == FQUARTER);
        CHECK(f.r0.vf[7].w[3] == F1_16);
        CHECK(f.r0.vf[8].w[3] == F1_16);
    }
    SUBCASE("a stall in between does not delay Q (fdivdelay stalled)") {
        Fix f;
        f.r0.q = F1;
        f.r0.vf[16].w[3] = F4;
        f.p0(0, NOPU, DIV(FW, 0, FW, 16));
        f.p0(1, ADD(DXYZW, 30, 23, 0));
        f.p0(2, CLIP(30, 30));  // stalls to +5
        for (u32 k = 1; k <= 3; ++k) f.p0(k + 2, MULq(DW, k, 0) | (k == 3 ? EB : 0));
        f.p0(6, NOPU);
        f.vu0.start(0);
        CHECK(f.vu0.run_to_idle());
        CHECK(f.r0.vf[1].w[3] == F1);        // +6
        CHECK(f.r0.vf[2].w[3] == FQUARTER);  // +7
    }
    SUBCASE("program end drains a pending Q") {
        Fix f;
        f.r0.q = F1;
        f.r0.vf[16].w[3] = F4;
        f.p0(0, NOPU | EB, DIV(FW, 0, FW, 16));
        f.p0(1, NOPU);
        f.vu0.start(0);
        CHECK(f.vu0.run_to_idle());
        CHECK(f.r0.q == FQUARTER);
        CHECK(f.vu0.vpu_stat() == 0);
    }
}

TEST_CASE("VU core: clip flags visible to FCGET 4 cycles later (clip.expected)") {
    Fix f;
    f.r0.vf[1] = qw(F2, F2, F2, F2);
    f.p0(0, CLIP(1, 0), FCGET(1));  // sees the old clip
    f.p0(1, NOPU, FCGET(2));        // +1
    f.p0(2, NOPU);
    f.p0(3, NOPU, FCGET(3));  // +3
    f.p0(4, NOPU | EB, FCGET(4));  // +4
    f.p0(5, NOPU);
    f.vu0.start(0);
    CHECK(f.vu0.run_to_idle());
    CHECK(f.r0.vi[1] == 0);
    CHECK(f.r0.vi[2] == 0);
    CHECK(f.r0.vi[3] == 0);
    CHECK(f.r0.vi[4] == 0x15);
    CHECK(f.r0.clip == 0x15);
    // Idle: lower readers see the registers.
    CHECK(f.vu0.flags_visible().clip == 0x15);
}

TEST_CASE("VU core: XGKICK to GIF PATH1, refused kick resumed, second kick stalls") {
    // Packet at VU1 qword 0x10: PACKED NLOOP 1 NREG 2 (PRIM, XYZ2) EOP: a point.
    // PATH1 moves one quadword every kPath1CyclesPerQw (2) cycles from the
    // end of the pair after the XGKICK pair (C2), reading VU1 memory as it goes.
    static_assert(kPath1CyclesPerQw == 2, "the timelines below assume 2 cycles per quadword");
    auto setup = [](Fix& f) {
        f.q1(0x10, 1u | (1u << 15) | (u64{2} << 60), 0x50);
        f.q1(0x11, 0, 0);  // PRIM = point
        f.q1(0x12, 0x100 | (u64{0x100} << 32), 0);
        f.r1.vi[1] = 0x10;
        f.p1(0, NOPU, XGKICK(1));
        f.p1(1, NOPU, XGKICK(1));
        f.p1(2, NOPU | EB);
        f.p1(3, NOPU);
    };
    SUBCASE("free GIF: the second kick waits for the first; the transfer outlives the program") {
        Fix f;
        setup(f);
        f.vu1.start(0);
        // Pair 0 @100 kicks: quadwords move @102, 104, 106 (done @108). Pair 1
        // @101 kicks again and the unit stalls until 108, when the second
        // transfer starts (108, 110, 112); pairs 2 and 3 run @108, 109.
        CHECK(f.vu1.run_to_idle());
        CHECK(f.vu1.xgkicks() == 2);
        CHECK(f.vu1.clock() == 110);
        CHECK(f.ends[1] == 1);
        CHECK(f.vu1.xgkick_pending());  // one quadword moved, two to go
        CHECK(f.gif.prims_by_path(1) == 1);
        f.vu1.run_to(111);
        CHECK(f.vu1.xgkick_pending());  // the one @112 is not due yet
        CHECK(f.gif.prims_by_path(1) == 1);
        f.vu1.run_to(112);
        CHECK_FALSE(f.vu1.xgkick_pending());
        CHECK(f.gif.prims_by_path(1) == 2);
        CHECK(f.gif.idle());
        CHECK(f.ends[1] == 2);  // the end hook fires again: VIF1 MSCALF/FLUSH may go on
    }
    SUBCASE("a store after XGKICK to a quadword not yet transferred is sent (EOP in the E-bit delay slot)") {
        Fix f;
        // Two packets, neither with EOP in memory; the program writes EOP
        // into the second tag's x word in the delay slot of `XGKICK` + E.
        f.q1(0x10, 1u | (u64{2} << 60), 0x50);
        f.q1(0x11, 0, 0);
        f.q1(0x12, 0x100 | (u64{0x100} << 32), 0);
        f.q1(0x13, 1u | (u64{2} << 60), 0x50);
        f.q1(0x14, 0, 0);
        f.q1(0x15, 0x200 | (u64{0x200} << 32), 0);
        f.r1.vi[1] = 0x10;
        f.r1.vi[2] = 0x8001;  // NLOOP 1 | EOP
        f.p1(0, NOPU | EB, XGKICK(1));
        f.p1(1, NOPU, t7(0x05, 8, 0, 2, 0x13));  // ISW.x vi2, 0x13(vi0)
        f.vu1.start(0);
        CHECK(f.vu1.run_to_idle());
        f.vu1.run_to(200);
        CHECK_FALSE(f.vu1.xgkick_pending());
        CHECK(f.gif.prims_by_path(1) == 2);
        CHECK(f.gif.idle());  // the walk ended at the second tag, not in the zeros after it
        CHECK_FALSE(f.gif.path_busy(1));
    }
    SUBCASE("EOP stored into the kicked GIFtag itself in the E-bit delay slot is seen (C2)") {
        // Going Commando's / Deadlocked's sprite program: one packet whose
        // tag gets its EOP from `ISW.x` in the pair after `XGKICK` + E.
        Fix f;
        f.q1(0x10, 1u | (u64{2} << 60), 0x50);
        f.q1(0x11, 0, 0);
        f.q1(0x12, 0x100 | (u64{0x100} << 32), 0);
        f.r1.vi[1] = 0x10;
        f.r1.vi[2] = 0x8001;  // NLOOP 1 | EOP
        f.p1(0, NOPU | EB, XGKICK(1));
        f.p1(1, NOPU, t7(0x05, 8, 0, 2, 0x10));  // ISW.x vi2, 0x10(vi0)
        f.vu1.start(0);
        CHECK(f.vu1.run_to_idle());
        f.vu1.run_to(200);
        CHECK_FALSE(f.vu1.xgkick_pending());
        CHECK(f.gif.prims_by_path(1) == 1);
        CHECK(f.gif.idle());
        CHECK_FALSE(f.gif.path_busy(1));
    }
    SUBCASE("PATH3 owns the GIF") {
        Fix f;
        setup(f);
        // PATH3 packet: tag A+D NLOOP 1 EOP, data held back.
        const u128 tag = [] {
            u128 q{};
            q.d[0] = 1u | (1u << 15) | (u64{1} << 60);
            q.d[1] = 0xE;
            return q;
        }();
        REQUIRE(f.gif.push(3, std::span<const u128>(&tag, 1)) == 1);
        f.vu1.start(0);
        f.vu1.run_to(150);
        CHECK(f.vu1.busy());
        CHECK(f.vu1.xgkick_pending());
        CHECK(f.vu1.pairs() == 2);  // the second XGKICK's pair ran, then the unit stalls
        CHECK(f.vu1.kick_stall_);
        CHECK(f.vu1.clock() == 150);
        CHECK(f.gif.prims_by_path(1) == 0);
        // Finish PATH3 (A+D TEXFLUSH): the GIF frees and PATH1 resumes from
        // the retry (VU clock 150): its tag moves now, the rest @152, 154.
        u128 ad{};
        ad.d[1] = 0x3F;
        CHECK(f.gif.push(3, std::span<const u128>(&ad, 1)) == 1);
        CHECK(f.gif.prims_by_path(1) == 0);
        CHECK(f.vu1.kick_stall_);
        CHECK(f.vu1.xgkick_pending());
        // The first transfer ends @156, the second starts then, the program
        // resumes and ends; its transfer finishes inside run_to.
        f.vu1.run_to(200);
        CHECK(f.gif.prims_by_path(1) == 2);
        CHECK_FALSE(f.vu1.kick_stall_);
        CHECK_FALSE(f.vu1.xgkick_pending());
        CHECK_FALSE(f.vu1.busy());
        CHECK(f.vu1.pairs() == 4);
        CHECK(f.vu1.clock() == 200);
    }
    SUBCASE("start address and packet data wrap at 16 KB") {
        Fix f;
        // A tag at the last quadword whose data wraps to 0.
        f.q1(0x3FF, 1u | (1u << 15) | (u64{2} << 60), 0x50);
        f.q1(0x000, 0, 0);
        f.q1(0x001, 0x100 | (u64{0x100} << 32), 0);
        f.r1.vi[1] = 0x3FF + 0x400;
        f.p1(0, NOPU | EB, XGKICK(1));
        f.p1(1, NOPU);
        f.vu1.start(0);
        CHECK(f.vu1.run_to_idle());
        f.vu1.run_to(110);
        CHECK(f.gif.prims_by_path(1) == 1);
        CHECK_FALSE(f.vu1.xgkick_pending());
    }
}

TEST_CASE("VU core: run_to_mbit stops after the M-bit pair, or at the program end") {
    constexpr u32 MB = 1u << 29;
    Fix f;
    f.p0(0, NOPU, IADDIU(1, 0, 1));
    f.p0(1, NOPU | MB, IADDIU(2, 0, 2));
    f.p0(2, NOPU, IADDIU(3, 0, 3));
    f.p0(3, NOPU | EB, IADDIU(4, 0, 4));
    f.p0(4, NOPU);
    f.vu0.start(0);
    CHECK(f.vu0.run_to_mbit());
    CHECK(f.vu0.busy());
    CHECK(f.r0.vi[2] == 2);  // the M-bit pair executed
    CHECK(f.r0.vi[3] == 0);  // nothing after it
    CHECK(f.vu0.run_to_mbit());  // no further M bit: runs to the end
    CHECK_FALSE(f.vu0.busy());
    CHECK(f.r0.vi[4] == 4);
}
