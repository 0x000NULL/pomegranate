// VU1 block JIT (M9 wave 2d, vu/jit/vu_jit.h): a unit running through the
// JIT must be indistinguishable from one that decodes every pair and runs
// it through the pre-M9 generic body. Random VU1 programs (the pair-cache
// test's generator: random upper and lower words, E and I bits, short
// branches, FDIV/EFU, WAITQ/WAITP, loads/stores, XGKICK) run on both rigs
// in random run_to slices, many of them a few cycles long so blocks stop
// before every kind of pair; between slices both rigs get the same micro-
// memory rewrites and sometimes a restart. After every slice the unit's
// serialized state, registers, data memory, GIF prim count and end-hook
// counts must match. A counted transform loop checks the long-running
// case and that the JIT actually ran.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <array>
#include <cstring>
#include <vector>

#include "common/counters.h"
#include "common/ps2float_avx512.h"
#include "vu/jit/vu_jit.h"
#include "vu_rig.h"

using namespace ps2;
using namespace ps2::vu;
using namespace ps2::vu::test;

namespace {

/// Speed III: a float whose exponent sits on one of the inline FMAC's
/// boundaries (zero / denormal, the add gap of 63-64, the product's
/// [128, 380] sum window, 253-255, +-MAX), with a random sign and mantissa.
u32 edge_value(Rng& r) {
    static constexpr u32 kExp[] = {0, 0, 1, 2, 63, 64, 65, 66, 100, 126, 127, 128, 129, 189, 190, 191,
                                   192, 193, 252, 253, 254, 255, 255};
    const u32 e = r.chance(25) ? r.below(256) : kExp[r.below(sizeof kExp / sizeof kExp[0])];
    const u32 k = r.below(4);
    const u32 m = k == 0 ? 0u : (k == 1 ? 0x7FFFFFu : (r.next() & 0x7FFFFFu));
    return (r.chance(50) ? 0x80000000u : 0u) | (e << 23) | m;
}

void run_jit_lockstep(u64 seed, unsigned slices, bool short_slices, bool edge = false) {
    Rng r{seed};
    Rig a(true, true, true), b(false, false);
    REQUIRE(a.vu1.jit());
    REQUIRE(!b.vu1.jit());
    const u32 pcs = a.vu1.micro_size() / 8u;
    for (u32 i = 0; i < a.vu1.data_size() / 4u; ++i) {
        u32 v = r.chance(50) ? r.below(0x400) : (0x3F000000u + (r.next() & 0x01FFFFFFu));
        if (edge && r.chance(70)) v = edge_value(r);
        std::memcpy(a.data(1) + i * 4, &v, 4);
        std::memcpy(b.data(1) + i * 4, &v, 4);
    }
    for (u32 pc = 0; pc < pcs; ++pc) {
        const u32 up = random_upper(r), lo = random_lower(r, 1);
        put_pair(a, 1, pc, up, lo);
        put_pair(b, 1, pc, up, lo);
    }
    Cycles t = 100;
    for (unsigned s = 0; s < slices; ++s) {
        if (!a.vu1.busy() || r.chance(3)) {
            const u32 pc = r.below(pcs);
            a.vu1.start(pc);
            b.vu1.start(pc);
        }
        t += 1 + r.below(short_slices ? (r.chance(80) ? 4u : 40u) : (r.chance(50) ? 8u : 400u));
        a.vu1.run_to(t);
        b.vu1.run_to(t);
        INFO("seed " << seed << " slice " << s);
        const bool same_state = state_of(a, 1) == state_of(b, 1);
        CHECK(same_state);
        CHECK(std::memcmp(a.data(1), b.data(1), a.vu1.data_size()) == 0);
        CHECK(a.ends[1] == b.ends[1]);
        CHECK(a.rast.prims == b.rast.prims);
        if (!same_state) return;
        if (r.chance(30)) rewrite(r, a, b, 1, pcs);
    }
    CHECK(a.vu1.pairs() > slices / 4);
    CHECK(a.vu1.jit_stats()->blocks_run > 0);
    g_counters.clear();
}

// A counted loop in the shape of the games' VU1 transform microcode (the VU
// bench's program): LQI / MULAbc / MADDAbc / MADDbc / FTOI4 / SQI with vi
// pointers, ISUBIU / IBNE on the counter, E bit at the end.
constexpr u32 NOPU = 0x2FF, NOPL = 0x8000033C, EB = 1u << 30;
constexpr unsigned XYZW = 0xF;
constexpr u32 up6(u32 op6, unsigned dest, unsigned fd, unsigned fs, unsigned ft) {
    return (dest << 21) | (ft << 16) | (fs << 11) | (fd << 6) | op6;
}
constexpr u32 up11(u32 op11, unsigned dest, unsigned fs, unsigned ft) {
    return (dest << 21) | (ft << 16) | (fs << 11) | op11;
}
constexpr u32 MULAbc(unsigned bc, unsigned fs, unsigned ft) { return up11((0x6Fu << 2) | bc, XYZW, fs, ft); }
constexpr u32 MADDAbc(unsigned bc, unsigned fs, unsigned ft) { return up11((0x2Fu << 2) | bc, XYZW, fs, ft); }
constexpr u32 MADDbc(unsigned bc, unsigned fd, unsigned fs, unsigned ft) { return up6(0x08u | bc, XYZW, fd, fs, ft); }
constexpr u32 FTOI4(unsigned ft, unsigned fs) { return up11(0x17D, XYZW, fs, ft); }
constexpr u32 LQI(unsigned ft, unsigned is) { return 0x80000000u | (XYZW << 21) | (ft << 16) | (is << 11) | 0x37Cu; }
constexpr u32 SQI(unsigned fs, unsigned it) { return 0x80000000u | (XYZW << 21) | (it << 16) | (fs << 11) | 0x37Du; }
constexpr u32 ISUBIU(unsigned t, unsigned s, u32 imm) {
    return (0x09u << 25) | (t << 16) | (s << 11) | (imm & 0x7FF) | ((imm & 0x7800) << 10);
}
constexpr u32 IBNE(unsigned t, unsigned s, s32 off) {
    return (0x29u << 25) | (t << 16) | (s << 11) | (static_cast<u32>(off) & 0x7FFu);
}

void transform_program(Rig& g) {
    put_pair(g, 1, 0, MULAbc(0, 10, 1), LQI(2, 1));
    put_pair(g, 1, 1, MADDAbc(1, 11, 1), NOPL);
    put_pair(g, 1, 2, MADDAbc(2, 12, 1), NOPL);
    put_pair(g, 1, 3, MADDbc(3, 3, 13, 1), ISUBIU(3, 3, 1));
    put_pair(g, 1, 4, FTOI4(4, 3), NOPL);
    put_pair(g, 1, 5, MULAbc(0, 10, 2), SQI(4, 2));
    put_pair(g, 1, 6, MADDAbc(1, 11, 2), LQI(1, 1));
    put_pair(g, 1, 7, MADDAbc(2, 12, 2), IBNE(3, 0, -8));
    put_pair(g, 1, 8, MADDbc(3, 3, 13, 2), NOPL);
    put_pair(g, 1, 9, NOPU | EB, NOPL);
    put_pair(g, 1, 10, NOPU, NOPL);
}

}  // namespace

TEST_CASE("VU JIT: random VU1 programs, rewritten between slices, match the uncached generic decoder") {
    for (u64 seed = 1; seed <= 16; ++seed) run_jit_lockstep(seed * 0xD1B54A32D192ED03ull, 400, false);
}

TEST_CASE("VU JIT: very short run_to slices stop blocks before every kind of pair") {
    for (u64 seed = 1; seed <= 16; ++seed) run_jit_lockstep(seed * 0x9E3779B97F4A7C15ull, 1500, true);
}

TEST_CASE("VU JIT: the SSE2 FMAC handlers (AVX-512 off) also match") {
    const bool was = ps2f::avx512::enabled();
    ps2f::avx512::set_enabled(false);
    for (u64 seed = 1; seed <= 6; ++seed) run_jit_lockstep(seed * 0xBF58476D1CE4E5B9ull, 400, false);
    ps2f::avx512::set_enabled(was);
}

TEST_CASE("VU JIT: FMAC edge operands (inline fast path and its cold path) match") {
    for (u64 seed = 1; seed <= 12; ++seed) run_jit_lockstep(0xED6E0000u + seed, 1500, seed & 1u, true);
}

TEST_CASE("VU JIT: every inline FMAC form on edge operands matches, operand by operand") {
    // vf1, vf2, vf3 <- edge values; ACC <- vf3 (ADDA with vf0); then each
    // FMAC form once, with a full and a partial dest, and the I forms.
    constexpr u32 ADD = 0x28, MADD = 0x29, MUL = 0x2A, SUB = 0x2C, MSUB = 0x2D, MULi = 0x1E, ADDi = 0x22;
    constexpr u32 MSUBi = 0x27, ADDA = 0x2BC, MULbc = 0x18, MADDbc = 0x08, SUBbc = 0x04;
    auto LQ = [](unsigned ft, u32 imm) { return (XYZW << 21) | (ft << 16) | imm; };
    const u32 prog[][2] = {
        {NOPU, LQ(1, 0)},
        {NOPU, LQ(2, 1)},
        {NOPU, LQ(3, 2)},
        {up11(ADDA, XYZW, 3, 0), NOPL},
        {up6(ADD, XYZW, 4, 1, 2), NOPL},
        {up6(SUB, XYZW, 5, 1, 2), NOPL},
        {up6(MUL, XYZW, 6, 1, 2), NOPL},
        {up6(MADD, XYZW, 7, 1, 2), NOPL},
        {up6(MSUB, XYZW, 8, 1, 2), NOPL},
        {up6(MULbc | 1, 0xA, 9, 1, 2), NOPL},
        {up6(MADDbc | 2, 0x5, 10, 2, 1), NOPL},
        {up6(SUBbc | 3, 0x9, 11, 3, 1), NOPL},
        {NOPU | (1u << 31), 0},  // I bit: the lower word (an edge value) is I
        {up6(MULi, XYZW, 12, 1, 0), NOPL},
        {up6(ADDi, 0x6, 13, 2, 0), NOPL},
        {up6(MSUBi, XYZW, 14, 3, 0), NOPL},
        {up6(ADD, XYZW, 0, 1, 2), NOPL},  // fd = vf0: flags only
        {NOPU | EB, NOPL},
        {NOPU, NOPL},
    };
    Rng r{0xF3AC0001u};
    Rig a(true, true, true), b(false, false);
    Cycles t = 100;
    for (unsigned it = 0; it < 4000; ++it) {
        for (u32 pc = 0; pc < sizeof prog / sizeof prog[0]; ++pc) {
            u32 up = prog[pc][0], lo = prog[pc][1];
            if (pc == 12) lo = edge_value(r);  // the I-bit pair
            put_pair(a, 1, pc, up, lo);
            put_pair(b, 1, pc, up, lo);
        }
        for (u32 i = 0; i < 12; ++i) {
            const u32 v = edge_value(r);
            std::memcpy(a.data(1) + i * 4, &v, 4);
            std::memcpy(b.data(1) + i * 4, &v, 4);
        }
        a.vu1.start(0);
        b.vu1.start(0);
        t += 200;
        a.vu1.run_to(t);
        b.vu1.run_to(t);
        INFO("iteration " << it);
        const bool same = state_of(a, 1) == state_of(b, 1);
        CHECK(same);
        if (!same) break;
    }
    CHECK(a.vu1.jit_stats()->blocks_run > 0);
    g_counters.clear();
}

TEST_CASE("VU JIT: inline FTOI / ITOF / ABS / CLIP match on edge operands") {
    // M12 S5 (DECISIONS #127): every shift, full and partial dests, vf0 as
    // the target, CLIP twice (the clip register shifts), against the generic
    // decoder. Operands: the FMAC edge floats, exponents round FTOI's
    // saturation (142-160), and edge integers for ITOF.
    constexpr u32 FTOI[] = {0x17C, 0x17D, 0x17E, 0x17F}, ITOF[] = {0x13C, 0x13D, 0x13E, 0x13F};
    constexpr u32 ABS = 0x1FD, CLIP = 0x1FF;
    auto LQ = [](unsigned ft, u32 imm) { return (XYZW << 21) | (ft << 16) | imm; };
    std::vector<std::array<u32, 2>> prog = {{NOPU, LQ(1, 0)}, {NOPU, LQ(2, 1)}, {NOPU, LQ(3, 2)}};
    unsigned fd = 4;
    for (unsigned s = 0; s < 4; ++s) {
        prog.push_back({up11(FTOI[s], XYZW, 1, fd++), NOPL});
        prog.push_back({up11(FTOI[s], 0x5, 2, fd++), NOPL});
        prog.push_back({up11(ITOF[s], XYZW, 3, fd++), NOPL});
        prog.push_back({up11(ITOF[s], 0xA, 1, fd++), NOPL});
    }
    prog.push_back({up11(ABS, XYZW, 2, fd++), NOPL});
    prog.push_back({up11(ABS, 0x3, 3, fd++), NOPL});
    prog.push_back({up11(FTOI[1], XYZW, 1, 0), NOPL});  // to vf0: nothing written
    prog.push_back({up11(CLIP, 0xE, 1, 2), NOPL});
    prog.push_back({up11(CLIP, 0xE, 3, 1), NOPL});
    // The Q forms inline (#127): DIV q = vf1x / vf2y, then MULq / ADDq /
    // MADDq / SUBq while it is pending (the old Q) and after it lands.
    constexpr u32 MULq = 0x1C, ADDq = 0x20, MADDq = 0x21, SUBq = 0x24;
    prog.push_back({NOPU, (0x40u << 25) | (1u << 23) | (0u << 21) | (2u << 16) | (1u << 11) | 0x3BCu});
    prog.push_back({up6(MULq, XYZW, 26, 3, 0), NOPL});
    prog.push_back({up6(ADDq, 0x9, 27, 1, 0), NOPL});
    prog.push_back({up6(MADDq, XYZW, 28, 2, 0), NOPL});
    for (unsigned k = 0; k < 6; ++k) prog.push_back({NOPU, NOPL});
    prog.push_back({up6(MULq, XYZW, 29, 3, 0), NOPL});
    prog.push_back({up6(SUBq, 0x6, 30, 1, 0), NOPL});
    prog.push_back({NOPU | EB, NOPL});
    prog.push_back({NOPU, NOPL});
    auto operand = [](Rng& r) -> u32 {
        switch (r.below(4)) {
            case 0: return edge_value(r);
            case 1: return (r.chance(50) ? 0x80000000u : 0u) | ((140u + r.below(21)) << 23) | (r.next() & 0x7FFFFFu);
            case 2: {
                static constexpr u32 kInt[] = {0u, 1u, 0xFFFFFFFFu, 0x7FFFFFFFu, 0x80000000u, 0x01000000u, 0x01000001u,
                                               0xFEFFFFFFu, 0x00FFFFFFu, 0x80000001u};
                return kInt[r.below(sizeof kInt / sizeof kInt[0])];
            }
            default: return r.next();
        }
    };
    Rng r{0xC0F70001u};
    Rig a(true, true, true), b(false, false);
    Cycles t = 100;
    for (unsigned it = 0; it < 4000; ++it) {
        for (u32 pc = 0; pc < prog.size(); ++pc) {
            put_pair(a, 1, pc, prog[pc][0], prog[pc][1]);
            put_pair(b, 1, pc, prog[pc][0], prog[pc][1]);
        }
        for (u32 i = 0; i < 12; ++i) {
            const u32 v = operand(r);
            std::memcpy(a.data(1) + i * 4, &v, 4);
            std::memcpy(b.data(1) + i * 4, &v, 4);
        }
        a.vu1.start(0);
        b.vu1.start(0);
        t += 200;
        a.vu1.run_to(t);
        b.vu1.run_to(t);
        INFO("iteration " << it);
        const bool same = state_of(a, 1) == state_of(b, 1);
        CHECK(same);
        if (!same) break;
    }
    CHECK(a.vu1.jit_stats()->blocks_run > 0);
    g_counters.clear();
}

TEST_CASE("VU JIT: a counted transform loop matches and runs compiled") {
    Rig a(true, true, true), b(false, false);
    a.vu1.jit_diag()->upper_stats = true;  // counts chained blocks (M12 S5)
    for (Rig* g : {&a, &b}) {
        transform_program(*g);
        for (unsigned i = 0; i < 0x400; ++i) {
            const u32 v = 0x3F800000u + (i * 0x1234u & 0x7FFFFFu);
            std::memcpy(g->data(1) + i * 4, &v, 4);
        }
        for (unsigned v = 10; v <= 13; ++v)
            for (unsigned c = 0; c < 4; ++c) g->r1.vf[v].w[c] = 0x3E800000u + v * 0x10000u + c * 0x1000u;
        g->r1.vi[1] = 0;
        g->r1.vi[2] = 0x200;
        g->r1.vi[3] = 100;
        g->vu1.start(0);
    }
    Cycles t = 100;
    while (a.vu1.busy() || b.vu1.busy()) {
        t += 37;
        a.vu1.run_to(t);
        b.vu1.run_to(t);
        REQUIRE(state_of(a, 1) == state_of(b, 1));
        REQUIRE(t < 100000);
    }
    CHECK(std::memcmp(a.data(1), b.data(1), a.vu1.data_size()) == 0);
    CHECK(a.r1.vi[3] == 0);
    // Blocks entered from run_to or chained from the block before (M12 S5).
    CHECK(a.vu1.jit_stats()->blocks_run + a.vu1.jit_stats()->chained > 50);
    CHECK(a.vu1.jit_stats()->chained > 0);
    g_counters.clear();
}


TEST_CASE("VU JIT: the micro-memory epoch - an upload elsewhere keeps the blocks, a rewrite of a block recompiles it") {
    // M12 S6: a block checks one epoch word on entry. When it changed, run()
    // compares the block's own pairs: the same bytes refresh the word (no
    // recompile), changed bytes compile a new version.
    Rig a(true, true, true), b(false, false);
    auto setup = [&](Rig& g) {
        transform_program(g);
        for (unsigned i = 0; i < 0x400; ++i) {
            const u32 v = 0x3F800000u + (i * 0x1234u & 0x7FFFFFu);
            std::memcpy(g.data(1) + i * 4, &v, 4);
        }
        for (unsigned v = 10; v <= 13; ++v)
            for (unsigned c = 0; c < 4; ++c) g.r1.vf[v].w[c] = 0x3E800000u + v * 0x10000u + c * 0x1000u;
        g.r1.vi[1] = 0;
        g.r1.vi[2] = 0x200;
        g.r1.vi[3] = 100;
    };
    Cycles t = 100;
    auto run_both = [&] {
        a.vu1.start(0);
        b.vu1.start(0);
        while (a.vu1.busy() || b.vu1.busy()) {
            t += 37;
            a.vu1.run_to(t);
            b.vu1.run_to(t);
            REQUIRE(state_of(a, 1) == state_of(b, 1));
            REQUIRE(t < 1000000);
        }
    };
    for (Rig* g : {&a, &b}) setup(*g);
    run_both();
    const u64 compiled = a.vu1.jit_stats()->blocks_compiled;
    const u64 entered = a.vu1.jit_stats()->blocks_run;
    CHECK(compiled > 0);

    // An upload far from the program: the epoch moves, the blocks stay.
    const u32 far = a.vu1.micro_size() / 8u - 1u;
    const u64 epoch = a.vu1.micro_epoch();
    put_pair(a, 1, far, 0x000002FFu, 0x8000033Cu);
    put_pair(b, 1, far, 0x000002FFu, 0x8000033Cu);
    CHECK(a.vu1.micro_epoch() != epoch);
    for (Rig* g : {&a, &b}) setup(*g);
    run_both();
    CHECK(a.vu1.jit_stats()->blocks_compiled == compiled);
    CHECK(a.vu1.jit_stats()->blocks_run > entered);

    // The block at pc 0 rewritten (an E-bit NOP pair) after setup put the
    // program back: a new version, and both units stop at once.
    for (Rig* g : {&a, &b}) setup(*g);
    put_pair(a, 1, 0, 0x400002FFu, 0x8000033Cu);
    put_pair(b, 1, 0, 0x400002FFu, 0x8000033Cu);
    run_both();
    CHECK(a.vu1.jit_stats()->blocks_compiled > compiled);
    CHECK(a.r1.vi[3] == 100);  // the loop never ran
    CHECK(state_of(a, 1) == state_of(b, 1));
    g_counters.clear();
}
