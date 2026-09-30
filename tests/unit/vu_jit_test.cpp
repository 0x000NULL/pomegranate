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

#include <cstring>

#include "common/counters.h"
#include "common/ps2float_avx512.h"
#include "vu/jit/vu_jit.h"
#include "vu_rig.h"

using namespace ps2;
using namespace ps2::vu;
using namespace ps2::vu::test;

namespace {

void run_jit_lockstep(u64 seed, unsigned slices, bool short_slices) {
    Rng r{seed};
    Rig a(true, true, true), b(false, false);
    REQUIRE(a.vu1.jit());
    REQUIRE(!b.vu1.jit());
    const u32 pcs = a.vu1.micro_size() / 8u;
    for (u32 i = 0; i < a.vu1.data_size() / 4u; ++i) {
        const u32 v = r.chance(50) ? r.below(0x400) : (0x3F000000u + (r.next() & 0x01FFFFFFu));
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

TEST_CASE("VU JIT: a counted transform loop matches and runs compiled") {
    Rig a(true, true, true), b(false, false);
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
    CHECK(a.vu1.jit_stats()->blocks_run > 50);
    g_counters.clear();
}

