// VU pair decode cache (M9 wave 1, DECISIONS #85): a unit with the cache
// must be indistinguishable from one that decodes every pair. Random VU0 and
// VU1 programs (random upper and lower words, a few E/I bits, branches,
// FDIV/EFU, WAITQ/WAITP, loads/stores, XGKICK on VU1) run on two identical
// rigs, one with set_pair_cache(false), in random run_to slices; between
// slices both rigs get the same micro-memory rewrites (a pair, a run, the
// whole program: what VIF MPG and EE stores do while the unit is idle or
// between slices) and sometimes a restart. After every slice the unit's
// serialized state, its registers, data memory, the GIF's prim count and
// the end-hook counts must match.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <ios>
#include <memory>
#include <vector>

#include "common/counters.h"
#include "common/savestate.h"
#include "ee/ee_intc.h"
#include "gs/gif.h"
#include "gs/gs.h"
#include "gs/gs_mem.h"
#include "gs/gs_raster.h"
#include "vu/vu.h"
#include "vu/vu_regs.h"
#include "vu_rig.h"

using namespace ps2;
using namespace ps2::vu;
using namespace ps2::vu::test;

namespace {

void run_lockstep(u64 seed, unsigned n, unsigned slices) {
    Rng r{seed};
    // a: the cache and the specialized pair handlers; b: neither (every
    // pair decoded and run through the pre-M9 Generic body).
    Rig a(true, true), b(false, false);
    REQUIRE(a.vu(n).pair_cache());
    REQUIRE(!b.vu(n).pair_cache());
    REQUIRE(!b.vu(n).fast_pairs());
    const u32 pcs = a.vu(n).micro_size() / 8u;
    // Data memory and registers: small floats and addresses so loads,
    // stores and branches stay meaningful.
    for (u32 i = 0; i < a.vu(n).data_size() / 4u; ++i) {
        const u32 v = r.chance(50) ? r.below(0x400) : (0x3F000000u + (r.next() & 0x01FFFFFFu));
        std::memcpy(a.data(n) + i * 4, &v, 4);
        std::memcpy(b.data(n) + i * 4, &v, 4);
    }
    for (u32 pc = 0; pc < pcs; ++pc) {
        const u32 up = random_upper(r), lo = random_lower(r, n);
        put_pair(a, n, pc, up, lo);
        put_pair(b, n, pc, up, lo);
    }
    Cycles t = 100;
    for (unsigned s = 0; s < slices; ++s) {
        if (!a.vu(n).busy() || r.chance(3)) {
            const u32 pc = r.below(pcs);
            a.vu(n).start(pc);
            b.vu(n).start(pc);
        }
        t += 1 + r.below(r.chance(50) ? 8u : 400u);
        a.vu(n).run_to(t);
        b.vu(n).run_to(t);
        INFO("seed " << seed << " vu" << n << " slice " << s);
        const bool same_state = state_of(a, n) == state_of(b, n);
        CHECK(same_state);
        CHECK(std::memcmp(a.data(n), b.data(n), a.vu(n).data_size()) == 0);
        CHECK(a.ends[n] == b.ends[n]);
        CHECK(a.rast.prims == b.rast.prims);
        if (!same_state) return;
        if (r.chance(30)) rewrite(r, a, b, n, pcs);
    }
    CHECK(a.vu(n).pairs() > slices);
    g_counters.clear();
}

}  // namespace

TEST_CASE("VU cache: random VU0 programs, rewritten between slices, match the uncached generic decoder") {
    for (u64 seed = 1; seed <= 12; ++seed) run_lockstep(seed * 0x9E3779B97F4A7C15ull, 0, 400);
}

TEST_CASE("VU cache: random VU1 programs (EFU, XGKICK), rewritten between slices, match the uncached generic decoder") {
    for (u64 seed = 1; seed <= 12; ++seed) run_lockstep(seed * 0xD1B54A32D192ED03ull, 1, 400);
}

TEST_CASE("VU cache: a pair rewritten in place is decoded again") {
    Rig g(true);
    // pair 0: ADD.x vf1, vf0, vf0 (1 + 0: vf0.w is 1, x is 0 -> 0); pair 1: E bit, pair 2: slot.
    constexpr u32 NOPU = 0x2FF, NOPL = 0x8000033C;
    auto up_add = [](unsigned dest, unsigned d, unsigned s, unsigned t) {
        return (dest << 21) | (t << 16) | (s << 11) | (d << 6) | 0x28u;
    };
    put_pair(g, 1, 0, up_add(0x1, 1, 0, 0), NOPL);  // add.w vf1, vf0, vf0 -> 2.0
    put_pair(g, 1, 1, NOPU | (1u << 30), NOPL);
    put_pair(g, 1, 2, NOPU, NOPL);
    g.vu1.start(0);
    g.vu1.run_to_idle();
    CHECK(g.r1.vf[1].w[3] == 0x40000000u);
    // Same pc, new upper: add.w vf2 instead of vf1.
    put_pair(g, 1, 0, up_add(0x1, 2, 0, 0), NOPL);
    g.vu1.start(0);
    g.vu1.run_to_idle();
    CHECK(g.r1.vf[2].w[3] == 0x40000000u);
    // I bit on the same pair: the lower word becomes I.
    put_pair(g, 1, 0, NOPU | (1u << 31), 0x12345678u);
    g.vu1.start(0);
    g.vu1.run_to_idle();
    CHECK(g.r1.i == 0x12345678u);
}

#include "common/ps2float_avx512.h"

TEST_CASE("VU cache: the SSE2 FMAC handlers (AVX-512 off) also match the uncached generic decoder") {
    const bool was = ps2f::avx512::enabled();
    ps2f::avx512::set_enabled(false);
    for (u64 seed = 1; seed <= 6; ++seed) run_lockstep(seed * 0xBF58476D1CE4E5B9ull, 1, 400);
    for (u64 seed = 1; seed <= 4; ++seed) run_lockstep(seed * 0x94D049BB133111EBull, 0, 400);
    ps2f::avx512::set_enabled(was);
}

namespace {

/// Register values from the edge classes: zeros, denormal encodings,
/// exponent 255, values around 2^31 for FTOI (every shift), integers for
/// ITOF (0, +-1, INT_MIN/MAX, random), small floats, random bits.
u32 edge_value(Rng& r) {
    const u32 sign = r.chance(50) ? 0x80000000u : 0u;
    switch (r.below(9)) {
        case 0: return sign;
        case 1: return sign | (r.next() & 0x7FFFFFu);                           // exponent 0
        case 2: return sign | 0x7F800000u | (r.next() & 0x7FFFFFu);              // exponent 255
        case 3: return sign | ((140u + r.below(20)) << 23) | (r.next() & 0x7FFFFFu);  // near 2^31 >> shift
        case 4: {
            static constexpr u32 k[] = {0u, 1u, 0xFFFFFFFFu, 0x80000000u, 0x7FFFFFFFu, 0x00FFFFFFu, 0x01000001u};
            return k[r.below(7)];
        }
        case 5: return r.next();
        default: return sign | ((100u + r.below(55)) << 23) | (r.next() & 0x7FFFFFu);
    }
}

}  // namespace

TEST_CASE("VU fast pairs: single pairs on edge-class registers match the generic path (AVX-512 on and off)") {
    const bool was = ps2f::avx512::enabled();
    for (unsigned pass = 0; pass < 2; ++pass) {
        ps2f::avx512::set_enabled(pass == 0 && was);
        Rng r{0xE0E0E0ull + pass};
        Rig a(true, true), b(false, false);
        for (unsigned it = 0; it < 60000; ++it) {
            const unsigned n = r.below(2);
            a.vu(n).reset();
            b.vu(n).reset();
            VuRegs regs;
            for (unsigned v = 1; v < 32; ++v)
                for (unsigned c = 0; c < 4; ++c) regs.vf[v].w[c] = edge_value(r);
            for (unsigned c = 0; c < 4; ++c) regs.acc.w[c] = edge_value(r);
            regs.vf[0].w[3] = kVf0W;
            for (unsigned v = 1; v < 16; ++v) regs.vi[v] = static_cast<u16>(r.next());
            regs.i = edge_value(r);
            regs.status = r.next() & 0xFFFu;
            regs.mac = r.next() & 0xFFFFu;
            regs.clip = r.next() & 0xFFFFFFu;
            (n ? a.r1 : a.r0) = regs;
            (n ? b.r1 : b.r0) = regs;
            for (u32 i = 0; i < a.vu(n).data_size() / 4u; ++i) {
                const u32 v = edge_value(r);
                std::memcpy(a.data(n) + i * 4, &v, 4);
                std::memcpy(b.data(n) + i * 4, &v, 4);
            }
            u32 up = r.next() & 0x07FFFFFFu;
            if (r.chance(10)) up |= 1u << 31;  // I bit
            const u32 lo = random_lower(r, n);
            for (Rig* g : {&a, &b}) {
                put_pair(*g, n, 0, up, lo);
                put_pair(*g, n, 1, 0x2FFu | (1u << 30), 0x8000033Cu);
                put_pair(*g, n, 2, 0x2FFu, 0x8000033Cu);
                g->vu(n).start(0);
                g->vu(n).run_to(g->vu(n).clock() + 64);
            }
            const bool same_state = state_of(a, n) == state_of(b, n);
            const bool same_mem = std::memcmp(a.data(n), b.data(n), a.vu(n).data_size()) == 0;
            if (!same_state || !same_mem) {
                INFO("vu" << n << " upper " << std::hex << up << " lower " << lo << " avx512 " << ps2f::avx512::enabled());
                CHECK(same_state);
                CHECK(same_mem);
                break;
            }
        }
    }
    ps2f::avx512::set_enabled(was);
    g_counters.clear();
}
