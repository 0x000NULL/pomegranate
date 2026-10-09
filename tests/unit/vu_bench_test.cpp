// VU speed microbenchmark (M9): a VU1 vertex-transform loop (the shape of
// the games' VU1 microcode: a 4x4 matrix times each vertex through ACC,
// FTOI4, loads and stores through vi pointers, a counted branch) run many
// times; prints million pairs per second. Skipped by default; run it on the
// release build:
//   build/release/ps2emu_tests --test-case='VU bench*' --no-skip
// It checks nothing about speed, only that every variant computed the same
// memory and registers (the cache on and off).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <memory>

#include "ee/ee_intc.h"
#include "gs/gif.h"
#include "gs/gs.h"
#include "gs/gs_mem.h"
#include "gs/gs_raster.h"
#include "vu/vu.h"
#include "vu/vu_regs.h"
#include "pc_sampler.h"

using namespace ps2;
using namespace ps2::vu;

namespace {

constexpr u32 NOPU = 0x2FF, NOPL = 0x8000033C, EB = 1u << 30;
constexpr unsigned XYZW = 0xF;

constexpr u32 up6(u32 op6, unsigned dest, unsigned fd, unsigned fs, unsigned ft) {
    return (dest << 21) | (ft << 16) | (fs << 11) | (fd << 6) | op6;
}
constexpr u32 up11(u32 op11, unsigned dest, unsigned fs, unsigned ft) {
    return (dest << 21) | (ft << 16) | (fs << 11) | op11;
}
// ACC forms: MULAbc (0x6F), MADDAbc (0x2F) are op11 = group << 2 | bc.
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

struct NullRaster final : public gs::Rasterizer {
    void draw(const gs::Prim&, const gs::GsRegs&, gs::GsMemory&) override {}
};

struct Rig {
    alignas(16) u8 micro[0x4000]{};
    alignas(16) u8 data[0x4000]{};
    std::unique_ptr<gs::GsMemory> gmem = std::make_unique<gs::GsMemory>();
    NullRaster rast;
    ee::Intc intc{ee::IrqLine{}};
    gs::Gs gs{*gmem, rast, intc};
    gs::Gif gif{gs};
    VuRegs r;
    Vu vu{1, r, micro, data, intc, &gif};

    void put(u32 pc, u32 upper, u32 lower) {
        std::memcpy(micro + pc * 8, &lower, 4);
        std::memcpy(micro + pc * 8 + 4, &upper, 4);
        vu.micro_written();  // M12 S6
    }
    int upper_mode = 0;  // 0: the real uppers, 1: NOP, 2: MAX.bc (the upper plumbing without ps2float math)
    void put_u(u32 pc, u32 upper, u32 lower) {
        if (upper_mode == 1) upper = NOPU;
        if (upper_mode == 2) upper = up6(0x10u | (pc & 3u), XYZW, 3 + (pc & 1u), 10 + (pc & 3u), 1);
        put(pc, upper, lower);
    }
    void program() {
        // vi1 = input (qw 0x000), vi2 = output (qw 0x200), vi3 = vertex count.
        put_u(0, MULAbc(0, 10, 1), LQI(2, 1));
        put_u(1, MADDAbc(1, 11, 1), NOPL);
        put_u(2, MADDAbc(2, 12, 1), NOPL);
        put_u(3, MADDbc(3, 3, 13, 1), ISUBIU(3, 3, 1));
        put_u(4, FTOI4(4, 3), NOPL);
        put_u(5, MULAbc(0, 10, 2), SQI(4, 2));
        put_u(6, MADDAbc(1, 11, 2), LQI(1, 1));
        put_u(7, MADDAbc(2, 12, 2), IBNE(3, 0, -8));
        put_u(8, MADDbc(3, 3, 13, 2), NOPL);
        put(9, NOPU | EB, NOPL);
        put(10, NOPU, NOPL);
        for (u32 i = 0; i < 0x200 * 4; ++i) {
            const u32 f = 0x3F800000u + ((i * 2654435761u) & 0x007FFFFFu);  // [1, 2)
            std::memcpy(data + i * 4, &f, 4);
        }
        for (unsigned v = 10; v <= 13; ++v)
            for (unsigned c = 0; c < 4; ++c) r.vf[v].w[c] = 0x3E800000u + v * 0x10000u + c * 0x1000u;
    }
    void start() {
        r.vi[1] = 0;
        r.vi[2] = 0x200;
        r.vi[3] = 0x1F0;  // vertices (the output stays inside data memory)
        vu.start(0);
    }
};

double run(bool cache, u64& pairs, std::vector<u8>& out, int upper_mode = 0, bool jit = false) {
    auto g = std::make_unique<Rig>();
    g->intc.reset();
    g->gs.reset();
    g->gif.reset();
    g->vu.reset();
    g->vu.set_pair_cache(cache);
    g->vu.set_jit(jit);
    g->upper_mode = upper_mode;
    g->program();
    const auto t0 = std::chrono::steady_clock::now();
    for (unsigned rep = 0; rep < 2000; ++rep) {
        g->start();
        if (jit)
            g->vu.run_to(g->vu.clock() + (Cycles{1} << 40));  // run_to is the path the JIT takes
        else
            g->vu.run_to_idle();
    }
    const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    pairs = g->vu.pairs();
    out.assign(g->data, g->data + sizeof g->data);
    const u8* rb = reinterpret_cast<const u8*>(&g->r);
    out.insert(out.end(), rb, rb + sizeof g->r);
    return s;
}

}  // namespace

TEST_CASE("VU bench: VU1 transform loop, cache off and on" * doctest::skip()) {
    const test::PcSampler sampler;  // PC_SAMPLE=<file> (pc_sampler.h)
    u64 p0 = 0, p1 = 0;
    std::vector<u8> m0, m1;
    const double s0 = run(false, p0, m0);
    const double s1 = run(true, p1, m1);
    std::printf("VU bench: %llu pairs; uncached %.1f Mpairs/s, cached %.1f Mpairs/s\n",
                static_cast<unsigned long long>(p1), static_cast<double>(p0) / s0 / 1e6,
                static_cast<double>(p1) / s1 / 1e6);
    CHECK(p0 == p1);
    CHECK(m0 == m1);
    u64 p2 = 0;
    std::vector<u8> m2;
    const double s2 = run(true, p2, m2, 1);
    std::printf("VU bench: same loop with NOP uppers (lower + core overhead only): cached %.1f Mpairs/s\n",
                static_cast<double>(p2) / s2 / 1e6);
    u64 p3 = 0;
    std::vector<u8> m3;
    const double s3 = run(true, p3, m3, 2);
    std::printf("VU bench: same loop with MAX.bc uppers (upper plumbing, no float math): cached %.1f Mpairs/s\n",
                static_cast<double>(p3) / s3 / 1e6);
    for (int mode = 0; mode < 3; ++mode) {
        u64 pj = 0;
        std::vector<u8> mj;
        const double sj = run(true, pj, mj, mode, true);
        std::printf("VU bench: JIT, %s uppers: %.1f Mpairs/s\n", mode == 0 ? "real" : (mode == 1 ? "NOP" : "MAX.bc"),
                    static_cast<double>(pj) / sj / 1e6);
        if (mode == 0) {
            CHECK(pj == p1);
            CHECK(mj == m1);
        }
    }
}

#include "common/ps2float_avx512.h"
#include "common/ps2float_simd.h"
#include "vu/vu_alu.h"

TEST_CASE("VU bench: madd kernel, scalar x4 against madd4" * doctest::skip()) {
    constexpr unsigned N = 4096;
    static u32 a[N][4], b[N][4], c[N][4];
    u64 s = 12345;
    auto rnd = [&] {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        return static_cast<u32>(s >> 33);
    };
    for (unsigned i = 0; i < N; ++i)
        for (unsigned l = 0; l < 4; ++l) {
            a[i][l] = 0x3E000000u + (rnd() & 0x01FFFFFFu);
            b[i][l] = 0x3E000000u + (rnd() & 0x01FFFFFFu);
            c[i][l] = (rnd() & 0x80000000u) | (0x3E000000u + (rnd() & 0x01FFFFFFu));
        }
    u32 sink = 0;
    auto t0 = std::chrono::steady_clock::now();
    for (unsigned rep = 0; rep < 2000; ++rep)
        for (unsigned i = 0; i < N; ++i)
            for (unsigned l = 0; l < 4; ++l) {
                const ps2f::Result r = fmadd(ps2float{c[i][l]}, ps2float{a[i][l]}, ps2float{b[i][l]});
                sink += r.v.bits + r.flags;
            }
    const double ts = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    t0 = std::chrono::steady_clock::now();
    __m128i acc = _mm_setzero_si128();
    for (unsigned rep = 0; rep < 2000; ++rep)
        for (unsigned i = 0; i < N; ++i) {
            const ps2f::simd::R4 r = ps2f::simd::madd4(_mm_loadu_si128(reinterpret_cast<const __m128i*>(c[i])),
                                                       _mm_loadu_si128(reinterpret_cast<const __m128i*>(a[i])),
                                                       _mm_loadu_si128(reinterpret_cast<const __m128i*>(b[i])));
            acc = _mm_add_epi32(acc, _mm_add_epi32(r.v, r.f));
        }
    const double tv = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    sink += static_cast<u32>(_mm_cvtsi128_si32(acc));
    double th = 0;
    if (ps2f::avx512::available()) {
        t0 = std::chrono::steady_clock::now();
        acc = _mm_setzero_si128();
        for (unsigned rep = 0; rep < 2000; ++rep)
            for (unsigned i = 0; i < N; ++i) {
                const ps2f::simd::R4 r = ps2f::avx512::madd4(
                    _mm_loadu_si128(reinterpret_cast<const __m128i*>(c[i])),
                    _mm_loadu_si128(reinterpret_cast<const __m128i*>(a[i])),
                    _mm_loadu_si128(reinterpret_cast<const __m128i*>(b[i])));
                acc = _mm_add_epi32(acc, _mm_add_epi32(r.v, r.f));
            }
        th = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        sink += static_cast<u32>(_mm_cvtsi128_si32(acc));
    }
    const double vecs = 2000.0 * N;
    std::printf("VU bench: madd per 4-lane vector: scalar %.2f ns, simd %.2f ns, avx512 %.2f ns (sink %u)\n",
                ts / vecs * 1e9, tv / vecs * 1e9, th / vecs * 1e9, sink);
}
