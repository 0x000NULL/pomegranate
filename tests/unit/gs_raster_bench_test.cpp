// GS rasterizer speed microbenchmark (M9): prims of the shapes the games
// draw most (bilinear CLUT triangles with blending and a depth test, CT32
// sprites, Gouraud triangles, bilinear CT24 full-screen sprites) drawn many
// times; prints million pixels per second per scene and a hash of GS memory
// (A/B runs must print the same hashes). Skipped by default; run it on the
// release build:
//   build/release/ps2emu_tests --test-case='GS bench*' --no-skip
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <bit>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <vector>

#if defined(__linux__)
#include <signal.h>
#include <sys/time.h>
#include <ucontext.h>
#endif

#include "ee/ee_regs.h"
#include "gs/gs_mem.h"
#include "gs/gs_raster.h"

using namespace ps2;
using namespace ps2::gs;

namespace {

namespace RG = ::ps2::ee::gs::reg;

struct Rng {
    u64 s;
    u32 next() {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        return static_cast<u32>(s >> 33);
    }
    u32 below(u32 n) { return next() % n; }
};

u32 fbits(float f) { return std::bit_cast<u32>(f); }

constexpr u32 kOfs = 2048u * 16u;  // XYOFFSET: window (0, 0) at 2048.0

struct Scene {
    const char* name;
    GsRegs regs;
    std::vector<Prim> prims;
};

GsRegs base_regs(u64 tex0, u64 tex1, u64 alpha, u64 test, u64 zbuf) {
    GsRegs g;
    g.r[RG::XYOFFSET_1] = u64{kOfs} | (u64{kOfs} << 32);
    g.r[RG::SCISSOR_1] = u64{0} | (u64{639} << 16) | (u64{0} << 32) | (u64{447} << 48);
    g.r[RG::FRAME_1] = u64{0} | (u64{10} << 16) | (u64{psm::CT32} << 24);
    g.r[RG::ZBUF_1] = zbuf;
    g.r[RG::TEX0_1] = tex0;
    g.r[RG::TEX1_1] = tex1;
    g.r[RG::ALPHA_1] = alpha;
    g.r[RG::TEST_1] = test;
    g.r[RG::COLCLAMP] = 1;
    g.r[RG::TEXA] = u64{0x80} | (u64{0x80} << 32);  // TA0 = TA1 = 0x80
    return g;
}

Vertex vtx(Rng& r, s32 x, s32 y) {
    Vertex v;
    v.x = static_cast<u16>(kOfs + static_cast<u32>(x) * 16u + r.below(16));
    v.y = static_cast<u16>(kOfs + static_cast<u32>(y) * 16u + r.below(16));
    v.z = 0x100000u + r.below(0x800000u);
    v.r = static_cast<u8>(r.next());
    v.g = static_cast<u8>(r.next());
    v.b = static_cast<u8>(r.next());
    v.a = static_cast<u8>(r.below(129));
    v.s = fbits(static_cast<float>(r.below(1024)) / 1024.0f);
    v.t = fbits(static_cast<float>(r.below(1024)) / 1024.0f);
    v.q = fbits(1.0f);
    return v;
}

std::vector<Scene> scenes() {
    std::vector<Scene> out;
    const u64 z24_test = (u64{1} << 16) | (u64{2} << 17);             // ZTE, GEQUAL
    const u64 zbuf24 = u64{0x100} | (u64{psm::Z24 & 15u} << 24);       // ZBP 0x100 (8 MB/32 words)
    const u64 zbuf_off = u64{0x100} | (u64{psm::Z24 & 15u} << 24) | (u64{1} << 32);  // ZMSK
    const u64 blend = 0x44;  // (Cs - Cd) * As + Cd
    const u64 bilin = 1u | (1u << 5) | (1u << 6);  // LCM 1 (LOD = K = 0), MMAG/MMIN linear
    auto tex0 = [](u32 tpsm, u32 tbp, u32 tbw, u32 tw, u32 th, u32 tfx, u32 cbp) {
        return u64{tbp} | (u64{tbw} << 14) | (u64{tpsm} << 20) | (u64{tw} << 26) | (u64{th} << 30) | (u64{1} << 34) |
               (u64{tfx} << 35) | (u64{cbp} << 37) | (u64{psm::CT32} << 51);
    };
    Rng r{12345};
    {
        Scene s{"tri bilinear T8 modulate blend z", base_regs(tex0(psm::T8, 0x3300, 4, 8, 8, 0, 0x3F00), bilin, blend, z24_test, zbuf24), {}};
        for (unsigned i = 0; i < 3000; ++i) {
            Prim p;
            p.type = prim_type::TRIANGLE;
            p.attr = f::IIP | f::TME | f::ABE;
            p.nverts = 3;
            const s32 cx = static_cast<s32>(r.below(600)), cy = static_cast<s32>(r.below(410));
            for (unsigned k = 0; k < 3; ++k)
                p.v[k] = vtx(r, cx + static_cast<s32>(r.below(40)), cy + static_cast<s32>(r.below(40)));
            s.prims.push_back(p);
        }
        out.push_back(s);
    }
    {
        Scene s{"sprite nearest CT32 decal", base_regs(tex0(psm::CT32, 0x3300, 4, 8, 8, 1, 0), 0, 0, 0, zbuf_off), {}};
        for (unsigned i = 0; i < 400; ++i) {
            Prim p;
            p.type = prim_type::SPRITE;
            p.attr = f::TME | f::FST;
            p.nverts = 2;
            const s32 x = static_cast<s32>(r.below(576)), y = static_cast<s32>(r.below(384));
            p.v[0] = vtx(r, x, y);
            p.v[1] = vtx(r, x + 64, y + 64);
            p.v[0].u = static_cast<u16>(r.below(128) * 16);
            p.v[0].v = static_cast<u16>(r.below(128) * 16);
            p.v[1].u = static_cast<u16>(p.v[0].u + 64 * 16);
            p.v[1].v = static_cast<u16>(p.v[0].v + 64 * 16);
            s.prims.push_back(p);
        }
        out.push_back(s);
    }
    {
        Scene s{"tri gouraud z", base_regs(0, 0, 0, z24_test, zbuf24), {}};
        for (unsigned i = 0; i < 3000; ++i) {
            Prim p;
            p.type = prim_type::TRIANGLE;
            p.attr = f::IIP;
            p.nverts = 3;
            const s32 cx = static_cast<s32>(r.below(600)), cy = static_cast<s32>(r.below(410));
            for (unsigned k = 0; k < 3; ++k)
                p.v[k] = vtx(r, cx + static_cast<s32>(r.below(40)), cy + static_cast<s32>(r.below(40)));
            s.prims.push_back(p);
        }
        out.push_back(s);
    }
    {
        Scene s{"sprite bilinear CT24 modulate blend", base_regs(tex0(psm::CT24, 0x3300, 8, 9, 8, 0, 0), bilin, blend, 0, zbuf_off), {}};
        for (unsigned i = 0; i < 12; ++i) {
            Prim p;
            p.type = prim_type::SPRITE;
            p.attr = f::TME | f::ABE;
            p.nverts = 2;
            p.v[0] = vtx(r, 0, 0);
            p.v[1] = vtx(r, 640, 448);
            p.v[0].s = fbits(0.0f);
            p.v[0].t = fbits(0.0f);
            p.v[1].s = fbits(0.625f);
            p.v[1].t = fbits(0.875f);
            s.prims.push_back(p);
        }
        out.push_back(s);
    }
    return out;
}

#if defined(__linux__)
// GSB_SAMPLE=<file>: a SIGPROF program-counter sampler (every 50 us of CPU
// time) that writes one hex offset from the executable's start per sample,
// for addr2line (gprof -l cannot read this binary).
extern "C" char __executable_start;
constexpr unsigned kSamples = 1u << 22;
unsigned long g_pc[kSamples];
volatile unsigned g_npc = 0;
void on_prof(int, siginfo_t*, void* uc) {
    const unsigned i = g_npc;
    if (i < kSamples) {
        g_pc[i] = static_cast<unsigned long>(static_cast<ucontext_t*>(uc)->uc_mcontext.gregs[REG_RIP]) -
                  reinterpret_cast<unsigned long>(&__executable_start);
        g_npc = i + 1;
    }
}
struct Sampler {
    const char* out = std::getenv("GSB_SAMPLE");
    Sampler() {
        if (!out) return;
        struct sigaction sa {};
        sa.sa_sigaction = on_prof;
        sa.sa_flags = SA_SIGINFO | SA_RESTART;
        sigaction(SIGPROF, &sa, nullptr);
        const itimerval it{{0, 50}, {0, 50}};
        setitimer(ITIMER_PROF, &it, nullptr);
    }
    ~Sampler() {
        if (!out) return;
        const itimerval off{};
        setitimer(ITIMER_PROF, &off, nullptr);
        if (FILE* f = std::fopen(out, "w")) {
            for (unsigned i = 0; i < g_npc; ++i) std::fprintf(f, "%lx\n", g_pc[i]);
            std::fclose(f);
        }
    }
};
#else
struct Sampler {};
#endif

u64 mem_hash(const GsMemory& m) {
    u64 h = 1469598103934665603ull;
    for (u32 i = 0; i < GsMemory::kWords; ++i) h = (h ^ m.words()[i]) * 1099511628211ull;
    return h;
}

}  // namespace

TEST_CASE("GS bench: rasterizer scenes" * doctest::skip()) {
    // GSB_SCENE=<text>: only the scenes whose name contains it; GSB_PATH=
    // span|pixel: only that path (for profiling one of them).
    const char* only = std::getenv("GSB_SCENE");
    const char* path = std::getenv("GSB_PATH");
    const Sampler sampler;
    const char* reps_env = std::getenv("GSB_REPS");  // repetitions per scene (default 8)
    const unsigned reps = reps_env ? static_cast<unsigned>(std::atoi(reps_env)) : 8u;
    for (Scene& s : scenes())
        for (const bool span : {false, true}) {
            if (only && !std::strstr(s.name, only)) continue;
            if (path && std::strcmp(path, span ? "span" : "pixel") != 0) continue;
            Rasterizer::set_span_path(span);
            GsMemory mem;
            Rng r{777};
            for (u32 i = 0; i < GsMemory::kWords; ++i) mem.words()[i] = r.next();
            Rasterizer ras;
            const auto t0 = std::chrono::steady_clock::now();
            for (unsigned rep = 0; rep < reps; ++rep)
                for (const Prim& p : s.prims) ras.draw(p, s.regs, mem);
            const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            std::printf("%-38s %-5s %7.1f ms %8.1f Mpix/s  hash %016llx\n", s.name, span ? "span" : "pixel",
                        sec * 1e3, static_cast<double>(ras.stats.pixels) / sec / 1e6,
                        static_cast<unsigned long long>(mem_hash(mem)));
            CHECK(ras.stats.pixels > 0);
        }
    Rasterizer::set_span_path(true);
}
