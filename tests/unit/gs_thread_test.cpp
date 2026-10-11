// GS threading (M7 lane T, gs_thread.h): the GS thread + N raster workers
// must leave GS memory, page classes, the CLUT, the cross-format counters
// and every RasterStats counter exactly as the synchronous GS does, for any
// N. Two drivers:
//   * random register streams (draws with random contexts over overlapping
//     frame / Z / texture pages, CLUT loads, host->local transfers in random
//     chunks, local->local copies) fed to a synchronous Gs and to threaded
//     ones with N = 1, 2, 4, 8, compared after each sync, repeatedly;
//   * the GS golden programs (tests/golden/ENABLED) on a Machine with
//     gs_threads 1, 2, 4, 8 against gs_threads 0: output, frame CRC, the
//     non-black frame count, raster statistics and state_hash.
// Run under TSan as well (DECISIONS #67): the workers share GS memory.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "common/counters.h"
#include "common/savestate.h"
#include "ee/ee_intc.h"
#include "ee/ee_regs.h"
#include "gs/gs.h"
#include "gs/gs_mem.h"
#include "gs/gs_raster.h"
#include "gs/gpu/gpu_gs.h"
#include "gs/gs_thread.h"
#include "gs/gs_verify.h"
#include "machine/machine.h"
#include "support/mips_bin.h"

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
    bool chance(u32 pct) { return below(100) < pct; }
    template <size_t N>
    u32 pick(const u32 (&a)[N]) { return a[below(N)]; }
};

constexpr u32 kFramePsm[] = {psm::CT32, psm::CT32, psm::CT32, psm::CT24, psm::CT16, psm::CT16S, psm::Z32, 0x05u};
constexpr u32 kZPsm[] = {0u, 1u, 2u, 0xAu, 3u};  // ZBUF.PSM field: Z32, Z24, Z16, Z16S, invalid
constexpr u32 kTexPsm[] = {psm::CT32, psm::CT24, psm::CT16, psm::CT16S, psm::T8,  psm::T8,
                           psm::T4,   psm::T4,   psm::T8H,  psm::T4HL,  psm::T4HH, psm::Z32};
constexpr u32 kCpsm[] = {psm::CT32, psm::CT32, psm::CT16, psm::CT16S};

u32 rfloat(Rng& r) {
    const u32 e = 127u - 6u + r.below(13);
    return (e << 23) | (r.next() & 0x7FFFFFu);
}

/// The GPU GS among Rig's backends (M12).
constexpr unsigned kGpu = ~0u;

/// One synchronous and several threaded (or GPU) GS front ends fed the same writes.
struct Rig {
    struct One {
        GsMemory mem;
        Rasterizer rast;
        ee::Intc intc{ee::IrqLine{}};
        Gs gs{mem, rast, intc};
        std::unique_ptr<GsBackend> be;
        GsThread* th = nullptr;  ///< be when it is a GS thread
        One(unsigned workers, bool small) {
            intc.reset();
            gs.reset();
            if (workers == kGpu) {
                // M12: the GPU GS (the `vulkan` ctest; lavapipe in Docker).
                std::string err;
                be = GpuGs::create(mem, rast, &err);
                INFO(err);
                REQUIRE(be);
            } else if (workers) {
                auto t = small ? std::make_unique<GsThread>(mem, rast, workers, 64, 1024)
                               : std::make_unique<GsThread>(mem, rast, workers);
                th = t.get();
                be = std::move(t);
            }
            gs.set_async(be.get());
        }
        ~One() {
            gs.set_async(nullptr);
            be.reset();
        }
    };
    std::vector<std::unique_ptr<One>> v;
    /// small: tiny hand-over rings, so they wrap and fill all the time.
    explicit Rig(std::initializer_list<unsigned> workers, bool small = false) {
        for (unsigned w : workers) v.push_back(std::make_unique<One>(w, small));
    }
    void reg(u32 r, u64 val) {
        for (auto& o : v) o->gs.write_reg(r, val);
    }
    void image(const std::vector<u8>& bytes) {
        size_t n0 = 0;
        for (size_t i = 0; i < v.size(); ++i) {
            const size_t n = v[i]->gs.image_write(bytes);
            if (i == 0) n0 = n;
            CHECK(n == n0);
        }
    }
    void fill(Rng& r) {
        std::vector<u32> w(GsMemory::kWords);
        for (u32& x : w) x = r.next();
        for (auto& o : v) std::memcpy(o->mem.words(), w.data(), GsMemory::kBytes);
    }
    static std::vector<u8> saved(GsMemory& m) {
        MemoryStream s;
        m.serialize(s);
        return s.data();
    }
    /// Syncs every threaded GS and compares it with v[0]; false on a mismatch.
    bool same(const char* where) {
        for (auto& o : v)
            if (o->be) o->be->sync();
        const One& a = *v[0];
        bool all = true;
        for (size_t i = 1; i < v.size(); ++i) {
            One& b = *v[i];
            INFO(where << ": " << (b.th ? "workers " + std::to_string(b.th->workers()) : std::string("gpu")));
            const bool mem = std::memcmp(a.mem.words(), b.mem.words(), GsMemory::kBytes) == 0;
            CHECK(mem);
            CHECK(a.rast.stats.pixels == b.rast.stats.pixels);
            CHECK(a.rast.stats.texels == b.rast.stats.texels);
            for (unsigned t = 0; t < 7; ++t) CHECK(a.rast.stats.prims[t] == b.rast.stats.prims[t]);
            CHECK(a.mem.cross_format_reads() == b.mem.cross_format_reads());
            const bool st = saved(v[0]->mem) == saved(b.mem);  // page classes, CLUT, CBP0/1, cross_seen
            CHECK(st);
            all = all && mem && st && a.rast.stats.pixels == b.rast.stats.pixels &&
                  a.rast.stats.texels == b.rast.stats.texels;
        }
        return all;
    }
};

/// calm: a game-like layout - one 640-wide frame at page 0, Z at page 200,
/// textures and transfers from page 300 on - so most prims run in parallel
/// in long epochs; otherwise everything overlaps everything.
void random_context(Rng& r, Rig& g, unsigned c, bool calm) {
    const u32 off = c;
    const u32 ofx = 2048u * 16u - 16u * r.below(8), ofy = 2048u * 16u - 16u * r.below(8);
    g.reg(RG::XYOFFSET_1 + off, u64{ofx} | (u64{ofy} << 32));
    // Mostly a screen-sized scissor so boxes span many worker row blocks.
    const u32 sx0 = r.below(24), sy0 = r.below(24);
    const u32 sx1 = r.chance(70) ? 100u + r.below(200) : sx0 + r.below(64);
    const u32 sy1 = r.chance(70) ? 60u + r.below(200) : sy0 + r.below(64);
    g.reg(RG::SCISSOR_1 + off, u64{sx0} | (u64{sx1 & 2047u} << 16) | (u64{sy0} << 32) | (u64{sy1 & 2047u} << 48));
    const u32 tpsm = r.pick(kTexPsm);
    const u32 tw = 3u + r.below(6), th = 3u + r.below(6);
    const u32 cld = r.chance(40) ? r.below(6) : 0u;
    // TBP0 over the first 48 pages: often the frame's or the Z buffer's own
    // pages (render to texture / feedback), often clear of both.
    const u32 tbase = calm ? 300u * 32u : 0u;
    const u64 tex0 = u64{tbase + r.below(48 * 32)} | (u64{1u + r.below(8)} << 14) | (u64{tpsm} << 20) | (u64{tw} << 26) |
                     (u64{th} << 30) | (u64{r.below(2)} << 34) | (u64{r.below(4)} << 35) |
                     (u64{tbase + r.below(48 * 32)} << 37) | (u64{r.pick(kCpsm)} << 51) | (u64{r.chance(20) ? 1u : 0u} << 55) |
                     (u64{r.below(32)} << 56) | (u64{cld} << 61);
    g.reg(RG::TEX0_1 + off, tex0);
    g.reg(RG::TEX1_1 + off, (u64{r.below(2)} << 5) | (u64{r.below(6)} << 6) | (u64{1} << 0));
    const u64 cl = u64{r.below(16)} | (u64{r.below(64)} << 4) | (u64{r.below(128)} << 14) | (u64{r.below(64)} << 24) |
                   (u64{r.below(128)} << 34);
    g.reg(RG::CLAMP_1 + off, cl);
    g.reg(RG::ALPHA_1 + off, u64{r.below(256)} | (u64{r.below(256)} << 32));
    u64 test = u64{r.next()} & 0x7FFFFu;
    if (r.chance(70)) {
        test &= ~u64{0x4001u};
        test = (test & ~(u64{3} << 17)) | (u64{1u + r.below(3)} << 17) | (u64{1} << 16);
    }
    g.reg(RG::TEST_1 + off, test);
    g.reg(RG::FBA_1 + off, r.below(2));
    // FRAME in pages 0..23 (widths 1..10 x 64, sometimes 0 or narrow so rows
    // alias), ZBUF in pages 8..39: overlapping each other and the textures.
    const u32 fbw = calm ? 10u : (r.chance(8) ? 0u : (r.chance(10) ? 1u : 2u + r.below(9)));
    const u32 fbmsk = r.chance(80) ? 0u : r.next();
    const u32 fbp = calm ? 0u : r.below(24), zbp = calm ? 200u : 8u + r.below(32);
    const u32 fpsm = calm ? (r.chance(80) ? psm::CT32 : psm::CT16S) : r.pick(kFramePsm);
    g.reg(RG::FRAME_1 + off, u64{fbp} | (u64{fbw} << 16) | (u64{fpsm} << 24) | (u64{fbmsk} << 32));
    g.reg(RG::ZBUF_1 + off, u64{zbp} | (u64{r.pick(kZPsm)} << 24) | (u64{r.chance(25) ? 1u : 0u} << 32));
}

void random_globals(Rng& r, Rig& g) {
    g.reg(RG::PRMODECONT, 1);
    g.reg(RG::TEXA, u64{r.below(256)} | (u64{r.below(2)} << 15) | (u64{r.below(256)} << 32));
    g.reg(RG::FOGCOL, r.next() & 0xFFFFFFu);
    g.reg(RG::DIMX, (u64{r.next()} << 32) | r.next());
    g.reg(RG::DTHE, r.below(2));
    g.reg(RG::COLCLAMP, r.chance(70) ? 1u : 0u);
    g.reg(RG::PABE, r.chance(20) ? 1u : 0u);
    g.reg(RG::SCANMSK, r.chance(85) ? 0u : r.below(4));
    g.reg(RG::TEXCLUT, r.next() & 0x3FFFFFu);
}

void random_prim(Rng& r, Rig& g) {
    static constexpr u32 kTypes[] = {prim_type::POINT,    prim_type::LINE,           prim_type::LINE_STRIP,
                                     prim_type::TRIANGLE, prim_type::TRIANGLE_STRIP, prim_type::TRIANGLE_FAN,
                                     prim_type::SPRITE,   prim_type::SPRITE};
    const u32 type = r.pick(kTypes);
    const u32 attr = r.next() & 0x7F8u;
    g.reg(RG::PRIM, type | attr);
    const bool big = r.chance(30);
    const unsigned nv = 1u + r.below(6);
    const u32 cx = 2048u * 16u + r.below(200 * 16), cy = 2048u * 16u + r.below(200 * 16);
    for (unsigned i = 0; i < nv; ++i) {
        const u32 span = big ? 300u * 16u : 40u * 16u;
        const u32 x = cx + r.below(span) - span / 2, y = cy + r.below(span) - span / 2;
        g.reg(RG::RGBAQ, u64{r.next()} | (u64{rfloat(r)} << 32));
        g.reg(RG::ST, u64{rfloat(r)} | (u64{rfloat(r)} << 32));
        g.reg(RG::UV, u64{r.below(0x3FFF)} | (u64{r.below(0x3FFF)} << 16));
        g.reg(RG::FOG, u64{r.below(256)} << 56);
        g.reg(RG::XYZ2, u64{x & 0xFFFFu} | (u64{y & 0xFFFFu} << 16) | (u64{r.next()} << 32));
    }
}

void random_transfer(Rng& r, Rig& g, bool calm) {
    static constexpr u32 kPsm[] = {psm::CT32, psm::CT24, psm::CT16, psm::T8, psm::T4, psm::T4HH, psm::Z32};
    const u32 p = r.pick(kPsm), sp = r.pick(kPsm);
    const u32 w = 1u + r.below(80), h = 1u + r.below(40);
    const u32 tbase = calm ? 300u * 32u : 0u;
    const u64 bitblt = u64{tbase + r.below(48 * 32)} | (u64{1u + r.below(6)} << 16) | (u64{sp} << 24) |
                       (u64{tbase + r.below(48 * 32)} << 32) | (u64{1u + r.below(6)} << 48) | (u64{p} << 56);
    // Near the 2048 wrap sometimes.
    const u32 dx = r.chance(10) ? 2048u - r.below(40) : r.below(200), dy = r.chance(10) ? 2048u - r.below(20) : r.below(200);
    const u64 pos = u64{r.below(200)} | (u64{r.below(200)} << 16) | (u64{dx & 2047u} << 32) | (u64{dy & 2047u} << 48) |
                    (u64{r.below(4)} << 59);
    g.reg(RG::BITBLTBUF, bitblt);
    g.reg(RG::TRXPOS, pos);
    g.reg(RG::TRXREG, u64{w} | (u64{h} << 32));
    if (r.chance(30)) {
        g.reg(RG::TRXDIR, 2);
        return;
    }
    g.reg(RG::TRXDIR, 0);
    const unsigned bits = psm::bpp(p);
    size_t left = (static_cast<size_t>(w) * h * bits + 7) / 8 + r.below(24);
    while (left > 0) {
        // GIF-like quadwords half the time (coalesced into one command).
        const size_t n = std::min<size_t>(left, r.chance(50) ? 16u : 1u + r.below(700));
        std::vector<u8> bytes(n);
        for (u8& b : bytes) b = static_cast<u8>(r.next());
        g.image(bytes);
        left -= n;
    }
}

void run_stream(u64 seed, unsigned steps, bool calm, bool small = false,
                std::initializer_list<unsigned> who = {0u, 1u, 2u, 4u, 8u}) {
    Rng r{seed};
    Rig g(who, small);
    g.fill(r);
    random_globals(r, g);
    random_context(r, g, 0, calm);
    random_context(r, g, 1, calm);
    for (unsigned n = 0; n < steps; ++n) {
        const u32 k = r.below(100);
        if (k < 4) {
            random_context(r, g, r.below(2), calm);
        } else if (k < 6) {
            random_globals(r, g);
        } else if (k < 10) {
            random_transfer(r, g, calm);
        } else {
            random_prim(r, g);
        }
        if (n % 97 == 96 && !g.same("mid-stream")) {
            MESSAGE("seed " << seed << " diverged by step " << n);
            g_counters.clear();
            return;
        }
    }
    g.same("end");
    g_counters.clear();  // the invalid FRAME/TEX0 counters other tests count
}

u32 float_bits(float f) {
    u32 b;
    std::memcpy(&b, &f, 4);
    return b;
}

/// M9: textured sprites that read one region of their own frame buffer
/// and write another (post-process strips), sometimes overlapping, with
/// UV or STQ, nearest or bilinear, every CLAMP mode. Band-split only when
/// the sprite's UV box (Rasterizer::sprite_texels) misses its frame.
void run_copy_stream(u64 seed, unsigned steps, std::initializer_list<unsigned> who = {0u, 1u, 2u, 4u, 8u}) {
    Rng r{seed};
    Rig g(who);
    g.fill(r);
    random_globals(r, g);
    g.reg(RG::XYOFFSET_1, u64{2048u * 16u} | (u64{2048u * 16u} << 32));
    g.reg(RG::SCISSOR_1, u64{0} | (u64{639} << 16) | (u64{0} << 32) | (u64{447} << 48));
    g.reg(RG::FRAME_1, u64{0} | (u64{10} << 16) | (u64{psm::CT32} << 24));
    g.reg(RG::ZBUF_1, u64{200} | (u64{1} << 32));  // ZMSK
    g.reg(RG::TEST_1, (u64{1} << 16) | (u64{1} << 17));  // ZTE, ZTST always
    g.reg(RG::ALPHA_1, 0);
    for (unsigned n = 0; n < steps; ++n) {
        if (n % 16 == 0) {
            const u32 tw = 9u + r.below(2), th = 9u + r.below(2);
            g.reg(RG::TEX0_1, u64{0} | (u64{10} << 14) | (u64{psm::CT32} << 20) | (u64{tw} << 26) | (u64{th} << 30) |
                                  (u64{1} << 34));
            g.reg(RG::TEX1_1, r.below(2) ? (u64{1} << 5) | (u64{1} << 6) : 0u);  // MMAG/MMIN linear
            const u32 wms = r.below(4), wmt = r.below(4);
            const u32 mnu = r.below(300), mnv = r.below(200);
            g.reg(RG::CLAMP_1, u64{wms} | (u64{wmt} << 2) | (u64{mnu} << 4) | (u64{mnu + r.below(300)} << 14) |
                                   (u64{mnv} << 24) | (u64{mnv + r.below(200)} << 34));
        }
        const bool fst = r.chance(60);
        g.reg(RG::PRIM, prim_type::SPRITE | (1u << 4) | (fst ? 1u << 8 : 0u) | (r.chance(30) ? 1u << 6 : 0u));
        const u32 w = 1u + r.below(r.chance(50) ? 32u : 200u), h = 1u + r.below(r.chance(50) ? 440u : 120u);
        const u32 x = r.below(640 - w), y = r.below(448 - h);
        // Source: near the destination (often overlapping it) or elsewhere.
        const s32 du = r.chance(50) ? static_cast<s32>(r.below(81)) - 40 : static_cast<s32>(r.below(400)) - 200;
        const s32 dv = r.chance(50) ? static_cast<s32>(r.below(21)) - 10 : static_cast<s32>(r.below(400)) - 200;
        for (unsigned i = 0; i < 2; ++i) {
            const s32 px = static_cast<s32>(x + (i ? w : 0u)), py = static_cast<s32>(y + (i ? h : 0u));
            const s32 u = std::max(0, px + du), v = std::max(0, py + dv);
            g.reg(RG::RGBAQ, u64{r.next()} | (u64{float_bits(1.0f)} << 32));
            g.reg(RG::ST, u64{float_bits(static_cast<float>(u) / 1024.0f)} |
                              (u64{float_bits(static_cast<float>(v) / 1024.0f)} << 32));
            g.reg(RG::UV, u64{static_cast<u32>(u) * 16u + r.below(16)} | (u64{static_cast<u32>(v) * 16u + r.below(16)} << 16));
            g.reg(RG::XYZ2, u64{(2048u + static_cast<u32>(px)) * 16u} | (u64{(2048u + static_cast<u32>(py)) * 16u} << 16));
        }
        if (n % 61 == 60 && !g.same("copy stream")) {
            MESSAGE("seed " << seed << " diverged by step " << n);
            g_counters.clear();
            return;
        }
    }
    g.same("copy end");
    // Both paths ran: sprites whose source misses their destination went
    // to the workers, overlapping ones were drawn whole by the front.
    if (g.v.size() > 3 && g.v[3]->th) {
        const GsThread::Diag d = g.v[3]->th->diag();
        CHECK(d.jobs > steps / 8);
        CHECK(d.serial > steps / 8);
    }
    g_counters.clear();
}

}  // namespace

TEST_CASE("GS thread: sprites copying within their own frame buffer match the synchronous GS for N = 1, 2, 4, 8") {
    for (u64 seed = 1; seed <= 4; ++seed) run_copy_stream(seed * 0xC2B2AE3D27D4EB4Full, 600);
}

TEST_CASE("GS thread: random register streams match the synchronous GS for N = 1, 2, 4, 8") {
    for (u64 seed = 1; seed <= 6; ++seed) run_stream(seed * 0x9E3779B97F4A7C15ull, 1500, false);
    for (u64 seed = 7; seed <= 10; ++seed) run_stream(seed * 0x9E3779B97F4A7C15ull, 1500, true);
}

TEST_CASE("GS thread: repeated runs of one stream stay identical (scheduling never shows)") {
    for (unsigned rep = 0; rep < 3; ++rep) {
        run_stream(0x5EED0000u + 17u, 1200, false);
        run_stream(0x5EED0000u + 18u, 1200, true);
    }
}

/// Every GS golden program (tests/golden/ENABLED) on the plain synchronous
/// GS against `variants` runs of the same program: GS threads n, or the GPU
/// GS (kGpu).
void golden_variants(std::initializer_list<unsigned> variants) {
    using ps2::test::find_repo_file;
    const auto list = find_repo_file("tests/golden/ENABLED");
    const auto bin = find_repo_file("tests/mips/bin");
    if (list.empty() || bin.empty()) {
        MESSAGE("tests/golden/ENABLED or tests/mips/bin not found; skipping");
        return;
    }
    std::string text;
    REQUIRE(ps2::test::read_file_text(list, text));
    for (const ps2::test::EnabledRow& row : ps2::test::parse_enabled_list(text)) {
        if (row.xfail) continue;
        std::vector<u8> bytes;
        REQUIRE(ps2::test::read_file_bytes(bin / row.name, bytes));
        struct Result {
            std::string out;
            u32 crc = 0;
            u64 frame = 0, nonblack = 0, hash = 0, pixels = 0, texels = 0, cross = 0;
        };
        auto run = [&](unsigned v) {
            MachineConfig cfg;
            cfg.libc_fio_hook = false;
            if (v == kGpu)
                cfg.gs = MachineConfig::GsKind::Gpu;
            else
                cfg.gs_threads = v;
            Machine m(cfg);
            std::string err;
            REQUIRE_MESSAGE(m.load_elf(bytes, row.name, &err), err);
            RunBudget b;
            b.cycles = 400'000'000;
            m.run(b);
            Result res;
            res.out = m.sio().captured();
            res.crc = m.last_frame().crc();
            res.frame = m.last_frame_index();
            res.nonblack = m.frames_nonblack();
            res.hash = m.state_hash();
            res.pixels = m.raster().stats.pixels;
            res.texels = m.raster().stats.texels;
            res.cross = m.gs_mem().cross_format_reads();
            g_counters.clear();
            return res;
        };
        const Result ref = run(0);
        for (unsigned v : variants) {
            INFO(row.name << (v == kGpu ? " gs gpu" : " gs_threads ") << (v == kGpu ? 0u : v));
            const Result got = run(v);
            CHECK(got.out == ref.out);
            CHECK(got.crc == ref.crc);
            CHECK(got.frame == ref.frame);
            CHECK(got.nonblack == ref.nonblack);
            CHECK(got.hash == ref.hash);
            CHECK(got.pixels == ref.pixels);
            CHECK(got.texels == ref.texels);
            CHECK(got.cross == ref.cross);
        }
    }
}

TEST_CASE("EE elf: GS golden programs are identical with gs_threads 1, 2, 4, 8") { golden_variants({1u, 2u, 4u, 8u, 4u}); }

TEST_CASE("GPU GS: GS golden programs are identical with the GPU GS") { golden_variants({kGpu}); }

namespace {

/// The GS golden programs (tests/golden/ENABLED, no xfails) as (name, ELF).
std::vector<std::pair<std::string, std::vector<u8>>> golden_programs() {
    using ps2::test::find_repo_file;
    std::vector<std::pair<std::string, std::vector<u8>>> out;
    const auto list = find_repo_file("tests/golden/ENABLED");
    const auto bin = find_repo_file("tests/mips/bin");
    if (list.empty() || bin.empty()) return out;
    std::string text;
    if (!ps2::test::read_file_text(list, text)) return out;
    for (const ps2::test::EnabledRow& row : ps2::test::parse_enabled_list(text)) {
        if (row.xfail) continue;
        std::vector<u8> bytes;
        if (ps2::test::read_file_bytes(bin / row.name, bytes)) out.emplace_back(row.name, std::move(bytes));
    }
    return out;
}

bool gpu_present() {
    GsMemory mem;
    Rasterizer r;
    std::string err;
    return GpuGs::create(mem, r, &err) != nullptr;
}

}  // namespace

// M12 G4 (DECISIONS #137): `--gs-verify` runs the software GS beside the GPU
// GS and compares the whole GS state every frame and every capture.
TEST_CASE("GPU GS: --gs-verify finds nothing on the GS golden programs and changes no hash") {
    const auto progs = golden_programs();
    if (progs.empty() || !gpu_present()) {
        MESSAGE("no golden programs or no Vulkan device; skipping");
        return;
    }
    u64 checks = 0;
    for (const auto& [name, bytes] : progs) {
        INFO(name);
        auto run = [&](bool verify, u64& n_checks, u64& n_frames, u64& n_bad) {
            MachineConfig cfg;
            cfg.libc_fio_hook = false;
            cfg.gs = MachineConfig::GsKind::Gpu;
            cfg.gs_threads = 2;
            cfg.gs_verify = verify ? 1 : 0;
            Machine m(cfg);
            std::string err;
            REQUIRE_MESSAGE(m.load_elf(bytes, name, &err), err);
            RunBudget b;
            b.cycles = 400'000'000;
            m.run(b);
            const u64 h = m.state_hash();
            if (gs::VerifyGs* v = m.gs_verify()) {
                n_checks = v->checks();
                n_frames = v->frames_compared();
                n_bad = v->mismatches();
                INFO(v->first());
                CHECK(v->first().empty());
            }
            g_counters.clear();
            return h;
        };
        u64 c = 0, f = 0, bad = 0;
        const u64 plain = run(false, c, f, bad);
        const u64 verified = run(true, c, f, bad);
        CHECK(verified == plain);
        CHECK(bad == 0);
        CHECK(f > 0);
        checks += c;
    }
    CHECK(checks > 0);
}

TEST_CASE("GPU GS: --gs-verify reports a reference page that differs, once") {
    GsMemory mem;
    Rasterizer raster;
    std::string err;
    auto g = GpuGs::create(mem, raster, &err);
    if (!g) {
        MESSAGE("no Vulkan device (" << err << "); skipping");
        return;
    }
    VerifyGs v(std::move(g), mem, raster, 2, 1);
    GsPriv priv;
    v.capture(priv, false, 1);
    CHECK(v.mismatches() == 0);
    v.corrupt_reference(37u * 8192u + 5u);
    v.capture(priv, false, 2);
    CHECK(v.checks() == 2);
    CHECK(v.mismatches() == 1);
    CHECK(v.first().find("frame 2: GS memory page 37 (byte 0x04a004)") == 0);
    v.capture(priv, false, 3);  // the reference was re-seeded: nothing new
    CHECK(v.mismatches() == 1);
    Frame f;
    u64 index = 0;
    u64 taken = 0;
    while (v.captures_in_flight()) {
        v.wait_capture();
        while (v.take_capture(f, index)) ++taken;
    }
    CHECK(taken == 3);
    CHECK(v.frames_compared() == 3);
    CHECK(v.mismatches() == 1);
}

// PS2EMU_GS_DRAW_DUMP=FILE (a PS2EMU_GS_VERIFY_DUMP file, gs/gs_verify.h):
// the one draw --gs-verify found, on the synchronous GS and on the GPU GS
// from the same state; prints the frame pixels that differ. A diagnostic:
// skipped without the variable.
TEST_CASE("GPU GS: replay a --gs-verify draw dump") {
    const char* path = std::getenv("PS2EMU_GS_DRAW_DUMP");
    if (!path || !*path) return;
    DrawDump d;
    REQUIRE_MESSAGE(d.read(path), path);
    std::string report, err;
    const u32 n = replay_draw(d, 64, &report, &err);
    REQUIRE_MESSAGE(n != ~0u, err);
    MESSAGE(report);
    CHECK(n == 0);
}

TEST_CASE("GPU GS: a save state made with one GS backend continues identically on the other") {
    const auto progs = golden_programs();
    if (progs.empty() || !gpu_present()) {
        MESSAGE("no golden programs or no Vulkan device; skipping");
        return;
    }
    for (const auto& [name, bytes] : progs) {
        for (const bool gpu_first : {true, false}) {
            INFO(name << (gpu_first ? " gpu -> soft" : " soft -> gpu"));
            auto make = [&](bool gpu) {
                MachineConfig cfg;
                cfg.libc_fio_hook = false;
                if (gpu)
                    cfg.gs = MachineConfig::GsKind::Gpu;
                else
                    cfg.gs_threads = 2;
                auto m = std::make_unique<Machine>(cfg);
                std::string err;
                REQUIRE_MESSAGE(m->load_elf(bytes, name, &err), err);
                return m;
            };
            auto a = make(gpu_first);
            RunBudget b;
            b.cycles = 150'000'000;
            a->run(b);
            std::vector<u8> st;
            std::string err;
            REQUIRE_MESSAGE(a->save_state(st, &err), err);
            auto c = make(!gpu_first);
            REQUIRE_MESSAGE(c->load_state(st, &err), err);
            CHECK(c->state_hash() == a->state_hash());
            a->run(b);
            c->run(b);
            CHECK(c->state_hash() == a->state_hash());
            g_counters.clear();
        }
    }
}

TEST_CASE("EE elf: GS golden programs run in short calls without the GS sync on return match the synced runs") {
    // RunBudget::sync_gs = false (bench / play, M9): the GS thread keeps
    // drawing across run() calls; the state, the frames and the counters
    // must not notice. Every variant runs the same 1M-cycle calls, so only
    // the sync differs.
    using ps2::test::find_repo_file;
    const auto list = find_repo_file("tests/golden/ENABLED");
    const auto bin = find_repo_file("tests/mips/bin");
    if (list.empty() || bin.empty()) {
        MESSAGE("tests/golden/ENABLED or tests/mips/bin not found; skipping");
        return;
    }
    std::string text;
    REQUIRE(ps2::test::read_file_text(list, text));
    for (const ps2::test::EnabledRow& row : ps2::test::parse_enabled_list(text)) {
        if (row.xfail) continue;
        std::vector<u8> bytes;
        REQUIRE(ps2::test::read_file_bytes(bin / row.name, bytes));
        struct Result {
            u32 crc = 0;
            u64 frame = 0, nonblack = 0, hash = 0, pixels = 0;
            std::vector<u64> frames;  // (index << 32 | crc) of every capture, from the frame sink
            bool in_order = true;     // last_frame_index() never went back between calls
        };
        auto run = [&](unsigned threads, bool sync) {
            MachineConfig cfg;
            cfg.libc_fio_hook = false;
            cfg.gs_threads = threads;
            Machine m(cfg);
            std::string err;
            REQUIRE_MESSAGE(m.load_elf(bytes, row.name, &err), err);
            Result res;
            m.set_frame_sink(&res.frames, [](void* self, const gs::Frame& f, u64 index) {
                static_cast<std::vector<u64>*>(self)->push_back(index << 32 | f.crc());
            });
            u64 seen = 0;
            for (unsigned i = 0; i < 400; ++i) {
                RunBudget b;
                b.cycles = 1'000'000;
                b.sync_gs = sync;
                const RunResult r = m.run(b);
                if (m.last_frame_index() < seen) res.in_order = false;
                seen = m.last_frame_index();
                if (r.reason != StopReason::BudgetCycles) break;
            }
            res.hash = m.state_hash();  // syncs: every capture is in
            res.crc = m.last_frame().crc();
            res.frame = m.last_frame_index();
            res.nonblack = m.frames_nonblack();
            res.pixels = m.raster().stats.pixels;
            m.set_frame_sink(nullptr, nullptr);
            g_counters.clear();
            return res;
        };
        const Result ref = run(0, true);
        CHECK(!ref.frames.empty());
        for (const bool sync : {true, false}) {
            INFO(row.name << " sync_gs " << sync);
            const Result got = run(4, sync);
            CHECK(got.crc == ref.crc);
            CHECK(got.frame == ref.frame);
            CHECK(got.nonblack == ref.nonblack);
            CHECK(got.hash == ref.hash);
            CHECK(got.pixels == ref.pixels);
            CHECK(got.frames == ref.frames);  // unsynced they may arrive later, never different
            CHECK(got.in_order);
        }
    }
}

TEST_CASE("GS thread: a local->host download (TRXDIR 1) reads what every earlier draw wrote, for N = 0, 1, 4") {
    Rig rig({0, 1, 4});
    rig.reg(RG::FRAME_1, u64{1} << 16);  // FBP 0, FBW 1 (64 pixels), CT32
    rig.reg(RG::SCISSOR_1, (u64{63} << 16) | (u64{63} << 48));
    for (u32 k = 0; k < 8; ++k) {
        rig.reg(RG::PRIM, 6);  // sprite
        rig.reg(RG::RGBAQ, 0x80000000u | (k * 0x1F0Fu));
        rig.reg(RG::XYZ2, u64{k * 4 * 16} | (u64{k * 2 * 16} << 16));
        rig.reg(RG::XYZ2, u64{(k * 4 + 20) * 16} | (u64{(k * 2 + 30) * 16} << 16));
    }
    rig.reg(RG::BITBLTBUF, u64{1} << 16);  // SBP 0, SBW 1, CT32
    rig.reg(RG::TRXPOS, u64{8} | (u64{4} << 16));
    rig.reg(RG::TRXREG, u64{32} | (u64{24} << 32));
    rig.reg(RG::TRXDIR, 1);  // no sync in between: image_read must see every draw
    std::vector<std::vector<u8>> got;
    for (auto& o : rig.v) {
        CHECK(o->gs.download_active());
        std::vector<u8> b(32 * 24 * 4 + 16);
        const size_t n = o->gs.image_read(b);
        CHECK(n == 32u * 24u * 4u);
        b.resize(n);
        CHECK(!o->gs.download_active());
        got.push_back(b);
    }
    for (size_t i = 1; i < got.size(); ++i) CHECK(got[i] == got[0]);
    u32 first = 0;
    std::memcpy(&first, got[0].data(), 4);
    CHECK(first == rig.v[0]->mem.read(psm::CT32, 0, 1, 8, 4));
    CHECK(first != 0u);
}

TEST_CASE("GS thread: tiny hand-over rings (wrap-around, full rings, split images) change nothing") {
    for (u64 seed = 21; seed <= 23; ++seed) run_stream(seed * 0x9E3779B97F4A7C15ull, 1200, false, true);
    for (u64 seed = 24; seed <= 26; ++seed) run_stream(seed * 0x9E3779B97F4A7C15ull, 1200, true, true);
}

// M12 (DECISIONS #111): the GPU GS against the synchronous one on the same
// streams - transfers and copies on the GPU where they are one to one, the
// rest on the CPU mirror, pages moved between them. Named `GPU ...` so they
// run in the `vulkan` ctest.
TEST_CASE("GPU GS: random register streams match the synchronous GS") {
    for (u64 seed = 1; seed <= 3; ++seed) run_stream(seed * 0x9E3779B97F4A7C15ull, 1500, false, false, {0u, kGpu});
    for (u64 seed = 7; seed <= 9; ++seed) run_stream(seed * 0x9E3779B97F4A7C15ull, 1500, true, false, {0u, kGpu});
}

TEST_CASE("GPU GS: transfer-heavy streams match the synchronous GS and use the GPU") {
    // Mostly transfers and copies (k < 10 in run_stream picks them 4% of the
    // time; here every step is one), in the calm layout and the overlapping
    // one, so both the GPU kernels and the CPU fallbacks run.
    for (u64 seed = 1; seed <= 4; ++seed) {
        Rng r{seed * 0xD1B54A32D192ED03ull};
        Rig g({0u, kGpu});
        g.fill(r);
        random_globals(r, g);
        random_context(r, g, 0, seed & 1u);
        for (unsigned n = 0; n < 300; ++n) {
            random_transfer(r, g, seed & 1u);
            if (n % 10 == 9) random_prim(r, g);
            if (n % 50 == 49 && !g.same("transfers")) break;
        }
        g.same("transfers end");
        const GpuGs& gpu = static_cast<const GpuGs&>(*g.v[1]->be);
        CHECK(gpu.diag().gpu_images > 50);
        CHECK(gpu.diag().gpu_copies > 10);
        MESSAGE("images gpu " << gpu.diag().gpu_images << " cpu " << gpu.diag().cpu_images << ", copies gpu "
                              << gpu.diag().gpu_copies << " cpu " << gpu.diag().cpu_copies);
        g_counters.clear();
    }
}

// M12 G3: run_stream's mix with every prim one of `types` (any attributes,
// texture formats, tests, blends, CLAMP modes), the calm layout and the
// overlapping one; the kernel draws the ones whose pixels are order-free.
void run_gpu_prims(std::initializer_list<u32> types, u64 salt) {
    for (u64 seed = 1; seed <= 6; ++seed) {
        Rng r{seed * 0x94D049BB133111EBull + salt};
        const bool calm = seed <= 4;
        Rig g({0u, kGpu});
        g.fill(r);
        random_globals(r, g);
        random_context(r, g, 0, calm);
        random_context(r, g, 1, calm);
        for (unsigned n = 0; n < 600; ++n) {
            const u32 k = r.below(100);
            if (k < 5) {
                random_context(r, g, r.below(2), calm);
            } else if (k < 8) {
                random_globals(r, g);
            } else if (k < 10) {
                random_transfer(r, g, calm);
            } else {
                const u32 type = types.begin()[r.below(static_cast<u32>(types.size()))];
                g.reg(RG::PRIM, type | (r.next() & 0x7F8u));
                const bool big = r.chance(30);
                const u32 cx = 2048u * 16u + r.below(200 * 16), cy = 2048u * 16u + r.below(200 * 16);
                const unsigned nv = type == prim_type::SPRITE ? 2u : 3u + r.below(3);
                for (unsigned i = 0; i < nv; ++i) {
                    const u32 span = big ? 300u * 16u : 40u * 16u;
                    const u32 x = cx + r.below(span) - span / 2, y = cy + r.below(span) - span / 2;
                    g.reg(RG::RGBAQ, u64{r.next()} | (u64{rfloat(r)} << 32));
                    g.reg(RG::ST, u64{rfloat(r)} | (u64{rfloat(r)} << 32));
                    g.reg(RG::UV, u64{r.below(0x3FFF)} | (u64{r.below(0x3FFF)} << 16));
                    g.reg(RG::FOG, u64{r.below(256)} << 56);
                    g.reg(RG::XYZ2, u64{x & 0xFFFFu} | (u64{y & 0xFFFFu} << 16) | (u64{r.next()} << 32));
                }
            }
            if (n % 50 == 49 && !g.same("sprites")) break;
        }
        g.same("sprites end");
        const GpuGs& gpu = static_cast<const GpuGs&>(*g.v[1]->be);
        MESSAGE("seed " << seed << ": draws gpu " << gpu.diag().gpu_draws << " cpu " << gpu.diag().cpu_draws
                        << " (serial " << gpu.diag().cpu_draw_why[1] << ", range " << gpu.diag().cpu_draw_why[3]
                        << ")");
        CHECK(gpu.diag().gpu_draws > 50);
        g_counters.clear();
    }
}

TEST_CASE("GPU GS: sprite streams draw on the GPU and match the synchronous GS") {
    run_gpu_prims({prim_type::SPRITE}, 0);
}

TEST_CASE("GPU GS: triangle streams draw on the GPU and match the synchronous GS") {
    run_gpu_prims({prim_type::TRIANGLE, prim_type::TRIANGLE_STRIP, prim_type::TRIANGLE_FAN}, 0x5555);
}

TEST_CASE("GPU GS: point and line streams draw on the GPU and match the synchronous GS") {
    run_gpu_prims({prim_type::POINT, prim_type::LINE, prim_type::LINE_STRIP}, 0xAAAA);
}

TEST_CASE("GPU GS: sprites copying within their own frame buffer match the synchronous GS") {
    for (u64 seed = 1; seed <= 2; ++seed) run_copy_stream(seed * 0xC2B2AE3D27D4EB4Full, 300, {0u, kGpu});
}

// M12 G3: prims sampling the buffers they write, as post effects do: a
// sprite or a quad of two triangles (UV or STQ) over a 640 x 448 CT32
// frame, reading it near the destination (ahead of or behind the pixel
// order), through CT32, T8H + CLUT (the frame's alpha), CT16 (another
// layout class), or a Z32 buffer the prim also writes. Snapshot prims and
// CPU fallbacks both run, and every one matches the synchronous GS.
TEST_CASE("GPU GS: prims sampling their own frame or Z buffer match the synchronous GS") {
    for (u64 seed = 1; seed <= 4; ++seed) {
        Rng r{seed * 0xA0761D6478BD642Full};
        Rig g({0u, kGpu});
        g.fill(r);
        random_globals(r, g);
        g.reg(RG::XYOFFSET_1, u64{2048u * 16u} | (u64{2048u * 16u} << 32));
        g.reg(RG::SCISSOR_1, u64{0} | (u64{639} << 16) | (u64{0} << 32) | (u64{447} << 48));
        g.reg(RG::FRAME_1, u64{0} | (u64{10} << 16) | (u64{psm::CT32} << 24));
        g.reg(RG::ALPHA_1, r.chance(50) ? 0u : u64{1} << 2 | u64{1} << 6);  // (Cs - Cd) * As + Cd
        for (unsigned n = 0; n < 240; ++n) {
            if (n % 12 == 6) {
                // A CT16 fill somewhere in the frame: its pages change class
                // under the CT32 prims that sample them next.
                g.reg(RG::FRAME_1, u64{0} | (u64{10} << 16) | (u64{psm::CT16} << 24));
                g.reg(RG::PRIM, prim_type::SPRITE);
                const u32 fx = r.below(560), fy = r.below(400);
                g.reg(RG::RGBAQ, r.next());
                g.reg(RG::XYZ2, u64{(2048u + fx) * 16u} | (u64{(2048u + fy) * 16u} << 16));
                g.reg(RG::XYZ2, u64{(2048u + fx + 1 + r.below(80)) * 16u} | (u64{(2048u + fy + 1 + r.below(48)) * 16u} << 16));
                g.reg(RG::FRAME_1, u64{0} | (u64{10} << 16) | (u64{psm::CT32} << 24));
            }
            if (n % 12 == 0) {
                // 0: CT32, 1: T8H through a CLUT, 2: CT16, 3: the Z32 buffer at page 200.
                const u32 mode = r.below(4);
                const bool zw = mode == 3 || r.chance(30);
                g.reg(RG::ZBUF_1, u64{200} | (u64{psm::Z32 & 0xFu} << 24) | (zw ? 0u : u64{1} << 32));
                // ZTE with ZTST always / >= / >; now and then an alpha test.
                g.reg(RG::TEST_1, (r.chance(25) ? u64{1} | (u64{2 + r.below(5)} << 1) | (u64{r.below(256)} << 4) : 0u) |
                                      (u64{1} << 16) | (u64{1 + r.below(3)} << 17));
                const u32 psm_t = mode == 1 ? psm::T8H : mode == 2 ? psm::CT16 : mode == 3 ? psm::Z32 : psm::CT32;
                const u32 tbp = mode == 3 ? 200u * 32u : 0u;
                const u32 tw = 10u, th = 9u;
                g.reg(RG::TEX0_1, u64{tbp} | (u64{10} << 14) | (u64{psm_t} << 20) | (u64{tw} << 26) | (u64{th} << 30) |
                                      (u64{1} << 34) | (u64{r.below(4)} << 35) | (u64{0x3800} << 37) |
                                      (u64{psm::CT32} << 51) | (u64{1} << 61));  // CLUT at block 0x3800, CLD 1
                g.reg(RG::TEX1_1, r.below(2) ? (u64{1} << 5) | (u64{1} << 6) : 0u);  // MMAG/MMIN linear
                g.reg(RG::CLAMP_1, u64{r.below(2)} | (u64{r.below(2)} << 2));
            }
            const bool tri = r.chance(50), fst = r.chance(60);
            const u32 w = 1u + r.below(r.chance(50) ? 32u : 160u), h = 1u + r.below(r.chance(50) ? 300u : 64u);
            const u32 x = r.below(640 - w), y = r.below(448 - h);
            // Source: a few pixels off (ahead or behind), or exactly on it
            // with a half-texel bias (GoW II's blur), or 2:1 downscaled.
            const u32 how = r.below(3);
            const s32 du = how == 0 ? static_cast<s32>(r.below(9)) - 4 : 0;
            const s32 dv = how == 0 ? static_cast<s32>(r.below(5)) - 2 : 0;
            const s32 sc = how == 2 ? 2 : 1, bias = how == 1 ? static_cast<s32>(r.below(2)) * 8 : 0;
            auto vert = [&](u32 i, u32 j) {
                const s32 px = static_cast<s32>(x + i * w), py = static_cast<s32>(y + j * h);
                const s32 u = std::max(0, px * sc + du), v = std::max(0, py * sc + dv);
                g.reg(RG::RGBAQ, u64{r.next()} | (u64{float_bits(1.0f)} << 32));
                g.reg(RG::ST, u64{float_bits(static_cast<float>(u) / 1024.0f)} |
                                  (u64{float_bits(static_cast<float>(v) / 512.0f)} << 32));
                g.reg(RG::UV, u64{static_cast<u32>(u * 16 + bias)} | (u64{static_cast<u32>(v * 16 + bias)} << 16));
                g.reg(RG::XYZ2, u64{(2048u + static_cast<u32>(px)) * 16u} |
                                    (u64{(2048u + static_cast<u32>(py)) * 16u} << 16) | (u64{r.next()} << 32));
            };
            const u32 flags = (1u << 4) | (fst ? 1u << 8 : 0u) | (r.chance(30) ? 1u << 6 : 0u);
            // Now and then the same geometry again (new colours and Z), as a
            // blur's passes repeat: self_order_ok answers from its memo, and
            // the check build re-walks every answer it gives that way.
            const unsigned reps = r.chance(30) ? 2u : 1u;
            for (unsigned rep = 0; rep < reps; ++rep) {
                if (tri) {
                    g.reg(RG::PRIM, prim_type::TRIANGLE | flags);
                    vert(0, 0), vert(1, 0), vert(0, 1);
                    vert(1, 0), vert(1, 1), vert(0, 1);
                } else {
                    g.reg(RG::PRIM, prim_type::SPRITE | flags);
                    vert(0, 0), vert(1, 1);
                }
            }
            if (n % 40 == 39 && !g.same("self")) break;
        }
        g.same("self end");
        const GpuGs& gpu = static_cast<const GpuGs&>(*g.v[1]->be);
        MESSAGE("seed " << seed << ": draws gpu " << gpu.diag().gpu_draws << " (snapshot " << gpu.diag().snap_draws
                        << ") cpu " << gpu.diag().cpu_draws << " (sampling own pages " << gpu.diag().serial_why[2]
                        << "), self_order_ok memo hits " << gpu.diag().selfo_hits);
        CHECK(gpu.diag().snap_draws > 40);
        CHECK(gpu.diag().selfo_hits > 10);
        CHECK(gpu.diag().serial_why[2] > 10);
        g_counters.clear();
    }
}

// M12 G3: CLUT loads where their source is (GpuGs::clut_load) - on the GPU
// when transfers or GPU draws left the source pages newer there (in the
// open batch or after it), on the CPU mirror otherwise - with every CLD,
// CSM1 / CSM2, CT32 / CT16 / CT16S, T8 / T4 with CSA, between CLUT-indexed
// sprites drawn on the GPU (each reading the CLUT of its own moment) and on
// the CPU (FBW 0 aliases the frame rows), which download the GPU's CLUT.
TEST_CASE("GPU GS: CLUT loads on the GPU and the CPU match the synchronous GS") {
    static constexpr u32 kClutPsm[] = {psm::T8, psm::T8H, psm::T4, psm::T4HL, psm::T4HH};
    for (u64 seed = 1; seed <= 4; ++seed) {
        Rng r{seed * 0xE7037ED1A0B428DBull};
        Rig g({0u, kGpu});
        g.fill(r);
        random_globals(r, g);
        g.reg(RG::XYOFFSET_1, u64{2048u * 16u} | (u64{2048u * 16u} << 32));
        g.reg(RG::XYOFFSET_2, u64{2048u * 16u} | (u64{2048u * 16u} << 32));
        g.reg(RG::SCISSOR_1, u64{0} | (u64{639} << 16) | (u64{0} << 32) | (u64{447} << 48));
        g.reg(RG::SCISSOR_2, u64{0} | (u64{255} << 16) | (u64{0} << 32) | (u64{255} << 48));
        g.reg(RG::TEST_1, 0);
        g.reg(RG::TEST_2, 0);
        g.reg(RG::ZBUF_1, u64{200} | (u64{1} << 32));  // ZMSK
        g.reg(RG::ZBUF_2, u64{200} | (u64{1} << 32));
        // Context 2 draws untextured fills into the CLUT area (pages 300+).
        g.reg(RG::FRAME_2, u64{300} | (u64{4} << 16) | (u64{r.chance(50) ? psm::CT16 : psm::CT32} << 24));
        for (unsigned n = 0; n < 400; ++n) {
            const u32 k = r.below(100);
            if (k < 12) {
                random_transfer(r, g, true);
            } else if (k < 22) {
                g.reg(RG::PRIM, prim_type::SPRITE | (1u << 9));  // context 2
                const u32 x = r.below(240), y = r.below(240);
                g.reg(RG::RGBAQ, r.next());
                g.reg(RG::XYZ2, u64{(2048u + x) * 16u} | (u64{(2048u + y) * 16u} << 16));
                g.reg(RG::XYZ2, u64{(2048u + x + 1u + r.below(16)) * 16u} | (u64{(2048u + y + 1u + r.below(16)) * 16u} << 16));
            } else if (k < 26) {
                g.reg(RG::TEXCLUT, u64{1u + r.below(4)} | (u64{r.below(4)} << 6) | (u64{r.below(64)} << 12));
            } else if (k < 50) {
                const u32 cbp = 300u * 32u + r.below(16 * 32);
                const u64 tex0 = u64{300u * 32u + r.below(48 * 32)} | (u64{2} << 14) | (u64{r.pick(kClutPsm)} << 20) |
                       (u64{6} << 26) | (u64{6} << 30) | (u64{1} << 34) | (u64{cbp} << 37) |
                       (u64{r.pick(kCpsm)} << 51) | (u64{r.chance(25) ? 1u : 0u} << 55) | (u64{r.below(32)} << 56) |
                       (u64{r.below(6)} << 61);
                g.reg(RG::TEX0_1, tex0);
            } else {
                const bool cpu = r.chance(15);  // FBW 0: frame rows alias, drawn on the CPU
                g.reg(RG::FRAME_1, u64{0} | (u64{cpu ? 0u : 10u} << 16) | (u64{psm::CT32} << 24));
                g.reg(RG::PRIM, prim_type::SPRITE | (1u << 4) | (1u << 8));  // TME, FST
                const u32 x = r.below(560), y = r.below(400), w = 1u + r.below(64), h = 1u + r.below(32);
                const u32 u = r.below(48), v = r.below(48);
                g.reg(RG::RGBAQ, r.next());
                g.reg(RG::UV, u64{u * 16u} | (u64{v * 16u} << 16));
                g.reg(RG::XYZ2, u64{(2048u + x) * 16u} | (u64{(2048u + y) * 16u} << 16));
                g.reg(RG::UV, u64{(u + w) * 16u} | (u64{(v + h) * 16u} << 16));
                g.reg(RG::XYZ2, u64{(2048u + x + w) * 16u} | (u64{(2048u + y + h) * 16u} << 16));
            }
            if (n % 60 == 59 && !g.same("clut")) break;
        }
        g.same("clut end");
        const GpuGs& gpu = static_cast<const GpuGs&>(*g.v[1]->be);
        const GpuGs::Diag& d = gpu.diag();
        MESSAGE("seed " << seed << ": CLUT loads gpu " << d.gpu_cluts << " cpu " << d.cpu_cluts << ", up " << d.clut_ups
                        << " down " << d.clut_downs << " versions " << d.clut_vers << "; draws gpu " << d.gpu_draws
                        << " cpu " << d.cpu_draws);
        CHECK(d.gpu_cluts > 10);
        CHECK(d.cpu_cluts > 5);
        CHECK(d.clut_downs > 2);
        CHECK(d.clut_vers > 10);
        g_counters.clear();
    }
}

// M12 (#124): prims whose pixels read what earlier pixels of the same prim
// wrote, as God of War II's recursive box blur (bilinear taps at pixel
// corners: left, upper-left, upper) and KH2's in-place rescales (taps a
// little up or left), drawn by draw_wave.comp in rows, columns or
// anti-diagonals when GpuGs proves a schedule; and taps up-right plus right
// (no schedule stands: the CPU). Frames CT32 / CT24 / CT16 (two pixels a
// word), sprites and UV quads, blending, alpha tests that never stop the
// frame write (NEVER with FB_ONLY: the first-writer table) or may; every
// step identical to the synchronous GS.
TEST_CASE("GPU GS: self-sampling prims drawn in levels match the synchronous GS") {
    static constexpr u32 kWaveFramePsm[] = {psm::CT32, psm::CT24, psm::CT16};
    u64 waves[3]{}, cpu = 0;
    for (u64 seed = 1; seed <= 4; ++seed) {
        Rng r{seed * 0xBF58476D1CE4E5B9ull};
        Rig g({0u, kGpu});
        g.fill(r);
        random_globals(r, g);
        g.reg(RG::XYOFFSET_1, u64{2048u * 16u} | (u64{2048u * 16u} << 32));
        g.reg(RG::SCISSOR_1, u64{0} | (u64{639} << 16) | (u64{0} << 32) | (u64{447} << 48));
        g.reg(RG::ZBUF_1, u64{200} | (u64{psm::Z32 & 0xFu} << 24) | (u64{1} << 32));  // ZMSK
        for (unsigned n = 0; n < 160; ++n) {
            if (n % 10 == 0) {
                const u32 fpsm = r.pick(kWaveFramePsm);
                g.reg(RG::FRAME_1, u64{0} | (u64{10} << 16) | (u64{fpsm} << 24));
                // The texture is the frame itself, bilinear.
                g.reg(RG::TEX0_1, u64{0} | (u64{10} << 14) | (u64{fpsm} << 20) | (u64{10} << 26) | (u64{9} << 30) |
                                      (u64{1} << 34) | (u64{r.below(2)} << 35));
                g.reg(RG::TEX1_1, (u64{1} << 5) | (u64{1} << 6));
                g.reg(RG::CLAMP_1, u64{1} | (u64{1} << 2));  // CLAMP both
                g.reg(RG::ALPHA_1, r.chance(50) ? 0u : (u64{1} << 2) | (u64{1} << 6));
                // ATE with NEVER + FB_ONLY (every pixel still writes the
                // frame), or a real alpha test, or none; ZTE always.
                const u32 at = r.below(3);
                const u64 atest = at == 0   ? 0u
                                  : at == 1 ? u64{1} | (u64{0} << 1) | (u64{1} << 12)
                                            : u64{1} | (u64{2 + r.below(5)} << 1) | (u64{r.below(256)} << 4) |
                                                  (u64{r.below(4)} << 12);
                g.reg(RG::TEST_1, atest | (u64{1} << 16) | (u64{1} << 17));
            }
            const u32 w = 4u + r.below(r.chance(50) ? 40u : 200u), h = 4u + r.below(r.chance(50) ? 60u : 200u);
            const u32 x = r.below(640 - w), y = r.below(448 - h);
            // Taps (UV in 1/16 texel): 0 blur (u = 16 x, v = 16 y: fu = fv
            // = 128, left / upper-left / upper), 1 vertical shrink (v up to
            // a few rows up), 2 horizontal shrink (u left), 3 up-right and
            // right (no schedule).
            const u32 how = r.below(4);
            auto uv = [&](s32 px, s32 py, s32& u, s32& v) {
                switch (how) {
                    case 0: u = px * 16; v = py * 16; break;
                    case 1: u = px * 16 + 8; v = py * 15 + 8; break;
                    case 2: u = px * 15 + 8; v = py * 16 + 8; break;
                    default: u = px * 16 + 24; v = py * 16; break;
                }
            };
            auto vert = [&](u32 i, u32 j) {
                const s32 px = static_cast<s32>(x + i * w), py = static_cast<s32>(y + j * h);
                s32 u, v;
                uv(px, py, u, v);
                g.reg(RG::RGBAQ, u64{r.next()} | (u64{float_bits(1.0f)} << 32));
                g.reg(RG::UV, u64{static_cast<u32>(std::max(0, u))} | (u64{static_cast<u32>(std::max(0, v))} << 16));
                g.reg(RG::XYZ2, u64{(2048u + static_cast<u32>(px)) * 16u} |
                                    (u64{(2048u + static_cast<u32>(py)) * 16u} << 16) | (u64{r.next()} << 32));
            };
            const u32 flags = (1u << 4) | (1u << 8) | (r.chance(30) ? 1u << 6 : 0u);  // TME, FST, sometimes ABE
            if (r.chance(30)) {
                g.reg(RG::PRIM, prim_type::TRIANGLE | flags);
                vert(0, 0), vert(1, 0), vert(0, 1);
                vert(1, 0), vert(1, 1), vert(0, 1);
            } else {
                g.reg(RG::PRIM, prim_type::SPRITE | flags);
                vert(0, 0), vert(1, 1);
            }
            if (n % 20 == 19 && !g.same("waves")) break;
        }
        g.same("waves end");
        const GpuGs& gpu = static_cast<const GpuGs&>(*g.v[1]->be);
        const GpuGs::Diag& d = gpu.diag();
        MESSAGE("seed " << seed << ": waves rows " << d.wave_draws[0] << " columns " << d.wave_draws[1]
                        << " diagonals " << d.wave_draws[2] << ", snapshot " << d.snap_draws << ", cpu "
                        << d.serial_why[2]);
        for (unsigned s = 0; s < 3; ++s) waves[s] += d.wave_draws[s];
        cpu += d.serial_why[2];
        g_counters.clear();
    }
    // Every schedule and the CPU fallback were taken (lavapipe and NVIDIA
    // have the 256-invocation workgroups the kernel needs).
    CHECK(waves[0] > 10);
    CHECK(waves[1] > 10);
    CHECK(waves[2] > 10);
    CHECK(cpu > 10);
}

// M12 (#130): runs of wave prims side by side - God of War II's blur is
// eight 32 x 256 strips across one buffer - drawn as one group (one
// draw_wave.comp dispatch, levels over their union box) when they share
// their buffers and every member's schedule stands for the run in CPU
// order; strips of random widths, taps that do or do not chain across a
// strip's edge (blur, shrinks, up-right), alpha tests that always write
// (one first-writer table for the group) or may not, and now and then an
// overlapping prim or a plain draw that closes the group. Every step
// identical to the synchronous GS.
TEST_CASE("GPU GS: runs of wave prims drawn as one group match the synchronous GS") {
    static constexpr u32 kWaveFramePsm[] = {psm::CT32, psm::CT24, psm::CT16};
    u64 joined = 0, waves = 0;
    for (u64 seed = 1; seed <= 4; ++seed) {
        Rng r{seed * 0x94D049BB133111EBull};
        Rig g({0u, kGpu});
        g.fill(r);
        random_globals(r, g);
        g.reg(RG::XYOFFSET_1, u64{2048u * 16u} | (u64{2048u * 16u} << 32));
        g.reg(RG::SCISSOR_1, u64{0} | (u64{639} << 16) | (u64{0} << 32) | (u64{447} << 48));
        g.reg(RG::ZBUF_1, u64{200} | (u64{psm::Z32 & 0xFu} << 24) | (u64{1} << 32));  // ZMSK
        for (unsigned run = 0; run < 24; ++run) {
            const u32 fpsm = r.pick(kWaveFramePsm);
            g.reg(RG::FRAME_1, u64{0} | (u64{10} << 16) | (u64{fpsm} << 24));
            g.reg(RG::TEX0_1, u64{0} | (u64{10} << 14) | (u64{fpsm} << 20) | (u64{10} << 26) | (u64{9} << 30) |
                                  (u64{1} << 34) | (u64{r.below(2)} << 35));
            g.reg(RG::TEX1_1, (u64{1} << 5) | (u64{1} << 6));
            g.reg(RG::CLAMP_1, u64{1} | (u64{1} << 2));
            g.reg(RG::ALPHA_1, r.chance(50) ? 0u : (u64{1} << 2) | (u64{1} << 6));
            const u32 at = r.below(3);
            const u64 atest = at == 0   ? 0u
                              : at == 1 ? u64{1} | (u64{0} << 1) | (u64{1} << 12)
                                        : u64{1} | (u64{2 + r.below(5)} << 1) | (u64{r.below(256)} << 4) |
                                              (u64{r.below(4)} << 12);
            g.reg(RG::TEST_1, atest | (u64{1} << 16) | (u64{1} << 17));
            // A run: n strips of width sw side by side (or stacked rows of
            // height sh), each a sprite with the run's taps.
            const bool across = r.chance(70);
            const u32 n = 2u + r.below(10);
            const u32 sw = across ? 4u + r.below(40) : 16u + r.below(120);
            const u32 sh = across ? 16u + r.below(200) : 4u + r.below(30);
            const u32 x = r.below(640 - (across ? sw * n : sw)), y = r.below(448 - (across ? sh : sh * n));
            const u32 how = r.below(r.chance(80) ? 3u : 4u);
            for (u32 k = 0; k < n; ++k) {
                const u32 px0 = across ? x + k * sw : x, py0 = across ? y : y + k * sh;
                auto vert = [&](u32 px, u32 py) {
                    s32 u = 0, v = 0;
                    const s32 sx = static_cast<s32>(px), sy = static_cast<s32>(py);
                    switch (how) {
                        case 0: u = sx * 16; v = sy * 16; break;
                        case 1: u = sx * 16 + 8; v = sy * 15 + 8; break;
                        case 2: u = sx * 15 + 8; v = sy * 16 + 8; break;
                        default: u = sx * 16 + 24; v = sy * 16; break;
                    }
                    g.reg(RG::RGBAQ, u64{r.next()} | (u64{float_bits(1.0f)} << 32));
                    g.reg(RG::UV, u64{static_cast<u32>(std::max(0, u))} | (u64{static_cast<u32>(std::max(0, v))} << 16));
                    g.reg(RG::XYZ2, u64{(2048u + px) * 16u} | (u64{(2048u + py) * 16u} << 16) | (u64{r.next()} << 32));
                };
                g.reg(RG::PRIM, prim_type::SPRITE | (1u << 4) | (1u << 8) | (r.chance(20) ? 1u << 6 : 0u));
                vert(px0, py0);
                vert(px0 + sw, py0 + sh);
                if (r.chance(8)) {
                    // Something that closes the group: an overlapping strip,
                    // or a plain untextured sprite elsewhere.
                    if (r.chance(50)) {
                        g.reg(RG::PRIM, prim_type::SPRITE | (1u << 4) | (1u << 8));
                        vert(px0 + sw / 2, py0);
                        vert(px0 + sw / 2 + sw, py0 + sh);
                    } else {
                        g.reg(RG::PRIM, prim_type::SPRITE);
                        g.reg(RG::RGBAQ, u64{r.next()});
                        g.reg(RG::XYZ2, u64{(2048u + 600u) * 16u} | (u64{(2048u + 400u) * 16u} << 16));
                        g.reg(RG::XYZ2, u64{(2048u + 620u) * 16u} | (u64{(2048u + 420u) * 16u} << 16));
                    }
                }
            }
            if (run % 6 == 5 && !g.same("groups")) break;
        }
        g.same("groups end");
        const GpuGs& gpu = static_cast<const GpuGs&>(*g.v[1]->be);
        const GpuGs::Diag& d = gpu.diag();
        MESSAGE("seed " << seed << ": wave dispatches " << d.wave_draws[0] + d.wave_draws[1] + d.wave_draws[2]
                        << ", prims joined " << d.wave_joined << ", cpu " << d.serial_why[2]);
        joined += d.wave_joined;
        waves += d.wave_draws[0] + d.wave_draws[1] + d.wave_draws[2];
        g_counters.clear();
    }
    CHECK(joined > 40);
    CHECK(waves > 20);
}

// M12 (#123): CRTC captures on the GPU (capture.comp over Crtc::layout)
// are Crtc::readback's frames. Random display registers - one or both
// circuits, every merge (MMOD, SLBG, ALP), FIELD / FRAME interlace with
// both fields, magnification, the display formats and invalid ones, now
// and then a frame too large for a slot (the CPU path) - between random
// prims and transfers, so the open batch and pages newer on either side
// come before a capture. Captures are collected as Machine does (at most
// two in flight), then all of them after a sync, in order.
TEST_CASE("GPU GS: captures on the GPU are the reference readback") {
    namespace R = ::ps2::ee::gs;
    static constexpr u32 kDispPsm[] = {psm::CT32, psm::CT32, psm::CT24, psm::CT16, psm::CT16S, psm::T8, 0x1Fu};
    for (u64 seed = 1; seed <= 3; ++seed) {
        Rng r{seed * 0x9E3779B97F4A7C15ull};
        Rig g({0u, kGpu});
        g.fill(r);
        random_globals(r, g);
        random_context(r, g, 0, true);
        GsBackend& be = *g.v[1]->be;
        std::vector<Frame> want;
        std::vector<Frame> got;
        auto collect = [&](bool all) {
            Frame f;
            u64 index = 0;
            for (;;) {
                while (be.take_capture(f, index)) {
                    CHECK(index == got.size());
                    got.push_back(std::move(f));
                }
                if (be.captures_in_flight() <= (all ? 0u : 2u)) return;
                be.wait_capture();
            }
        };
        for (u64 n = 0; n < 120; ++n) {
            for (unsigned k = r.below(6); k > 0; --k) {
                if (r.chance(70)) random_prim(r, g);
                else random_transfer(r, g, true);
            }
            GsPriv p;
            p.pmode = (r.chance(85) ? R::pmode::EN1 : 0u) | (r.chance(50) ? R::pmode::EN2 : 0u) |
                      (r.chance(50) ? R::pmode::MMOD : 0u) | (r.chance(30) ? R::pmode::SLBG : 0u) |
                      (u64{r.below(256)} << R::pmode::ALP_SHIFT);
            p.smode2 = r.below(4);  // INT, FFMD
            p.bgcolor = r.next() & 0xFFFFFFu;
            const bool huge = r.chance(5);
            for (unsigned c = 0; c < 2; ++c) {
                const u32 magh = r.chance(50) ? 3u : r.below(16), magv = r.below(2);
                const u32 dw = huge ? 4095u : (r.chance(70) ? 640u * (magh + 1u) - 1u : r.below(1500));
                const u32 dh = huge ? 2047u : (r.chance(70) ? 447u : r.below(600));
                p.dispfb[c] = u64{r.below(64)} | (u64{r.chance(70) ? 10u : r.below(64)} << R::dispfb::FBW_SHIFT) |
                              (u64{r.pick(kDispPsm)} << R::dispfb::PSM_SHIFT) |
                              (u64{r.chance(70) ? 0u : r.below(2048)} << R::dispfb::DBX_SHIFT) |
                              (u64{r.chance(70) ? 0u : r.below(2048)} << R::dispfb::DBY_SHIFT);
                p.display[c] = u64{r.below(700)} | (u64{r.below(60)} << R::display::DY_SHIFT) |
                               (u64{magh} << R::display::MAGH_SHIFT) | (u64{magv} << R::display::MAGV_SHIFT) |
                               (u64{dw} << R::display::DW_SHIFT) | (u64{dh} << R::display::DH_SHIFT);
            }
            const bool odd = r.chance(50);
            Frame f;
            Crtc{}.readback(p, g.v[0]->mem, odd, f);
            want.push_back(std::move(f));
            be.capture(p, odd, n);
            collect(false);
        }
        be.sync();
        collect(true);
        REQUIRE(got.size() == want.size());
        for (size_t i = 0; i < want.size(); ++i) {
            INFO("seed " << seed << " capture " << i);
            CHECK(got[i].width == want[i].width);
            CHECK(got[i].height == want[i].height);
            CHECK(got[i].rgba == want[i].rgba);
        }
        CHECK(g.same("captures"));
        const GpuGs& gpu = static_cast<const GpuGs&>(be);
        MESSAGE("seed " << seed << ": captures gpu " << gpu.diag().gpu_captures << " cpu "
                        << gpu.diag().cpu_captures);
        CHECK(gpu.diag().gpu_captures > 90);
        g_counters.clear();
    }
}

// M12 (#131): a local->host download with the GPU GS brings down only the
// pages it reads (sync_read), not every page the GPU holds, and leaves the
// rest on the GPU: nothing moves back up afterwards. Downloads of pages the
// open batch is drawing, of pages drawn in earlier submits and of pages the
// GPU never touched; every step identical to the synchronous GS.
// H1 (#144): one buffer's prims share a batch only while their rows
// together do not wrap the 4 MB. FBW 16 is 16 CT32 pages a row, so page
// row 32 (y 1024) is page row 0 again: two sprites there write the same
// words from different tiles, in no fixed order on the GPU.
TEST_CASE("GPU GS: prims whose rows wrap onto the same pages are not batched together") {
    Rng r{0xE7037ED1A0B428DBull};
    Rig g({0u, kGpu});
    g.fill(r);
    g.reg(RG::FRAME_1, u64{16} << 16);          // FBP 0, FBW 16, CT32
    g.reg(RG::ZBUF_1, u64{200} | (u64{1} << 32));  // ZMSK
    g.reg(RG::SCISSOR_1, (u64{1023} << 16) | (u64{2047} << 48));
    const GpuGs& gpu = static_cast<const GpuGs&>(*g.v[1]->be);
    g.same("wrap start");
    const u64 b0 = gpu.diag().batches;
    for (const u32 y : {0u, 1024u}) {
        g.reg(RG::PRIM, prim_type::SPRITE);
        g.reg(RG::RGBAQ, r.next());
        g.reg(RG::XYZ2, u64{y * 16} << 16);
        g.reg(RG::XYZ2, u64{64 * 16} | (u64{(y + 32) * 16} << 16));
    }
    g.same("wrapped rows");
    CHECK(gpu.diag().batches - b0 == 2);
    g_counters.clear();
}

TEST_CASE("GPU GS: a local->host download brings down only the pages it reads") {
    Rng r{0xA0761D6478BD642Full};
    Rig g({0u, kGpu});
    g.fill(r);
    g.reg(RG::FRAME_1, u64{10} << 16);  // FBP 0, FBW 10 (640 pixels), CT32
    g.reg(RG::SCISSOR_1, (u64{639} << 16) | (u64{447} << 48));
    const GpuGs& gpu = static_cast<const GpuGs&>(*g.v[1]->be);
    auto sprites = [&](u32 n) {
        for (u32 k = 0; k < n; ++k) {
            const u32 w = 8 + r.below(200), h = 8 + r.below(200);
            const u32 x = r.below(640 - w), y = r.below(448 - h);
            g.reg(RG::PRIM, prim_type::SPRITE);
            g.reg(RG::RGBAQ, r.next());
            g.reg(RG::XYZ2, u64{x * 16} | (u64{y * 16} << 16));
            g.reg(RG::XYZ2, u64{(x + w) * 16} | (u64{(y + h) * 16} << 16));
        }
    };
    // The whole frame once, so its pages are on the GPU (again after each
    // same(), whose sync() hands every page back to the CPU).
    auto cover = [&] {
        g.reg(RG::PRIM, prim_type::SPRITE);
        g.reg(RG::RGBAQ, r.next());
        g.reg(RG::XYZ2, 0);
        g.reg(RG::XYZ2, u64{640 * 16} | (u64{448 * 16} << 16));
    };
    cover();
    for (unsigned round = 0; round < 24; ++round) {
        sprites(round % 3 == 0 ? 300u : 20u);  // some rounds submit, some leave the batch open
        // A small region: over the frame, or (every fourth round) beyond it,
        // in pages no draw writes.
        const u32 w = 4 + r.below(60), h = 4 + r.below(40);
        const u32 sbp = round % 4 == 3 ? 2048u * 7u / 2u : 0u;  // 3.5 MB: past the 640 x 448 frame
        const u32 x = r.below(640 - w), y = r.below(448 - h);
        g.reg(RG::BITBLTBUF, u64{sbp} | (u64{10} << 16));  // SBW 10, CT32
        g.reg(RG::TRXPOS, u64{x} | (u64{y} << 16));
        g.reg(RG::TRXREG, u64{w} | (u64{h} << 32));
        g.reg(RG::TRXDIR, 1);
        PageSet want;
        pages::add_rect_wrap(want, GsMemory::swz(psm::CT32, sbp, 10), sbp, x, w, y, h);
        u32 nwant = 0;
        want.each([&](u32) { ++nwant; });
        const u64 down0 = gpu.diag().pages_down;
        std::vector<std::vector<u8>> got;
        for (auto& o : g.v) {
            std::vector<u8> b(size_t{w} * h * 4u + 16u);
            const size_t n = o->gs.image_read(b);
            CHECK(n == size_t{w} * h * 4u);
            b.resize(n);
            got.push_back(b);
        }
        CHECK(got[1] == got[0]);
        CHECK(gpu.diag().pages_down - down0 <= nwant);
        // Drawing again over pages that stayed on the GPU uploads nothing.
        const u64 up0 = gpu.diag().pages_up;
        sprites(10);
        CHECK(gpu.diag().pages_up == up0);
        if (round % 6 == 5) {
            if (!g.same("download")) break;
            cover();
        }
    }
    g.same("download end");
    MESSAGE("pages down " << gpu.diag().pages_down << " up " << gpu.diag().pages_up);
    g_counters.clear();
}
