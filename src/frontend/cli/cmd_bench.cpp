// `ps2emu bench <image>`: wall-clock speed of a headless run (M7).
//
//   ps2emu bench <image> [--frames N] [--warmup W] [--input F]
//                        [--load-state S] [--save-state S] [--mc1 F] [--mc2 F]
//                        [--jit] [--gs-threads N] [--phases]
//
// Boots like `run`, optionally loads a state, runs W untimed warm-up frames,
// then times N frames and reports emulated frames per second, % of real
// time (NTSC 59.94 / PAL 50 fields per second), EE/IOP MIPS, VU1 Mpairs/s
// and GS Mpixels/s, plus the final state_hash and frame CRC so every speed
// change can be checked for bit-identical results. --save-state writes the
// state at the end (tools/bench/scenes.sh makes each scene's start state
// this way). M9: the timed frames run one at a time, as `play` runs them, so
// each frame's wall time is known; "low1" is the 1%-low, the fps of the mean
// of the slowest 1% of frame times (at least one frame), the second number of
// the Phase 2 §2.7 gate. Host time is read here, in the frontend only; the Machine never sees
// it (determinism rule, PS2EMU_PROMPT.md rule 6).
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "card_file.h"
#include "cli_util.h"
#include "commands.h"
#include "common/input.h"
#include "common/log.h"
#include "common/phase.h"
#include "disc/block_device.h"
#include "machine/machine.h"
#include "pc_sample.h"
#include "vu/jit/vu_jit.h"

using namespace ps2;

namespace {

int usage() {
    std::fputs(
        "usage: ps2emu bench <image> [--frames N] [--warmup W] [--input F] [--load-state S]\n"
        "                    [--save-state S] [--mc1 F] [--mc2 F] [--jit] [--no-vu-jit]\n"
        "                    [--gs-threads N]\n",
        stderr);
    return 2;
}

bool parse_s64(const char* s, s64& out) {
    char* end = nullptr;
    const long long v = std::strtoll(s, &end, 0);
    if (!end || *end != '\0' || end == s || v < 0) return false;
    out = static_cast<s64>(v);
    return true;
}

int fail(const char* what, const std::string& detail) {
    std::fprintf(stderr, "ps2emu bench: %s%s%s\n", what, detail.empty() ? "" : ": ", detail.c_str());
    return 7;
}

}  // namespace

int cmd_bench(int argc, char** argv) {
    std::string image, input_path, load_state, save_state, mc[2];
    s64 frames = 600, warmup = 0;
    bool jit = false, phases = false, vu_jit = true;
    std::string pc_sample;  // M9: --pc-sample FILE (Linux, pc_sample.h)
    unsigned gs_threads = 0;
    for (int i = 0; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--frames" && i + 1 < argc) {
            if (!parse_s64(argv[++i], frames) || frames == 0) return usage();
        } else if (a == "--warmup" && i + 1 < argc) {
            if (!parse_s64(argv[++i], warmup)) return usage();
        } else if (a == "--input" && i + 1 < argc) {
            input_path = argv[++i];
        } else if (a == "--load-state" && i + 1 < argc) {
            load_state = argv[++i];
        } else if (a == "--save-state" && i + 1 < argc) {
            save_state = argv[++i];
        } else if ((a == "--mc1" || a == "--mc2") && i + 1 < argc) {
            mc[a[4] - '1'] = argv[++i];
        } else if (a == "--jit") {
            jit = true;
        } else if (a == "--no-vu-jit") {
            vu_jit = false;
        } else if (a == "--phases") {
            phases = true;
        } else if (a == "--pc-sample" && i + 1 < argc) {
            pc_sample = argv[++i];
        } else if (a == "--gs-threads" && i + 1 < argc) {
            s64 n = 0;
            if (!parse_s64(argv[++i], n) || n > 64) return usage();
            gs_threads = static_cast<unsigned>(n);
        } else if (!a.empty() && a[0] == '-') {
            return usage();
        } else if (image.empty()) {
            image = a;
        } else {
            return usage();
        }
    }
    if (image.empty()) return usage();

    cli::Boot boot;
    std::string err;
    if (!cli::boot_from_image(image, true, boot, &err)) return fail(image.c_str(), err);
    input::InputScript script;
    if (!input_path.empty()) {
        std::vector<u8> text;
        if (!cli::read_whole_file(input_path, text)) return fail("cannot read", input_path);
        if (!script.parse(std::string_view(reinterpret_cast<const char*>(text.data()), text.size()), &err))
            return fail(input_path.c_str(), err);
    }

    MachineConfig cfg;
    cfg.region = cli::is_pal(boot.vmode) ? ee::Region::Pal : ee::Region::Ntsc;
    cfg.libc_fio_hook = false;
    cfg.jit = jit;
    cfg.vu_jit = vu_jit;
    cfg.gs_threads = gs_threads;
    Machine m(cfg);
    std::unique_ptr<disc::BlockDevice> dev = disc::open_image(image, &err);
    if (!dev || !m.attach_disc(std::move(dev), &err)) return fail(image.c_str(), err);
    // M8: memory cards (card_file.h), written through like `run`'s.
    std::unique_ptr<cli::CardFile> cards[2];
    for (unsigned slot = 0; slot < 2; ++slot)
        if (!mc[slot].empty() && !cli::attach_card(m, slot, mc[slot], cards[slot], false, &err))
            return fail("memory card", err);
    if (!m.load_elf(boot.elf, boot.boot2, &err)) return fail(boot.boot2.c_str(), err);
    if (!load_state.empty()) {
        std::vector<u8> st;
        if (!cli::read_whole_file(load_state, st)) return fail("cannot read state", load_state);
        if (!m.load_state(st, &err)) return fail(load_state.c_str(), err);
    }
    if (!input_path.empty()) m.set_input(&script);

    if (warmup > 0) {
        RunBudget w;
        w.frames = warmup;
        m.run(w);
    }

    const u64 f0 = m.frames(), ee0 = m.core().s.instructions, iop0 = m.iop_core().s.instructions;
    const u64 vu0 = m.vu(1).pairs(), px0 = m.raster().stats.pixels;
    const gs::GsThread::Diag gd0 = m.gs_thread_diag();
    const ee::jit::EeJit& jt = m.core().jit;
    const u64 jc0 = jt.blocks_compiled, jr0 = jt.blocks_run, jf0 = jt.fallbacks, je0 = jt.evictions, js0 = jt.stale,
              ja0 = jt.arena_resets;
    RunBudget b;
    b.frames = 1;
    std::vector<double> frame_secs;
    frame_secs.reserve(static_cast<size_t>(frames));
    RunResult r;
    // M9 (--phases): the emulation thread's phase (common/phase.h), sampled
    // every millisecond by a host thread over the timed frames. Off by
    // default: the timed numbers are taken without the extra thread.
    std::atomic<bool> sampling{phases};
    u64 phase_hits[phase::Count]{};
    u64 front_hits[phase::FrontCount]{};
    u64 worker_hits[phase::kWorkerTags]{};
    std::thread sampler([&] {
        while (sampling.load(std::memory_order_relaxed)) {
            const u8 ph = phase::g_current.load(std::memory_order_relaxed);
            if (ph < phase::Count) ++phase_hits[ph];
            const u8 fr = phase::g_front.load(std::memory_order_relaxed);
            if (fr < phase::FrontCount) ++front_hits[fr];
            for (unsigned w = 0; w < phase::kWorkerTags; ++w)
                worker_hits[w] += phase::g_worker[w].load(std::memory_order_relaxed);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });
    if (!pc_sample.empty() && !cli::pc_sample_start())
        std::fprintf(stderr, "ps2emu: --pc-sample is not supported on this host\n");
    const auto t0 = std::chrono::steady_clock::now();
    auto tf = t0;
    for (s64 i = 0; i < frames; ++i) {
        r = m.run(b);
        const auto tn = std::chrono::steady_clock::now();
        frame_secs.push_back(std::chrono::duration<double>(tn - tf).count());
        tf = tn;
        if (r.reason != StopReason::BudgetFrames) break;
    }
    const double secs = std::chrono::duration<double>(tf - t0).count();
    sampling.store(false);
    sampler.join();
    if (!pc_sample.empty())
        std::printf("pc_sample: %u samples -> %s\n", cli::pc_sample_stop(pc_sample.c_str()), pc_sample.c_str());
    std::sort(frame_secs.begin(), frame_secs.end(), [](double x, double y) { return x > y; });
    const size_t slow_n = std::min(frame_secs.size(), std::max<size_t>(1, frame_secs.size() / 100));
    double slow_sum = 0;
    for (size_t i = 0; i < slow_n; ++i) slow_sum += frame_secs[i];
    const double low1 = slow_sum > 0 ? static_cast<double>(slow_n) / slow_sum : 0.0;

    const u64 df = m.frames() - f0;
    const double rate = cfg.region == ee::Region::Pal ? 50.0 : 59.94;
    const double fps = secs > 0 ? static_cast<double>(df) / secs : 0.0;
    auto per_s = [&](u64 d) { return secs > 0 ? static_cast<double>(d) / secs / 1e6 : 0.0; };

    if (!save_state.empty()) {
        std::vector<u8> st;
        if (!m.save_state(st, &err) || !cli::write_whole_file(save_state, st.data(), st.size()))
            return fail("cannot write state", save_state);
    }

    std::printf("bench: %s\n", boot.boot_id.empty() ? image.c_str() : boot.boot_id.c_str());
    std::printf("frames: %" PRIu64 " (to %" PRIu64 ", stop %s)\n", df, m.frames(), stop_reason_name(r.reason));
    std::printf("seconds: %.3f\n", secs);
    std::printf("fps: %.2f\n", fps);
    std::printf("low1: %.2f\n", low1);
    std::printf("speed: %.1f%%\n", fps / rate * 100.0);
    std::printf("ee_mips: %.1f\n", per_s(m.core().s.instructions - ee0));
    std::printf("iop_mips: %.1f\n", per_s(m.iop_core().s.instructions - iop0));
    std::printf("vu1_mpairs: %.2f\n", per_s(m.vu(1).pairs() - vu0));
    std::printf("gs_mpixels: %.2f\n", per_s(m.raster().stats.pixels - px0));
    u64 phase_total = 0;
    for (u64 h : phase_hits) phase_total += h;
    if (phase_total) {
        std::printf("phases:");
        for (unsigned i = 0; i < phase::Count; ++i)
            std::printf(" %s %.1f%%", phase::kNames[i],
                        100.0 * static_cast<double>(phase_hits[i]) / static_cast<double>(phase_total));
        std::printf("\n");
        if (gs_threads > 0) {
            std::printf("gs_front:");
            for (unsigned i = 0; i < phase::FrontCount; ++i)
                std::printf(" %s %.1f%%", phase::kFrontNames[i],
                            100.0 * static_cast<double>(front_hits[i]) / static_cast<double>(phase_total));
            std::printf("\ngs_workers busy:");
            for (unsigned w = 0; w < static_cast<unsigned>(gs_threads) && w < phase::kWorkerTags; ++w)
                std::printf(" %.0f%%", 100.0 * static_cast<double>(worker_hits[w]) / static_cast<double>(phase_total));
            std::printf("\n");
        }
    }
    if (jit)
        std::printf("jit: compiled %" PRIu64 " (evictions %" PRIu64 ", stale %" PRIu64 ", arena resets %" PRIu64
                    ") dispatched %" PRIu64 " fallbacks %" PRIu64 "\n",
                    jt.blocks_compiled - jc0, jt.evictions - je0, jt.stale - js0, jt.arena_resets - ja0,
                    jt.blocks_run - jr0, jt.fallbacks - jf0);
    if (const vu::jit::VuJit* vj = m.vu(1).jit_stats())
        std::printf("vu_jit: compiled %" PRIu64 " stale %" PRIu64 " arena resets %" PRIu64 " blocks run %" PRIu64 "\n",
                    vj->blocks_compiled, vj->stale, vj->arena_resets, vj->blocks_run);
    if (gs_threads > 0) {
        const gs::GsThread::Diag gd = m.gs_thread_diag();
        std::printf("gs_thread: jobs %" PRIu64 " serial %" PRIu64 " barriers %" PRIu64 " waits %" PRIu64 "\n",
                    gd.jobs - gd0.jobs, gd.serial - gd0.serial, gd.barriers - gd0.barriers, gd.waits - gd0.waits);
    }
    std::printf("state_hash: %016" PRIx64 "\n", m.state_hash());
    std::printf("last_frame: %" PRIu64 " crc %08x\n", m.last_frame_index(), m.last_frame().crc());
    return 0;
}
