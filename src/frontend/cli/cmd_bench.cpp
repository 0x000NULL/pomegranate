// `ps2emu bench <image>`: wall-clock speed of a headless run (M7).
//
//   ps2emu bench <image> [--frames N] [--warmup W] [--input F]
//                        [--load-state S] [--save-state S] [--mc1 F] [--mc2 F]
//                        [--jit] [--gs-threads N] [--phases] [--vu-sync-stats] [--frame-sync]
//                        [--gs-stats] [--jit-stats] [--gs soft|gpu|null]
//
// M12 G0: --gs null drops every GS memory command (gs/gs_null.h), so the
// numbers are the emulation thread's alone - the ceiling a faster GS could
// reach. The game may take another path than with a real GS (downloads read
// stale memory); a diagnostic, refused with --save-state.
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
// the Phase 2 §2.7 gate. Like `play`, a run() call does not wait for the GS
// thread on return (RunBudget::sync_gs), so the GS draws one frame while the
// emulation thread runs the next; the timed span ends after the last frame
// is drawn. --frame-sync restores the wait. Host time is read here, in the
// frontend only; the Machine never sees it (determinism rule,
// PS2EMU_PROMPT.md rule 6).
//
// M9 wave 7 diagnostics (they cost time: never on for the timed numbers):
// --gs-stats counts why the GS front thread waited for its lanes, why prims
// were drawn serially, and which triangles / sprites took the span path
// (with --phases also the share of time per wait reason); --jit-stats counts
// the EE JIT's calls into C++ handlers by instruction class and the VU1
// JIT's upper-op calls by opcode (fast handler or exec_upper).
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
#include "common/sync_probe.h"
#include "disc/block_device.h"
#include "gs/gpu/gpu_gs.h"
#include "machine/machine.h"
#include "gs_opt.h"
#include "pc_sample.h"
#include "ui/slots.h"
#include "vu/jit/vu_jit.h"

using namespace ps2;

namespace {

int usage() {
    std::fputs(
        "usage: ps2emu bench <image> [--frames N] [--warmup W] [--input F] [--load-state S]\n"
        "                    [--save-state S] [--mc1 F] [--mc2 F] [--jit] [--no-vu-jit]\n"
        "                    [--gs-threads N] [--phases] [--pc-sample F] [--vu-sync-stats]\n"
        "                    [--frame-sync] [--gs-stats] [--jit-stats] [--gs soft|gpu|null]\n"
        "                    [--gs-verify[=N]]\n",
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

// M9 wave 6 (--vu-sync-stats): host time of each part of every scheduler
// slice (Machine::set_slice_hook), and how much of it a VU1 host thread could
// overlap. "trail" is the design where VU1 trails the EE inside the slice:
// its time overlaps the EE + IOP + SPU2 time of the same slice, except in a
// slice where the EE touched the VU1 domain while VU1 was busy (counted as no
// overlap at all). "iop" overlaps VU1 with the IOP and SPU2 only.
constexpr const char* kEventNames[] = {"vblank_start", "vblank_end", "hblank", "ee_timer0", "ee_timer1", "ee_timer2",
                                       "ee_timer3", "iop_timer0", "iop_timer1", "iop_timer2", "iop_timer3",
                                       "iop_timer4", "iop_timer5", "dma_step", "dma_complete", "iop_dma_step",
                                       "spu2_sample", "ipu_step", "cdvd", "sif_poll", "alarm", "iop_kernel", "intc_raise", "test",
                                       "cap"};
static_assert(sizeof(kEventNames) / sizeof(kEventNames[0]) == static_cast<size_t>(EventKind::Count) + 1);

struct SliceStats {
    using Clock = std::chrono::steady_clock;
    Clock::time_point at[7];
    double ahead = 0;  // this slice's VU1-ahead run (counted as vu)
    u64 slices = 0, idle = 0, busy_slices = 0, busy_mark = 0;
    u64 kinds[static_cast<size_t>(EventKind::Count) + 1]{};
    double part[5]{};  // ee, iop, vu, spu2, events (seconds)
    double save_trail = 0, save_iop = 0;

    static u64 busy_total() {
        u64 n = 0;
        for (u64 v : probe::g_sync.touch_busy) n += v;
        return n;
    }
    static void hook(void* self, Machine::SliceMark mark, bool idle, EventKind kind) {
        SliceStats& s = *static_cast<SliceStats*>(self);
        const unsigned i = static_cast<unsigned>(mark);
        s.at[i] = Clock::now();
        if (mark == Machine::SliceMark::VuAhead) return;
        if (mark == Machine::SliceMark::Start) {
            s.ahead = std::chrono::duration<double>(s.at[0] - s.at[6]).count();
            ++s.slices;
            if (idle) ++s.idle;
            ++s.kinds[static_cast<size_t>(kind)];
            s.busy_mark = busy_total();
            return;
        }
        if (mark != Machine::SliceMark::Events) return;
        double d[5];
        for (unsigned k = 0; k < 5; ++k) {
            d[k] = std::chrono::duration<double>(s.at[k + 1] - s.at[k]).count();
            s.part[k] += d[k];
        }
        d[2] += s.ahead;
        s.part[2] += s.ahead;
        const double others = d[0] + d[1] + d[3];
        if (busy_total() != s.busy_mark)
            ++s.busy_slices;
        else
            s.save_trail += std::min(d[2], others);
        s.save_iop += std::min(d[2], d[1] + d[3]);
    }

    void print(u64 frames, double secs) const {
        const double nf = frames ? static_cast<double>(frames) : 1.0;
        const double ns = slices ? static_cast<double>(slices) : 1.0;
        std::printf("vu_sync: slices/frame %.0f (ee idle %.1f%%) deadline:", static_cast<double>(slices) / nf,
                    100.0 * static_cast<double>(idle) / ns);
        for (size_t k = 0; k <= static_cast<size_t>(EventKind::Count); ++k)
            if (kinds[k] * 200 >= slices) std::printf(" %s %.1f%%", kEventNames[k], 100.0 * static_cast<double>(kinds[k]) / ns);
        std::printf("\nvu_sync: touches/frame (while VU1 busy):");
        for (size_t k = 0; k < static_cast<size_t>(probe::Touch::Count); ++k)
            if (probe::g_sync.touch[k])
                std::printf(" %s %.1f (%.1f)", probe::kTouchNames[k], static_cast<double>(probe::g_sync.touch[k]) / nf,
                            static_cast<double>(probe::g_sync.touch_busy[k]) / nf);
        std::printf("\nvu_sync: slices with a busy touch %.1f%%, vu1 programs/frame %.1f, idle restarts %" PRIu64
                    ", epilogue restarts %" PRIu64 "\n",
                    100.0 * static_cast<double>(busy_slices) / ns, static_cast<double>(probe::g_sync.vu1_starts) / nf,
                    probe::g_sync.idle_restart, probe::g_sync.epilogue_restart);
        const probe::SyncProbe& sp = probe::g_sync;
        std::printf("vu_sync: dma steps/frame %.0f: stalled %.0f (took nothing %.0f), stall-poll retries %.0f, "
                    "lost wakes %" PRIu64 ", retries that took data/frame:",
                    static_cast<double>(sp.dma_steps) / nf, static_cast<double>(sp.dma_stalled) / nf,
                    static_cast<double>(sp.dma_stalled_zero) / nf, static_cast<double>(sp.dma_polls) / nf,
                    sp.dma_lost_wake);
        for (size_t ch = 0; ch < sp.dma_polls_accepted.size(); ++ch)
            if (sp.dma_polls_accepted[ch])
                std::printf(" ch%zu %.1f", ch, static_cast<double>(sp.dma_polls_accepted[ch]) / nf);
        std::printf("\n");
        const double ms = 1e3 / nf;
        double in_slices = 0;
        for (double p : part) in_slices += p;
        std::printf("vu_sync: ms/frame total %.2f, in slices %.2f: ee %.2f iop %.2f vu %.2f spu2 %.2f events %.2f\n",
                    secs * ms, in_slices * ms, part[0] * ms, part[1] * ms, part[2] * ms, part[3] * ms, part[4] * ms);
        // Projected speedup with a handoff cost per slice.
        for (const double c_us : {0.3, 1.0}) {
            const double hand = static_cast<double>(slices) * c_us * 1e-6;
            std::printf("vu_sync: projected at %.1f us/slice: trail %.2fx (overlap %.2f ms/frame), iop %.2fx (%.2f)\n",
                        c_us, secs / (secs - save_trail + hand), save_trail * ms, secs / (secs - save_iop + hand),
                        save_iop * ms);
        }
    }
};

}  // namespace

int cmd_bench(int argc, char** argv) {
    std::string image, input_path, load_state, save_state, mc[2];
    s64 frames = 600, warmup = 0;
    bool jit = false, phases = false, vu_jit = true, sync_stats = false, frame_sync = false;
    bool gs_stats = false, jit_stats = false;
    std::string pc_sample;  // M9: --pc-sample FILE (Linux and Windows, pc_sample.h)
    unsigned gs_threads = 0;
    MachineConfig::GsKind gs_kind = MachineConfig::GsKind::Soft;
    u64 gs_verify = 0;  // M12 G4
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
        } else if (a == "--vu-sync-stats") {
            sync_stats = true;
        } else if (a == "--frame-sync") {
            frame_sync = true;
        } else if (a == "--gs-stats") {
            gs_stats = true;
        } else if (a == "--jit-stats") {
            jit_stats = true;
        } else if (a == "--pc-sample" && i + 1 < argc) {
            pc_sample = argv[++i];
        } else if (a == "--gs-threads" && i + 1 < argc) {
            s64 n = 0;
            if (!parse_s64(argv[++i], n) || n > 64) return usage();
            gs_threads = static_cast<unsigned>(n);
        } else if (const int g = cli::gs_flag(argc, argv, i, true, gs_kind); g != 0) {
            // M12: soft (default), gpu, or null (gs_null.h: no GS cost at all).
            if (g < 0) return usage();
        } else if (const int v = cli::gs_verify_flag(a, gs_verify); v != 0) {
            if (v < 0) return usage();
        } else if (!a.empty() && a[0] == '-') {
            return usage();
        } else if (image.empty()) {
            image = a;
        } else {
            return usage();
        }
    }
    if (image.empty()) return usage();
    if (gs_kind == MachineConfig::GsKind::Null && !save_state.empty()) {
        // GS memory never changes under --gs null: the state would be wrong.
        std::fputs("ps2emu: --save-state cannot be used with --gs null\n", stderr);
        return 2;
    }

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
    cfg.gs = gs_kind;
    cfg.gs_verify = gs_verify;
    if (!cli::gs_verify_usage_ok(cfg)) return usage();
    cfg.vu_sync_probe = sync_stats;
    Machine m(cfg);
    if (!cli::gs_ok(m)) return 1;
    std::unique_ptr<disc::BlockDevice> dev = disc::open_image(image, &err);
    if (!dev || !m.attach_disc(std::move(dev), &err)) return fail(image.c_str(), err);
    // M8: memory cards (card_file.h), written through like `run`'s.
    std::unique_ptr<cli::CardFile> cards[2];
    if (!cli::attach_cards(m, mc, cards, false, &err)) return fail("memory card", err);
    if (!m.load_elf(boot.elf, boot.boot2, &err)) return fail(boot.boot2.c_str(), err);
    if (!load_state.empty()) {
        std::vector<u8> st;
        if (!cli::read_whole_file(load_state, st)) return fail("cannot read state", load_state);
        for (const std::string& c : mc)
            if (!c.empty() && !ui::backup_card(c)) return fail("cannot back up memory card", c);
        if (!m.load_state(st, &err)) return fail(load_state.c_str(), err);
    }
    if (!input_path.empty()) m.set_input(&script);
    if (jit_stats) {
        m.core().jit.helper_stats = true;
        if (vu::jit::VuJit* vj = m.vu(1).jit_diag()) vj->upper_stats = true;
    }
    gs::g_span_diag.on.store(gs_stats);
    if (gs_stats && m.gpu_gs() && !m.gpu_gs()->enable_timers())
        std::printf("bench: no GPU timestamps on this device\n");

    if (warmup > 0) {
        RunBudget w;
        w.frames = warmup;
        m.run(w);
    }

    const u64 f0 = m.frames(), ee0 = m.core().s.instructions, iop0 = m.iop_core().s.instructions;
    const u64 vu0 = m.vu(1).pairs(), vu0p = m.vu(0).pairs(), px0 = m.raster().stats.pixels;
    const gs::GsThread::Diag gd0 = m.gs_thread_diag();
    const gs::Gs::Traffic tr0 = m.gs().traffic();
    const u64 clut0 = m.gs_mem().clut_generation();
    const gs::GpuGs::Diag gpu0 = m.gpu_gs() ? m.gpu_gs()->diag() : gs::GpuGs::Diag{};
    const u64 cross0 = m.gs_mem().cross_format_reads(), texels0 = m.raster().stats.texels;
    double gpu_ns0[gs::GpuGs::TCount]{};
    if (m.gpu_gs())
        for (u32 t = 0; t < gs::GpuGs::TCount; ++t) gpu_ns0[t] = m.gpu_gs()->gpu_ns(static_cast<gs::GpuGs::GpuTimer>(t));
    const ee::jit::EeJit& jt = m.core().jit;
    const u64 jc0 = jt.blocks_compiled, jr0 = jt.blocks_run, jf0 = jt.fallbacks, je0 = jt.evictions, js0 = jt.stale,
              ja0 = jt.arena_resets;
    RunBudget b;
    b.frames = 1;
    b.sync_gs = frame_sync;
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
    u64 why_hits[gs::GsThread::WaitWhyCount]{};
    std::thread sampler([&] {
        while (sampling.load(std::memory_order_relaxed)) {
            const u8 ph = phase::g_current.load(std::memory_order_relaxed);
            if (ph < phase::Count) ++phase_hits[ph];
            const u8 fr = phase::g_front.load(std::memory_order_relaxed);
            if (fr < phase::FrontCount) ++front_hits[fr];
            if (fr == phase::FrontWaitLanes) {
                const u8 why = phase::g_front_why.load(std::memory_order_relaxed);
                if (why < gs::GsThread::WaitWhyCount) ++why_hits[why];
            }
            for (unsigned w = 0; w < phase::kWorkerTags; ++w)
                worker_hits[w] += phase::g_worker[w].load(std::memory_order_relaxed);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });
    if (!pc_sample.empty() && !cli::pc_sample_start())
        std::fprintf(stderr, "ps2emu: --pc-sample is not supported on this host\n");
    SliceStats slice_stats;
    if (sync_stats) {
        probe::g_sync.on = true;
        m.set_slice_hook(&slice_stats, &SliceStats::hook);
    }
    const auto t0 = std::chrono::steady_clock::now();
    auto tf = t0;
    for (s64 i = 0; i < frames; ++i) {
        r = m.run(b);
        const auto tn = std::chrono::steady_clock::now();
        frame_secs.push_back(std::chrono::duration<double>(tn - tf).count());
        tf = tn;
        if (r.reason != StopReason::BudgetFrames) break;
    }
    if (!frame_sync) {
        (void)m.raster();  // the last frames drawn: inside the timed span
        tf = std::chrono::steady_clock::now();
    }
    const double secs = std::chrono::duration<double>(tf - t0).count();
    m.set_slice_hook(nullptr, nullptr);
    probe::g_sync.on = false;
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
        if (!m.save_state(st, &err) || !cli::write_atomic(save_state, st.data(), st.size()))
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
    std::printf("vu0_mpairs: %.2f\n", per_s(m.vu(0).pairs() - vu0p));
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
    if (const vu::jit::VuJit* vj = m.vu(1).jit_stats()) {
        // S6: chained entries are counted only with --jit-stats (the count is code in every block).
        char chained[32] = "n/a";
        if (vj->upper_stats) std::snprintf(chained, sizeof chained, "%" PRIu64, vj->chained);
        std::printf("vu_jit: compiled %" PRIu64 " stale %" PRIu64 " arena resets %" PRIu64 " blocks entered %" PRIu64
                    " chained %s (%" PRIu64 " pairs, %.0f code bytes per pair)\n",
                    vj->blocks_compiled, vj->stale, vj->arena_resets, vj->blocks_run, chained, vj->pairs_compiled,
                    vj->pairs_compiled ? static_cast<double>(vj->code_bytes) / static_cast<double>(vj->pairs_compiled)
                                       : 0.0);
    }
    if (gs_threads > 0) {
        const gs::GsThread::Diag gd = m.gs_thread_diag();
        std::printf("gs_thread: jobs %" PRIu64 " serial %" PRIu64 " barriers %" PRIu64 " waits %" PRIu64 "\n",
                    gd.jobs - gd0.jobs, gd.serial - gd0.serial, gd.barriers - gd0.barriers, gd.waits - gd0.waits);
        if (gs_stats) {
            using G = gs::GsThread;
            std::printf("gs_waits:");
            for (unsigned i = 0; i < G::WaitWhyCount; ++i)
                std::printf(" %s %" PRIu64, G::kWaitNames[i], gd.wait_why[i] - gd0.wait_why[i]);
            std::printf("\ngs_serial:");
            for (unsigned i = 0; i < G::SerialWhyCount; ++i)
                std::printf(" %s %" PRIu64, G::kSerialNames[i], gd.serial_why[i] - gd0.serial_why[i]);
            std::printf("\n");
            u64 why_total = 0;
            for (u64 h : why_hits) why_total += h;
            if (phase_total) {
                std::printf("gs_wait_time:");
                for (unsigned i = 0; i < G::WaitWhyCount; ++i)
                    std::printf(" %s %.1f%%", G::kWaitNames[i],
                                100.0 * static_cast<double>(why_hits[i]) / static_cast<double>(phase_total));
                std::printf(" (of the run; wait_lanes samples %" PRIu64 ")\n", why_total);
            }
        }
    }
    if (gs_stats) {
        // M12 G0: GS memory traffic per timed frame (gs.h Gs::Traffic); CLUT
        // loads are GsMemory's generation steps (none under --gs null).
        const gs::Gs::Traffic& tr = m.gs().traffic();
        const double nf = df ? static_cast<double>(df) : 1.0;
        auto pf = [&](u64 now, u64 then) { return static_cast<double>(now - then) / nf; };
        std::printf("gs_traffic per frame: images %.1f (%.1f KB) downloads %.2f (reads %.1f, %.1f KB) copies %.1f "
                    "tex0 %.1f clut_loads %.1f\n",
                    pf(tr.images, tr0.images), pf(tr.image_bytes, tr0.image_bytes) / 1024.0,
                    pf(tr.downloads, tr0.downloads), pf(tr.download_reads, tr0.download_reads),
                    pf(tr.download_bytes, tr0.download_bytes) / 1024.0, pf(tr.copies, tr0.copies),
                    pf(tr.tex0_writes, tr0.tex0_writes), pf(m.gs_mem().clut_generation(), clut0));
        if (const gs::GpuGs* gg = m.gpu_gs()) {
            // M12 G3: where --gs gpu ran each prim, and why on the CPU.
            const gs::GpuGs::Diag& d = gg->diag();
            std::printf("gs_gpu per frame: draws gpu %.1f cpu %.1f (type %.1f serial %.1f [rows %.1f f=z %.1f self %.1f] "
                        "no-int64 %.1f range %.1f) batches %.1f submits %.1f pages up %.1f down %.1f\n",
                        pf(d.gpu_draws, gpu0.gpu_draws), pf(d.cpu_draws, gpu0.cpu_draws),
                        pf(d.cpu_draw_why[0], gpu0.cpu_draw_why[0]), pf(d.cpu_draw_why[1], gpu0.cpu_draw_why[1]),
                        pf(d.serial_why[0], gpu0.serial_why[0]), pf(d.serial_why[1], gpu0.serial_why[1]),
                        pf(d.serial_why[2], gpu0.serial_why[2]),
                        pf(d.cpu_draw_why[2], gpu0.cpu_draw_why[2]), pf(d.cpu_draw_why[3], gpu0.cpu_draw_why[3]),
                        pf(d.batches, gpu0.batches), pf(d.submits, gpu0.submits), pf(d.pages_up, gpu0.pages_up),
                        pf(d.pages_down, gpu0.pages_down));
            std::printf("gs_gpu pages down per frame by cause: cpu draw %.1f clut %.1f cpu copy %.1f cpu image %.1f "
                        "capture %.1f sync %.1f\n",
                        pf(d.pages_down_why[0], gpu0.pages_down_why[0]), pf(d.pages_down_why[1], gpu0.pages_down_why[1]),
                        pf(d.pages_down_why[2], gpu0.pages_down_why[2]), pf(d.pages_down_why[3], gpu0.pages_down_why[3]),
                        pf(d.pages_down_why[4], gpu0.pages_down_why[4]), pf(d.pages_down_why[5], gpu0.pages_down_why[5]));
            std::printf("gs_gpu tiles per frame: %.1f walking %.1f prims, longest walks %.1f\n",
                        pf(d.tiles, gpu0.tiles), pf(d.tile_prims, gpu0.tile_prims), pf(d.chain, gpu0.chain));
            std::printf("gs_gpu recording per frame: box tiles %.1f, self-sampling prims %.1f, self_order_ok "
                        "memo hits %.1f, pixels walked %.1f\n",
                        pf(d.bin_tested, gpu0.bin_tested), pf(d.snap_draws, gpu0.snap_draws),
                        pf(d.selfo_hits, gpu0.selfo_hits), pf(d.selfo_pixels, gpu0.selfo_pixels));
            std::printf("gs_gpu waves per frame: rows %.2f columns %.2f diagonals %.2f, steps %.1f, prims joined "
                        "to a group %.2f\n",
                        pf(d.wave_draws[0], gpu0.wave_draws[0]), pf(d.wave_draws[1], gpu0.wave_draws[1]),
                        pf(d.wave_draws[2], gpu0.wave_draws[2]), pf(d.wave_steps, gpu0.wave_steps),
                        pf(d.wave_joined, gpu0.wave_joined));
            std::printf("gs_gpu textured prims per frame: %.1f (%.1f skip the cross check); cross reads %.1f, texels %.1f\n",
                        pf(d.tex_prims, gpu0.tex_prims), pf(d.nocross_prims, gpu0.nocross_prims),
                        pf(m.gs_mem().cross_format_reads(), cross0), pf(m.raster().stats.texels, texels0));
            double ms[gs::GpuGs::TCount];
            for (u32 t = 0; t < gs::GpuGs::TCount; ++t)
                ms[t] = (gg->gpu_ns(static_cast<gs::GpuGs::GpuTimer>(t)) - gpu_ns0[t]) / 1e6 / nf;
            std::printf("gs_gpu GPU ms per frame: draw %.2f snapshot %.2f upload %.2f image %.2f copy %.2f "
                        "download %.2f clut %.2f capture %.2f wave %.2f\n",
                        ms[0], ms[1], ms[2], ms[3], ms[4], ms[5], ms[6], ms[7], ms[8]);
            std::printf("gs_gpu CLUT per frame: loads gpu %.1f cpu %.1f, up %.1f down %.1f, versions %.1f; "
                        "captures gpu %.2f cpu %.2f\n",
                        pf(d.gpu_cluts, gpu0.gpu_cluts), pf(d.cpu_cluts, gpu0.cpu_cluts),
                        pf(d.clut_ups, gpu0.clut_ups), pf(d.clut_downs, gpu0.clut_downs),
                        pf(d.clut_vers, gpu0.clut_vers), pf(d.gpu_captures, gpu0.gpu_captures),
                        pf(d.cpu_captures, gpu0.cpu_captures));
            std::printf("gs_gpu submits per frame by cause: cpu draw %.1f clut down %.1f cpu copy %.1f cpu image %.1f "
                        "capture %.1f sync %.1f staging %.1f records %.1f early %.1f\n",
                        pf(d.submit_why[0], gpu0.submit_why[0]), pf(d.submit_why[1], gpu0.submit_why[1]),
                        pf(d.submit_why[2], gpu0.submit_why[2]), pf(d.submit_why[3], gpu0.submit_why[3]),
                        pf(d.submit_why[4], gpu0.submit_why[4]), pf(d.submit_why[5], gpu0.submit_why[5]),
                        pf(d.submit_why[6], gpu0.submit_why[6]), pf(d.submit_why[7], gpu0.submit_why[7]),
                        pf(d.submit_why[8], gpu0.submit_why[8]));
        }
        const gs::SpanDiag& sd = gs::g_span_diag;
        static constexpr const char* kKind[2] = {"triangles", "sprites"};
        for (unsigned k = 0; k < 2; ++k)
            std::printf("gs_span %s: span %" PRIu64 " off %" PRIu64 " frame_meets_z %" PRIu64 " tex_meets %" PRIu64
                        " (own box clear %" PRIu64 ")\n",
                        kKind[k], sd.span[k].load(), sd.off[k].load(), sd.fz[k].load(), sd.tex[k].load(),
                        sd.tex_box[k].load());
    }
    if (jit_stats) {
        const u64* fw = m.core().jit.fallback_why;
        std::printf("jit fallbacks: compile %" PRIu64 " hook %" PRIu64 " slice_target %" PRIu64 " compare %" PRIu64
                    " stale %" PRIu64 "\n",
                    fw[0], fw[1], fw[2], fw[3], fw[4]);
        m.core().jit.dump_helpers(stdout, 40);
        m.core().jit.dump_hot(stdout, 12);
        if (const vu::jit::VuJit* vj = m.vu(1).jit_stats()) {
            std::printf("vu_jit: not_run %" PRIu64 "\n", vj->not_run);
            if (vj->not_run_by)
                for (u32 k = 0; k < vu::jit::VuJit::kLowerKeys; ++k)
                    if (vj->not_run_by[k])
                        std::printf("vu_jit not_run lower key %3u (%s) %" PRIu64 "\n", k,
                                    k == vu::jit::VuJit::kLowerKeys - 1 ? "D/T bit"
                                    : k < 128                           ? "op bits 25-31"
                                    : k < 192                           ? "128+special funct"
                                                                        : "192+(bits6-10<<2)+low2",
                                    vj->not_run_by[k]);
            if (vj->upper_calls) {
                // M12 S2: by kind (vu_jit.h upper_calls): a call, or inline
                // (and how often an inline op's cold path called after all).
                static constexpr const char* kKind[4] = {"generic", "fast", "inline", "inline_cold"};
                struct Row {
                    u32 key;
                    unsigned kind;
                    u64 n;
                };
                std::vector<Row> rows;
                u64 tot[4]{};
                for (u32 key = 0; key < vu::jit::VuJit::kUpperKeys; ++key)
                    for (unsigned kind = 0; kind < 4; ++kind)
                        if (const u64 n = vj->upper_calls[key * 4 + kind]) {
                            rows.push_back({key, kind, n});
                            tot[kind] += n;
                        }
                std::sort(rows.begin(), rows.end(), [](const Row& x, const Row& y) { return x.n > y.n; });
                std::printf("vu_jit upper: inline %" PRIu64 " (cold %" PRIu64 ") fast %" PRIu64 " generic %" PRIu64 "\n",
                            tot[2], tot[3], tot[1], tot[0]);
                for (size_t i = 0; i < rows.size() && i < 40; ++i)
                    std::printf("vu_jit upper key %3u (%s) %s %" PRIu64 "\n", rows[i].key,
                                rows[i].key < 64 ? "funct" : "64+(bits6-10<<2)+low2", kKind[rows[i].kind], rows[i].n);
            }
        }
    }
    if (sync_stats) slice_stats.print(df, secs);
    std::printf("state_hash: %016" PRIx64 "\n", m.state_hash());
    if (gs_verify) {
        cli::VerifyTally verify;
        verify.add(m);
        if (!verify.print(stdout, "")) return 4;
    }
    std::printf("last_frame: %" PRIu64 " crc %08x\n", m.last_frame_index(), m.last_frame().crc());
    return 0;
}
