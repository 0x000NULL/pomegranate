// `ps2emu run <image>`: boot a disc image's SYSTEM.CNF boot ELF on the HLE
// kernel and run to a fatal exception, a guest exit, or the budget (the SIF
// boundary is gone as of M3: the IOP side now exists, so there is nothing
// left to fence at).
//
//   ps2emu run <image> [--frames N | --cycles N] [--trace ch,..]
//                      [--save-state F] [--load-state F] [--stop-on-unimpl]
//                      [--summary F|-] [--quiet] [--input F] [--dump-frames DIR]
//                      [--boot-elf FILE] [--wav F] [--mc1 F] [--mc2 F]
//
// Boot: disc::open_image -> ISO9660 -> SYSTEM.CNF -> boot ELF bytes (or
// --boot-elf FILE, which also works with no image at all) ->
// Machine::load_elf(bytes, BOOT2 string as argv[0], e.g.
// "cdrom0:\SLUS_206.66;1"). The region follows VMODE (PAL when VMODE=PAL,
// NTSC otherwise). Default budget: 300 frames.
//
// The disc is attached to the Machine (M3): the IOP HLE's cdvdfsv, fileio and
// loadfile servers read from it, and the IOP reboot finds IOPRP images on it.
//
// Exit codes: without a guest exit or a fatal exception, `run` ends on its
// frame/cycle budget - 0 if the unimplemented-syscall histogram is empty and
// no IOP import trapped (IMPORT-MISSING / IMPORT-UNIMPL, Cat::iop_import),
// 6 if not (or --stop-on-unimpl fired). Otherwise `ps2emu elf`'s codes:
// 1 guest exit != 0, 2 usage, 3 fatal, 7 host error.
//
// The summary adds the IOP side: iop_instructions, iop_idle_cycles, the
// import trap counts, cdvd sectors read, fileio opens, RPC binds, the module
// list (IopHle::module_summary) and the IOP event log (module loads, RPC
// binds, the reboot) - the M3 artifact.
//
// --input F replays a pad script (common/input.h) through the SIO2 pads, and
// --wav F writes the SPU2 output (M6). --dump-frames DIR writes every
// (--dump-every N-th) vblank capture as DIR/frame_NNNNN.png (M4); the
// summary adds the GS counters (cli::print_gs_summary).
//
// --mc1/--mc2 F (M8) insert memory card files into slots 1/2 (SIO2 ports
// 2/3; cli::attach_card, a missing file is created formatted); every card
// write goes straight to the file. The summary's card_N lines count pages
// read / written and blocks erased.
//
// M8: the summary ends with the hang-triage dump (machine/triage.h): both
// CPUs' thread tables with wait objects, interrupt lines, DMA, SIF, the IOP
// callback queue, the RPC history and the "triage:" verdict line.
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "card_file.h"
#include "cli_util.h"
#include "commands.h"
#include "common/audio.h"
#include "common/counters.h"
#include "common/input.h"
#include "common/log.h"
#include "disc/block_device.h"
#include "disc/iso9660.h"
#include "disc/system_cnf.h"
#include "gs/gpu/gpu_gs.h"
#include "gs_opt.h"
#include "gs_output.h"
#include "machine/machine.h"
#include "machine/triage.h"
#include "ui/slots.h"

using namespace ps2;

namespace {

constexpr s64 kDefaultFrames = 300;

enum ExitCode : int {
    kOk = 0,
    kGuestExitNonZero = 1,
    kUsage = 2,
    kFatal = 3,
    kGsVerify = 4,  ///< M12 G4: --gs-verify found a mismatch
    kUnimpl = 6,
    kHostError = 7,
};

struct Options {
    std::string image;
    s64 frames = -1;
    s64 cycles = -1;
    std::string trace;
    std::string save_state;
    std::string load_state;
    bool stop_on_unimpl = false;
    std::string summary;
    bool quiet = false;
    std::string input;
    std::string dump_frames;
    s64 dump_every = 1;
    std::string boot_elf;
    std::string wav;
    bool jit = false;           ///< M7 --jit
    bool vu_jit = true;         ///< M9 --no-vu-jit clears it
    unsigned gs_threads = 0;    ///< M7 --gs-threads N
    MachineConfig::GsKind gs = MachineConfig::GsKind::Soft;  ///< M12 --gs soft|gpu
    u64 gs_verify = 0;          ///< M12 G4 --gs-verify[=N]
    std::string mc[2];          ///< M8 --mc1 / --mc2
};

int usage() {
    std::fputs(
        "usage: ps2emu run <image> [--frames N | --cycles N] [--trace ch,..] [--save-state F]\n"
        "                  [--load-state F] [--stop-on-unimpl] [--summary F|-] [--quiet]\n"
        "                  [--input F] [--dump-frames DIR [--dump-every N]] [--boot-elf FILE]\n"
        "                  [--wav F] [--mc1 F] [--mc2 F] [--jit] [--gs-threads N] [--gs soft|gpu]\n"
        "                  [--gs-verify[=N]]\n",
        stderr);
    return kUsage;
}

bool parse_s64(const char* s, s64& out) {
    char* end = nullptr;
    long long v = std::strtoll(s, &end, 0);
    if (!end || *end != '\0' || end == s || v < 0) return false;
    out = static_cast<s64>(v);
    return true;
}

int host_error(const char* what, const std::string& detail) {
    std::fprintf(stderr, "ps2emu run: %s%s%s\n", what, detail.empty() ? "" : ": ", detail.c_str());
    return kHostError;
}

/// Sum of the Cat::iop_import entries whose name contains `tag`.
u64 import_count(const char* tag) {
    u64 n = 0;
    for (const Counters::Entry& e : g_counters.ranked(Cat::iop_import))
        if (e.name.find(tag) != std::string::npos) n += e.count;
    return n;
}

/// Print `text` with every line prefixed by two spaces.
void print_indented(FILE* f, const std::string& text) {
    size_t pos = 0;
    while (pos < text.size()) {
        size_t nl = text.find('\n', pos);
        if (nl == std::string::npos) nl = text.size();
        std::fprintf(f, "  %.*s\n", static_cast<int>(nl - pos), text.c_str() + pos);
        pos = nl + 1;
    }
}

}  // namespace

int cmd_run(int argc, char** argv) {
    Options opt;
    for (int i = 0; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--frames" && i + 1 < argc) {
            if (!parse_s64(argv[++i], opt.frames)) return usage();
        } else if (a == "--cycles" && i + 1 < argc) {
            if (!parse_s64(argv[++i], opt.cycles)) return usage();
        } else if (a == "--trace" && i + 1 < argc) {
            opt.trace = argv[++i];
        } else if (a == "--save-state" && i + 1 < argc) {
            opt.save_state = argv[++i];
        } else if (a == "--load-state" && i + 1 < argc) {
            opt.load_state = argv[++i];
        } else if (a == "--stop-on-unimpl") {
            opt.stop_on_unimpl = true;
        } else if (a == "--summary" && i + 1 < argc) {
            opt.summary = argv[++i];
        } else if (a == "--quiet") {
            opt.quiet = true;
        } else if (a == "--input" && i + 1 < argc) {
            opt.input = argv[++i];
        } else if (a == "--dump-frames" && i + 1 < argc) {
            opt.dump_frames = argv[++i];
        } else if (a == "--dump-every" && i + 1 < argc) {
            if (!parse_s64(argv[++i], opt.dump_every) || opt.dump_every == 0) return usage();
        } else if (a == "--boot-elf" && i + 1 < argc) {
            opt.boot_elf = argv[++i];
        } else if (a == "--wav" && i + 1 < argc) {
            opt.wav = argv[++i];
        } else if ((a == "--mc1" || a == "--mc2") && i + 1 < argc) {
            opt.mc[a[4] - '1'] = argv[++i];
        } else if (a == "--jit") {
            opt.jit = true;
        } else if (a == "--no-vu-jit") {
            opt.vu_jit = false;
        } else if (a == "--gs-threads" && i + 1 < argc) {
            s64 n = 0;
            if (!parse_s64(argv[++i], n) || n > 64) return usage();
            opt.gs_threads = static_cast<unsigned>(n);
        } else if (const int g = cli::gs_flag(argc, argv, i, false, opt.gs); g != 0) {
            if (g < 0) return usage();
        } else if (const int v = cli::gs_verify_flag(a, opt.gs_verify); v != 0) {
            if (v < 0) return usage();
        } else if (!a.empty() && a[0] == '-') {
            return usage();
        } else if (opt.image.empty()) {
            opt.image = a;
        } else {
            return usage();
        }
    }
    if (opt.image.empty() && opt.boot_elf.empty()) return usage();
    if (opt.frames >= 0 && opt.cycles >= 0) return usage();

    if (!opt.trace.empty() && !g_log.parse_trace_list(opt.trace)) return usage();
    if (!opt.quiet) g_log.enable(LogCh::ee_stdout);
    input::InputScript script;
    if (!opt.input.empty()) {
        std::vector<u8> text;
        std::string perr;
        if (!cli::read_whole_file(opt.input, text)) return host_error("cannot read input script", opt.input);
        if (!script.parse(std::string_view(reinterpret_cast<const char*>(text.data()), text.size()), &perr))
            return host_error(opt.input.c_str(), perr);
    }

    // --- boot -----------------------------------------------------------------
    cli::Boot boot;
    std::string err;
    if (!opt.image.empty()) {
        if (!cli::boot_from_image(opt.image, opt.boot_elf.empty(), boot, &err)) return host_error(opt.image.c_str(), err);
    }
    if (!opt.boot_elf.empty()) {
        if (!cli::read_whole_file(opt.boot_elf, boot.elf)) return host_error("cannot read", opt.boot_elf);
        if (boot.boot2.empty()) boot.boot2 = opt.boot_elf;
    }

    MachineConfig cfg;
    cfg.region = cli::is_pal(boot.vmode) ? ee::Region::Pal : ee::Region::Ntsc;
    cfg.stop_on_unimpl = opt.stop_on_unimpl;
    cfg.libc_fio_hook = false;
    cfg.pc_histograms = !opt.summary.empty();
    cfg.jit = opt.jit;
    cfg.vu_jit = opt.vu_jit;
    cfg.gs_threads = opt.gs_threads;
    cfg.gs = opt.gs;
    cfg.gs_verify = opt.gs_verify;
    if (!cli::gs_verify_usage_ok(cfg)) return usage();
    Machine m(cfg);
    if (!cli::gs_ok(m)) return 1;
    if (!opt.image.empty()) {
        std::unique_ptr<disc::BlockDevice> dev = disc::open_image(opt.image, &err);
        if (!dev || !m.attach_disc(std::move(dev), &err)) return host_error(opt.image.c_str(), err);
    }
    std::unique_ptr<cli::CardFile> cards[2];
    if (!cli::attach_cards(m, opt.mc, cards, opt.quiet, &err)) return host_error("memory card", err);
    if (!m.load_elf(boot.elf, boot.boot2, &err)) return host_error(boot.boot2.c_str(), err);
    if (!opt.load_state.empty()) {
        std::vector<u8> st;
        if (!cli::read_whole_file(opt.load_state, st)) return host_error("cannot read state", opt.load_state);
        // The state replaces each inserted card's file: keep one backup (DECISIONS #94).
        for (const std::string& c : opt.mc)
            if (!c.empty() && !ui::backup_card(c)) return host_error("cannot back up memory card", c);
        if (!m.load_state(st, &err)) return host_error(opt.load_state.c_str(), err);
    }
    if (!opt.quiet)
        std::fprintf(stderr, "ps2emu run: boot %s (%s, %s, %zu-byte ELF, entry %08x)\n", boot.boot2.c_str(),
                     boot.boot_id.empty() ? "?" : boot.boot_id.c_str(), cfg.region == ee::Region::Pal ? "PAL" : "NTSC",
                     boot.elf.size(), m.elf_entry());

    if (!opt.input.empty()) m.set_input(&script);
    WavWriter wav;
    if (!opt.wav.empty()) {
        if (!wav.open(opt.wav)) return host_error("cannot write", opt.wav);
        m.set_audio_sink(&wav);
    }

    cli::FrameDumper dumper;
    if (!opt.dump_frames.empty()) {
        std::error_code ec;
        std::filesystem::create_directories(opt.dump_frames, ec);
        dumper.dir = opt.dump_frames;
        dumper.every = static_cast<unsigned long long>(opt.dump_every);
        m.set_frame_sink(&dumper, &cli::FrameDumper::sink);
    }

    // --- run ------------------------------------------------------------------
    RunBudget budget;
    if (opt.cycles >= 0)
        budget.cycles = opt.cycles;
    else
        budget.frames = opt.frames >= 0 ? opt.frames : kDefaultFrames;
    const RunResult r = m.run(budget);
    if (m.gpu_gs() && m.gpu_gs()->lost()) return host_error("--gs gpu", "the graphics card was lost");
    std::fflush(g_log.sink());
    m.set_audio_sink(nullptr);
    wav.close();

    if (!opt.save_state.empty()) {
        std::vector<u8> st;
        if (!m.save_state(st, &err) || !cli::write_atomic(opt.save_state, st.data(), st.size()))
            return host_error("cannot write state", opt.save_state + (err.empty() ? "" : ": " + err));
    }

    const u64 unimpl_syscalls = g_counters.total(Cat::syscall);
    const u64 iop_imports = g_counters.total(Cat::iop_import);
    const iop::hle::IopHle& ih = m.iop_hle();
    cli::VerifyTally verify;
    verify.add(m);

    if (!opt.summary.empty()) {
        FILE* f = opt.summary == "-" ? stdout : std::fopen(opt.summary.c_str(), "w");
        if (!f) return host_error("cannot write summary", opt.summary);
        std::fprintf(f,
                     "image: %s\nboot: %s\nboot_id: %s\nregion: %s\nelf_sha256: %s\nstop: %s\nexit_code: %d\n"
                     "cycles: %" PRId64 "\nframes: %" PRIu64 "\ninstructions: %" PRIu64 "\npc: %08x\nidle_cycles: %" PRId64
                     "\nthreads_created: %u\nthread_switches: %" PRIu64 "\n"
                     "unimplemented_syscalls: %" PRIu64 "\nsio_bytes: %zu\nstate_hash: %016" PRIx64 "\n",
                     opt.image.empty() ? "-" : opt.image.c_str(), boot.boot2.c_str(),
                     boot.boot_id.empty() ? "?" : boot.boot_id.c_str(), cfg.region == ee::Region::Pal ? "pal" : "ntsc",
                     m.elf_sha256_hex().c_str(), stop_reason_name(r.reason), r.exit_code, r.cycles, r.frames,
                     m.core().s.instructions, m.core().s.pc, r.idle_cycles, m.kernel().threads_created(),
                     m.kernel().thread_switches(),
                     unimpl_syscalls, m.sio().captured().size(), m.state_hash());
        std::fprintf(f,
                     "iop_instructions: %" PRIu64 "\niop_pc: %08x\niop_idle_cycles: %" PRId64
                     "\nimport_missing: %" PRIu64 "\nimport_unimpl: %" PRIu64 "\ncdvd_sectors_read: %u\n"
                     "fileio_opens: %u\nrpc_binds: %u\n",
                     m.iop_core().s.instructions, m.iop_core().s.pc, r.iop_idle_cycles, import_count("MISSING"),
                     import_count("UNIMPL"), ih.r.cd_sectors, ih.r.fio_opens, ih.r.binds);
        cli::print_gs_summary(f, m, dumper);
        if (opt.gs_verify) verify.print(f, "");
        std::fprintf(f,
                     "input_events: %zu\npad_commands: %" PRIu64 "\ncard_commands: %" PRIu64
                     "\nspu2_samples: %" PRIu64 "\nspu2_keyons: %" PRIu64 "\n",
                     script.events().size(), m.sio2().pad_commands(), m.sio2().card_commands(), m.spu2().samples(),
                     m.spu2().keyons());
        for (unsigned slot = 0; slot < 2; ++slot) {
            const iop::MemCard& c = m.sio2().card(slot);
            if (c.present())
                std::fprintf(f, "card_%u: pages_read %" PRIu64 " pages_written %" PRIu64 " blocks_erased %" PRIu64 "\n",
                             slot + 1, c.pages_read(), c.pages_written(), c.blocks_erased());
        }
        if (!opt.wav.empty())
            std::fprintf(f, "audio_frames: %" PRIu64 "\naudio_nonsilent: %" PRIu64 "\naudio_peak: %u\naudio_hash: %016" PRIx64 "\n",
                         wav.frames(), wav.nonsilent_frames(), wav.peak(), wav.hash());
        std::fprintf(f, "modules:\n");
        print_indented(f, ih.module_summary());
        std::fprintf(f, "iop_events:\n");
        print_indented(f, ih.event_log());
        g_counters.print_ranked(f);
        // M8 hang triage: thread tables with wait objects, interrupt lines
        // with their last delivery, DMA, the #64 callback queue, the last 8
        // RPCs per direction, and the "triage:" verdict line (machine/triage.h).
        print_triage(f, m);
        if (f != stdout)
            std::fclose(f);
        else
            std::fflush(f);
    }

    if (!opt.quiet)
        std::fprintf(stderr,
                     "ps2emu run: %s after %" PRId64 " cycles, %" PRIu64 " frames (idle %" PRId64
                     "); unimplemented syscalls: %" PRIu64 "; IOP import traps: %" PRIu64 "\n",
                     stop_reason_name(r.reason), r.cycles, r.frames, r.idle_cycles, unimpl_syscalls, iop_imports);

    if (opt.gs_verify && !verify.print(stderr, "ps2emu run: ")) return kGsVerify;
    switch (r.reason) {
        case StopReason::Unimpl: return kUnimpl;
        case StopReason::Fatal:
        case StopReason::Trampoline: return kFatal;
        case StopReason::BudgetCycles:
        case StopReason::BudgetFrames: return unimpl_syscalls == 0 && iop_imports == 0 ? kOk : kUnimpl;
        case StopReason::None:
        case StopReason::GuestExit: break;
    }
    if (r.exit_code != 0) return kGuestExitNonZero;
    return kOk;
}
