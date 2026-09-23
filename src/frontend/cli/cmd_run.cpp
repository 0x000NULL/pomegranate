// `ps2emu run <image>`: boot a disc image's SYSTEM.CNF boot ELF on the HLE
// kernel and run until the EE's first SIF interaction (the M2 fence: the
// IOP side is M3), a fatal exception, a guest exit, or the budget.
//
//   ps2emu run <image> [--frames N | --cycles N] [--trace ch,..]
//                      [--save-state F] [--load-state F] [--stop-on-unimpl]
//                      [--summary F|-] [--quiet] [--input F] [--dump-frames DIR]
//                      [--boot-elf FILE]
//
// Boot: disc::open_image -> ISO9660 -> SYSTEM.CNF -> boot ELF bytes (or
// --boot-elf FILE, which also works with no image at all) ->
// Machine::load_elf(bytes, BOOT2 string as argv[0], e.g.
// "cdrom0:\SLUS_206.66;1"). The region follows VMODE (PAL when VMODE=PAL,
// NTSC otherwise). Default budget: 300 frames.
//
// Exit codes: 0 = SIF boundary reached with zero unimplemented syscalls (the
// M2 exit criterion); 6 = SIF boundary reached with unimplemented syscalls
// in the histogram, or --stop-on-unimpl fired; otherwise `ps2emu elf`'s
// codes: 1 guest exit != 0, 2 usage, 3 fatal, 4 budget, 7 host error.
//
// --input and --dump-frames are parsed and STUB-logged (M6 / M4).
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "cli_util.h"
#include "commands.h"
#include "common/counters.h"
#include "common/log.h"
#include "disc/block_device.h"
#include "disc/iso9660.h"
#include "disc/system_cnf.h"
#include "machine/machine.h"

using namespace ps2;

namespace {

constexpr s64 kDefaultFrames = 300;

enum ExitCode : int {
    kOk = 0,
    kGuestExitNonZero = 1,
    kUsage = 2,
    kFatal = 3,
    kBudget = 4,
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
    std::string boot_elf;
};

int usage() {
    std::fputs(
        "usage: ps2emu run <image> [--frames N | --cycles N] [--trace ch,..] [--save-state F]\n"
        "                  [--load-state F] [--stop-on-unimpl] [--summary F|-] [--quiet]\n"
        "                  [--input F] [--dump-frames DIR] [--boot-elf FILE]\n",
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

/// What the disc tells us before the ELF runs.
struct Boot {
    std::string boot2;    // "cdrom0:\SLUS_206.66;1" (argv[0])
    std::string boot_id;  // "SLUS-20666"
    std::string vmode;    // "NTSC" / "PAL" / ""
    std::vector<u8> elf;
};

/// image -> ISO9660 -> SYSTEM.CNF -> boot ELF. `boot.elf` is left alone
/// when `want_elf` is false (a --boot-elf override supplies it).
bool boot_from_image(const std::string& path, bool want_elf, Boot& boot, std::string* err) {
    auto dev = disc::open_image(path, err);
    if (!dev) return false;
    disc::Iso9660 iso;
    if (!iso.open(*dev, err)) return false;
    const disc::DirEntry* cnf = iso.find("SYSTEM.CNF");
    if (!cnf) {
        *err = "no SYSTEM.CNF on the disc";
        return false;
    }
    std::vector<u8> cnf_bytes;
    if (!iso.read_file(*cnf, cnf_bytes)) {
        *err = "SYSTEM.CNF unreadable";
        return false;
    }
    disc::SystemCnf sc;
    if (!disc::SystemCnf::parse(std::string_view(reinterpret_cast<const char*>(cnf_bytes.data()), cnf_bytes.size()),
                                sc)) {
        *err = "SYSTEM.CNF has no BOOT2 line";
        return false;
    }
    boot.boot2 = sc.boot2;
    boot.boot_id = sc.boot_id();
    boot.vmode = sc.vmode;
    if (!want_elf) return true;
    const disc::DirEntry* e = iso.find(sc.boot_path());
    if (!e) e = iso.find(sc.boot2);
    if (!e) {
        *err = "boot ELF not found on the disc: " + sc.boot2;
        return false;
    }
    if (!iso.read_file(*e, boot.elf)) {
        *err = "boot ELF unreadable: " + sc.boot2;
        return false;
    }
    return true;
}

bool is_pal(const std::string& vmode) {
    if (vmode.size() != 3) return false;
    return (vmode[0] == 'P' || vmode[0] == 'p') && (vmode[1] == 'A' || vmode[1] == 'a') &&
           (vmode[2] == 'L' || vmode[2] == 'l');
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
        } else if (a == "--boot-elf" && i + 1 < argc) {
            opt.boot_elf = argv[++i];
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
    if (!opt.input.empty()) STUB("cli.run", "--input replay (M6)");
    if (!opt.dump_frames.empty()) STUB("cli.run", "--dump-frames (M4)");

    // --- boot -----------------------------------------------------------------
    Boot boot;
    std::string err;
    if (!opt.image.empty()) {
        if (!boot_from_image(opt.image, opt.boot_elf.empty(), boot, &err)) return host_error(opt.image.c_str(), err);
    }
    if (!opt.boot_elf.empty()) {
        if (!cli::read_whole_file(opt.boot_elf, boot.elf)) return host_error("cannot read", opt.boot_elf);
        if (boot.boot2.empty()) boot.boot2 = opt.boot_elf;
    }

    MachineConfig cfg;
    cfg.region = is_pal(boot.vmode) ? ee::Region::Pal : ee::Region::Ntsc;
    cfg.stop_on_unimpl = opt.stop_on_unimpl;
    cfg.libc_fio_hook = false;
    cfg.stop_at_sif = true;
    Machine m(cfg);
    if (!m.load_elf(boot.elf, boot.boot2, &err)) return host_error(boot.boot2.c_str(), err);
    if (!opt.load_state.empty()) {
        std::vector<u8> st;
        if (!cli::read_whole_file(opt.load_state, st)) return host_error("cannot read state", opt.load_state);
        if (!m.load_state(st, &err)) return host_error(opt.load_state.c_str(), err);
    }
    if (!opt.quiet)
        std::fprintf(stderr, "ps2emu run: boot %s (%s, %s, %zu-byte ELF, entry %08x)\n", boot.boot2.c_str(),
                     boot.boot_id.empty() ? "?" : boot.boot_id.c_str(), cfg.region == ee::Region::Pal ? "PAL" : "NTSC",
                     boot.elf.size(), m.elf_entry());

    // --- run ------------------------------------------------------------------
    RunBudget budget;
    if (opt.cycles >= 0)
        budget.cycles = opt.cycles;
    else
        budget.frames = opt.frames >= 0 ? opt.frames : kDefaultFrames;
    const RunResult r = m.run(budget);
    std::fflush(g_log.sink());

    if (!opt.save_state.empty()) {
        std::vector<u8> st;
        if (!m.save_state(st, &err) || !cli::write_whole_file(opt.save_state, st.data(), st.size()))
            return host_error("cannot write state", opt.save_state + (err.empty() ? "" : ": " + err));
    }

    const u64 unimpl_syscalls = g_counters.total(Cat::syscall);
    const std::string first_sif = sif_boundary_text(r.first_sif_kind, r.first_sif);

    if (!opt.summary.empty()) {
        FILE* f = opt.summary == "-" ? stdout : std::fopen(opt.summary.c_str(), "w");
        if (!f) return host_error("cannot write summary", opt.summary);
        std::fprintf(f,
                     "image: %s\nboot: %s\nboot_id: %s\nregion: %s\nelf_sha256: %s\nstop: %s\nexit_code: %d\n"
                     "cycles: %" PRId64 "\nframes: %" PRIu64 "\ninstructions: %" PRIu64 "\npc: %08x\nidle_cycles: %" PRId64
                     "\nthreads_created: %u\nthread_switches: %" PRIu64 "\nfirst_sif: %s\nfirst_sif_pc: %08x\n"
                     "unimplemented_syscalls: %" PRIu64 "\nsio_bytes: %zu\nstate_hash: %016" PRIx64 "\n",
                     opt.image.empty() ? "-" : opt.image.c_str(), boot.boot2.c_str(),
                     boot.boot_id.empty() ? "?" : boot.boot_id.c_str(), cfg.region == ee::Region::Pal ? "pal" : "ntsc",
                     m.elf_sha256_hex().c_str(), stop_reason_name(r.reason), r.exit_code, r.cycles, r.frames,
                     m.core().s.instructions, m.core().s.pc, r.idle_cycles, m.kernel().threads_created(),
                     m.kernel().thread_switches(),
                     first_sif.c_str(), r.first_sif_pc, unimpl_syscalls, m.sio().captured().size(), m.state_hash());
        g_counters.print_ranked(f);
        if (f != stdout)
            std::fclose(f);
        else
            std::fflush(f);
    }

    if (!opt.quiet)
        std::fprintf(stderr, "ps2emu run: %s after %" PRId64 " cycles, %" PRIu64 " frames (idle %" PRId64
                             "); first_sif: %s at pc %08x; unimplemented syscalls: %" PRIu64 "\n",
                     stop_reason_name(r.reason), r.cycles, r.frames, r.idle_cycles, first_sif.c_str(), r.first_sif_pc,
                     unimpl_syscalls);

    switch (r.reason) {
        case StopReason::SifBoundary: return unimpl_syscalls == 0 ? kOk : kUnimpl;
        case StopReason::Unimpl: return kUnimpl;
        case StopReason::Fatal:
        case StopReason::Trampoline: return kFatal;
        case StopReason::BudgetCycles:
        case StopReason::BudgetFrames: return kBudget;
        case StopReason::None:
        case StopReason::GuestExit: break;
    }
    if (r.exit_code != 0) return kGuestExitNonZero;
    return kOk;
}
