// `ps2emu elf <file.elf>`: run a bare ELF on the HLE kernel, no disc.
//
//   ps2emu elf <file.elf> [--frames N | --cycles N] [--trace ch,..]
//                         [--save-state F] [--load-state F] [--stop-on-unimpl]
//                         [--expect F] [--summary F|-] [--pal] [--quiet]
//                         [--no-fio-hook] [--input F]
//
// Exit codes: 0 ok; 1 guest exit code != 0; 2 usage; 3 fatal exception;
// 4 budget exhausted; 5 --expect mismatch; 6 stopped on an unimplemented
// counter (--stop-on-unimpl); 7 host error (unreadable file, bad ELF,
// state file problems).
//
// --expect compares the SIO capture with the file byte for byte, except
// that a ps2autotests-style expected file (contains "-- TEST BEGIN") has
// both sides normalized like the upstream gentest.py (CRLF -> LF, text
// from "-- TEST BEGIN" through the "-- TEST END" line).
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#include "cli_util.h"
#include "commands.h"
#include "common/counters.h"
#include "common/log.h"
#include "gs_output.h"
#include "common/input.h"
#include "machine/machine.h"
#include "machine/triage.h"

using namespace ps2;

namespace {

/// Default cycle budget when neither --frames nor --cycles is given.
constexpr s64 kDefaultCycles = 50'000'000;

enum ExitCode : int {
    kOk = 0,
    kGuestExitNonZero = 1,
    kUsage = 2,
    kFatal = 3,
    kBudget = 4,
    kExpectMismatch = 5,
    kUnimpl = 6,
    kHostError = 7,
};

struct Options {
    std::string elf;
    s64 frames = -1;
    s64 cycles = -1;
    std::string trace;
    std::string save_state;
    std::string load_state;
    bool stop_on_unimpl = false;
    std::string expect;
    std::string summary;
    bool pal = false;
    bool quiet = false;
    bool fio_hook = true;
    std::string dump_frames;
    s64 dump_every = 1;
    std::string input;
};

int usage() {
    std::fputs(
        "usage: ps2emu elf <file.elf> [--frames N | --cycles N] [--trace ch,..] [--save-state F]\n"
        "                  [--load-state F] [--stop-on-unimpl] [--expect F] [--summary F|-] [--pal]\n"
        "                  [--quiet] [--no-fio-hook] [--dump-frames DIR [--dump-every N]] [--input F]\n",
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

/// Prints the first differing line of two texts as `-expected` / `+actual`.
void print_first_diff(const std::string& expected, const std::string& actual) {
    size_t ep = 0, ap = 0;
    size_t line = 1;
    while (ep < expected.size() || ap < actual.size()) {
        size_t ee = expected.find('\n', ep);
        size_t ae = actual.find('\n', ap);
        std::string el = expected.substr(ep, ee == std::string::npos ? std::string::npos : ee - ep);
        std::string al = actual.substr(ap, ae == std::string::npos ? std::string::npos : ae - ap);
        const bool e_has = ep < expected.size();
        const bool a_has = ap < actual.size();
        if (!e_has || !a_has || el != al) {
            std::fprintf(stderr, "line %zu:\n-%s\n+%s\n", line, e_has ? el.c_str() : "<end of expected>",
                         a_has ? al.c_str() : "<end of actual>");
            return;
        }
        ep = ee == std::string::npos ? expected.size() : ee + 1;
        ap = ae == std::string::npos ? actual.size() : ae + 1;
        ++line;
    }
}

}  // namespace

int cmd_elf(int argc, char** argv) {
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
        } else if (a == "--expect" && i + 1 < argc) {
            opt.expect = argv[++i];
        } else if (a == "--summary" && i + 1 < argc) {
            opt.summary = argv[++i];
        } else if (a == "--pal") {
            opt.pal = true;
        } else if (a == "--quiet") {
            opt.quiet = true;
        } else if (a == "--no-fio-hook") {
            opt.fio_hook = false;
        } else if (a == "--input" && i + 1 < argc) {
            opt.input = argv[++i];
        } else if (a == "--dump-frames" && i + 1 < argc) {
            opt.dump_frames = argv[++i];
        } else if (a == "--dump-every" && i + 1 < argc) {
            if (!parse_s64(argv[++i], opt.dump_every) || opt.dump_every == 0) return usage();
        } else if (!a.empty() && a[0] == '-') {
            return usage();
        } else if (opt.elf.empty()) {
            opt.elf = a;
        } else {
            return usage();
        }
    }
    if (opt.elf.empty()) return usage();
    if (opt.frames >= 0 && opt.cycles >= 0) return usage();

    if (!opt.trace.empty() && !g_log.parse_trace_list(opt.trace)) return usage();
    if (!opt.quiet) g_log.enable(LogCh::ee_stdout);

    std::vector<u8> bytes;
    if (!cli::read_whole_file(opt.elf, bytes)) {
        std::fprintf(stderr, "ps2emu elf: cannot read %s\n", opt.elf.c_str());
        return kHostError;
    }

    input::InputScript script;
    if (!opt.input.empty()) {
        std::vector<u8> text;
        std::string perr;
        if (!cli::read_whole_file(opt.input, text) ||
            !script.parse(std::string_view(reinterpret_cast<const char*>(text.data()), text.size()), &perr)) {
            std::fprintf(stderr, "ps2emu elf: %s: %s\n", opt.input.c_str(), perr.empty() ? "unreadable" : perr.c_str());
            return kHostError;
        }
    }

    MachineConfig cfg;
    cfg.region = opt.pal ? ee::Region::Pal : ee::Region::Ntsc;
    cfg.stop_on_unimpl = opt.stop_on_unimpl;
    cfg.libc_fio_hook = opt.fio_hook;
    Machine m(cfg);
    std::string err;
    if (!m.load_elf(bytes, opt.elf, &err)) {
        std::fprintf(stderr, "ps2emu elf: %s: %s\n", opt.elf.c_str(), err.c_str());
        return kHostError;
    }
    if (!opt.input.empty()) m.set_input(&script);
    if (!opt.load_state.empty()) {
        std::vector<u8> st;
        if (!cli::read_whole_file(opt.load_state, st)) {
            std::fprintf(stderr, "ps2emu elf: cannot read state %s\n", opt.load_state.c_str());
            return kHostError;
        }
        if (!m.load_state(st, &err)) {
            std::fprintf(stderr, "ps2emu elf: %s: %s\n", opt.load_state.c_str(), err.c_str());
            return kHostError;
        }
    }

    cli::FrameDumper dumper;
    if (!opt.dump_frames.empty()) {
        std::error_code ec;
        std::filesystem::create_directories(opt.dump_frames, ec);
        dumper.dir = opt.dump_frames;
        dumper.every = static_cast<unsigned long long>(opt.dump_every);
        m.set_frame_sink(&dumper, &cli::FrameDumper::sink);
    }

    RunBudget budget;
    if (opt.frames >= 0)
        budget.frames = opt.frames;
    else
        budget.cycles = opt.cycles >= 0 ? opt.cycles : kDefaultCycles;
    const RunResult r = m.run(budget);
    std::fflush(g_log.sink());

    if (!opt.save_state.empty()) {
        std::vector<u8> st;
        if (!m.save_state(st, &err) || !cli::write_whole_file(opt.save_state, st.data(), st.size())) {
            std::fprintf(stderr, "ps2emu elf: cannot write state %s: %s\n", opt.save_state.c_str(), err.c_str());
            return kHostError;
        }
    }

    if (!opt.summary.empty()) {
        FILE* f = opt.summary == "-" ? stdout : std::fopen(opt.summary.c_str(), "w");
        if (!f) {
            std::fprintf(stderr, "ps2emu elf: cannot write summary %s\n", opt.summary.c_str());
            return kHostError;
        }
        std::fprintf(f, "elf: %s\nsha256: %s\nstop: %s\nexit_code: %d\ncycles: %" PRId64 "\nframes: %" PRIu64
                        "\ninstructions: %" PRIu64 "\nsio_bytes: %zu\nfio_hook: %08x\nstate_hash: %016" PRIx64 "\n",
                     opt.elf.c_str(), m.elf_sha256_hex().c_str(), stop_reason_name(r.reason), r.exit_code, r.cycles,
                     r.frames, m.core().s.instructions, m.sio().captured().size(), m.fio_hook_pc(), m.state_hash());
        cli::print_gs_summary(f, m, dumper);
        g_counters.print_ranked(f);
        print_triage(f, m);  // M8 hang triage (machine/triage.h), ends with the "triage:" verdict
        if (f != stdout) std::fclose(f);
        else std::fflush(f);
    }

    bool expect_ok = true;
    if (!opt.expect.empty()) {
        std::vector<u8> eb;
        if (!cli::read_whole_file(opt.expect, eb)) {
            std::fprintf(stderr, "ps2emu elf: cannot read %s\n", opt.expect.c_str());
            return kHostError;
        }
        std::string expected(eb.begin(), eb.end());
        std::string actual = m.sio().captured();
        if (looks_like_autotest_output(expected)) {
            expected = normalize_autotest_output(expected);
            actual = normalize_autotest_output(actual);
        }
        expect_ok = expected == actual;
        if (!expect_ok) {
            std::fprintf(stderr, "ps2emu elf: output mismatch against %s (expected %zu bytes, actual %zu bytes)\n",
                         opt.expect.c_str(), expected.size(), actual.size());
            print_first_diff(expected, actual);
        }
    }

    if (!opt.quiet)
        std::fprintf(stderr, "ps2emu elf: %s (exit code %d) after %" PRId64 " cycles, %" PRIu64 " frames%s\n",
                     stop_reason_name(r.reason), r.exit_code, r.cycles, r.frames,
                     opt.expect.empty() ? "" : (expect_ok ? ", output matches" : ", OUTPUT MISMATCH"));

    switch (r.reason) {
        case StopReason::Fatal:
        case StopReason::Trampoline: return kFatal;
        case StopReason::Unimpl: return kUnimpl;
        case StopReason::BudgetCycles:
        case StopReason::BudgetFrames: return kBudget;
        case StopReason::None:
        case StopReason::GuestExit: break;
    }
    if (!expect_ok) return kExpectMismatch;
    if (r.exit_code != 0) return kGuestExitNonZero;
    return kOk;
}
