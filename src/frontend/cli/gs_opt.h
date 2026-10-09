// `--gs soft|gpu|null` (also `--gs=X`) for run, regress and bench (M12,
// DECISIONS #111): which GS backend the machine uses. null is bench's
// diagnostic only (gs/gs_null.h). `--gs-verify[=N]` (M12 G4, #137): with
// `--gs gpu`, the software GS runs beside it and the whole GS state is
// compared every N frames, every captured frame pixel for pixel
// (gs/gs_verify.h).
#pragma once
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "machine/machine.h"

namespace ps2::cli {

/// If argv[i] is --gs: parses its value into `out`, leaves i on the last
/// word used and returns 1, or returns -1 for a missing, unknown or (without
/// allow_null) null value. 0 when argv[i] is another flag.
inline int gs_flag(int argc, char** argv, int& i, bool allow_null, MachineConfig::GsKind& out) {
    const std::string a = argv[i];
    std::string v;
    if (a == "--gs") {
        if (i + 1 >= argc) return -1;
        v = argv[++i];
    } else if (a.rfind("--gs=", 0) == 0) {
        v = a.substr(5);
    } else {
        return 0;
    }
    if (v == "soft")
        out = MachineConfig::GsKind::Soft;
    else if (v == "gpu")
        out = MachineConfig::GsKind::Gpu;
    else if (v == "null" && allow_null)
        out = MachineConfig::GsKind::Null;
    else
        return -1;
    return 1;
}

/// If `a` is --gs-verify or --gs-verify=N (N >= 1): sets `every` and
/// returns 1; -1 for a bad N; 0 for another flag.
inline int gs_verify_flag(const std::string& a, u64& every) {
    if (a == "--gs-verify") {
        every = 1;
        return 1;
    }
    if (a.rfind("--gs-verify=", 0) != 0) return 0;
    char* end = nullptr;
    const unsigned long long n = std::strtoull(a.c_str() + 12, &end, 10);
    if (!end || *end != '\0' || end == a.c_str() + 12 || n == 0) return -1;
    every = n;
    return 1;
}

/// --gs-verify checks the GPU GS: false (and a message) without --gs gpu.
inline bool gs_verify_usage_ok(const MachineConfig& c) {
    if (c.gs_verify == 0 || c.gs == MachineConfig::GsKind::Gpu) return true;
    std::fputs("ps2emu: --gs-verify needs --gs gpu\n", stderr);
    return false;
}

/// --gs-verify's counts over one or more machines (regress reboots).
struct VerifyTally {
    u64 checks = 0, frames = 0, mismatches = 0;
    std::string first;
    void add(Machine& m) {
        gs::VerifyGs* v = m.gs_verify();
        if (!v) return;
        checks += v->checks();
        frames += v->frames_compared();
        mismatches += v->mismatches();
        if (first.empty()) first = v->first();
    }
    /// "gs_verify: ..." (prefix before it); false when anything mismatched.
    bool print(FILE* f, const char* prefix) const {
        std::fprintf(f,
                     "%sgs_verify: %" PRIu64 " state checks, %" PRIu64 " frames compared, %" PRIu64
                     " mismatches%s%s\n",
                     prefix, checks, frames, mismatches, mismatches ? "; first: " : "", first.c_str());
        return mismatches == 0;
    }
};

/// After constructing a Machine: false (and a message) if its GS backend
/// could not start.
inline bool gs_ok(const Machine& m) {
    if (m.gs_error().empty()) return true;
    std::fprintf(stderr, "ps2emu: --gs gpu: %s\n", m.gs_error().c_str());
    return false;
}

}  // namespace ps2::cli
