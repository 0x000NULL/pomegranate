// `--gs soft|gpu|null` (also `--gs=X`) for run, regress and bench (M12,
// DECISIONS #111): which GS backend the machine uses. null is bench's
// diagnostic only (gs/gs_null.h).
#pragma once
#include <cstdio>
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

/// After constructing a Machine: false (and a message) if its GS backend
/// could not start.
inline bool gs_ok(const Machine& m) {
    if (m.gs_error().empty()) return true;
    std::fprintf(stderr, "ps2emu: --gs gpu: %s\n", m.gs_error().c_str());
    return false;
}

}  // namespace ps2::cli
