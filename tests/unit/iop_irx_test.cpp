// IRX-level runs on an in-process Machine (M3), the IOP twin of
// ee_elf_test.cpp:
//   "IOP irx: own test programs"  every IRX in tests/mips/bin/ENABLED_IOP must
//                                 end with GuestExit code 0 (the HLE kernel's
//                                 harness stop, iop_hle.h load_irx), print
//                                 exactly its .expected on the IOP stdout,
//                                 and hit no unimplemented counter;
//   "IOP irx: ps2autotests"       every row of tests/autotests/ENABLED_IOP is
//                                 compared against the hardware-recorded
//                                 .expected (gentest.py normalization).
// In both lists `xfail <reason>` rows must NOT pass. ctest runs these with
// the ELF-level tests (`elf`).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

#include "common/counters.h"
#include "machine/machine.h"
#include "support/mips_bin.h"

using namespace ps2;
using ps2::test::EnabledRow;
using ps2::test::find_repo_file;
using ps2::test::parse_enabled_list;
using ps2::test::read_file_bytes;
using ps2::test::read_file_text;

namespace {

/// IOP tests are short; the budget only bounds a hang.
constexpr s64 kIrxBudgetCycles = 1'000'000'000;

struct IrxRun {
    bool loaded = false;
    RunResult result;
    std::string captured;
    bool any_unimpl = false;
    std::string err;
};

IrxRun run_irx(const std::filesystem::path& path) {
    IrxRun out;
    std::vector<u8> bytes;
    if (!read_file_bytes(path, bytes)) {
        out.err = "cannot read " + path.string();
        return out;
    }
    MachineConfig cfg;
    cfg.libc_fio_hook = false;
    Machine m(cfg);
    g_counters.clear();
    if (!m.load_irx(bytes, path.filename().string(), &out.err)) return out;
    out.loaded = true;
    RunBudget b;
    b.cycles = kIrxBudgetCycles;
    out.result = m.run(b);
    out.captured = m.iop_hle().stdout_captured();
    out.any_unimpl = g_counters.any_unimpl();
    if (out.any_unimpl) g_counters.print_ranked(stderr);
    return out;
}

bool passes(const IrxRun& r, const std::string& expected, bool autotest) {
    if (!r.loaded || r.result.reason != StopReason::GuestExit || r.result.exit_code != 0) return false;
    if (autotest) return normalize_autotest_output(r.captured) == expected;
    return r.captured == expected && !r.any_unimpl;
}

void run_list(const char* list_rel, const std::filesystem::path& root_override, bool autotest) {
    const auto list = find_repo_file(list_rel);
    if (list.empty()) {
        MESSAGE(list_rel << " not found; skipping");
        return;
    }
    const std::filesystem::path root = root_override.empty() ? list.parent_path() : root_override;
    std::string text;
    REQUIRE(read_file_text(list, text));
    const auto rows = parse_enabled_list(text);
    REQUIRE(!rows.empty());

    unsigned passed = 0, xfailed = 0;
    for (const EnabledRow& row : rows) {
        INFO("irx: " << row.name);
        std::string stem = row.name;
        if (stem.size() > 4 && stem.compare(stem.size() - 4, 4, ".irx") == 0) stem.erase(stem.size() - 4);
        const std::filesystem::path irx_path = root / (stem + ".irx");
        const std::filesystem::path exp_path = root / (stem + ".expected");
        std::string expected;
        REQUIRE_MESSAGE(read_file_text(exp_path, expected), "missing " << exp_path.string());
        if (autotest) expected = normalize_autotest_output(expected);

        const IrxRun r = run_irx(irx_path);
        const bool ok = passes(r, expected, autotest);
        if (row.xfail) {
            CHECK_MESSAGE(!ok, row.name << " passed but is listed xfail (" << row.xfail_reason << "); promote it in "
                                        << list_rel);
            MESSAGE(row.name << ": xfail (" << row.xfail_reason << ") -> "
                             << (r.loaded ? stop_reason_name(r.result.reason) : r.err.c_str()));
            if (!ok) ++xfailed;
            continue;
        }
        REQUIRE_MESSAGE(r.loaded, r.err);
        REQUIRE_MESSAGE(r.result.reason == StopReason::GuestExit,
                        "stop " << stop_reason_name(r.result.reason) << " after " << r.result.cycles
                                << " cycles; output so far:\n"
                                << r.captured);
        CHECK(r.result.exit_code == 0);
        const std::string actual = autotest ? normalize_autotest_output(r.captured) : r.captured;
        CHECK_MESSAGE(actual == expected, "expected:\n" << expected << "\nactual:\n" << actual);
        if (!autotest) CHECK_MESSAGE(!r.any_unimpl, "unimplemented counters fired (ranked table on stderr)");
        if (ok) ++passed;
        MESSAGE(row.name << ": " << (ok ? "pass" : "FAIL") << ", " << r.result.cycles << " cycles");
    }
    MESSAGE(list_rel << ": " << passed << " passed, " << xfailed << " xfail, of " << rows.size());
}

}  // namespace

TEST_CASE("IOP irx: own test programs") { run_list("tests/mips/bin/ENABLED_IOP", {}, /*autotest=*/false); }

TEST_CASE("IOP irx: ps2autotests") {
    const auto root = find_repo_file("third_party/ps2autotests/tests");
    if (root.empty()) {
        MESSAGE("third_party/ps2autotests submodule not checked out; skipping");
        return;
    }
    run_list("tests/autotests/ENABLED_IOP", root, /*autotest=*/true);
}
