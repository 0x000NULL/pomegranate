// ELF-level runs on an in-process Machine:
//   "EE elf: own test programs"  every ELF in tests/mips/bin/ENABLED must
//                                reach the exit port with code 0, print
//                                exactly its .expected, and hit no
//                                unimplemented counter;
//   "EE elf: ps2autotests"       every row of tests/autotests/ENABLED runs
//                                with the libc fioWrite intercept and is
//                                compared against the hardware-recorded
//                                .expected (gentest.py normalization);
//                                `xfail` rows must NOT pass.
// These are the slow tests; ctest runs them as the `elf` test, apart from
// `unit`.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cinttypes>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

#include "common/counters.h"
#include "common/input.h"
#include "common/log.h"
#include "machine/machine.h"
#include "support/mips_bin.h"

using namespace ps2;
using ps2::test::EnabledRow;
using ps2::test::find_repo_file;
using ps2::test::parse_enabled_list;
using ps2::test::read_file_bytes;
using ps2::test::read_file_text;

namespace {

/// intc_order waits 72 vblanks (~354 M cycles); the idle EE makes that
/// cheap in host time, so the budget is generous.
constexpr s64 kBudgetCycles = 2'000'000'000;

/// Prints the first differing line of two texts (doctest MESSAGE).
std::string first_diff(const std::string& expected, const std::string& actual) {
    size_t ep = 0, ap = 0, line = 1;
    while (ep < expected.size() || ap < actual.size()) {
        size_t ee = expected.find('\n', ep);
        size_t ae = actual.find('\n', ap);
        std::string el = expected.substr(ep, ee == std::string::npos ? std::string::npos : ee - ep);
        std::string al = actual.substr(ap, ae == std::string::npos ? std::string::npos : ae - ap);
        const bool e_has = ep < expected.size(), a_has = ap < actual.size();
        if (!e_has || !a_has || el != al) {
            return "line " + std::to_string(line) + ":\n-" + (e_has ? el : "<end of expected>") + "\n+" +
                   (a_has ? al : "<end of actual>");
        }
        ep = ee == std::string::npos ? expected.size() : ee + 1;
        ap = ae == std::string::npos ? actual.size() : ae + 1;
        ++line;
    }
    return "(identical)";
}

struct ElfRun {
    bool loaded = false;
    RunResult result;
    std::string captured;
    bool any_unimpl = false;
    std::string err;
};

ElfRun run_elf(const std::filesystem::path& elf_path, bool fio_hook, const std::filesystem::path& input = {}) {
    ElfRun out;
    std::vector<u8> bytes;
    if (!read_file_bytes(elf_path, bytes)) {
        out.err = "cannot read " + elf_path.string();
        return out;
    }
    input::InputScript script;
    if (!input.empty()) {
        std::string text;
        if (!read_file_text(input, text) || !script.parse(text, &out.err)) {
            if (out.err.empty()) out.err = "cannot read " + input.string();
            return out;
        }
    }
    MachineConfig cfg;
    cfg.libc_fio_hook = fio_hook;
    Machine m(cfg);
    g_counters.clear();
    if (!m.load_elf(bytes, elf_path.filename().string(), &out.err)) return out;
    if (!input.empty()) m.set_input(&script);
    out.loaded = true;
    RunBudget b;
    b.cycles = kBudgetCycles;
    out.result = m.run(b);
    out.captured = m.sio().captured();
    out.any_unimpl = g_counters.any_unimpl();
    if (out.any_unimpl) g_counters.print_ranked(stderr);
    return out;
}

}  // namespace

TEST_CASE("EE elf: own test programs") {
    const auto list = find_repo_file("tests/mips/bin/ENABLED");
    if (list.empty()) {
        MESSAGE("tests/mips/bin/ENABLED not found; skipping");
        return;
    }
    std::string text;
    REQUIRE(read_file_text(list, text));
    const auto rows = parse_enabled_list(text);
    REQUIRE(!rows.empty());
    const std::filesystem::path bin = list.parent_path();

    for (const EnabledRow& row : rows) {
        INFO("elf: " << row.name);
        const std::filesystem::path elf_path = bin / row.name;
        std::string stem = row.name;
        if (stem.size() > 4 && stem.compare(stem.size() - 4, 4, ".elf") == 0) stem.erase(stem.size() - 4);
        const std::filesystem::path exp_path = bin / (stem + ".expected");
        std::string expected;
        REQUIRE_MESSAGE(read_file_text(exp_path, expected), "missing " << exp_path.string());

        ElfRun r = run_elf(elf_path, /*fio_hook=*/false, row.input.empty() ? std::filesystem::path{} : bin / row.input);
        REQUIRE_MESSAGE(r.loaded, r.err);
        if (row.xfail) {
            // M5: own programs may be listed xfail until their feature lands.
            const bool ok = r.result.reason == StopReason::GuestExit && r.result.exit_code == 0 &&
                            r.captured == expected && !r.any_unimpl;
            CHECK_MESSAGE(!ok, row.name << " passed but is listed xfail (" << row.xfail_reason
                                        << "); promote it in tests/mips/bin/ENABLED");
            MESSAGE(row.name << ": xfail (" << row.xfail_reason << ") -> " << stop_reason_name(r.result.reason));
            continue;
        }
        REQUIRE_MESSAGE(r.result.reason == StopReason::GuestExit,
                        "stop " << stop_reason_name(r.result.reason) << " after " << r.result.cycles
                                << " cycles; output so far:\n"
                                << r.captured);
        CHECK(r.result.exit_code == 0);
        CHECK_MESSAGE(r.captured == expected, first_diff(expected, r.captured));
        CHECK_MESSAGE(!r.any_unimpl, "unimplemented counters fired (ranked table on stderr)");
        MESSAGE(row.name << ": " << stop_reason_name(r.result.reason) << " code " << r.result.exit_code << ", "
                         << r.result.cycles << " cycles");
    }
}

TEST_CASE("EE elf: ps2autotests") {
    const auto list = find_repo_file("tests/autotests/ENABLED");
    if (list.empty()) {
        MESSAGE("tests/autotests/ENABLED not found; skipping");
        return;
    }
    const auto root = find_repo_file("third_party/ps2autotests/tests");
    if (root.empty()) {
        MESSAGE("third_party/ps2autotests submodule not checked out; skipping");
        return;
    }
    std::string text;
    REQUIRE(read_file_text(list, text));
    const auto rows = parse_enabled_list(text);
    REQUIRE(!rows.empty());

    unsigned passed = 0, xfailed = 0;
    for (const EnabledRow& row : rows) {
        INFO("autotest: " << row.name);
        const std::filesystem::path elf_path = root / (row.name + ".elf");
        const std::filesystem::path exp_path = root / (row.name + ".expected");
        std::string expected_raw;
        REQUIRE_MESSAGE(read_file_text(exp_path, expected_raw), "missing " << exp_path.string());
        const std::string expected = normalize_autotest_output(expected_raw);

        ElfRun r = run_elf(elf_path, /*fio_hook=*/true);
        REQUIRE_MESSAGE(r.loaded, r.err);
        const std::string actual = normalize_autotest_output(r.captured);
        const bool ok = r.result.reason == StopReason::GuestExit && r.result.exit_code == 0 && actual == expected;

        if (row.xfail) {
            // A silent pass must be noticed: the row would then be promoted.
            CHECK_MESSAGE(!ok, row.name << " passed but is listed xfail (" << row.xfail_reason
                                        << "); promote it in tests/autotests/ENABLED");
            MESSAGE(row.name << ": xfail (" << row.xfail_reason << ") -> " << stop_reason_name(r.result.reason)
                             << " after " << r.result.cycles << " cycles");
            if (!ok) ++xfailed;
        } else {
            REQUIRE_MESSAGE(r.result.reason == StopReason::GuestExit,
                            "stop " << stop_reason_name(r.result.reason) << " after " << r.result.cycles
                                    << " cycles; output so far:\n"
                                    << actual);
            CHECK(r.result.exit_code == 0);
            CHECK_MESSAGE(actual == expected, first_diff(expected, actual));
            if (ok) ++passed;
            MESSAGE(row.name << ": " << (ok ? "pass" : "FAIL") << ", " << r.result.cycles << " cycles");
        }
    }
    MESSAGE("ps2autotests: " << passed << " passed, " << xfailed << " xfail, of " << rows.size());
}
