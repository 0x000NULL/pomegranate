// ELF-level runs with the EE JIT on (M7, lane J): every EE ELF of
// tests/mips/bin/ENABLED and tests/autotests/ENABLED runs twice on an
// in-process Machine, once interpreted and once with EeCore::jit enabled,
// and the two runs must end identically: stop reason, exit code, cycles,
// captured output and the whole-machine state_hash (every counter, all
// memory). The JIT run must also meet the row's expectation exactly like
// "EE elf: own test programs" / "EE elf: ps2autotests" (pass, or not pass
// for xfail rows). Part of the `elf` ctest (filter "EE elf:*").
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <filesystem>
#include <string>
#include <vector>

#include "common/counters.h"
#include "common/input.h"
#include "machine/machine.h"
#include "support/mips_bin.h"

using namespace ps2;
using ps2::test::EnabledRow;
using ps2::test::find_repo_file;
using ps2::test::parse_enabled_list;
using ps2::test::read_file_bytes;
using ps2::test::read_file_text;

namespace {

constexpr s64 kBudgetCycles = 2'000'000'000;

struct Outcome {
    bool loaded = false;
    RunResult result;
    std::string captured;
    u64 hash = 0;
    u64 jit_blocks = 0;
    std::string err;
};

Outcome run(const std::filesystem::path& elf_path, bool fio_hook, const std::filesystem::path& input, bool jit) {
    Outcome out;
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
    cfg.jit = jit;
    Machine m(cfg);
    m.core().jit.enabled = jit;  // whether or not the Machine wires cfg.jit itself
    g_counters.clear();
    if (!m.load_elf(bytes, elf_path.filename().string(), &out.err)) return out;
    if (!input.empty()) m.set_input(&script);
    out.loaded = true;
    RunBudget b;
    b.cycles = kBudgetCycles;
    out.result = m.run(b);
    out.captured = m.sio().captured();
    out.hash = m.state_hash();
    out.jit_blocks = m.core().jit.blocks_run;
    return out;
}

/// Runs one row both ways; returns whether the JIT run passed.
bool check_row(const std::filesystem::path& elf, bool fio_hook, const std::filesystem::path& input,
               const std::string& expected, bool autotest, u64& jit_blocks) {
    const Outcome a = run(elf, fio_hook, input, false);
    const Outcome b = run(elf, fio_hook, input, true);
    REQUIRE_MESSAGE(a.loaded, a.err);
    REQUIRE_MESSAGE(b.loaded, b.err);
    CHECK(a.result.reason == b.result.reason);
    CHECK(a.result.exit_code == b.result.exit_code);
    CHECK(a.result.cycles == b.result.cycles);
    CHECK(a.captured == b.captured);
    CHECK_MESSAGE(a.hash == b.hash, "state_hash differs with the JIT");
    jit_blocks += b.jit_blocks;
    const std::string actual = autotest ? normalize_autotest_output(b.captured) : b.captured;
    return b.result.reason == StopReason::GuestExit && b.result.exit_code == 0 && actual == expected;
}

}  // namespace

TEST_CASE("EE elf: jit own programs match the interpreter") {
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
    u64 jit_blocks = 0;
    for (const EnabledRow& row : rows) {
        INFO("elf: " << row.name);
        std::string stem = row.name;
        if (stem.size() > 4 && stem.compare(stem.size() - 4, 4, ".elf") == 0) stem.erase(stem.size() - 4);
        std::string expected;
        REQUIRE(read_file_text(bin / (stem + ".expected"), expected));
        const bool ok = check_row(bin / row.name, false, row.input.empty() ? std::filesystem::path{} : bin / row.input,
                                  expected, false, jit_blocks);
        CHECK_MESSAGE(ok != row.xfail, row.name << (row.xfail ? " passed with the JIT but is xfail" : " fails with the JIT"));
    }
    MESSAGE("own programs with the JIT: " << rows.size() << " rows, " << jit_blocks << " JIT dispatches");
    CHECK(jit_blocks > 0);
}

TEST_CASE("EE elf: jit ps2autotests match the interpreter") {
    const auto list = find_repo_file("tests/autotests/ENABLED");
    const auto root = find_repo_file("third_party/ps2autotests/tests");
    if (list.empty() || root.empty()) {
        MESSAGE("tests/autotests/ENABLED or the ps2autotests submodule not found; skipping");
        return;
    }
    std::string text;
    REQUIRE(read_file_text(list, text));
    const auto rows = parse_enabled_list(text);
    REQUIRE(!rows.empty());
    unsigned passed = 0, xfailed = 0;
    u64 jit_blocks = 0;
    for (const EnabledRow& row : rows) {
        INFO("autotest: " << row.name);
        std::string expected_raw;
        REQUIRE(read_file_text(root / (row.name + ".expected"), expected_raw));
        const bool ok = check_row(root / (row.name + ".elf"), true, {}, normalize_autotest_output(expected_raw), true,
                                  jit_blocks);
        CHECK_MESSAGE(ok != row.xfail, row.name << (row.xfail ? " passed with the JIT but is xfail" : " fails with the JIT"));
        if (ok && !row.xfail) ++passed;
        if (!ok && row.xfail) ++xfailed;
    }
    MESSAGE("ps2autotests with the JIT: " << passed << " passed, " << xfailed << " xfail, of " << rows.size() << "; "
                                          << jit_blocks << " JIT dispatches");
    CHECK(jit_blocks > 0);
}
