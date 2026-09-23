// "EE elf: GS golden" (M4): every row of tests/golden/ENABLED names an own
// GS test program in tests/mips/bin (e.g. `ee_gs_clear.elf`). The program
// draws, waits for a vblank so the CRTC captures its frame, prints its
// .expected text and exits with code 0. The captured frame
// (Machine::last_frame) must have the CRC-32 stored in
// tests/golden/<stem>.crc (8 hex digits). On a mismatch or a missing .crc
// the frame is written to runs/golden/<stem>.png for inspection; a golden
// is committed only after its PNG has been looked at (tests/golden/README.md
// describes each one). `xfail` rows must not pass.
//
// The goldens are regression locks, not hardware truth: there are no
// hardware captures. Pixel-level truth comes from the rasterizer unit
// tests (hand-computed values, ps2tek rules).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <vector>

#include "common/counters.h"
#include "gs/gs_crtc.h"
#include "machine/machine.h"
#include "support/mips_bin.h"

using namespace ps2;
using ps2::test::EnabledRow;
using ps2::test::find_repo_file;
using ps2::test::parse_enabled_list;
using ps2::test::read_file_bytes;
using ps2::test::read_file_text;

namespace {

constexpr s64 kGoldenBudgetCycles = 400'000'000;

bool parse_crc(const std::string& text, u32& out) {
    char* end = nullptr;
    const unsigned long v = std::strtoul(text.c_str(), &end, 16);
    if (end == text.c_str()) return false;
    out = static_cast<u32>(v);
    return true;
}

void dump_png(const std::string& stem, const gs::Frame& f) {
    std::filesystem::path runs = find_repo_file("runs");
    if (runs.empty()) return;
    std::filesystem::path dir = runs / "golden";
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    std::vector<u8> png;
    if (!gs::encode_png(f, png)) return;
    const std::string path = (dir / (stem + ".png")).string();
    if (FILE* fp = std::fopen(path.c_str(), "wb")) {
        std::fwrite(png.data(), 1, png.size(), fp);
        std::fclose(fp);
        MESSAGE("wrote " << path);
    }
}

}  // namespace

TEST_CASE("EE elf: GS golden") {
    const auto list = find_repo_file("tests/golden/ENABLED");
    const auto bin = find_repo_file("tests/mips/bin");
    if (list.empty() || bin.empty()) {
        MESSAGE("tests/golden/ENABLED or tests/mips/bin not found; skipping");
        return;
    }
    std::string text;
    REQUIRE(read_file_text(list, text));
    const auto rows = parse_enabled_list(text);
    const std::filesystem::path golden_dir = list.parent_path();

    unsigned passed = 0, xfailed = 0;
    for (const EnabledRow& row : rows) {
        INFO("golden: " << row.name);
        std::string stem = row.name;
        if (stem.size() > 4 && stem.compare(stem.size() - 4, 4, ".elf") == 0) stem.erase(stem.size() - 4);

        std::vector<u8> bytes;
        REQUIRE_MESSAGE(read_file_bytes(bin / row.name, bytes), "missing " << (bin / row.name).string());
        std::string expected;
        REQUIRE_MESSAGE(read_file_text(bin / (stem + ".expected"), expected), "missing " << stem << ".expected");

        MachineConfig cfg;
        cfg.libc_fio_hook = false;
        Machine m(cfg);
        g_counters.clear();
        std::string err;
        REQUIRE_MESSAGE(m.load_elf(bytes, row.name, &err), err);
        RunBudget b;
        b.cycles = kGoldenBudgetCycles;
        const RunResult r = m.run(b);

        const gs::Frame& f = m.last_frame();
        const u32 crc = f.crc();
        std::string crc_text;
        u32 want = 0;
        const bool have_crc = read_file_text(golden_dir / (stem + ".crc"), crc_text) && parse_crc(crc_text, want);
        const bool ran = r.reason == StopReason::GuestExit && r.exit_code == 0 && m.sio().captured() == expected &&
                         !g_counters.any_unimpl();
        const bool ok = ran && have_crc && crc == want;
        if (!ok) dump_png(stem, f);
        char got[16];
        std::snprintf(got, sizeof got, "%08x", crc);

        if (row.xfail) {
            CHECK_MESSAGE(!ok, row.name << " passed but is listed xfail (" << row.xfail_reason
                                        << "); promote it in tests/golden/ENABLED");
            MESSAGE(row.name << ": xfail (" << row.xfail_reason << "), stop " << stop_reason_name(r.reason) << ", frame "
                             << f.width << "x" << f.height << " crc " << got);
            if (!ok) ++xfailed;
            continue;
        }
        if (g_counters.any_unimpl()) g_counters.print_ranked(stderr);
        REQUIRE_MESSAGE(r.reason == StopReason::GuestExit,
                        "stop " << stop_reason_name(r.reason) << " after " << r.cycles << " cycles; output:\n"
                                << m.sio().captured());
        CHECK(r.exit_code == 0);
        CHECK(m.sio().captured() == expected);
        CHECK_MESSAGE(!g_counters.any_unimpl(), "unimplemented counters fired (ranked table on stderr)");
        CHECK_MESSAGE(have_crc, "no tests/golden/" << stem << ".crc (frame crc " << got << ")");
        CHECK_MESSAGE(crc == want, stem << ": frame crc " << got << " (" << f.width << "x" << f.height << ")");
        if (ok) ++passed;
    }
    MESSAGE("GS golden: " << passed << " passed, " << xfailed << " xfail, of " << rows.size());
}
