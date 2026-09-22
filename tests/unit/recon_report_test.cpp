#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <algorithm>
#include <cstdio>
#include <string>
#include <vector>

#include "common/recon_report.h"

using namespace ps2;

namespace {

/// Renders `report` via write_json() into an in-memory temp file and
/// returns the resulting text. tmpfile() (not fmemopen/tmpnam) so this
/// works identically under the strict -std=c++20 the check/release presets
/// build with, without relying on POSIX-only stdio extensions.
std::string render_json(const ReconReport& report) {
    FILE* f = std::tmpfile();
    if (!f) return {};
    write_json(report, f);
    std::fflush(f);
    std::rewind(f);
    std::string content;
    char chunk[256];
    size_t n = 0;
    while ((n = std::fread(chunk, 1, sizeof(chunk), f)) > 0) content.append(chunk, n);
    std::fclose(f);
    return content;
}

}  // namespace

TEST_CASE("compute_score: baseline is 100, fmv_at_boot is none") {
    ReconReport r;
    CHECK(compute_score(r) == 100);
    CHECK(r.score == 100);
    CHECK(r.fmv_at_boot == "none");
}

TEST_CASE("compute_score: PAL in vmode or region costs -30, case-insensitively") {
    ReconReport r1;
    r1.vmode = "PAL";
    CHECK(compute_score(r1) == 70);

    ReconReport r2;
    r2.region = "Pal";
    CHECK(compute_score(r2) == 70);

    ReconReport r3;
    r3.vmode = "NTSC";
    CHECK(compute_score(r3) == 100);
}

TEST_CASE("compute_score: disc IRX modules beyond 3 cost -3 each, capped at -30") {
    ReconReport r1;
    r1.disc_irx = {"a", "b", "c"};  // exactly 3: no penalty
    CHECK(compute_score(r1) == 100);

    ReconReport r2;
    r2.disc_irx = std::vector<std::string>(7, "x");  // 4 over -> -12
    CHECK(compute_score(r2) == 88);

    ReconReport r3;
    r3.disc_irx = std::vector<std::string>(20, "x");  // 17 over -> min(51, 30) = -30
    CHECK(compute_score(r3) == 70);
}

TEST_CASE("compute_score: fmv_at_boot none/possible/likely and their score penalties") {
    ReconReport r_none;
    CHECK(compute_score(r_none) == 100);
    CHECK(r_none.fmv_at_boot == "none");

    ReconReport r_possible;
    r_possible.video_files = {"MOVIES/INTRO.PSS"};
    CHECK(compute_score(r_possible) == 90);
    CHECK(r_possible.fmv_at_boot == "possible");

    ReconReport r_likely;
    r_likely.video_files = {"MOVIES/INTRO.PSS"};
    r_likely.strings.strings.push_back(StringHit{"movies/intro.pss", 3});  // case-insensitive basename match
    CHECK(compute_score(r_likely) == 75);
    CHECK(r_likely.fmv_at_boot == "likely");
}

TEST_CASE("compute_score: VU estimated_bytes thresholds") {
    ReconReport r1;
    r1.vu.estimated_bytes = 16384;
    CHECK(compute_score(r1) == 100);
    ReconReport r2;
    r2.vu.estimated_bytes = 16385;
    CHECK(compute_score(r2) == 90);
    ReconReport r3;
    r3.vu.estimated_bytes = 65536;
    CHECK(compute_score(r3) == 90);
    ReconReport r4;
    r4.vu.estimated_bytes = 65537;
    CHECK(compute_score(r4) == 80);
}

TEST_CASE("compute_score: elf_size beyond 4 MiB costs -10") {
    ReconReport r1;
    r1.elf_size = 4u * 1024u * 1024u;
    CHECK(compute_score(r1) == 100);
    ReconReport r2;
    r2.elf_size = 4u * 1024u * 1024u + 1u;
    CHECK(compute_score(r2) == 90);
}

TEST_CASE("compute_score: raw_size beyond 4.4e9 costs -10") {
    ReconReport r1;
    r1.raw_size = 4400000000ull;
    CHECK(compute_score(r1) == 100);
    ReconReport r2;
    r2.raw_size = 4400000001ull;
    CHECK(compute_score(r2) == 90);
}

TEST_CASE("compute_score: distinct syscalls beyond 30 cost -1 each") {
    ReconReport r;
    r.syscalls.distinct = 30;
    CHECK(compute_score(r) == 100);
    r.syscalls.distinct = 35;
    CHECK(compute_score(r) == 95);
}

TEST_CASE("compute_score: penalties from every category stack") {
    ReconReport r;
    r.vmode = "PAL";                                 // -30
    r.disc_irx = std::vector<std::string>(5, "x");    // 2 over -> -6
    r.video_files = {"a.PSS"};                        // possible, no matching string -> -10
    r.vu.estimated_bytes = 20000;                     // -10
    r.elf_size = 5u * 1024u * 1024u;                  // -10
    r.raw_size = 5000000000ull;                       // -10
    r.syscalls.distinct = 33;                         // -3

    const int expected = 100 - 30 - 6 - 10 - 10 - 10 - 10 - 3;
    CHECK(compute_score(r) == expected);
    CHECK(r.score == expected);
    CHECK(r.fmv_at_boot == "possible");
}

TEST_CASE("write_json escapes quotes, backslashes and control characters") {
    ReconReport r;
    r.file_name = "game \"quote\" \\slash\\.iso";
    r.format = "iso";
    r.notes = {"line1\nline2\ttabbed"};

    const std::string content = render_json(r);
    REQUIRE_FALSE(content.empty());

    CHECK(content.find("\\\"quote\\\"") != std::string::npos);
    CHECK(content.find("\\\\slash\\\\") != std::string::npos);
    CHECK(content.find("\\n") != std::string::npos);
    CHECK(content.find("\\t") != std::string::npos);

    CHECK(content.front() == '{');
    CHECK(content.back() == '}');
    CHECK(std::count(content.begin(), content.end(), '{') == std::count(content.begin(), content.end(), '}'));
    CHECK(std::count(content.begin(), content.end(), '[') == std::count(content.begin(), content.end(), ']'));
}

TEST_CASE("write_json round-trips numeric and boolean fields losslessly enough to find them") {
    ReconReport r;
    r.elf_entry = 0x00100008u;
    r.score = -5;
    r.mpeg.starts_with_pack_header = true;
    r.vu.has_vu_sections = false;

    const std::string content = render_json(r);
    CHECK(content.find("\"elf_entry\":1048584") != std::string::npos);  // 0x00100008 == 1048584
    CHECK(content.find("\"score\":-5") != std::string::npos);
    CHECK(content.find("\"starts_with_pack_header\":true") != std::string::npos);
    CHECK(content.find("\"has_vu_sections\":false") != std::string::npos);
}

TEST_CASE("manifest_row and manifest_header agree on column count") {
    ReconReport r;
    r.file_name = "Game.iso";
    r.boot_id = "SLUS_123.45";
    r.format = "iso";
    r.media = "CD";
    r.raw_size = 700ull * 1024ull * 1024ull;
    r.disc_irx = {"a.irx", "b.irx"};
    r.video_files = {"a.pss"};
    r.score = 87;
    r.sha256_hex = "deadbeef";

    const std::string row = manifest_row(r);
    const std::string header = manifest_header();

    auto count_pipes = [](const std::string& s) { return static_cast<size_t>(std::count(s.begin(), s.end(), '|')); };
    const size_t first_line_len = header.find('\n');
    REQUIRE(first_line_len != std::string::npos);
    const size_t header_pipes = count_pipes(header.substr(0, first_line_len));

    CHECK(header_pipes == 10);  // 9 columns
    CHECK(count_pipes(row) == header_pipes);
    CHECK(row.find("Game.iso") != std::string::npos);
    CHECK(row.find("SLUS_123.45") != std::string::npos);
    CHECK(row.find("87") != std::string::npos);
    CHECK(row.find("deadbeef") != std::string::npos);
}
