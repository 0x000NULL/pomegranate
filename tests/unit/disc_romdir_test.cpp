#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <vector>

#include "disc/romdir.h"
#include "support/iso_builder.h"

using namespace ps2;
using namespace ps2::disc;
using namespace ps2::disc::testsupport;

TEST_CASE("parse_romdir reads the hand-made RESET/ROMDIR/EXTINFO/CDVDMAN table") {
    std::vector<u8> image = build_test_romdir_image();
    std::vector<RomDirEntry> entries;
    std::string err;
    REQUIRE(parse_romdir(image, entries, &err));
    REQUIRE(entries.size() == 4);

    CHECK(entries[0].name == "RESET");
    CHECK(entries[0].size == 0);
    CHECK(entries[0].extinfo_size == 0);
    CHECK(entries[0].offset == 0);

    CHECK(entries[1].name == "ROMDIR");
    CHECK(entries[1].size == 80);
    CHECK(entries[1].offset == 0);  // RESET contributed 0 bytes, so ROMDIR starts at 0 too

    CHECK(entries[2].name == "EXTINFO");
    CHECK(entries[2].size == 16);
    CHECK(entries[2].offset == 80);  // round_up16(80) == 80

    CHECK(entries[3].name == "CDVDMAN");
    CHECK(entries[3].size == 32);
    CHECK(entries[3].extinfo_size == 4);
    CHECK(entries[3].offset == 96);  // 80 + round_up16(16)
}

TEST_CASE("parse_romdir finds RESET scanning forward from a non-zero offset") {
    // 16 bytes of leading padding before the table, still on a 16-byte
    // boundary; parse_romdir must scan past it.
    std::vector<u8> padded(16, 0xFF);
    std::vector<u8> table = build_test_romdir_image();
    padded.insert(padded.end(), table.begin(), table.end());

    std::vector<RomDirEntry> entries;
    std::string err;
    REQUIRE(parse_romdir(padded, entries, &err));
    REQUIRE(entries.size() == 4);
    CHECK(entries[0].name == "RESET");
    CHECK(entries[1].name == "ROMDIR");
}

TEST_CASE("parse_romdir fails cleanly on garbage input") {
    std::vector<u8> garbage(64, 0x42);
    std::vector<RomDirEntry> entries;
    std::string err;
    CHECK_FALSE(parse_romdir(garbage, entries, &err));
    CHECK(entries.empty());
    CHECK_FALSE(err.empty());
}

TEST_CASE("parse_romdir fails cleanly on an empty image") {
    std::vector<u8> empty;
    std::vector<RomDirEntry> entries;
    std::string err;
    CHECK_FALSE(parse_romdir(empty, entries, &err));
    CHECK(entries.empty());
}

TEST_CASE("parse_romdir fails cleanly on a truncated table") {
    std::vector<u8> table = build_test_romdir_image();
    table.resize(20);  // cuts off mid-way through the ROMDIR entry, before its terminator
    std::vector<RomDirEntry> entries;
    std::string err;
    CHECK_FALSE(parse_romdir(table, entries, &err));
    CHECK(entries.empty());
    CHECK_FALSE(err.empty());
}
