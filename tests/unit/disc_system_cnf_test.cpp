#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include "disc/system_cnf.h"

using namespace ps2::disc;

TEST_CASE("SystemCnf::parse handles CRLF, spacing and case") {
    SystemCnf cnf;
    REQUIRE(SystemCnf::parse("BOOT2 = cdrom0:\\SLUS_123.45;1\r\nVER = 1.00\r\nVMODE = NTSC\r\n", cnf));
    CHECK(cnf.boot2 == "cdrom0:\\SLUS_123.45;1");
    CHECK(cnf.ver == "1.00");
    CHECK(cnf.vmode == "NTSC");
}

TEST_CASE("SystemCnf::parse handles bare LF, no spaces, lowercase keys") {
    SystemCnf cnf;
    REQUIRE(SystemCnf::parse("boot2=cdrom0:\\SLUS_999.99;1\nver=2.00\nvmode=PAL\n", cnf));
    CHECK(cnf.boot2 == "cdrom0:\\SLUS_999.99;1");
    CHECK(cnf.ver == "2.00");
    CHECK(cnf.vmode == "PAL");
}

TEST_CASE("SystemCnf::parse tolerates extra whitespace and unknown keys") {
    SystemCnf cnf;
    REQUIRE(SystemCnf::parse("  BOOT2   =   cdrom0:\\SCUS_111.11;1  \r\nEXTRA = ignored\r\nVER=3.0\r\n", cnf));
    CHECK(cnf.boot2 == "cdrom0:\\SCUS_111.11;1");
    CHECK(cnf.ver == "3.0");
}

TEST_CASE("SystemCnf::parse fails without a BOOT2 line") {
    SystemCnf cnf;
    CHECK_FALSE(SystemCnf::parse("VER = 1.00\r\nVMODE = NTSC\r\n", cnf));
    CHECK_FALSE(SystemCnf::parse("", cnf));
}

TEST_CASE("SystemCnf::boot_id and boot_path") {
    SystemCnf cnf;
    REQUIRE(SystemCnf::parse("BOOT2 = cdrom0:\\SLUS_200.62;1\r\n", cnf));
    CHECK(cnf.boot_id() == "SLUS-20062");
    CHECK(cnf.boot_path() == "\\SLUS_200.62");
}

TEST_CASE("SystemCnf::region_guess covers every documented prefix") {
    auto region_for = [](const char* boot_id_path) {
        SystemCnf cnf;
        std::string text = std::string("BOOT2 = cdrom0:\\") + boot_id_path + ";1\r\n";
        REQUIRE(SystemCnf::parse(text, cnf));
        return cnf.region_guess();
    };
    CHECK(region_for("SLUS_200.62") == "NTSC-U");
    CHECK(region_for("SCUS_971.19") == "NTSC-U");
    CHECK(region_for("SLES_500.01") == "PAL");
    CHECK(region_for("SCES_500.02") == "PAL");
    CHECK(region_for("SLPS_250.01") == "NTSC-J");
    CHECK(region_for("SLPM_650.01") == "NTSC-J");
    CHECK(region_for("SCPS_150.01") == "NTSC-J");
    CHECK(region_for("SCAJ_200.01") == "NTSC-J");
    CHECK(region_for("SLKA_250.01") == "NTSC-K");
    CHECK(region_for("ZZZZ_999.99") == "?");
}
