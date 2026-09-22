#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <algorithm>

#include "disc/block_device.h"
#include "disc/iso9660.h"
#include "support/iso_builder.h"

using namespace ps2;
using namespace ps2::disc;
using namespace ps2::disc::testsupport;

namespace {

struct Fixture {
    TestIsoLayout layout;
    MemoryBlockDevice dev;
    Iso9660 fs;

    Fixture() : dev(build_test_iso(&layout)) {
        std::string err;
        REQUIRE(fs.open(dev, &err));
    }
};

}  // namespace

TEST_CASE("Iso9660::open reads the PVD") {
    Fixture f;
    CHECK(f.fs.volume_id() == "PS2EMUTEST");
    CHECK(f.fs.volume_sectors() == f.layout.total_sectors);
    CHECK(f.fs.device() == &f.dev);
}

TEST_CASE("Iso9660::open rejects a device with no valid PVD") {
    std::vector<u8> junk(32 * 2048, 0);
    MemoryBlockDevice dev(junk);
    Iso9660 fs;
    std::string err;
    CHECK_FALSE(fs.open(dev, &err));
    CHECK_FALSE(err.empty());
}

TEST_CASE("Iso9660 entries() count and sort order") {
    Fixture f;
    const auto& entries = f.fs.entries();
    CHECK(entries.size() == kExpectedEntryCount);
    CHECK(std::is_sorted(entries.begin(), entries.end(),
                          [](const DirEntry& a, const DirEntry& b) { return a.path < b.path; }));

    bool found_irx_dir = false;
    bool found_sio2man = false;
    for (const auto& e : entries) {
        if (e.path == kIrxDirPath) {
            found_irx_dir = true;
            CHECK(e.is_dir);
        }
        if (e.path == kSio2manPath) {
            found_sio2man = true;
            CHECK_FALSE(e.is_dir);
            CHECK(e.size == sio2man_contents().size());
        }
    }
    CHECK(found_irx_dir);
    CHECK(found_sio2man);
}

TEST_CASE("Iso9660::find resolves every documented spelling") {
    Fixture f;

    const DirEntry* a = f.fs.find("system.cnf");
    const DirEntry* b = f.fs.find("/SYSTEM.CNF;1");
    const DirEntry* c = f.fs.find("cdrom0:\\SYSTEM.CNF;1");
    const DirEntry* d = f.fs.find(kSystemCnfPath);
    REQUIRE(a != nullptr);
    REQUIRE(b != nullptr);
    REQUIRE(c != nullptr);
    REQUIRE(d != nullptr);
    CHECK(a->path == std::string(kSystemCnfPath));
    CHECK(b->path == a->path);
    CHECK(c->path == a->path);
    CHECK(d->path == a->path);

    const DirEntry* irx_file = f.fs.find("IRX/sio2man.irx");
    REQUIRE(irx_file != nullptr);
    CHECK(irx_file->path == std::string(kSio2manPath));

    CHECK(f.fs.find(kMissingPath) == nullptr);
}

TEST_CASE("Iso9660::read_file round-trips SYSTEM.CNF and IOPRP123.IMG") {
    Fixture f;

    const DirEntry* cnf = f.fs.find(kSystemCnfPath);
    REQUIRE(cnf != nullptr);
    std::vector<u8> cnf_bytes;
    REQUIRE(f.fs.read_file(*cnf, cnf_bytes));
    REQUIRE(cnf_bytes.size() == kSystemCnfContents.size());
    CHECK(std::equal(cnf_bytes.begin(), cnf_bytes.end(), kSystemCnfContents.begin()));

    const DirEntry* ioprp = f.fs.find(kIoprpPath);
    REQUIRE(ioprp != nullptr);
    std::vector<u8> ioprp_bytes;
    REQUIRE(f.fs.read_file(*ioprp, ioprp_bytes));
    CHECK(ioprp_bytes == build_test_romdir_image());

    const DirEntry* slus = f.fs.find(kSlusPath);
    REQUIRE(slus != nullptr);
    std::vector<u8> slus_bytes;
    REQUIRE(f.fs.read_file(*slus, slus_bytes));
    CHECK(slus_bytes == slus_contents());
}

TEST_CASE("Iso9660::read_file_prefix stops at max_bytes") {
    Fixture f;
    const DirEntry* cnf = f.fs.find(kSystemCnfPath);
    REQUIRE(cnf != nullptr);

    std::vector<u8> prefix;
    REQUIRE(f.fs.read_file_prefix(*cnf, 5, prefix));
    REQUIRE(prefix.size() == 5);
    CHECK(std::equal(prefix.begin(), prefix.end(), kSystemCnfContents.begin()));

    std::vector<u8> whole;
    REQUIRE(f.fs.read_file_prefix(*cnf, 10000, whole));
    CHECK(whole.size() == kSystemCnfContents.size());
}

TEST_CASE("Iso9660::find on a missing file returns nullptr") {
    Fixture f;
    CHECK(f.fs.find("\\DOES\\NOT\\EXIST.BIN") == nullptr);
}
