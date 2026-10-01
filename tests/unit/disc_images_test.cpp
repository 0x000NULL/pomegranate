#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <vector>

#include "common/file64.h"
#include "disc/block_device.h"
#include "disc/iso9660.h"
#include "disc/system_cnf.h"
#include "support/iso_builder.h"
#if PS2EMU_HAVE_CHD
#include "disc/image_chd.h"
#endif

using namespace ps2;
using namespace ps2::disc;
using namespace ps2::disc::testsupport;

namespace {

const u8 kSync[12] = {0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};

bool write_file(const std::filesystem::path& p, const std::vector<u8>& bytes) {
    std::ofstream out(p, std::ios::binary | std::ios::trunc);
    if (!out) return false;
    out.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    return out.good();
}

/// Wraps each 2048-byte logical sector of `iso` in a synthetic raw MODE1
/// (2352-byte) CD frame: sync + address + mode=1 + data, ECC left zero
/// (never read by this layer).
std::vector<u8> make_bare_bin(const std::vector<u8>& iso) {
    const size_t sectors = iso.size() / 2048;
    std::vector<u8> bin(sectors * 2352, 0);
    for (size_t s = 0; s < sectors; ++s) {
        u8* frame = bin.data() + s * 2352;
        std::memcpy(frame, kSync, 12);
        frame[15] = 1;  // MODE1
        std::memcpy(frame + 16, iso.data() + s * 2048, 2048);
    }
    return bin;
}

}  // namespace

TEST_CASE("open_image opens a plain .iso written to disk") {
    std::vector<u8> iso_bytes = build_test_iso();
    auto path = std::filesystem::temp_directory_path() / "ps2emu_test.iso";
    REQUIRE(write_file(path, iso_bytes));

    std::string err;
    auto dev = open_image(path.string(), &err);
    REQUIRE(dev != nullptr);
    CHECK(std::string(dev->format_name()) == "iso");
    CHECK(dev->sector_count() == iso_bytes.size() / 2048);
    CHECK(dev->raw_size() == iso_bytes.size());

    MemoryBlockDevice mem(iso_bytes);
    REQUIRE(dev->sector_count() == mem.sector_count());
    u8 a[2048], b[2048];
    for (u32 lba : {0u, 16u, 17u, dev->sector_count() - 1u}) {
        REQUIRE(dev->read_sector(lba, a));
        REQUIRE(mem.read_sector(lba, b));
        CHECK(std::memcmp(a, b, 2048) == 0);
    }

    // Filesystem layer works through the opened device too.
    Iso9660 fs;
    REQUIRE(fs.open(*dev, &err));
    CHECK(fs.volume_id() == "PS2EMUTEST");
    CHECK(fs.find(kSystemCnfPath) != nullptr);

    std::error_code ec;
    std::filesystem::remove(path, ec);
}

TEST_CASE("open_image opens a bare .bin (no .cue) of synthetic MODE1 frames") {
    std::vector<u8> iso_bytes = build_test_iso();
    std::vector<u8> bin_bytes = make_bare_bin(iso_bytes);
    auto path = std::filesystem::temp_directory_path() / "ps2emu_test.bin";
    REQUIRE(write_file(path, bin_bytes));

    std::string err;
    auto dev = open_image(path.string(), &err);
    REQUIRE(dev != nullptr);
    CHECK(std::string(dev->format_name()) == "bin/cue");
    CHECK(dev->sector_count() == iso_bytes.size() / 2048);

    u8 got[2048];
    for (u32 lba : {0u, 16u, 17u, dev->sector_count() - 1u}) {
        REQUIRE(dev->read_sector(lba, got));
        CHECK(std::memcmp(got, iso_bytes.data() + static_cast<size_t>(lba) * 2048, 2048) == 0);
    }

    Iso9660 fs;
    REQUIRE(fs.open(*dev, &err));
    CHECK(fs.volume_id() == "PS2EMUTEST");
    const DirEntry* cnf = fs.find(kSystemCnfPath);
    REQUIRE(cnf != nullptr);
    std::vector<u8> cnf_bytes;
    REQUIRE(fs.read_file(*cnf, cnf_bytes));
    CHECK(std::equal(cnf_bytes.begin(), cnf_bytes.end(), kSystemCnfContents.begin()));

    std::error_code ec;
    std::filesystem::remove(path, ec);
}

TEST_CASE("open_image reports an error for an unknown/unopenable path") {
    std::string err;
    auto dev = open_image("this/path/does/not/exist.iso", &err);
    CHECK(dev == nullptr);
    CHECK_FALSE(err.empty());
}

// ---------------------------------------------------------------------------
// Real-CHD probe. Not a correctness check on our own logic beyond "did the
// CHD backend open a real ROM and find its filesystem" -- purely informational,
// and a no-op whenever the ROM set isn't present (never hard-depend on ROMs).
// ---------------------------------------------------------------------------
#if PS2EMU_HAVE_CHD
TEST_CASE("CHD probe: roms/Viewtiful Joe.chd (skipped if absent)") {
    const std::filesystem::path path = "/work/roms/Viewtiful Joe.chd";
    if (!std::filesystem::exists(path)) {
        std::printf("[chd-probe] %s not present, skipping\n", path.string().c_str());
        return;
    }

    std::string err;
    auto dev = open_chd(path.string(), &err);
    REQUIRE_MESSAGE(dev != nullptr, err);

    auto* chd = static_cast<ChdImage*>(dev.get());
    const ChdInfo& info = chd->info();
    std::printf("[chd-probe] file: %s\n", path.string().c_str());
    std::printf("[chd-probe] chd version=%u hunkbytes=%u unitbytes=%u logicalbytes=%llu\n", info.version,
                info.hunkbytes, info.unitbytes, static_cast<unsigned long long>(info.logicalbytes));
    for (const auto& line : info.track_lines) std::printf("[chd-probe] track: %s\n", line.c_str());
    std::printf("[chd-probe] media=%s sector_count=%u\n", dev->media() == Media::DVD ? "DVD" : "CD",
                dev->sector_count());

    Iso9660 fs;
    REQUIRE_MESSAGE(fs.open(*dev, &err), err);
    std::printf("[chd-probe] volume_id=%s\n", fs.volume_id().c_str());

    const DirEntry* cnf = fs.find("\\SYSTEM.CNF");
    if (cnf) {
        std::vector<u8> bytes;
        if (fs.read_file(*cnf, bytes)) {
            std::string text(bytes.begin(), bytes.end());
            std::printf("[chd-probe] SYSTEM.CNF (%zu bytes):\n%s\n", bytes.size(), text.c_str());
            SystemCnf cnf_parsed;
            if (SystemCnf::parse(text, cnf_parsed)) {
                std::printf("[chd-probe] boot_id=%s region=%s\n", cnf_parsed.boot_id().c_str(),
                            cnf_parsed.region_guess().c_str());
            }
        }
    } else {
        std::printf("[chd-probe] SYSTEM.CNF not found\n");
    }
}
#endif  // PS2EMU_HAVE_CHD

TEST_CASE("open_image reads sectors past 2 GB and 4 GB of a large .iso (64-bit offsets)") {
    // A sparse 4.5 GB image: the test ISO at the start, a marked sector near
    // the end. std::fseek's `long` offset is 32 bits on Windows; the readers
    // use common/file64.h.
    std::vector<u8> iso_bytes = build_test_iso();
    auto path = std::filesystem::temp_directory_path() / "ps2emu_test_big.iso";
    REQUIRE(write_file(path, iso_bytes));
    const u64 size = 4608ull << 20;  // 4.5 GiB
    const u32 far_lba = u32(size / 2048) - 1, mid_lba = u32((3ull << 30) / 2048);
    {
        std::FILE* f = std::fopen(path.string().c_str(), "r+b");
        REQUIRE(f != nullptr);
        u8 mark[2048];
        for (u32 lba : {mid_lba, far_lba}) {
            for (size_t i = 0; i < sizeof mark; ++i) mark[i] = u8(lba + i);
            REQUIRE(seek64(f, s64(u64(lba) * 2048), SEEK_SET) == 0);
            REQUIRE(std::fwrite(mark, 1, sizeof mark, f) == sizeof mark);
        }
        std::fclose(f);
    }
    std::string err;
    auto dev = open_image(path.string(), &err);
    REQUIRE(dev != nullptr);
    CHECK(dev->raw_size() == size);
    CHECK(dev->sector_count() == far_lba + 1);
    u8 got[2048];
    for (u32 lba : {mid_lba, far_lba}) {
        REQUIRE(dev->read_sector(lba, got));
        CHECK(got[0] == u8(lba));
        CHECK(got[2047] == u8(lba + 2047));
    }
    std::error_code ec;
    std::filesystem::remove(path, ec);
}
