// Synthetic ISO9660 image builder for disc/ unit tests. Hand-masters a
// small but structurally realistic image: a 16-sector system area, a PVD,
// a volume descriptor set terminator, a root directory extent padded with
// filler entries so it spans two sectors (exercising the "record must not
// cross a sector boundary" rule the same way real mastering tools do), one
// "IRX" subdirectory, and four real files -- including an IOPRP-style
// ROMDIR image built by build_test_romdir_image(), which disc_romdir_test
// also parses directly.
#pragma once
#include <cstdio>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include "common/types.h"

namespace ps2::disc::testsupport {

inline constexpr const char* kSystemCnfPath = "\\SYSTEM.CNF";
inline constexpr const char* kSlusPath = "\\SLUS_123.45";
inline constexpr const char* kIrxDirPath = "\\IRX";
inline constexpr const char* kSio2manPath = "\\IRX\\SIO2MAN.IRX";
inline constexpr const char* kIoprpPath = "\\IOPRP123.IMG";
inline constexpr const char* kMissingPath = "\\NOSUCHFILE.BIN";  // guaranteed absent

inline constexpr size_t kFillerCount = 40;  // root-dir-only filler entries, "\PADnnnn.BIN"

// SYSTEM.CNF, SLUS_123.45, IRX (dir), IRX\SIO2MAN.IRX, IOPRP123.IMG, plus filler.
inline constexpr size_t kExpectedEntryCount = 5 + kFillerCount;

inline const std::string kSystemCnfContents =
    "BOOT2 = cdrom0:\\SLUS_123.45;1\r\nVER = 1.00\r\nVMODE = NTSC\r\n";

/// Deterministic non-zero filler, distinct per byte offset so a truncated
/// or misaligned read is caught by a content comparison.
inline std::vector<u8> deterministic_bytes(size_t n, u8 seed) {
    std::vector<u8> v(n);
    for (size_t i = 0; i < n; ++i) v[i] = static_cast<u8>(seed + i * 37u + (i >> 3));
    return v;
}

inline const std::vector<u8>& slus_contents() {
    static const std::vector<u8> v = deterministic_bytes(100, 0x11);
    return v;
}

inline const std::vector<u8>& sio2man_contents() {
    static const std::vector<u8> v = deterministic_bytes(64, 0x55);
    return v;
}

namespace detail {

inline void put_le16(u8* p, u16 v) {
    p[0] = static_cast<u8>(v & 0xFF);
    p[1] = static_cast<u8>((v >> 8) & 0xFF);
}
inline void put_be16(u8* p, u16 v) {
    p[0] = static_cast<u8>((v >> 8) & 0xFF);
    p[1] = static_cast<u8>(v & 0xFF);
}
inline void put_le32(u8* p, u32 v) {
    p[0] = static_cast<u8>(v & 0xFF);
    p[1] = static_cast<u8>((v >> 8) & 0xFF);
    p[2] = static_cast<u8>((v >> 16) & 0xFF);
    p[3] = static_cast<u8>((v >> 24) & 0xFF);
}
inline void put_be32(u8* p, u32 v) {
    p[0] = static_cast<u8>((v >> 24) & 0xFF);
    p[1] = static_cast<u8>((v >> 16) & 0xFF);
    p[2] = static_cast<u8>((v >> 8) & 0xFF);
    p[3] = static_cast<u8>(v & 0xFF);
}

/// Packs directory records into 2048-byte sectors, never letting one record
/// straddle a sector boundary (zero-fills the remainder of a sector and
/// starts the next record at the following sector, as real mastering does).
class DirPacker {
public:
    void add(u32 lba, u32 size, bool is_dir, const std::string& name) {
        size_t rec_len = 33 + name.size();
        if (rec_len % 2 != 0) rec_len += 1;

        if (data_.empty()) {
            data_.resize(2048, 0);
            pos_ = 0;
        }
        if (pos_ + rec_len > 2048) {
            data_.resize(data_.size() + 2048, 0);
            pos_ = 0;
        }

        u8* r = data_.data() + (data_.size() - 2048) + pos_;
        r[0] = static_cast<u8>(rec_len);
        r[1] = 0;  // extended attribute record length
        put_le32(r + 2, lba);
        put_be32(r + 6, lba);
        put_le32(r + 10, size);
        put_be32(r + 14, size);
        // [18..24] recording date/time: left zero, unused by our reader.
        r[25] = is_dir ? 0x02 : 0x00;
        r[26] = 0;  // file unit size
        r[27] = 0;  // interleave gap size
        put_le16(r + 28, 1);
        put_be16(r + 30, 1);
        r[32] = static_cast<u8>(name.size());
        std::memcpy(r + 33, name.data(), name.size());
        // Any trailing pad byte is already zero from the sector's init.

        pos_ += rec_len;
    }

    std::vector<u8> take() { return std::move(data_); }

private:
    std::vector<u8> data_;
    size_t pos_ = 0;
};

}  // namespace detail

/// Small hand-made ROMDIR image: RESET (marker, size 0), ROMDIR (the table
/// itself, offset 0, size 80 = 5 * 16), EXTINFO (16 bytes of padding data),
/// CDVDMAN (32 bytes of stub module data), terminated by an all-zero entry.
/// Used both as IOPRP123.IMG's contents in build_test_iso() and directly by
/// disc_romdir_test.
inline std::vector<u8> build_test_romdir_image() {
    std::vector<u8> buf(128, 0);

    auto write_entry = [&](size_t pos, const char* name, u16 extinfo_size, u32 size) {
        u8* e = buf.data() + pos;
        std::memset(e, 0, 10);
        std::memcpy(e, name, std::strlen(name));  // <= 10 bytes for our fixed names
        detail::put_le16(e + 10, extinfo_size);
        detail::put_le32(e + 12, size);
    };

    write_entry(0, "RESET", 0, 0);
    write_entry(16, "ROMDIR", 0, 80);
    write_entry(32, "EXTINFO", 0, 16);
    write_entry(48, "CDVDMAN", 4, 32);
    // bytes [64..79]: terminator, already zero.

    // Recognisable, non-zero payload bytes for EXTINFO (offset 80) and
    // CDVDMAN (offset 96), so a content round-trip has something to check.
    for (size_t i = 80; i < buf.size(); ++i) buf[i] = static_cast<u8>(0xA0 + (i % 16));

    return buf;
}

/// Layout facts about the image build_test_iso() returns, for tests that
/// want to check specific LBAs/sizes rather than only going through
/// Iso9660::find().
struct TestIsoLayout {
    u32 pvd_lba = 16;
    u32 total_sectors = 0;

    u32 root_lba = 0;
    u32 root_size = 0;  // bytes; should be 2 * 2048 (spans two sectors)

    u32 irx_lba = 0;
    u32 irx_size = 0;  // bytes; one sector

    u32 system_cnf_lba = 0;
    u32 system_cnf_size = 0;
    u32 slus_lba = 0;
    u32 slus_size = 0;
    u32 sio2man_lba = 0;
    u32 sio2man_size = 0;
    u32 ioprp_lba = 0;
    u32 ioprp_size = 0;
};

inline u32 sectors_for(size_t bytes) { return static_cast<u32>((bytes + 2047) / 2048); }

/// Builds the synthetic image. Pass `layout_out` to also get the exact
/// LBAs/sizes chosen for each piece.
inline std::vector<u8> build_test_iso(TestIsoLayout* layout_out = nullptr) {
    TestIsoLayout layout;

    const std::vector<u8> ioprp_contents = build_test_romdir_image();

    // ---- Assign LBAs -----------------------------------------------------
    u32 next_lba = 18;  // 0..15 system area, 16 PVD, 17 terminator

    layout.root_lba = next_lba;
    layout.root_size = 2 * 2048;  // fixed: forced to span exactly two sectors below
    next_lba += 2;

    layout.irx_lba = next_lba;
    layout.irx_size = 2048;
    next_lba += 1;

    layout.system_cnf_lba = next_lba;
    layout.system_cnf_size = static_cast<u32>(kSystemCnfContents.size());
    next_lba += sectors_for(layout.system_cnf_size);

    layout.slus_lba = next_lba;
    layout.slus_size = static_cast<u32>(slus_contents().size());
    next_lba += sectors_for(layout.slus_size);

    layout.sio2man_lba = next_lba;
    layout.sio2man_size = static_cast<u32>(sio2man_contents().size());
    next_lba += sectors_for(layout.sio2man_size);

    layout.ioprp_lba = next_lba;
    layout.ioprp_size = static_cast<u32>(ioprp_contents.size());
    next_lba += sectors_for(layout.ioprp_size);

    layout.total_sectors = next_lba;

    // ---- Root directory extent (must land on exactly two sectors) --------
    detail::DirPacker root;
    root.add(layout.root_lba, layout.root_size, true, std::string(1, '\0'));  // "."
    root.add(layout.root_lba, layout.root_size, true, std::string(1, '\1'));  // ".."
    root.add(layout.system_cnf_lba, layout.system_cnf_size, false, "SYSTEM.CNF;1");
    root.add(layout.slus_lba, layout.slus_size, false, "SLUS_123.45;1");
    root.add(layout.irx_lba, layout.irx_size, true, "IRX");
    root.add(layout.ioprp_lba, layout.ioprp_size, false, "IOPRP123.IMG;1");
    for (size_t i = 1; i <= kFillerCount; ++i) {
        char name[32];
        std::snprintf(name, sizeof name, "PAD%04zu.BIN;1", i);
        root.add(0, 0, false, name);  // filler: never read by tests
    }
    std::vector<u8> root_bytes = root.take();
    root_bytes.resize(layout.root_size, 0);  // pad/verify exactly two sectors

    // ---- IRX subdirectory extent (one sector) -----------------------------
    detail::DirPacker irx;
    irx.add(layout.irx_lba, layout.irx_size, true, std::string(1, '\0'));   // "."
    irx.add(layout.root_lba, layout.root_size, true, std::string(1, '\1'));  // ".."
    irx.add(layout.sio2man_lba, layout.sio2man_size, false, "SIO2MAN.IRX;1");
    std::vector<u8> irx_bytes = irx.take();
    irx_bytes.resize(layout.irx_size, 0);

    // ---- Assemble the image ----------------------------------------------
    std::vector<u8> image(static_cast<size_t>(layout.total_sectors) * 2048, 0);
    // Data need not fill a whole sector; the trailing partial sector is
    // simply left zeroed (harmless: reads are size-bounded by callers).
    auto put_data = [&](u32 lba, const void* src, size_t n) {
        std::memcpy(image.data() + static_cast<size_t>(lba) * 2048, src, n);
    };

    // PVD (sector 16).
    {
        u8 pvd[2048] = {};
        pvd[0] = 1;
        std::memcpy(pvd + 1, "CD001", 5);
        pvd[6] = 1;
        std::memset(pvd + 8, ' ', 32);   // system id
        std::memset(pvd + 40, ' ', 32);  // volume id
        std::memcpy(pvd + 40, "PS2EMUTEST", 10);
        detail::put_le32(pvd + 80, layout.total_sectors);
        detail::put_be32(pvd + 84, layout.total_sectors);
        detail::put_le16(pvd + 120, 1);
        detail::put_be16(pvd + 122, 1);
        detail::put_le16(pvd + 124, 1);
        detail::put_be16(pvd + 126, 1);
        detail::put_le16(pvd + 128, 2048);
        detail::put_be16(pvd + 130, 2048);
        // Root directory record, 34 bytes, at offset 156.
        u8* r = pvd + 156;
        r[0] = 34;
        r[1] = 0;
        detail::put_le32(r + 2, layout.root_lba);
        detail::put_be32(r + 6, layout.root_lba);
        detail::put_le32(r + 10, layout.root_size);
        detail::put_be32(r + 14, layout.root_size);
        r[25] = 0x02;  // directory
        detail::put_le16(r + 28, 1);
        detail::put_be16(r + 30, 1);
        r[32] = 1;
        r[33] = 0;  // name: single 0x00 byte ("this directory")
        put_data(16, pvd, sizeof pvd);
    }

    // Volume descriptor set terminator (sector 17).
    {
        u8 term[2048] = {};
        term[0] = 255;
        std::memcpy(term + 1, "CD001", 5);
        term[6] = 1;
        put_data(17, term, sizeof term);
    }

    put_data(layout.root_lba, root_bytes.data(), root_bytes.size());
    put_data(layout.irx_lba, irx_bytes.data(), irx_bytes.size());
    put_data(layout.system_cnf_lba, kSystemCnfContents.data(), kSystemCnfContents.size());
    put_data(layout.slus_lba, slus_contents().data(), slus_contents().size());
    put_data(layout.sio2man_lba, sio2man_contents().data(), sio2man_contents().size());
    put_data(layout.ioprp_lba, ioprp_contents.data(), ioprp_contents.size());

    if (layout_out) *layout_out = layout;
    return image;
}

/// A one-directory ISO9660 volume holding `files` (";1" appended).
inline std::vector<u8> iso_of(const std::vector<std::pair<std::string, std::vector<u8>>>& files) {
    constexpr u32 kRoot = 18, kFirst = 20;
    u32 lba = kFirst;
    std::vector<u32> at;
    for (const auto& f : files) {
        at.push_back(lba);
        lba += (static_cast<u32>(f.second.size()) + 2047) / 2048;
    }
    std::vector<u8> img(static_cast<size_t>(lba) * 2048, 0);
    auto le32 = [&](size_t o, u32 v) { std::memcpy(&img[o], &v, 4); };
    auto rec = [&](size_t o, u32 l, u32 size, u8 flags, const std::string& id) {
        const size_t len = 33 + id.size() + ((33 + id.size()) & 1);
        img[o] = static_cast<u8>(len);
        le32(o + 2, l);
        le32(o + 10, size);
        img[o + 25] = flags;
        img[o + 32] = static_cast<u8>(id.size());
        std::memcpy(&img[o + 33], id.data(), id.size());
        return len;
    };
    size_t o = static_cast<size_t>(kRoot) * 2048;
    o += rec(o, kRoot, 2048, 2, std::string(1, '\0'));
    o += rec(o, kRoot, 2048, 2, std::string(1, '\1'));
    for (size_t i = 0; i < files.size(); ++i) {
        o += rec(o, at[i], static_cast<u32>(files[i].second.size()), 0, files[i].first + ";1");
        std::memcpy(&img[static_cast<size_t>(at[i]) * 2048], files[i].second.data(), files[i].second.size());
    }
    const size_t pvd = 16 * 2048;
    img[pvd] = 1;
    std::memcpy(&img[pvd + 1], "CD001", 5);
    le32(pvd + 80, lba);
    img[pvd + 128] = 0x00;
    img[pvd + 129] = 0x08;  // logical block size 2048
    rec(pvd + 156, kRoot, 2048, 2, std::string(1, '\0'));
    img[17 * 2048] = 255;
    std::memcpy(&img[17 * 2048 + 1], "CD001", 5);
    return img;
}
}  // namespace ps2::disc::testsupport
