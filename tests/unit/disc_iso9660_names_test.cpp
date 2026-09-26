// M8 (lane G): ISO9660 name resolution per ECMA-119 - query normalisation
// (device prefixes, separators, ".", "..", ";version", the trailing '.' of
// an extensionless name), level-2 long names, file versions, associated
// files, multi-extent files, and a cross-check of the path table (9.4)
// against the directory-record walk (9.1) on a synthetic image and, when
// roms/ has it, on Disgaea's disc.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <algorithm>
#include <cstring>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "disc/block_device.h"
#include "disc/iso9660.h"
#include "support/mips_bin.h"

using namespace ps2;
using namespace ps2::disc;

namespace {

void le16(u8* p, u16 v) { p[0] = static_cast<u8>(v), p[1] = static_cast<u8>(v >> 8); }
void be16(u8* p, u16 v) { p[0] = static_cast<u8>(v >> 8), p[1] = static_cast<u8>(v); }
void le32(u8* p, u32 v) {
    for (int i = 0; i < 4; ++i) p[i] = static_cast<u8>(v >> (8 * i));
}
void be32(u8* p, u32 v) {
    for (int i = 0; i < 4; ++i) p[i] = static_cast<u8>(v >> (24 - 8 * i));
}

/// A directory record (9.1) appended to `out` (records never straddle a
/// sector: the caller sizes directories to one sector).
void dir_record(std::vector<u8>& out, u32 lba, u32 size, u8 flags, const std::string& id) {
    size_t len = 33 + id.size();
    len += len & 1;
    const size_t at = out.size();
    out.resize(at + len, 0);
    u8* r = out.data() + at;
    r[0] = static_cast<u8>(len);
    le32(r + 2, lba);
    be32(r + 6, lba);
    le32(r + 10, size);
    be32(r + 14, size);
    r[25] = flags;
    le16(r + 28, 1);
    be16(r + 30, 1);
    r[32] = static_cast<u8>(id.size());
    std::memcpy(r + 33, id.data(), id.size());
}

struct Dir {
    std::string id;  ///< recorded identifier ("" = root)
    u16 parent;      ///< path table number of the parent (1-based)
    u32 lba;
};

/// Synthetic volume. Path table order (9.4.3: by level, then parent number,
/// then identifier): 1 root, 2 A_VERY_LONG_DIRECTORY_NAME_30CH, 3 DATA,
/// 4 VIDEO, 5 DATA\SUB, 6 DATA\SUB\DEEP.
struct Image {
    std::vector<u8> bytes;
    std::vector<Dir> dirs;
    u32 file_lba = 0;

    Image() {
        const u32 kPtL = 18, kPtM = 19, kDir0 = 20;
        dirs = {{"", 1, kDir0}, {"A_VERY_LONG_DIRECTORY_NAME_30CH", 1, kDir0 + 1}, {"DATA", 1, kDir0 + 2},
                {"VIDEO", 1, kDir0 + 3}, {"SUB", 3, kDir0 + 4}, {"DEEP", 5, kDir0 + 5}};
        file_lba = kDir0 + static_cast<u32>(dirs.size());
        const u32 total = file_lba + 16;
        bytes.assign(static_cast<size_t>(total) * 2048, 0);
        auto sector = [&](u32 lba) { return bytes.data() + static_cast<size_t>(lba) * 2048; };

        // Path tables, L and M.
        std::vector<u8> ptl, ptm;
        for (const Dir& d : dirs) {
            const std::string id = d.id.empty() ? std::string(1, '\0') : d.id;
            const size_t at = ptl.size(), len = 8 + id.size() + (id.size() & 1);
            ptl.resize(at + len, 0);
            ptm.resize(at + len, 0);
            ptl[at] = ptm[at] = static_cast<u8>(id.size());
            le32(&ptl[at + 2], d.lba);
            be32(&ptm[at + 2], d.lba);
            le16(&ptl[at + 6], d.parent);
            be16(&ptm[at + 6], d.parent);
            std::memcpy(&ptl[at + 8], id.data(), id.size());
            std::memcpy(&ptm[at + 8], id.data(), id.size());
        }
        std::memcpy(sector(kPtL), ptl.data(), ptl.size());
        std::memcpy(sector(kPtM), ptm.data(), ptm.size());

        // Files: lba file_lba + n.
        const u32 f = file_lba;
        auto dir_bytes = [&](size_t di, const std::vector<std::pair<size_t, std::string>>& subdirs,
                             const std::vector<std::tuple<u32, u32, u8, std::string>>& files) {
            std::vector<u8> out;
            const u32 parent = dirs[dirs[di].parent - 1].lba;
            dir_record(out, dirs[di].lba, 2048, 0x02, std::string(1, '\0'));
            dir_record(out, parent, 2048, 0x02, std::string(1, '\1'));
            for (const auto& [lba, size, flags, id] : files) dir_record(out, lba, size, flags, id);
            for (const auto& [idx, id] : subdirs) dir_record(out, dirs[idx].lba, 2048, 0x02, id);
            REQUIRE(out.size() <= 2048);
            std::memcpy(sector(dirs[di].lba), out.data(), out.size());
        };
        dir_bytes(0, {{1, dirs[1].id}, {2, "DATA"}, {3, "VIDEO"}},
                  {
                      {f + 0, 4096 + 100, 0x04, "BIG.DAT;1"},  // associated file: ignored
                      {f + 0, 4096, 0x80, "BIG.DAT;1"},        // extent 1 of 2
                      {f + 2, 100, 0x00, "BIG.DAT;1"},         // extent 2
                      {f + 3, 11, 0x00, "LONG_LEVEL2_FILENAME_27.DAT;1"},
                      {f + 4, 22, 0x00, "OLD.BIN;2"},  // current version
                      {f + 5, 33, 0x00, "OLD.BIN;1"},
                      {f + 6, 44, 0x00, "README.;1"},  // extensionless
                      {f + 7, 55, 0x00, "SYSTEM.CNF;1"},
                  });
        dir_bytes(1, {}, {{f + 8, 66, 0x00, "INSIDE.TXT;1"}});
        dir_bytes(2, {{4, "SUB"}}, {{f + 9, 77, 0x00, "A.BIN;1"}});
        dir_bytes(3, {}, {{f + 10, 88, 0x00, "ROCKSTAR.PSS;1"}});
        dir_bytes(4, {{5, "DEEP"}}, {});
        dir_bytes(5, {}, {{f + 11, 99, 0x00, "LEAF;1"}});  // no '.' at all (tolerated)

        u8* pvd = sector(16);
        pvd[0] = 1;
        std::memcpy(pvd + 1, "CD001", 5);
        pvd[6] = 1;
        std::memset(pvd + 40, ' ', 32);
        std::memcpy(pvd + 40, "NAMES", 5);
        le32(pvd + 80, total);
        be32(pvd + 84, total);
        le16(pvd + 128, 2048);
        be16(pvd + 130, 2048);
        le32(pvd + 132, static_cast<u32>(ptl.size()));
        be32(pvd + 136, static_cast<u32>(ptl.size()));
        le32(pvd + 140, kPtL);
        be32(pvd + 148, kPtM);
        u8* r = pvd + 156;
        r[0] = 34;
        le32(r + 2, dirs[0].lba);
        be32(r + 6, dirs[0].lba);
        le32(r + 10, 2048);
        be32(r + 14, 2048);
        r[25] = 0x02;
        r[32] = 1;
        u8* term = sector(17);
        term[0] = 255;
        std::memcpy(term + 1, "CD001", 5);
    }
};

struct Fix {
    Image img;
    MemoryBlockDevice dev;
    Iso9660 fs;
    Fix() : dev(img.bytes) {
        std::string err;
        REQUIRE(fs.open(dev, &err));
    }
};

std::vector<DirEntry> walked_dirs(const Iso9660& fs) {
    std::vector<DirEntry> v;
    for (const DirEntry& e : fs.entries())
        if (e.is_dir) v.push_back(DirEntry{e.path, e.lba, 0, true});
    return v;
}

bool same_dirs(const std::vector<DirEntry>& a, const std::vector<DirEntry>& b) {
    return a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin(), [](const DirEntry& x, const DirEntry& y) {
               return x.path == y.path && x.lba == y.lba;
           });
}

}  // namespace

TEST_CASE("Iso9660::normalize: device prefixes, separators, dots, versions") {
    CHECK(Iso9660::normalize("cdrom0:\\VIDEO\\ROCKSTAR.PSS;1") == "\\VIDEO\\ROCKSTAR.PSS");
    CHECK(Iso9660::normalize("cdrom:\\NFS\\IOPRP280.IMG") == "\\NFS\\IOPRP280.IMG");
    CHECK(Iso9660::normalize("CDROM0:SYSTEM.CNF;1") == "\\SYSTEM.CNF");
    CHECK(Iso9660::normalize("cdrom1:/a//b\\\\c/") == "\\A\\B\\C");
    CHECK(Iso9660::normalize("\\STREAMS.DAT;1;1") == "\\STREAMS.DAT");
    CHECK(Iso9660::normalize("README.;1") == "\\README");
    CHECK(Iso9660::normalize("README.") == "\\README");
    CHECK(Iso9660::normalize("\\DATA\\.\\SUB\\..\\A.BIN") == "\\DATA\\A.BIN");
    CHECK(Iso9660::normalize("\\..\\SYSTEM.CNF") == "\\SYSTEM.CNF");
    CHECK(Iso9660::normalize("") == "\\");
    CHECK(Iso9660::normalize("cdrom0:") == "\\");
    // Not the disc's device: left alone (so it never matches).
    CHECK(Iso9660::normalize("host0:FOO") == "\\HOST0:FOO");
}

TEST_CASE("Iso9660::find: ECMA-119 spellings on a synthetic volume") {
    Fix f;
    const DirEntry* pss = f.fs.find("cdrom0:\\VIDEO\\ROCKSTAR.PSS;1");
    REQUIRE(pss != nullptr);
    CHECK(pss->path == "\\VIDEO\\ROCKSTAR.PSS");
    CHECK(pss->lba == f.img.file_lba + 10);
    CHECK(f.fs.find("cdrom:/video/rockstar.pss") == pss);
    CHECK(f.fs.find("cdrom0:\\\\VIDEO\\\\ROCKSTAR.PSS") == pss);

    // Extensionless name recorded as "README.;1".
    const DirEntry* readme = f.fs.find("\\README");
    REQUIRE(readme != nullptr);
    CHECK(readme->size == 44);
    CHECK(f.fs.find("README.;1") == readme);
    CHECK(f.fs.find("readme.") == readme);

    // Level-2 long names (file and directory).
    const DirEntry* lng = f.fs.find("LONG_LEVEL2_FILENAME_27.DAT;1");
    REQUIRE(lng != nullptr);
    CHECK(lng->size == 11);
    const DirEntry* in = f.fs.find("/a_very_long_directory_name_30ch/inside.txt");
    REQUIRE(in != nullptr);
    CHECK(in->size == 66);

    // Versions: the first (highest) recorded version is the file.
    const DirEntry* old = f.fs.find("OLD.BIN;1");
    REQUIRE(old != nullptr);
    CHECK(old->lba == f.img.file_lba + 4);
    CHECK(old->size == 22);

    // Multi-extent (contiguous) merged; the associated file is not the file.
    const DirEntry* big = f.fs.find("BIG.DAT");
    REQUIRE(big != nullptr);
    CHECK(big->lba == f.img.file_lba);
    CHECK(big->size == 4096 + 100);

    // Depth, "." / ".." and trailing separators.
    CHECK(f.fs.find("cdrom0:\\DATA\\SUB\\DEEP\\LEAF;1") != nullptr);
    CHECK(f.fs.find("\\DATA\\SUB\\..\\A.BIN;1") != nullptr);
    const DirEntry* sub = f.fs.find("DATA/SUB/");
    REQUIRE(sub != nullptr);
    CHECK(sub->is_dir);

    CHECK(f.fs.find("\\VIDEO\\MISSING.PSS;1") == nullptr);
    CHECK(f.fs.find("\\VIDEO\\ROCKSTAR") == nullptr);
    // Root: 5 files + 3 dirs; INSIDE.TXT; A.BIN + SUB; ROCKSTAR.PSS; DEEP; LEAF.
    CHECK(f.fs.entries().size() == 8 + 1 + 2 + 1 + 1 + 1);
}

TEST_CASE("Iso9660::path_table_dirs agrees with the directory-record walk (synthetic)") {
    Fix f;
    std::vector<DirEntry> pt;
    std::string err;
    REQUIRE_MESSAGE(f.fs.path_table_dirs(pt, &err), err);
    CHECK(pt.size() == f.img.dirs.size() - 1);
    CHECK(same_dirs(pt, walked_dirs(f.fs)));
    for (const DirEntry& d : pt) CHECK(f.fs.find(d.path) != nullptr);
}

TEST_CASE("Iso9660::path_table_dirs rejects disagreeing L and M tables") {
    Image img;
    // Corrupt the type-M copy's extent of record 2.
    u8* m = img.bytes.data() + 19u * 2048u;
    const size_t rec2 = 8 + 1 + 1;  // root record: 8 + 1-byte id + pad
    m[rec2 + 5] ^= 1;
    MemoryBlockDevice dev(img.bytes);
    Iso9660 fs;
    std::string err;
    REQUIRE(fs.open(dev, &err));
    std::vector<DirEntry> pt;
    CHECK_FALSE(fs.path_table_dirs(pt, &err));
}

TEST_CASE("Iso9660::path_table_dirs agrees with the directory-record walk (Disgaea, skipped if absent)") {
    const auto path = ps2::test::find_repo_file("roms/Disgaea - Hour of Darkness (USA).iso");
    if (path.empty()) {
        MESSAGE("Disgaea ISO not found under roms/; skipping");
        return;
    }
    std::string err;
    auto dev = open_image(path.string(), &err);
    REQUIRE_MESSAGE(dev != nullptr, err);
    Iso9660 fs;
    REQUIRE_MESSAGE(fs.open(*dev, &err), err);
    std::vector<DirEntry> pt;
    REQUIRE_MESSAGE(fs.path_table_dirs(pt, &err), err);
    CHECK(!pt.empty());
    CHECK(same_dirs(pt, walked_dirs(fs)));
    CHECK(fs.find("cdrom0:\\SYSTEM.CNF;1") != nullptr);
}
