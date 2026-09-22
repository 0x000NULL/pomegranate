// Minimal ISO9660 (ECMA-119) reader: Primary Volume Descriptor + directory
// tree walk (not the path table -- the path table is an optional shortcut
// this layer doesn't need). No Joliet, no Rock Ridge: PS2 discs are plain
// ISO9660 with ";1" version suffixes.
#pragma once
#include <string>
#include <string_view>
#include <vector>

#include "common/types.h"
#include "disc/block_device.h"

namespace ps2::disc {

/// One file or directory in the volume tree. `path` is normalised:
/// uppercase, backslash-separated, a leading backslash, and no ";n" version
/// suffix -- e.g. "\SYSTEM.CNF", "\IRX\SIO2MAN.IRX".
struct DirEntry {
    std::string path;
    u32 lba = 0;
    u32 size = 0;
    bool is_dir = false;
};

class Iso9660 {
public:
    /// Reads the PVD at LBA 16 and walks the whole directory tree rooted at
    /// it. Fails if the PVD is missing/malformed, the logical block size
    /// isn't 2048, or a directory sector can't be read.
    bool open(BlockDevice& dev, std::string* err);

    /// Every file and directory found, depth-first, sorted by path. Does
    /// not include the root directory itself.
    const std::vector<DirEntry>& entries() const { return entries_; }

    /// Looks up `path`, case-insensitively. Accepts '/' or '\' separators,
    /// with or without a leading separator, an optional ";n" version
    /// suffix, and an optional "cdrom0:" device prefix (as ps2sdk/BOOT2
    /// paths spell it). Returns null if not found.
    const DirEntry* find(std::string_view path) const;

    /// Reads the whole contents of file `e` into `out`.
    bool read_file(const DirEntry& e, std::vector<u8>& out);

    /// Reads at most `max_bytes` of file `e` into `out` (out.size() ==
    /// min(max_bytes, e.size)).
    bool read_file_prefix(const DirEntry& e, size_t max_bytes, std::vector<u8>& out);

    std::string volume_id() const { return volume_id_; }
    u32 volume_sectors() const { return volume_sectors_; }
    BlockDevice* device() const { return dev_; }

private:
    bool walk_directory(u32 lba, u32 size_bytes, const std::string& parent_path, int depth,
                         std::vector<u32>& visited_lbas, std::string* err);
    bool read_bytes(const DirEntry& e, size_t limit, std::vector<u8>& out);

    BlockDevice* dev_ = nullptr;
    std::string volume_id_;
    u32 volume_sectors_ = 0;
    std::vector<DirEntry> entries_;
};

}  // namespace ps2::disc
