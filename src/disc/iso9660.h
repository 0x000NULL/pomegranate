// Minimal ISO9660 (ECMA-119) reader: Primary Volume Descriptor + directory
// tree walk. The path table (ECMA-119 9.4) is read too, but only as a
// cross-check (path_table_dirs); lookups use the directory records, which
// carry the file extents. No Joliet, no Rock Ridge: PS2 discs are plain
// ISO9660 with ";1" version suffixes (the PS2 DVD's UDF bridge descriptors
// are ignored: cdvdman resolves names through ISO9660).
#pragma once
#include <string>
#include <string_view>
#include <vector>

#include "common/types.h"
#include "disc/block_device.h"

namespace ps2::disc {

/// One file or directory in the volume tree. `path` is normalised:
/// uppercase, backslash-separated, a leading backslash, no ";n" version
/// suffix and no trailing '.' of an extensionless file name (ECMA-119 7.5.1
/// records "NAME" as "NAME.;1") -- e.g. "\SYSTEM.CNF", "\IRX\SIO2MAN.IRX".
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

    /// Looks up `path`, case-insensitively, after normalize().
    /// Returns null if not found.
    const DirEntry* find(std::string_view path) const;

    /// A query path in DirEntry::path form. Accepts, as the PS2's
    /// cdvdman/ioman callers spell them: a "cdrom:"/"cdromN:" device prefix
    /// (any case), '/' or '\' separators, duplicate and trailing separators,
    /// "." and ".." components, a ";n" version suffix on any component and a
    /// trailing '.' on an extensionless name (both ECMA-119 7.5.1).
    static std::string normalize(std::string_view path);

    /// The directories of the type-L path table (ECMA-119 9.4), with full
    /// normalised paths (DirEntry::size is 0; lba = the directory extent),
    /// the root excluded, sorted by path. False (with `err`) if the table
    /// can't be read, is malformed, or disagrees with the type-M copy.
    bool path_table_dirs(std::vector<DirEntry>& out, std::string* err) const;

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
    bool read_path_table(u32 lba, bool big_endian, std::vector<DirEntry>& out, std::string* err) const;

    BlockDevice* dev_ = nullptr;
    std::string volume_id_;
    u32 volume_sectors_ = 0;
    u32 root_lba_ = 0;
    u32 pt_size_ = 0, pt_l_lba_ = 0, pt_m_lba_ = 0;
    std::vector<DirEntry> entries_;
};

}  // namespace ps2::disc
