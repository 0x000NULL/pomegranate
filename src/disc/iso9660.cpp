#include "disc/iso9660.h"

#include <algorithm>
#include <cctype>
#include <cstring>

namespace ps2::disc {

namespace {

void set_err(std::string* err, const std::string& msg) {
    if (err) *err = msg;
}

u16 read_le16(const u8* p) { return static_cast<u16>(p[0] | (static_cast<u16>(p[1]) << 8)); }

u32 read_le32(const u8* p) {
    return static_cast<u32>(p[0]) | (static_cast<u32>(p[1]) << 8) | (static_cast<u32>(p[2]) << 16) |
           (static_cast<u32>(p[3]) << 24);
}

std::string trim_trailing(std::string s) {
    while (!s.empty() && (s.back() == ' ' || s.back() == '\0')) s.pop_back();
    return s;
}

char upper_char(char c) { return static_cast<char>(std::toupper(static_cast<unsigned char>(c))); }

std::string to_upper(std::string s) {
    for (auto& c : s) c = upper_char(c);
    return s;
}

/// Strips a trailing ";n" ISO9660 version suffix, if present.
std::string strip_version(std::string_view name) {
    auto semi = name.find(';');
    if (semi != std::string_view::npos) name = name.substr(0, semi);
    return std::string(name);
}

/// Normalises a find() query the same way stored DirEntry::path values are
/// normalised: uppercase, backslash-separated, leading backslash, no ";n",
/// with an optional leading "cdrom0:" device prefix stripped.
std::string normalize_query(std::string_view in) {
    std::string s(in);
    if (s.size() >= 7 && to_upper(s.substr(0, 7)) == "CDROM0:") s = s.substr(7);
    for (auto& c : s) {
        if (c == '/') c = '\\';
    }
    s = strip_version(s);
    if (s.empty() || s.front() != '\\') s = "\\" + s;
    return to_upper(s);
}

}  // namespace

bool Iso9660::open(BlockDevice& dev, std::string* err) {
    dev_ = &dev;
    entries_.clear();
    volume_id_.clear();
    volume_sectors_ = 0;

    u8 pvd[2048];
    if (!dev.read_sector(16, pvd)) {
        set_err(err, "iso9660: failed to read PVD at LBA 16");
        return false;
    }
    if (pvd[0] != 1) {
        set_err(err, "iso9660: LBA 16 is not a Primary Volume Descriptor (type != 1)");
        return false;
    }
    if (std::memcmp(pvd + 1, "CD001", 5) != 0) {
        set_err(err, "iso9660: missing CD001 standard identifier");
        return false;
    }
    const u16 block_size = read_le16(pvd + 128);
    if (block_size != 2048) {
        set_err(err, "iso9660: unsupported logical block size (must be 2048)");
        return false;
    }

    volume_sectors_ = read_le32(pvd + 80);
    volume_id_ = trim_trailing(std::string(reinterpret_cast<const char*>(pvd + 40), 32));

    const u8* root = pvd + 156;
    const u32 root_lba = read_le32(root + 2);
    const u32 root_size = read_le32(root + 10);

    std::vector<u32> visited;
    if (!walk_directory(root_lba, root_size, "", 0, visited, err)) return false;

    std::sort(entries_.begin(), entries_.end(), [](const DirEntry& a, const DirEntry& b) { return a.path < b.path; });
    return true;
}

bool Iso9660::walk_directory(u32 lba, u32 size_bytes, const std::string& parent_path, int depth,
                              std::vector<u32>& visited_lbas, std::string* err) {
    if (std::find(visited_lbas.begin(), visited_lbas.end(), lba) != visited_lbas.end()) {
        return true;  // loop guard: already walked this extent
    }
    visited_lbas.push_back(lba);

    const u32 num_sectors = (size_bytes + 2047u) / 2048u;
    u8 buf[2048];
    for (u32 s = 0; s < num_sectors; ++s) {
        if (!dev_->read_sector(lba + s, buf)) {
            set_err(err, "iso9660: failed to read directory sector at LBA " + std::to_string(lba + s));
            return false;
        }

        u32 pos = 0;
        while (pos < 2048) {
            const u8 rec_len = buf[pos];
            if (rec_len == 0) break;  // rest of this sector is padding
            if (pos + rec_len > 2048) break;  // corrupt record, stop at this sector

            const u8* rec = buf + pos;
            const u32 child_lba = read_le32(rec + 2);
            const u32 child_size = read_le32(rec + 10);
            const u8 flags = rec[25];
            const u8 name_len = rec[32];
            const bool is_dir = (flags & 0x02) != 0;

            // Skip the "." (0x00) and ".." (0x01) self/parent entries.
            const bool is_dot_entry = (name_len == 1 && (rec[33] == 0x00 || rec[33] == 0x01));
            if (!is_dot_entry && pos + 33u + name_len <= 2048) {
                std::string raw_name(reinterpret_cast<const char*>(rec + 33), name_len);
                std::string name = to_upper(strip_version(raw_name));
                if (!name.empty()) {
                    std::string full_path = parent_path + "\\" + name;
                    entries_.push_back(DirEntry{full_path, child_lba, child_size, is_dir});
                    if (is_dir && depth + 1 <= 8) {
                        if (!walk_directory(child_lba, child_size, full_path, depth + 1, visited_lbas, err)) {
                            return false;
                        }
                    }
                }
            }

            pos += rec_len;
        }
    }
    return true;
}

const DirEntry* Iso9660::find(std::string_view path) const {
    const std::string query = normalize_query(path);
    for (const auto& e : entries_) {
        if (e.path == query) return &e;
    }
    return nullptr;
}

bool Iso9660::read_bytes(const DirEntry& e, size_t limit, std::vector<u8>& out) {
    const size_t want = std::min<size_t>(limit, e.size);
    out.assign(want, 0);
    if (want == 0) return true;

    u8 sector[2048];
    size_t done = 0;
    u32 lba = e.lba;
    while (done < want) {
        if (!dev_->read_sector(lba, sector)) return false;
        const size_t chunk = std::min<size_t>(2048, want - done);
        std::memcpy(out.data() + done, sector, chunk);
        done += chunk;
        ++lba;
    }
    return true;
}

bool Iso9660::read_file(const DirEntry& e, std::vector<u8>& out) { return read_bytes(e, e.size, out); }

bool Iso9660::read_file_prefix(const DirEntry& e, size_t max_bytes, std::vector<u8>& out) {
    return read_bytes(e, max_bytes, out);
}

}  // namespace ps2::disc
