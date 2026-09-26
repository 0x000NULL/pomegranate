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
u16 read_be16(const u8* p) { return static_cast<u16>((static_cast<u16>(p[0]) << 8) | p[1]); }

u32 read_le32(const u8* p) {
    return static_cast<u32>(p[0]) | (static_cast<u32>(p[1]) << 8) | (static_cast<u32>(p[2]) << 16) |
           (static_cast<u32>(p[3]) << 24);
}
u32 read_be32(const u8* p) {
    return (static_cast<u32>(p[0]) << 24) | (static_cast<u32>(p[1]) << 16) | (static_cast<u32>(p[2]) << 8) |
           static_cast<u32>(p[3]);
}

std::string trim_trailing(std::string s) {
    while (!s.empty() && (s.back() == ' ' || s.back() == '\0')) s.pop_back();
    return s;
}

char upper_char(char c) { return static_cast<char>(std::toupper(static_cast<unsigned char>(c))); }

/// One path component in DirEntry form (ECMA-119 7.5.1: "name.ext;version";
/// the '.' separator is recorded even when the extension is empty): drop
/// the ";version", then the trailing '.' of an extensionless name, and
/// uppercase (d-characters are upper case; queries are case-insensitive).
std::string norm_component(std::string_view c) {
    if (const size_t semi = c.find(';'); semi != std::string_view::npos) c = c.substr(0, semi);
    if (c.size() > 1 && c.back() == '.' && c != "..") c.remove_suffix(1);
    std::string s(c);
    for (auto& ch : s) ch = upper_char(ch);
    return s;
}

/// "cdrom:" / "cdromN:" (the cdvdman device names, any case).
bool is_cdrom_prefix(std::string_view dev) {
    if (dev.size() < 5) return false;
    for (size_t i = 0; i < 5; ++i)
        if (upper_char(dev[i]) != "CDROM"[i]) return false;
    for (size_t i = 5; i < dev.size(); ++i)
        if (dev[i] < '0' || dev[i] > '9') return false;
    return true;
}

}  // namespace

std::string Iso9660::normalize(std::string_view in) {
    if (const size_t colon = in.find(':'); colon != std::string_view::npos && is_cdrom_prefix(in.substr(0, colon)))
        in = in.substr(colon + 1);
    std::vector<std::string> parts;
    size_t pos = 0;
    while (pos <= in.size()) {
        size_t end = in.find_first_of("\\/", pos);
        if (end == std::string_view::npos) end = in.size();
        std::string_view raw = in.substr(pos, end - pos);
        pos = end + 1;
        if (raw.empty()) continue;  // leading, duplicate or trailing separator
        // "." / ".." (possibly with a ";n" typed after them) are navigation.
        std::string_view nav = raw.substr(0, std::min(raw.find(';'), raw.size()));
        if (nav == ".") continue;
        if (nav == "..") {
            if (!parts.empty()) parts.pop_back();
            continue;
        }
        std::string c = norm_component(raw);
        if (!c.empty()) parts.push_back(std::move(c));
    }
    if (parts.empty()) return "\\";
    std::string out;
    for (const auto& p : parts) {
        out += '\\';
        out += p;
    }
    return out;
}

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
    // ECMA-119 8.4.14-8.4.17: path table size, type-L and type-M locations.
    pt_size_ = read_le32(pvd + 132);
    pt_l_lba_ = read_le32(pvd + 140);
    pt_m_lba_ = read_be32(pvd + 148);

    const u8* root = pvd + 156;
    root_lba_ = read_le32(root + 2);
    const u32 root_size = read_le32(root + 10);

    std::vector<u32> visited;
    if (!walk_directory(root_lba_, root_size, "", 0, visited, err)) return false;

    std::sort(entries_.begin(), entries_.end(), [](const DirEntry& a, const DirEntry& b) { return a.path < b.path; });
    return true;
}

bool Iso9660::walk_directory(u32 lba, u32 size_bytes, const std::string& parent_path, int depth,
                              std::vector<u32>& visited_lbas, std::string* err) {
    if (std::find(visited_lbas.begin(), visited_lbas.end(), lba) != visited_lbas.end()) {
        return true;  // loop guard: already walked this extent
    }
    visited_lbas.push_back(lba);

    // Records of this directory, in recording order (ECMA-119 9.3: by
    // name, then by version descending), before descending into subdirs.
    const size_t first = entries_.size();
    bool continues = false;  // the previous record had the multi-extent flag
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
            if (rec_len < 34 || pos + rec_len > 2048) break;  // corrupt record, stop at this sector

            const u8* rec = buf + pos;
            pos += rec_len;
            const u32 child_lba = read_le32(rec + 2) + rec[1];  // + extended attribute record (9.1.2)
            const u32 child_size = read_le32(rec + 10);
            const u8 flags = rec[25];  // 9.1.6: 0x02 directory, 0x04 associated, 0x80 multi-extent
            const u8 name_len = rec[32];
            const bool is_dir = (flags & 0x02) != 0;

            // Skip the "." (0x00) and ".." (0x01) self/parent entries.
            if (name_len == 1 && (rec[33] == 0x00 || rec[33] == 0x01)) continue;
            if (33u + name_len > rec_len) continue;
            // An associated file shares its file's identifier (9.1.6 bit 2).
            if (flags & 0x04) continue;

            std::string name = norm_component(std::string_view(reinterpret_cast<const char*>(rec + 33), name_len));
            if (name.empty()) continue;
            std::string full_path = parent_path + "\\" + name;
            if (entries_.size() > first && entries_.back().path == full_path) {
                // Same identifier again: either the file's next extent
                // (6.5.1, 9.1.6 bit 7 set on the previous record; DirEntry
                // holds one extent, so contiguous extents are merged - every
                // PS2 mastering case seen), or an older version (9.3:
                // versions sort descending, the first is the current file).
                DirEntry& prev = entries_.back();
                if (continues && child_lba == prev.lba + (prev.size + 2047u) / 2048u) prev.size += child_size;
                continues = continues && (flags & 0x80) != 0;
                continue;
            }
            continues = (flags & 0x80) != 0;
            entries_.push_back(DirEntry{std::move(full_path), child_lba, child_size, is_dir});
        }
    }
    // Descend (depth limit: ECMA-119 6.8.2.1 allows 8 levels).
    const size_t last = entries_.size();
    for (size_t i = first; i < last; ++i) {
        if (!entries_[i].is_dir || depth + 1 > 8) continue;
        const DirEntry d = entries_[i];
        if (!walk_directory(d.lba, d.size, d.path, depth + 1, visited_lbas, err)) return false;
    }
    return true;
}

bool Iso9660::read_path_table(u32 lba, bool big_endian, std::vector<DirEntry>& out, std::string* err) const {
    out.clear();
    if (pt_size_ == 0 || pt_size_ > (16u << 20)) {
        set_err(err, "iso9660: no usable path table");
        return false;
    }
    std::vector<u8> pt(static_cast<size_t>((pt_size_ + 2047u) / 2048u) * 2048u);
    for (size_t i = 0; i < pt.size() / 2048u; ++i) {
        if (!dev_->read_sector(lba + static_cast<u32>(i), pt.data() + i * 2048u)) {
            set_err(err, "iso9660: failed to read the path table");
            return false;
        }
    }
    // 9.4: records in directory-number order (1 = root); each names its
    // parent by number, which is always a lower number.
    std::vector<std::string> paths;
    std::vector<DirEntry> all;
    u32 p = 0;
    while (p + 8 <= pt_size_) {
        const u8 len = pt[p];
        if (len == 0 || p + 8u + len > pt_size_) {
            set_err(err, "iso9660: malformed path table record");
            return false;
        }
        const u32 extent = (big_endian ? read_be32(&pt[p + 2]) : read_le32(&pt[p + 2])) + pt[p + 1];
        const u16 parent = big_endian ? read_be16(&pt[p + 6]) : read_le16(&pt[p + 6]);
        const std::string_view id(reinterpret_cast<const char*>(&pt[p + 8]), len);
        p += 8u + len + (len & 1u);
        if (paths.empty()) {  // the root: identifier 0x00, parent 1
            paths.emplace_back();
            continue;
        }
        if (parent == 0 || parent > paths.size()) {
            set_err(err, "iso9660: path table parent out of order");
            return false;
        }
        std::string path = paths[parent - 1] + "\\" + norm_component(id);
        paths.push_back(path);
        out.push_back(DirEntry{std::move(path), extent, 0, true});
    }
    std::sort(out.begin(), out.end(), [](const DirEntry& a, const DirEntry& b) { return a.path < b.path; });
    return true;
}

bool Iso9660::path_table_dirs(std::vector<DirEntry>& out, std::string* err) const {
    if (!dev_) {
        set_err(err, "iso9660: not open");
        return false;
    }
    if (!read_path_table(pt_l_lba_, false, out, err)) return false;
    if (pt_m_lba_ != 0) {
        std::vector<DirEntry> m;
        if (!read_path_table(pt_m_lba_, true, m, err)) return false;
        const bool same = m.size() == out.size() &&
                          std::equal(m.begin(), m.end(), out.begin(), [](const DirEntry& a, const DirEntry& b) {
                              return a.path == b.path && a.lba == b.lba;
                          });
        if (!same) {
            set_err(err, "iso9660: type-L and type-M path tables disagree");
            return false;
        }
    }
    return true;
}

const DirEntry* Iso9660::find(std::string_view path) const {
    const std::string query = normalize(path);
    auto it = std::lower_bound(entries_.begin(), entries_.end(), query,
                               [](const DirEntry& e, const std::string& q) { return e.path < q; });
    return it != entries_.end() && it->path == query ? &*it : nullptr;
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
