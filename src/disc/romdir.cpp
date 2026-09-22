#include "disc/romdir.h"

#include <cstdint>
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

constexpr char kResetMagic[6] = {'R', 'E', 'S', 'E', 'T', '\0'};

}  // namespace

bool parse_romdir(std::span<const u8> image, std::vector<RomDirEntry>& out, std::string* err) {
    out.clear();

    size_t table_start = SIZE_MAX;
    for (size_t off = 0; off + 16 <= image.size(); off += 16) {
        if (std::memcmp(image.data() + off, kResetMagic, sizeof(kResetMagic)) == 0) {
            table_start = off;
            break;
        }
    }
    if (table_start == SIZE_MAX) {
        set_err(err, "romdir: no RESET entry found on a 16-byte boundary");
        return false;
    }

    u32 cumulative_offset = 0;
    size_t pos = table_start;
    while (true) {
        if (pos + 16 > image.size()) {
            set_err(err, "romdir: table runs past the end of the image");
            out.clear();
            return false;
        }
        const u8* e = image.data() + pos;

        bool all_zero = true;
        for (int i = 0; i < 16; ++i) {
            if (e[i] != 0) {
                all_zero = false;
                break;
            }
        }
        if (all_zero) break;  // terminator entry

        char name_buf[11] = {};
        std::memcpy(name_buf, e, 10);
        size_t name_len = 0;
        while (name_len < 10 && name_buf[name_len] != '\0') ++name_len;

        RomDirEntry entry;
        entry.name.assign(name_buf, name_len);
        entry.extinfo_size = read_le16(e + 10);
        entry.size = read_le32(e + 12);
        entry.offset = cumulative_offset;
        out.push_back(std::move(entry));

        cumulative_offset += (out.back().size + 15u) & ~15u;
        pos += 16;
    }

    return true;
}

}  // namespace ps2::disc
