// ROMDIR: the directory format used by both a real PS2 BIOS ROM and
// IOPRP*.IMG "extra IOP modules" images on disc. A flat table of 16-byte
// entries {char name[10]; u16 extinfo_size; u32 size;} starting with a
// "RESET" entry, terminated by an all-zero entry; the files it describes
// are laid out contiguously starting at offset 0 of the same image, each
// rounded up to a 16-byte boundary.
#pragma once
#include <span>
#include <string>
#include <vector>

#include "common/types.h"

namespace ps2::disc {

struct RomDirEntry {
    std::string name;
    u32 size = 0;
    u16 extinfo_size = 0;
    u32 offset = 0;  // byte offset of this file within `image`
};

/// Locates the ROMDIR table within `image` (by scanning for a "RESET\0"
/// entry name on a 16-byte boundary) and parses it into `out`. Returns
/// false, with `err` filled, if no RESET entry is found or the table runs
/// past the end of `image`.
bool parse_romdir(std::span<const u8> image, std::vector<RomDirEntry>& out, std::string* err);

}  // namespace ps2::disc
