// Small file/string helpers shared by the CLI sub-commands (and the SDL
// `play` command), frontend-only (the core never touches the file system).
// Mostly header-only; the disc boot helper lives in cli_util.cpp.
#pragma once
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "common/file_util.h"
#include "common/types.h"

namespace ps2::cli {

using ps2::read_whole_file;
using ps2::write_atomic;
using ps2::write_whole_file;

/// A non-negative integer argument (decimal, 0x hex or 0 octal), nothing after it.
inline bool parse_s64(const char* s, s64& out) {
    char* end = nullptr;
    const long long v = std::strtoll(s, &end, 0);
    if (!end || *end != '\0' || end == s || v < 0) return false;
    out = static_cast<s64>(v);
    return true;
}

inline bool ends_with_ci(const std::string& s, const char* suffix) {
    size_t n = std::strlen(suffix);
    if (s.size() < n) return false;
    for (size_t i = 0; i < n; ++i) {
        char a = static_cast<char>(std::tolower(static_cast<unsigned char>(s[s.size() - n + i])));
        char b = static_cast<char>(std::tolower(static_cast<unsigned char>(suffix[i])));
        if (a != b) return false;
    }
    return true;
}

/// What the disc tells us before the ELF runs.
struct Boot {
    std::string boot2;    // "cdrom0:\SLUS_206.66;1" (argv[0])
    std::string boot_id;  // "SLUS-20666"
    std::string vmode;    // "NTSC" / "PAL" / ""
    std::vector<u8> elf;
};

/// image -> ISO9660 -> SYSTEM.CNF -> boot ELF. `boot.elf` is left alone
/// when `want_elf` is false (a --boot-elf override supplies it).
bool boot_from_image(const std::string& path, bool want_elf, Boot& boot, std::string* err);

/// SYSTEM.CNF VMODE is "PAL" (any case).
bool is_pal(const std::string& vmode);

}  // namespace ps2::cli
