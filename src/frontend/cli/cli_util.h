// Small file/string helpers shared by the CLI sub-commands (and the SDL
// `play` command), frontend-only (the core never touches the file system).
// Mostly header-only; the disc boot helper lives in cli_util.cpp.
#pragma once
#include <cctype>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "common/types.h"

namespace ps2::cli {

inline bool read_whole_file(const std::string& path, std::vector<u8>& out) {
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return false;
    std::fseek(f, 0, SEEK_END);
    long n = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    if (n < 0) {
        std::fclose(f);
        return false;
    }
    out.resize(static_cast<size_t>(n));
    size_t got = n ? std::fread(out.data(), 1, out.size(), f) : 0;
    std::fclose(f);
    return got == out.size();
}

inline bool write_whole_file(const std::string& path, const void* data, size_t n) {
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    size_t put = n ? std::fwrite(data, 1, n, f) : 0;
    bool ok = std::fclose(f) == 0 && put == n;
    return ok;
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
