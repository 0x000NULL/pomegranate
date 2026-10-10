// Whole-file read and write for the frontends and the GUI library (header
// only; the emulation core never calls these).
#pragma once
#include <cstdio>
#include <filesystem>
#include <string>
#include <system_error>
#include <vector>

#include "common/types.h"

namespace ps2 {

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

/// Truncates `path` first: only for files nothing else holds (see write_atomic).
inline bool write_whole_file(const std::string& path, const void* data, size_t n) {
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    size_t put = n ? std::fwrite(data, 1, n, f) : 0;
    bool ok = std::fclose(f) == 0 && put == n;
    return ok;
}

/// Writes `path + ".tmp"` and renames it over `path`, so a crash or a full
/// disk never leaves half a file where the old one was.
inline bool write_atomic(const std::string& path, const void* data, size_t n) {
    const std::string tmp = path + ".tmp";
    std::error_code ec;
    if (write_whole_file(tmp, data, n)) {
        std::filesystem::rename(tmp, path, ec);
        if (!ec) return true;
    }
    std::filesystem::remove(tmp, ec);
    return false;
}

}  // namespace ps2
