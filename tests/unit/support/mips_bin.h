// Locating committed test binaries (tests/mips/bin/*.elf, the ps2autotests
// submodule) from wherever ctest runs the test executable: the repo root,
// build/<preset>, build/<lane>/<preset>, or /work inside the container.
// Header-only test support.
#pragma once
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

#include "common/types.h"

namespace ps2::test {

/// `relative` is a path from the repo root ("tests/mips/bin/ENABLED").
/// Returns the first existing candidate or an empty path.
inline std::filesystem::path find_repo_file(const std::string& relative) {
    const char* roots[] = {".", "../../../..", "../../..", "../..", "..", "/work"};
    for (const char* r : roots) {
        std::filesystem::path p = std::filesystem::path(r) / relative;
        std::error_code ec;
        if (std::filesystem::exists(p, ec)) return p;
    }
    return {};
}

inline bool read_file_bytes(const std::filesystem::path& p, std::vector<u8>& out) {
    FILE* f = std::fopen(p.string().c_str(), "rb");
    if (!f) return false;
    std::fseek(f, 0, SEEK_END);
    long n = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    out.resize(n > 0 ? static_cast<size_t>(n) : 0);
    size_t got = out.empty() ? 0 : std::fread(out.data(), 1, out.size(), f);
    std::fclose(f);
    return got == out.size();
}

inline bool read_file_text(const std::filesystem::path& p, std::string& out) {
    std::vector<u8> b;
    if (!read_file_bytes(p, b)) return false;
    out.assign(b.begin(), b.end());
    return true;
}

/// One row of an ENABLED list: the first token, an optional `input=<file>`
/// (M6: a pad script next to the list, common/input.h), plus `xfail
/// <reason>` if present. Comment lines ('#') and blank lines are skipped.
struct EnabledRow {
    std::string name;
    std::string input;
    bool xfail = false;
    std::string xfail_reason;
};

inline std::vector<EnabledRow> parse_enabled_list(const std::string& text) {
    std::vector<EnabledRow> rows;
    size_t pos = 0;
    while (pos < text.size()) {
        size_t nl = text.find('\n', pos);
        std::string line = text.substr(pos, nl == std::string::npos ? std::string::npos : nl - pos);
        pos = nl == std::string::npos ? text.size() : nl + 1;
        size_t hash = line.find('#');
        if (hash != std::string::npos) line.erase(hash);
        while (!line.empty() && (line.back() == ' ' || line.back() == '\t' || line.back() == '\r')) line.pop_back();
        size_t start = line.find_first_not_of(" \t");
        if (start == std::string::npos) continue;
        line.erase(0, start);
        EnabledRow row;
        size_t sp = line.find_first_of(" \t");
        row.name = line.substr(0, sp);
        if (sp != std::string::npos) {
            std::string rest = line.substr(sp);
            const size_t in = rest.find("input=");
            if (in != std::string::npos) {
                const size_t e = rest.find_first_of(" \t", in);
                row.input = rest.substr(in + 6, e == std::string::npos ? std::string::npos : e - in - 6);
                rest.erase(in, e == std::string::npos ? std::string::npos : e - in);
            }
            size_t x = rest.find("xfail");
            if (x != std::string::npos) {
                row.xfail = true;
                size_t rs = rest.find_first_not_of(" \t", x + 5);
                row.xfail_reason = rs == std::string::npos ? "" : rest.substr(rs);
            }
        }
        rows.push_back(row);
    }
    return rows;
}

}  // namespace ps2::test
