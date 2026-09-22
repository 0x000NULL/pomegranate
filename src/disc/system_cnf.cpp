#include "disc/system_cnf.h"

#include <cctype>

namespace ps2::disc {

namespace {

std::string_view trim(std::string_view s) {
    size_t b = 0, e = s.size();
    while (b < e && std::isspace(static_cast<unsigned char>(s[b]))) ++b;
    while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) --e;
    return s.substr(b, e - b);
}

std::string to_upper(std::string_view s) {
    std::string out(s);
    for (auto& c : out) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return out;
}

}  // namespace

bool SystemCnf::parse(std::string_view text, SystemCnf& out) {
    out = SystemCnf{};

    size_t pos = 0;
    while (pos <= text.size()) {
        size_t nl = text.find('\n', pos);
        std::string_view line = (nl == std::string_view::npos) ? text.substr(pos) : text.substr(pos, nl - pos);
        if (!line.empty() && line.back() == '\r') line.remove_suffix(1);

        size_t eq = line.find('=');
        if (eq != std::string_view::npos) {
            std::string key = to_upper(trim(line.substr(0, eq)));
            std::string value(trim(line.substr(eq + 1)));
            if (key == "BOOT2") out.boot2 = value;
            else if (key == "VER") out.ver = value;
            else if (key == "VMODE") out.vmode = value;
        }

        if (nl == std::string_view::npos) break;
        pos = nl + 1;
    }

    return !out.boot2.empty();
}

std::string SystemCnf::boot_path() const {
    std::string s = boot2;
    // Strip a leading "cdrom0:" device prefix (case-insensitive), if present.
    if (s.size() >= 7 && to_upper(s.substr(0, 7)) == "CDROM0:") s = s.substr(7);
    for (auto& c : s) {
        if (c == '/') c = '\\';
    }
    // Strip a trailing ";n" version suffix.
    auto semi = s.find(';');
    if (semi != std::string::npos) s = s.substr(0, semi);
    if (!s.empty() && s.front() != '\\') s = "\\" + s;
    return s;
}

std::string SystemCnf::boot_id() const {
    std::string path = boot_path();  // "\SLUS_200.62"
    if (!path.empty() && path.front() == '\\') path.erase(path.begin());
    if (path.empty()) return {};

    // "SLUS_200.62" -> replace the first '_' with '-', then drop the '.'.
    auto underscore = path.find('_');
    if (underscore == std::string::npos) return {};
    path[underscore] = '-';

    std::string id;
    id.reserve(path.size());
    for (char c : path) {
        if (c != '.') id.push_back(c);
    }
    return to_upper(id);
}

std::string SystemCnf::region_guess() const {
    const std::string id = boot_id();
    const auto dash = id.find('-');
    const std::string prefix = (dash == std::string::npos) ? id : id.substr(0, dash);

    auto starts_with = [&](const char* p) { return prefix.rfind(p, 0) == 0; };

    if (starts_with("SLUS") || starts_with("SCUS")) return "NTSC-U";
    if (starts_with("SLES") || starts_with("SCES")) return "PAL";
    if (starts_with("SLPS") || starts_with("SLPM") || starts_with("SCPS") || starts_with("SCAJ")) return "NTSC-J";
    if (starts_with("SLKA")) return "NTSC-K";
    return "?";
}

}  // namespace ps2::disc
