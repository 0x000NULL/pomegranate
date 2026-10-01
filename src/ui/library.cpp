#include "ui/library.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>

#include "disc/block_device.h"
#include "disc/iso9660.h"
#include "disc/system_cnf.h"

namespace ps2::ui {

namespace {

std::string lower(std::string_view s) {
    std::string out(s);
    for (char& c : out) c = char(std::tolower(u8(c)));
    return out;
}

std::string trim(std::string_view s) {
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t')) s.remove_prefix(1);
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t')) s.remove_suffix(1);
    return std::string(s);
}

std::vector<std::string> split(std::string_view line, char sep) {
    std::vector<std::string> out;
    size_t i = 0;
    while (true) {
        const size_t j = line.find(sep, i);
        out.emplace_back(line.substr(i, j == std::string_view::npos ? std::string_view::npos : j - i));
        if (j == std::string_view::npos) break;
        i = j + 1;
    }
    return out;
}

}  // namespace

const CompatRow* compat_row(std::string_view serial) {
    for (const CompatRow& r : compat_table())
        if (serial == r.serial) return &r;
    return nullptr;
}

std::string title_from_stem(std::string_view stem) {
    std::string s;
    int depth = 0;
    for (char c : stem) {
        if (c == '(' || c == '[') ++depth;
        else if ((c == ')' || c == ']') && depth > 0) --depth;
        else if (depth == 0) s += c;
    }
    std::string out;
    for (size_t i = 0; i < s.size(); ++i) {
        if (s.compare(i, 3, " - ") == 0) {
            out += " \xC2\xB7 ";
            i += 2;
        } else {
            out += s[i];
        }
    }
    // Collapse runs of spaces left by removed tags.
    std::string clean;
    for (char c : out)
        if (!(c == ' ' && !clean.empty() && clean.back() == ' ')) clean += c;
    return trim(clean);
}

std::string region_of(std::string_view serial, std::string_view vmode) {
    const std::string p(serial.substr(0, std::min<size_t>(4, serial.size())));
    if (p == "SLUS" || p == "SCUS") return "NTSC-U";
    if (p == "SLES" || p == "SCES" || p == "SCED") return "PAL";
    if (p == "SLPS" || p == "SLPM" || p == "SCPS" || p == "SLKA" || p == "SCAJ") return "NTSC-J";
    const std::string v = lower(vmode);
    if (v == "pal") return "PAL";
    if (v == "ntsc") return "NTSC";
    return "";
}

const char* tier_sentence(int tier) {
    switch (tier) {
    case 0:
        return "Does not reach its title screen yet.";
    case 1:
        return "Reaches the title screen.";
    case 2:
        return "Reaches gameplay. Longer play not yet tested.";
    case 3:
        return "Played for ten minutes, with a save and a load.";
    default:
        return "Not tested yet.";
    }
}

std::string image_format(std::string_view path) {
    const std::string ext = lower(std::filesystem::path(std::string(path)).extension().string());
    if (ext == ".chd") return "CHD";
    if (ext == ".iso") return "ISO";
    if (ext == ".cue") return "BIN";
    return "";
}

std::string size_text(u64 bytes) {
    char buf[32];
    const double gib = double(bytes) / (1024.0 * 1024.0 * 1024.0);
    if (gib >= 1) std::snprintf(buf, sizeof buf, "%.1f GB", gib);
    else std::snprintf(buf, sizeof buf, "%.0f MB", double(bytes) / (1024.0 * 1024.0));
    return buf;
}

std::string disc_line(const GameEntry& g) {
    std::string out;
    auto add = [&](const std::string& s) {
        if (s.empty()) return;
        if (!out.empty()) out += " \xC2\xB7 ";
        out += s;
    };
    add(g.media);
    add(region_of(g.serial, g.vmode));
    add(g.format);
    if (g.size) add(size_text(g.size));
    return out;
}

void probe_image(GameEntry& g) {
    g.readable = false;
    g.error.clear();
    g.format = image_format(g.path);
    std::string err;
    std::unique_ptr<disc::BlockDevice> dev = disc::open_image(g.path, &err);
    if (!dev) {
        g.error = err.empty() ? "cannot open the image" : err;
        return;
    }
    g.media = dev->media() == disc::Media::DVD ? "DVD" : dev->media() == disc::Media::CD ? "CD" : "";
    disc::Iso9660 iso;
    if (!iso.open(*dev, &err)) {
        g.error = err.empty() ? "not an ISO 9660 disc" : err;
        return;
    }
    const disc::DirEntry* cnf = iso.find("SYSTEM.CNF");
    std::vector<u8> bytes;
    if (!cnf || !iso.read_file(*cnf, bytes)) {
        g.error = "no SYSTEM.CNF on the disc";
        return;
    }
    disc::SystemCnf sc;
    if (!disc::SystemCnf::parse(std::string_view(reinterpret_cast<const char*>(bytes.data()), bytes.size()), sc)) {
        g.error = "SYSTEM.CNF has no BOOT2 line";
        return;
    }
    g.serial = sc.boot_id();
    g.vmode = sc.vmode;
    g.readable = true;
}

void derive(GameEntry& g) {
    const CompatRow* row = g.serial.empty() ? nullptr : compat_row(g.serial);
    g.tier = row ? row->tier : -1;
    g.title = title_from_stem(row ? std::string_view(row->title)
                                  : std::string_view(std::filesystem::path(g.file).stem().string()));
    if (g.title.empty()) g.title = g.file;
}

// ---- index ----------------------------------------------------------------

void LibraryIndex::load(std::string_view text) {
    rows_.clear();
    size_t i = 0;
    while (i < text.size()) {
        size_t j = text.find('\n', i);
        if (j == std::string_view::npos) j = text.size();
        const std::string_view line = text.substr(i, j - i);
        i = j + 1;
        if (line.empty() || line[0] == '#') continue;
        const std::vector<std::string> f = split(line, '\t');
        if (f.size() < 9) continue;
        GameEntry g;
        g.path = f[0];
        g.size = std::strtoull(f[1].c_str(), nullptr, 10);
        g.mtime = std::strtoll(f[2].c_str(), nullptr, 10);
        g.readable = f[3] == "1";
        g.serial = f[4], g.vmode = f[5], g.media = f[6], g.format = f[7], g.error = f[8];
        g.file = std::filesystem::path(g.path).filename().string();
        rows_.push_back(std::move(g));
    }
}

std::string LibraryIndex::save() const {
    std::string out = "# ps2emu library index: path size mtime readable serial vmode media format error\n";
    for (const GameEntry& g : rows_) {
        char nums[64];
        std::snprintf(nums, sizeof nums, "\t%llu\t%lld\t%d\t", static_cast<unsigned long long>(g.size),
                      static_cast<long long>(g.mtime), g.readable ? 1 : 0);
        out += g.path + nums + g.serial + "\t" + g.vmode + "\t" + g.media + "\t" + g.format + "\t" + g.error + "\n";
    }
    return out;
}

const GameEntry* LibraryIndex::find(const std::string& path, u64 size, s64 mtime) const {
    for (const GameEntry& g : rows_)
        if (g.path == path && g.size == size && g.mtime == mtime) return &g;
    return nullptr;
}

void LibraryIndex::put(const GameEntry& g) {
    for (GameEntry& r : rows_)
        if (r.path == g.path) {
            r = g;
            return;
        }
    rows_.push_back(g);
}

std::vector<GameEntry> scan_games(const std::string& dir, LibraryIndex& index, std::string* err) {
    std::vector<GameEntry> out;
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::directory_iterator it(fs::path(dir), ec), end;
    if (ec) {
        if (err) *err = ec.message();
        return out;
    }
    for (; it != end; it.increment(ec)) {
        if (ec) break;
        const fs::directory_entry& de = *it;
        std::error_code e2;
        if (!de.is_regular_file(e2)) continue;
        const std::string path = de.path().string();
        if (image_format(path).empty()) continue;
        const u64 size = u64(de.file_size(e2));
        const s64 mtime = s64(de.last_write_time(e2).time_since_epoch().count());
        GameEntry g;
        if (const GameEntry* hit = index.find(path, size, mtime)) {
            g = *hit;
        } else {
            g.path = path, g.size = size, g.mtime = mtime;
            probe_image(g);
            index.put(g);
        }
        g.file = de.path().filename().string();
        derive(g);
        out.push_back(std::move(g));
    }
    std::sort(out.begin(), out.end(), [](const GameEntry& a, const GameEntry& b) {
        const std::string la = lower(a.title), lb = lower(b.title);
        return la != lb ? la < lb : a.file < b.file;
    });
    return out;
}

}  // namespace ps2::ui
