#include "ui/slots.h"

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <vector>

#include "ui/image_io.h"

namespace ps2::ui {

namespace fs = std::filesystem;

namespace {

bool read_file(const std::string& path, std::vector<u8>& out) {
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return false;
    out.clear();
    u8 buf[1 << 16];
    size_t n;
    while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) out.insert(out.end(), buf, buf + n);
    const bool ok = !std::ferror(f);
    std::fclose(f);
    return ok;
}

bool write_file_atomic(const std::string& path, std::span<const u8> data) {
    const std::string tmp = path + ".tmp";
    FILE* f = std::fopen(tmp.c_str(), "wb");
    if (!f) return false;
    const bool ok = std::fwrite(data.data(), 1, data.size(), f) == data.size();
    if (std::fclose(f) != 0 || !ok) {
        std::remove(tmp.c_str());
        return false;
    }
    std::error_code ec;
    fs::rename(tmp, path, ec);
    return !ec;
}

/// Days since 1970-01-01 of a civil date (proleptic Gregorian).
s64 days_from_civil(int y, int m, int d) {
    y -= m <= 2;
    const s64 era = (y >= 0 ? y : y - 399) / 400;
    const s64 yoe = y - era * 400;
    const s64 doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const s64 doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468;
}

}  // namespace

SlotPaths slot_paths(const std::string& dir, const std::string& stem, int slot) {
    std::string base = dir;
    if (!base.empty() && base.back() != '/' && base.back() != '\\') base += '/';
    base += stem + ".s" + std::to_string(slot);
    return {base + ".state", base + ".png", base + ".toml"};
}

std::string slot_meta_text(const SlotMeta& m) {
    char buf[512];
    std::snprintf(buf, sizeof buf,
                  "# ps2emu save-state slot (docs/gui/SCREENS.md 03)\n"
                  "frame = %llu\nplay_seconds = %llu\nsaved_at = %lld\n"
                  "saved_local = \"%04d-%02d-%02d %02d:%02d\"\napp = \"%s\"\nformat = %u\ncards = \"%s\"\n",
                  static_cast<unsigned long long>(m.frame), static_cast<unsigned long long>(m.play_seconds),
                  static_cast<long long>(m.saved_at), m.saved_local.year, m.saved_local.month, m.saved_local.day,
                  m.saved_local.hour, m.saved_local.minute, m.app.c_str(), m.format, m.cards.c_str());
    return buf;
}

bool parse_slot_meta(std::string_view text, SlotMeta& out) {
    bool any = false;
    size_t i = 0;
    while (i < text.size()) {
        size_t j = text.find('\n', i);
        if (j == std::string_view::npos) j = text.size();
        std::string_view line = text.substr(i, j - i);
        i = j + 1;
        const size_t eq = line.find('=');
        if (line.empty() || line[0] == '#' || eq == std::string_view::npos) continue;
        std::string key(line.substr(0, eq)), val(line.substr(eq + 1));
        while (!key.empty() && key.back() == ' ') key.pop_back();
        while (!val.empty() && (val.front() == ' ')) val.erase(0, 1);
        while (!val.empty() && (val.back() == ' ' || val.back() == '\r')) val.pop_back();
        if (val.size() >= 2 && val.front() == '"' && val.back() == '"') val = val.substr(1, val.size() - 2);
        if (key == "frame") out.frame = std::strtoull(val.c_str(), nullptr, 10), any = true;
        else if (key == "play_seconds") out.play_seconds = std::strtoull(val.c_str(), nullptr, 10);
        else if (key == "saved_at") out.saved_at = std::strtoll(val.c_str(), nullptr, 10);
        else if (key == "saved_local") {
            LocalTime t;
            if (std::sscanf(val.c_str(), "%d-%d-%d %d:%d", &t.year, &t.month, &t.day, &t.hour, &t.minute) == 5)
                out.saved_local = t;
        } else if (key == "app") out.app = val;
        else if (key == "format") out.format = u32(std::strtoul(val.c_str(), nullptr, 10));
        else if (key == "cards") out.cards = val;
    }
    return any;
}

std::array<SlotInfo, kSlots> list_slots(const std::string& dir, const std::string& stem) {
    std::array<SlotInfo, kSlots> out;
    for (int s = 0; s < kSlots; ++s) {
        const SlotPaths p = slot_paths(dir, stem, s);
        std::error_code ec;
        if (!fs::is_regular_file(p.state, ec)) continue;
        out[size_t(s)].used = true;
        out[size_t(s)].state_path = p.state;
        std::vector<u8> text;
        if (read_file(p.meta, text))
            parse_slot_meta(std::string_view(reinterpret_cast<const char*>(text.data()), text.size()),
                            out[size_t(s)].meta);
    }
    return out;
}

int newest_slot(const std::array<SlotInfo, kSlots>& s) {
    int best = -1;
    for (int i = 0; i < kSlots; ++i)
        if (s[size_t(i)].used && (best < 0 || s[size_t(i)].meta.saved_at > s[size_t(best)].meta.saved_at)) best = i;
    return best;
}

int first_empty_slot(const std::array<SlotInfo, kSlots>& s) {
    for (int i = 0; i < kSlots; ++i)
        if (!s[size_t(i)].used) return i;
    return -1;
}

bool migrate_legacy_state(const std::string& legacy_dir, const std::string& dir, const std::string& stem) {
    std::string legacy = legacy_dir;
    if (!legacy.empty() && legacy.back() != '/' && legacy.back() != '\\') legacy += '/';
    legacy += stem + ".state";
    const SlotPaths p0 = slot_paths(dir, stem, 0);
    std::error_code ec;
    if (!fs::is_regular_file(legacy, ec) || fs::exists(p0.state, ec)) return false;
    fs::create_directories(dir, ec);
    return fs::copy_file(legacy, p0.state, ec) && !ec;
}

bool write_slot(const std::string& dir, const std::string& stem, int slot, std::span<const u8> state,
                const Image& frame, const SlotMeta& meta, std::string* err) {
    const SlotPaths p = slot_paths(dir, stem, slot);
    std::error_code ec;
    fs::create_directories(dir, ec);
    if (!write_file_atomic(p.state, state)) {
        if (err) *err = "cannot write " + p.state;
        return false;
    }
    std::vector<u8> png;
    if (!frame.empty() && encode_png(frame, png)) write_file_atomic(p.png, png);
    else fs::remove(p.png, ec);
    const std::string text = slot_meta_text(meta);
    write_file_atomic(p.meta, std::span<const u8>(reinterpret_cast<const u8*>(text.data()), text.size()));
    return true;
}

bool delete_slot(const std::string& dir, const std::string& stem, int slot) {
    const SlotPaths p = slot_paths(dir, stem, slot);
    std::error_code ec;
    const bool had = fs::remove(p.state, ec);
    fs::remove(p.png, ec);
    fs::remove(p.meta, ec);
    return had;
}

std::string when_text(const LocalTime& t, const LocalTime& now) {
    static const char* kMon[] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};
    char hm[8];
    std::snprintf(hm, sizeof hm, "%02d:%02d", t.hour, t.minute);
    const s64 dd = days_from_civil(now.year, now.month, now.day) - days_from_civil(t.year, t.month, t.day);
    if (dd == 0) return std::string("today ") + hm;
    if (dd == 1) return std::string("yesterday ") + hm;
    char buf[32];
    const char* mon = kMon[(t.month >= 1 && t.month <= 12) ? t.month - 1 : 0];
    if (t.year == now.year) std::snprintf(buf, sizeof buf, "%s %d %s", mon, t.day, hm);
    else std::snprintf(buf, sizeof buf, "%s %d %d", mon, t.day, t.year);
    return buf;
}

Image thumbnail(const Image& frame) { return resize_area(frame, 160, 120); }

bool backup_card(const std::string& card_path) {
    std::error_code ec;
    if (!fs::is_regular_file(card_path, ec)) return true;  // nothing to keep
    return fs::copy_file(card_path, card_path + ".bak", fs::copy_options::overwrite_existing, ec) && !ec;
}

}  // namespace ps2::ui
