#include "ui/cards.h"

#include <cstdio>

namespace ps2::ui {

namespace mc = iop::mc;

std::vector<CardSave> card_saves(std::span<const u8> image) {
    std::vector<CardSave> out;
    if (image.size() != mc::kImageBytes) return out;
    const mc::CardFs fs(image);
    if (!fs.ok()) return out;
    for (const mc::DirEntry& e : fs.list(fs.super().rootdir_cluster)) {
        if (!(e.mode & mc::mode::kExists) || !(e.mode & mc::mode::kDir) || e.name == "." || e.name == "..") continue;
        CardSave s;
        s.folder = e.name;
        s.modified = e.modified;
        for (const mc::DirEntry& f : fs.list(e.cluster, e.length))
            if ((f.mode & mc::mode::kExists) && (f.mode & mc::mode::kFile)) s.bytes += f.length;
        out.push_back(std::move(s));
    }
    return out;
}

std::vector<CardSave> saves_for(const std::vector<CardSave>& all, std::string_view serial) {
    std::vector<CardSave> out;
    if (serial.empty()) return out;
    // TODO(verify): saves are matched by the serial appearing in the folder
    // name (BASLUS-21005...), the convention every listed game follows on the
    // user's cards; a game that names its folder otherwise is not counted.
    for (const CardSave& s : all)
        if (s.folder.find(serial) != std::string::npos) out.push_back(s);
    return out;
}

std::string kb_text(u64 bytes) {
    const u64 kb = (bytes + 1023) / 1024;
    char digits[32];
    std::snprintf(digits, sizeof digits, "%llu", static_cast<unsigned long long>(kb));
    std::string d = digits, out;
    for (size_t i = 0; i < d.size(); ++i) {
        if (i && (d.size() - i) % 3 == 0) out += ',';
        out += d[i];
    }
    return out + " KB";
}

std::string card_line(std::string_view serial, const std::vector<CardSave>& card1,
                      const std::vector<CardSave>& card2) {
    const std::vector<CardSave> a = saves_for(card1, serial), b = saves_for(card2, serial);
    if (a.empty() && b.empty()) return "";
    u64 bytes = 0;
    for (const CardSave& s : a) bytes += s.bytes;
    for (const CardSave& s : b) bytes += s.bytes;
    char buf[96];
    auto saves = [](size_t n) { return n == 1 ? "save" : "saves"; };
    if (!a.empty() && !b.empty())
        std::snprintf(buf, sizeof buf, "%zu %s on card 1, %zu on card 2", a.size(), saves(a.size()), b.size());
    else
        std::snprintf(buf, sizeof buf, "%zu %s on card %d", a.empty() ? b.size() : a.size(),
                      saves(a.empty() ? b.size() : a.size()), a.empty() ? 2 : 1);
    return std::string(buf) + " \xC2\xB7 " + kb_text(bytes);
}

}  // namespace ps2::ui
