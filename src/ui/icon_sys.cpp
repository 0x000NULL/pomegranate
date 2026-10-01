#include "ui/icon_sys.h"

#include <algorithm>

namespace ps2::ui {

namespace {

constexpr size_t kTitleAt = 0xC0, kTitleBytes = 68;

/// One full-width Shift-JIS character (lead 0x81 / 0x82) as ASCII, or 0.
char fullwidth(u8 lead, u8 trail) {
    const u16 c = u16(lead << 8 | trail);
    if (c >= 0x824F && c <= 0x8258) return char('0' + (c - 0x824F));
    if (c >= 0x8260 && c <= 0x8279) return char('A' + (c - 0x8260));
    if (c >= 0x8281 && c <= 0x829A) return char('a' + (c - 0x8281));
    switch (c) {
    case 0x8140: return ' ';
    case 0x8143: return ',';
    case 0x8144: return '.';
    case 0x8146: return ':';
    case 0x8147: return ';';
    case 0x8148: return '?';
    case 0x8149: return '!';
    case 0x8151: return '_';
    case 0x815B: return '-';  // the long vowel bar, read as a dash in Latin titles
    case 0x815C: return '-';
    case 0x815D: return '-';
    case 0x815E: return '/';
    case 0x8160: return '~';
    case 0x8162: return '|';
    case 0x8165: return '\'';
    case 0x8166: return '\'';
    case 0x8167: return '"';
    case 0x8168: return '"';
    case 0x8169: return '(';
    case 0x816A: return ')';
    case 0x816D: return '[';
    case 0x816E: return ']';
    case 0x816F: return '{';
    case 0x8170: return '}';
    case 0x817B: return '+';
    case 0x817C: return '-';
    case 0x8181: return '=';
    case 0x8183: return '<';
    case 0x8184: return '>';
    case 0x8190: return '$';
    case 0x8193: return '%';
    case 0x8194: return '#';
    case 0x8195: return '&';
    case 0x8196: return '*';
    case 0x8197: return '@';
    default: return 0;
    }
}

std::string trim(std::string s) {
    while (!s.empty() && s.back() == ' ') s.pop_back();
    size_t i = 0;
    while (i < s.size() && s[i] == ' ') ++i;
    return s.substr(i);
}

}  // namespace

std::string sjis_to_text(std::span<const u8> b) {
    std::string out;
    for (size_t i = 0; i < b.size(); ++i) {
        const u8 c = b[i];
        if (c == 0) break;
        if (c < 0x80) {
            out += char(c);
        } else if (c >= 0xA1 && c <= 0xDF) {
            out += '?';  // half-width katakana
        } else if (i + 1 < b.size()) {
            const char a = fullwidth(c, b[i + 1]);
            out += a ? a : '?';
            ++i;
        }
    }
    return out;
}

bool parse_icon_sys(std::span<const u8> f, SaveTitle& out) {
    out = {};
    if (f.size() < kTitleAt + kTitleBytes || f[0] != 'P' || f[1] != 'S' || f[2] != '2' || f[3] != 'D') return false;
    const size_t nl = std::min<size_t>(size_t(f[6] | f[7] << 8), kTitleBytes);
    const std::span<const u8> title = f.subspan(kTitleAt, kTitleBytes);
    out.line1 = trim(sjis_to_text(title.subspan(0, nl)));
    out.line2 = trim(sjis_to_text(title.subspan(nl)));
    if (out.line1.empty()) std::swap(out.line1, out.line2);
    return true;
}

}  // namespace ps2::ui
