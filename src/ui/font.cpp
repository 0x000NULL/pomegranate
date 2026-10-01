#include "ui/font.h"

#include <cmath>
#include <unordered_map>

#include "stb_truetype.h"
#include "ui/assets.h"

namespace ps2::ui {

namespace {

constexpr const char* kFiles[size_t(Face::Count)] = {
    "ArchivoExtraCondensed-Black.ttf", "Archivo-SemiBold.ttf",    "Archivo-Bold.ttf",
    "SourceSerif4-Regular.ttf",        "IBMPlexMono-Regular.ttf", "IBMPlexMono-Medium.ttf",
    "IBMPlexMono-SemiBold.ttf",
};

struct Glyph {
    Mask m;
    int x0 = 0, y0 = 0;  // bitmap offset from the pen on the baseline
};

struct FontSet {
    stbtt_fontinfo info[size_t(Face::Count)];
    bool ok[size_t(Face::Count)] = {};
    int ascent[size_t(Face::Count)] = {}, descent[size_t(Face::Count)] = {};
    std::unordered_map<u64, Glyph> glyphs;
    std::unordered_map<u64, int> index;

    FontSet() {
        for (size_t f = 0; f < size_t(Face::Count); ++f) {
            const Blob b = asset(kFiles[f]);
            if (!b.data) continue;
            ok[f] = stbtt_InitFont(&info[f], b.data, stbtt_GetFontOffsetForIndex(b.data, 0)) != 0;
            if (!ok[f]) continue;
            int gap = 0;
            stbtt_GetFontVMetrics(&info[f], &ascent[f], &descent[f], &gap);
        }
    }
    int glyph_index(Face f, u32 cp) {
        const u64 key = u64(f) << 32 | cp;
        auto it = index.find(key);
        if (it != index.end()) return it->second;
        int g = stbtt_FindGlyphIndex(&info[size_t(f)], int(cp));
        if (g == 0 && cp == 0x2026) g = -1;  // no ellipsis glyph: drawn as "..."
        index.emplace(key, g);
        return g;
    }
    float scale(Face f, float px) { return stbtt_ScaleForMappingEmToPixels(&info[size_t(f)], px); }
    const Glyph& glyph(Face f, float px, int g, int sub) {
        const u64 key = u64(f) << 56 | u64(u32(std::lround(px * 64))) << 24 | u64(u32(g)) << 2 | u64(sub);
        auto it = glyphs.find(key);
        if (it != glyphs.end()) return it->second;
        Glyph out;
        const float sc = scale(f, px), sx = float(sub) * 0.25f;
        int x0, y0, x1, y1;
        stbtt_GetGlyphBitmapBoxSubpixel(&info[size_t(f)], g, sc, sc, sx, 0, &x0, &y0, &x1, &y1);
        out.x0 = x0, out.y0 = y0;
        out.m.w = std::max(0, x1 - x0), out.m.h = std::max(0, y1 - y0);
        out.m.a.assign(size_t(out.m.w) * size_t(out.m.h), 0);
        if (out.m.w && out.m.h)
            stbtt_MakeGlyphBitmapSubpixel(&info[size_t(f)], out.m.a.data(), out.m.w, out.m.h, out.m.w, sc, sc, sx, 0,
                                          g);
        return glyphs.emplace(key, std::move(out)).first->second;
    }
};

FontSet& fonts() {
    static FontSet s;
    return s;
}

u32 upper_cp(u32 cp, bool upper) { return upper && cp >= 'a' && cp <= 'z' ? cp - 32 : cp; }

/// Walks the text glyph by glyph, calling fn(glyph index, pen x) and
/// returning the final advance (trailing tracking excluded).
template <class Fn>
float layout(const TextStyle& s, std::string_view text, Fn&& fn) {
    FontSet& fs = fonts();
    const size_t f = size_t(s.face);
    if (!fs.ok[f]) return 0;
    const float sc = fs.scale(s.face, s.size);
    float pen = 0;
    int prev = 0;
    bool any = false;
    auto put = [&](int g) {
        if (prev && g) pen += float(stbtt_GetGlyphKernAdvance(&fs.info[f], prev, g)) * sc;
        if (any) pen += s.tracking;
        fn(g, pen);
        int adv = 0, lsb = 0;
        stbtt_GetGlyphHMetrics(&fs.info[f], g, &adv, &lsb);
        pen += float(adv) * sc;
        prev = g;
        any = true;
    };
    for (size_t i = 0; i < text.size();) {
        const u32 cp = upper_cp(next_codepoint(text, i), s.upper);
        const int g = fs.glyph_index(s.face, cp);
        if (g < 0) {
            const int dot = fs.glyph_index(s.face, '.');
            for (int k = 0; k < 3; ++k) put(dot);
            continue;
        }
        put(g);
    }
    return pen;
}

}  // namespace

u32 next_codepoint(std::string_view s, size_t& i) {
    const u8 c = u8(s[i++]);
    if (c < 0x80) return c;
    int n = c >= 0xF0 ? 3 : c >= 0xE0 ? 2 : c >= 0xC0 ? 1 : -1;
    if (n < 0) return 0xFFFD;
    u32 cp = c & (0x3F >> n);
    for (int k = 0; k < n; ++k) {
        if (i >= s.size() || (u8(s[i]) & 0xC0) != 0x80) return 0xFFFD;
        cp = cp << 6 | (u8(s[i++]) & 0x3F);
    }
    return cp;
}

float text_width(const TextStyle& s, std::string_view text) {
    return layout(s, text, [](int, float) {});
}

float text_ascent(const TextStyle& s) {
    FontSet& fs = fonts();
    return fs.ok[size_t(s.face)] ? float(fs.ascent[size_t(s.face)]) * fs.scale(s.face, s.size) : 0;
}

float text_descent(const TextStyle& s) {
    FontSet& fs = fonts();
    return fs.ok[size_t(s.face)] ? -float(fs.descent[size_t(s.face)]) * fs.scale(s.face, s.size) : 0;
}

static float glyph_top(const TextStyle& s, u32 cp) {
    FontSet& fs = fonts();
    if (!fs.ok[size_t(s.face)]) return 0;
    int x0, y0, x1, y1;
    if (!stbtt_GetGlyphBox(&fs.info[size_t(s.face)], fs.glyph_index(s.face, cp), &x0, &y0, &x1, &y1)) return 0;
    return float(y1) * fs.scale(s.face, s.size);
}

float cap_height(const TextStyle& s) { return glyph_top(s, 'H'); }
float x_height(const TextStyle& s) { return glyph_top(s, 'x'); }

float draw_text(Canvas& c, const TextStyle& s, float x, float baseline, Color col, std::string_view text) {
    FontSet& fs = fonts();
    const int by = int(std::lround(baseline));
    return layout(s, text, [&](int g, float pen) {
        const float px = x + pen;
        const float fl = std::floor(px);
        int sub = int(std::lround((px - fl) * 4));
        int ix = int(fl);
        if (sub == 4) sub = 0, ++ix;
        const Glyph& gl = fs.glyph(s.face, s.size, g, sub);
        if (gl.m.w) c.mask(gl.m, ix + gl.x0, by + gl.y0, col);
    });
}

Mask text_mask(const TextStyle& s, std::string_view text, int& baseline_px) {
    FontSet& fs = fonts();
    Mask m;
    const float w = text_width(s, text);
    const int asc = int(std::ceil(text_ascent(s))), desc = int(std::ceil(text_descent(s)));
    m.w = int(std::ceil(w)) + 2, m.h = asc + desc + 1;
    m.a.assign(size_t(m.w) * size_t(m.h), 0);
    baseline_px = asc;
    layout(s, text, [&](int g, float pen) {
        const float fl = std::floor(pen);
        int sub = int(std::lround((pen - fl) * 4));
        int ix = int(fl);
        if (sub == 4) sub = 0, ++ix;
        const Glyph& gl = fs.glyph(s.face, s.size, g, sub);
        for (int j = 0; j < gl.m.h; ++j)
            for (int i = 0; i < gl.m.w; ++i) {
                const int dx = ix + gl.x0 + i, dy = asc + gl.y0 + j;
                if (dx < 0 || dy < 0 || dx >= m.w || dy >= m.h) continue;
                u8& d = m.a[size_t(dy) * size_t(m.w) + size_t(dx)];
                d = u8(std::min(255, int(d) + int(gl.m.a[size_t(j) * size_t(gl.m.w) + size_t(i)])));
            }
    });
    return m;
}

namespace {

/// Byte offsets of each code point's start, plus the end.
std::vector<size_t> cp_starts(std::string_view t) {
    std::vector<size_t> out;
    for (size_t i = 0; i < t.size();) {
        out.push_back(i);
        next_codepoint(t, i);
    }
    out.push_back(t.size());
    return out;
}

std::string_view trim_right(std::string_view v) {
    while (!v.empty() && v.back() == ' ') v.remove_suffix(1);
    return v;
}

}  // namespace

std::string elide(const TextStyle& s, std::string_view text, float max_w, Elide where) {
    if (text_width(s, text) <= max_w) return std::string(text);
    static constexpr std::string_view kDots = "\xE2\x80\xA6";  // U+2026
    const std::vector<size_t> at = cp_starts(text);
    const size_t n = at.size() - 1;
    if (where == Elide::End) {
        for (size_t k = n; k-- > 0;) {
            std::string out(trim_right(text.substr(0, at[k])));
            out += kDots;
            if (text_width(s, out) <= max_w || k == 0) return out;
        }
    } else {
        for (size_t keep = n; keep-- > 0;) {
            const size_t head = (keep + 1) / 2, tail = keep / 2;
            std::string out(text.substr(0, at[head]));
            out += kDots;
            out += text.substr(at[n - tail]);
            if (text_width(s, out) <= max_w || keep == 0) return out;
        }
    }
    return std::string(kDots);
}

float fit_size(TextStyle s, std::string_view text, float max_w, std::initializer_list<float> sizes) {
    float last = s.size;
    for (float z : sizes) {
        s.size = last = z;
        if (text_width(s, text) <= max_w) return z;
    }
    return last;
}

bool wrap(const TextStyle& s, std::string_view text, float max_w, int max_lines, std::vector<std::string>& out) {
    out.clear();
    std::string line;
    size_t i = 0;
    while (i < text.size()) {
        size_t j = text.find(' ', i);
        if (j == std::string_view::npos) j = text.size();
        const std::string_view word = text.substr(i, j - i);
        std::string cand = line.empty() ? std::string(word) : line + " " + std::string(word);
        if (text_width(s, cand) <= max_w || line.empty()) {
            line = std::move(cand);
        } else {
            out.push_back(line);
            line = std::string(word);
        }
        i = j + 1;
    }
    if (!line.empty()) out.push_back(line);
    if (int(out.size()) > max_lines) return false;
    for (const std::string& l : out)
        if (text_width(s, l) > max_w) return false;
    return true;
}

}  // namespace ps2::ui
