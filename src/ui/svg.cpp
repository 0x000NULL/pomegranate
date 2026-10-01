#include "ui/svg.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <numbers>

namespace ps2::ui {

namespace {

bool parse_color(std::string_view v, bool& has, Color& c) {
    if (v == "none") {
        has = false;
        return true;
    }
    if (v.size() == 7 && v[0] == '#') {
        u32 hex = 0;
        for (size_t i = 1; i < 7; ++i) {
            const char ch = v[i];
            const int d = ch >= '0' && ch <= '9' ? ch - '0'
                          : ch >= 'a' && ch <= 'f' ? ch - 'a' + 10
                          : ch >= 'A' && ch <= 'F' ? ch - 'A' + 10
                                                   : -1;
            if (d < 0) return false;
            hex = hex << 4 | u32(d);
        }
        has = true;
        c = rgb(hex);
        return true;
    }
    return false;
}

float num(std::string_view v) {
    std::string s(v);
    return std::strtof(s.c_str(), nullptr);
}

/// Path-data tokenizer: commands and numbers (with the SVG rules that a
/// sign or a second '.' starts a new number).
struct Lexer {
    std::string_view s;
    size_t i = 0;
    void skip() {
        while (i < s.size() && (std::isspace(u8(s[i])) || s[i] == ',')) ++i;
    }
    bool at_number() {
        skip();
        return i < s.size() && (std::isdigit(u8(s[i])) || s[i] == '-' || s[i] == '+' || s[i] == '.');
    }
    bool number(float& out) {
        if (!at_number()) return false;
        const size_t st = i;
        if (s[i] == '-' || s[i] == '+') ++i;
        bool dot = false;
        while (i < s.size() && (std::isdigit(u8(s[i])) || (s[i] == '.' && !dot))) {
            if (s[i] == '.') dot = true;
            ++i;
        }
        if (i < s.size() && (s[i] == 'e' || s[i] == 'E')) {
            ++i;
            if (i < s.size() && (s[i] == '-' || s[i] == '+')) ++i;
            while (i < s.size() && std::isdigit(u8(s[i]))) ++i;
        }
        out = num(s.substr(st, i - st));
        return i > st;
    }
};

/// SVG elliptical arc (endpoint parameterization, SVG 1.1 appendix F.6),
/// emitted as cubics of at most a quarter turn each.
void arc_to(Path& out, float x1, float y1, float rx, float ry, float rot_deg, bool large, bool sweep, float x2,
            float y2, float sc, float ox, float oy) {
    auto X = [&](float x) { return x * sc + ox; };
    auto Y = [&](float y) { return y * sc + oy; };
    rx = std::fabs(rx), ry = std::fabs(ry);
    if (rx == 0 || ry == 0 || (x1 == x2 && y1 == y2)) {
        out.line_to(X(x2), Y(y2));
        return;
    }
    const float pi = std::numbers::pi_v<float>;
    const float phi = rot_deg * pi / 180, cp = std::cos(phi), sp = std::sin(phi);
    const float dx = (x1 - x2) / 2, dy = (y1 - y2) / 2;
    const float x1p = cp * dx + sp * dy, y1p = -sp * dx + cp * dy;
    const float lam = (x1p * x1p) / (rx * rx) + (y1p * y1p) / (ry * ry);
    if (lam > 1) {
        const float s = std::sqrt(lam);
        rx *= s, ry *= s;
    }
    const float num = rx * rx * ry * ry - rx * rx * y1p * y1p - ry * ry * x1p * x1p;
    const float den = rx * rx * y1p * y1p + ry * ry * x1p * x1p;
    float co = den > 0 ? std::sqrt(std::max(0.0f, num / den)) : 0;
    if (large == sweep) co = -co;
    const float cxp = co * rx * y1p / ry, cyp = -co * ry * x1p / rx;
    const float ccx = cp * cxp - sp * cyp + (x1 + x2) / 2, ccy = sp * cxp + cp * cyp + (y1 + y2) / 2;
    auto ang = [](float ux, float uy, float vx, float vy) {
        return std::atan2(ux * vy - uy * vx, ux * vx + uy * vy);
    };
    const float t1 = ang(1, 0, (x1p - cxp) / rx, (y1p - cyp) / ry);
    float dt = ang((x1p - cxp) / rx, (y1p - cyp) / ry, (-x1p - cxp) / rx, (-y1p - cyp) / ry);
    if (!sweep && dt > 0) dt -= 2 * pi;
    if (sweep && dt < 0) dt += 2 * pi;
    const int segs = std::max(1, int(std::ceil(std::fabs(dt) / (pi / 2) - 1e-4f)));
    const float step = dt / float(segs), k = 4.0f / 3 * std::tan(step / 4);
    float t = t1;
    for (int i = 0; i < segs; ++i) {
        const float c0 = std::cos(t), s0 = std::sin(t), c1 = std::cos(t + step), s1 = std::sin(t + step);
        // Points on the unit circle, scaled by the radii, rotated by phi.
        auto px = [&](float ux, float uy) { return ccx + cp * rx * ux - sp * ry * uy; };
        auto py = [&](float ux, float uy) { return ccy + sp * rx * ux + cp * ry * uy; };
        out.cubic_to(X(px(c0 - k * s0, s0 + k * c0)), Y(py(c0 - k * s0, s0 + k * c0)), X(px(c1 + k * s1, s1 - k * c1)),
                     Y(py(c1 + k * s1, s1 - k * c1)), X(px(c1, s1)), Y(py(c1, s1)));
        t += step;
    }
}

}  // namespace

bool svg_path(std::string_view d, float sc, float ox, float oy, Path& out) {
    Lexer lx{d};
    float cx = 0, cy = 0, sx = 0, sy = 0;     // current point and subpath start (SVG units)
    float lcx = 0, lcy = 0;                   // last cubic control point (for S)
    char cmd = 0, prev = 0;
    auto X = [&](float x) { return x * sc + ox; };
    auto Y = [&](float y) { return y * sc + oy; };
    while (true) {
        lx.skip();
        if (lx.i >= d.size()) return true;
        if (std::isalpha(u8(d[lx.i]))) {
            cmd = d[lx.i++];
        } else if (!cmd) {
            return false;
        }
        const bool rel = std::islower(u8(cmd)) != 0;
        const char C = char(std::toupper(u8(cmd)));
        const float bx = rel ? cx : 0, by = rel ? cy : 0;
        float a[6];
        auto read = [&](int n) {
            for (int k = 0; k < n; ++k)
                if (!lx.number(a[k])) return false;
            return true;
        };
        switch (C) {
        case 'Z':
            out.close();
            cx = sx, cy = sy;
            prev = 'Z';
            cmd = 0;
            continue;
        case 'M':
            if (!read(2)) return false;
            cx = bx + a[0], cy = by + a[1];
            sx = cx, sy = cy;
            out.move_to(X(cx), Y(cy));
            cmd = rel ? 'l' : 'L';  // further pairs are line-tos
            break;
        case 'L':
            if (!read(2)) return false;
            cx = bx + a[0], cy = by + a[1];
            out.line_to(X(cx), Y(cy));
            break;
        case 'H':
            if (!read(1)) return false;
            cx = bx + a[0];
            out.line_to(X(cx), Y(cy));
            break;
        case 'V':
            if (!read(1)) return false;
            cy = (rel ? cy : 0) + a[0];
            out.line_to(X(cx), Y(cy));
            break;
        case 'C':
            if (!read(6)) return false;
            out.cubic_to(X(bx + a[0]), Y(by + a[1]), X(bx + a[2]), Y(by + a[3]), X(bx + a[4]), Y(by + a[5]));
            lcx = bx + a[2], lcy = by + a[3];
            cx = bx + a[4], cy = by + a[5];
            break;
        case 'S': {
            if (!read(4)) return false;
            const bool smooth = prev == 'C' || prev == 'S';
            const float c1x = smooth ? 2 * cx - lcx : cx, c1y = smooth ? 2 * cy - lcy : cy;
            out.cubic_to(X(c1x), Y(c1y), X(bx + a[0]), Y(by + a[1]), X(bx + a[2]), Y(by + a[3]));
            lcx = bx + a[0], lcy = by + a[1];
            cx = bx + a[2], cy = by + a[3];
            break;
        }
        case 'A': {
            // rx ry x-axis-rotation large-arc-flag sweep-flag x y (flags may
            // be written without separators).
            float rx, ry, rot, fa, fs, ex, ey;
            if (!lx.number(rx) || !lx.number(ry) || !lx.number(rot)) return false;
            lx.skip();
            if (lx.i >= d.size()) return false;
            fa = float(d[lx.i++] == '1');
            lx.skip();
            if (lx.i >= d.size()) return false;
            fs = float(d[lx.i++] == '1');
            if (!lx.number(ex) || !lx.number(ey)) return false;
            ex += bx, ey += by;
            arc_to(out, cx, cy, rx, ry, rot, fa != 0, fs != 0, ex, ey, sc, ox, oy);
            cx = ex, cy = ey;
            break;
        }
        case 'Q':
            if (!read(4)) return false;
            out.quad_to(X(bx + a[0]), Y(by + a[1]), X(bx + a[2]), Y(by + a[3]));
            cx = bx + a[2], cy = by + a[3];
            break;
        default:
            return false;
        }
        prev = C;
    }
}

Svg parse_svg(std::string_view t) {
    Svg svg;
    bool def_fill = true, def_stroke = false;
    Color fill_c = rgb(0x000000), stroke_c{};
    float def_sw = 1;
    size_t i = 0;
    while ((i = t.find('<', i)) != std::string_view::npos) {
        if (t.substr(i, 4) == "<!--") {
            const size_t e = t.find("-->", i);
            if (e == std::string_view::npos) break;
            i = e + 3;
            continue;
        }
        const size_t e = t.find('>', i);
        if (e == std::string_view::npos) break;
        std::string_view tag = t.substr(i + 1, e - i - 1);
        i = e + 1;
        if (tag.empty() || tag[0] == '/' || tag[0] == '?') continue;
        size_t n = 0;
        while (n < tag.size() && !std::isspace(u8(tag[n])) && tag[n] != '/') ++n;
        const std::string_view name = tag.substr(0, n);
        // Attributes: name="value".
        auto attr = [&](std::string_view key, std::string_view& out) {
            size_t p = 0;
            while ((p = tag.find(key, p)) != std::string_view::npos) {
                const bool start = p > 0 && std::isspace(u8(tag[p - 1]));
                const size_t q = p + key.size();
                if (start && q + 1 < tag.size() && tag[q] == '=' && tag[q + 1] == '"') {
                    const size_t z = tag.find('"', q + 2);
                    if (z == std::string_view::npos) return false;
                    out = tag.substr(q + 2, z - q - 2);
                    return true;
                }
                p = q;
            }
            return false;
        };
        auto f = [&](std::string_view key, float dflt) {
            std::string_view v;
            return attr(key, v) ? num(v) : dflt;
        };
        std::string_view v;
        if (name == "svg") {
            svg.width = f("width", 0), svg.height = f("height", 0);
            if (attr("fill", v)) parse_color(v, def_fill, fill_c);
            if (attr("stroke", v)) parse_color(v, def_stroke, stroke_c);
            def_sw = f("stroke-width", 1);
            continue;
        }
        SvgShape s;
        if (name == "rect") {
            s.kind = SvgShape::Kind::Rect;
            s.x = f("x", 0), s.y = f("y", 0), s.w = f("width", 0), s.h = f("height", 0), s.rx = f("rx", 0);
        } else if (name == "circle") {
            s.kind = SvgShape::Kind::Circle;
            s.x = f("cx", 0), s.y = f("cy", 0), s.rx = f("r", 0);
        } else if (name == "path") {
            s.kind = SvgShape::Kind::Path;
            if (attr("d", v)) s.d = std::string(v);
        } else {
            continue;
        }
        s.has_fill = def_fill, s.fill = fill_c;
        s.has_stroke = def_stroke, s.stroke = stroke_c;
        s.stroke_width = def_sw;
        if (attr("fill", v)) parse_color(v, s.has_fill, s.fill);
        if (attr("stroke", v)) parse_color(v, s.has_stroke, s.stroke);
        s.stroke_width = f("stroke-width", s.stroke_width);
        if (attr("stroke-linecap", v) && v == "round") s.cap = Cap::Round;
        svg.shapes.push_back(std::move(s));
    }
    return svg;
}

void draw_svg(Canvas& c, const Svg& svg, float x, float y, float scale) {
    for (const SvgShape& s : svg.shapes) {
        Path p;
        switch (s.kind) {
        case SvgShape::Kind::Rect:
            p.rrect({x + s.x * scale, y + s.y * scale, s.w * scale, s.h * scale}, s.rx * scale);
            break;
        case SvgShape::Kind::Circle:
            p.circle(x + s.x * scale, y + s.y * scale, s.rx * scale);
            break;
        case SvgShape::Kind::Path:
            svg_path(s.d, scale, x, y, p);
            break;
        }
        if (s.has_fill) c.fill(p, s.fill);
        if (s.has_stroke) c.stroke(p, s.stroke_width * scale, s.stroke, s.cap);
    }
}

}  // namespace ps2::ui

#include <map>

#include "ui/assets.h"

namespace ps2::ui {

const Svg& embedded_svg(std::string_view name) {
    static std::map<std::string, Svg, std::less<>> cache;
    auto it = cache.find(name);
    if (it != cache.end()) return it->second;
    const Blob b = asset(name);
    Svg s = b.data ? parse_svg(std::string_view(reinterpret_cast<const char*>(b.data), b.size)) : Svg{};
    return cache.emplace(std::string(name), std::move(s)).first->second;
}

}  // namespace ps2::ui
