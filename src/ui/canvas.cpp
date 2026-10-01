#include "ui/canvas.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ps2::ui {

namespace {

constexpr float kPi = std::numbers::pi_v<float>;
constexpr float kKappa = 0.5522847498f;  // cubic approximation of a quarter circle

float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

u32 pack(float r, float g, float b, float a) {
    auto q = [](float v) { return u32(clampf(v, 0, 255) + 0.5f); };
    return q(r) | q(g) << 8 | q(b) << 16 | q(a) << 24;
}

/// Adds one polygon edge's signed area to the accumulation rows. `acc` has
/// `stride` = W + 2 cells per row and H rows; x is clamped to [0, W] per
/// row, which keeps the area to the right of the edge exact for every
/// visible cell.
void accum_line(float* acc, int stride, int H, float W, Pt p0, Pt p1) {
    if (p0.y == p1.y) return;
    float dir = 1;
    if (p0.y > p1.y) {
        std::swap(p0, p1);
        dir = -1;
    }
    const float dxdy = (p1.x - p0.x) / (p1.y - p0.y);
    const int ys = std::max(0, int(std::floor(p0.y)));
    const int ye = std::min(H, int(std::ceil(p1.y)));
    for (int y = ys; y < ye; ++y) {
        const float ya = std::max(float(y), p0.y), yb = std::min(float(y + 1), p1.y);
        if (yb <= ya) continue;
        const float d = (yb - ya) * dir;
        const float xa = clampf(p0.x + (ya - p0.y) * dxdy, 0, W);
        const float xb = clampf(p0.x + (yb - p0.y) * dxdy, 0, W);
        const float x0 = std::min(xa, xb), x1 = std::max(xa, xb);
        float* row = acc + size_t(y) * size_t(stride);
        const float x0f = std::floor(x0);
        const int x0i = int(x0f);
        const int x1i = int(std::ceil(x1));
        if (x1i <= x0i + 1) {
            const float xm = 0.5f * (xa + xb) - x0f;
            row[x0i] += d - d * xm;
            row[x0i + 1] += d * xm;
        } else {
            const float s = 1.0f / (x1 - x0);
            const float fx0 = x0 - x0f;
            const float a0 = 0.5f * s * (1 - fx0) * (1 - fx0);
            const float fx1 = x1 - float(x1i) + 1;
            const float am = 0.5f * s * fx1 * fx1;
            row[x0i] += d * a0;
            if (x1i == x0i + 2) {
                row[x0i + 1] += d * (1 - a0 - am);
            } else {
                const float a1 = s * (1.5f - fx0);
                row[x0i + 1] += d * (a1 - a0);
                for (int xi = x0i + 2; xi < x1i - 1; ++xi) row[xi] += d * s;
                const float a2 = a1 + float(x1i - x0i - 3) * s;
                row[x1i - 1] += d * (1 - a2 - am);
            }
            row[x1i] += d * am;
        }
    }
}

struct V {
    float x, y;
};
V sub(Pt a, Pt b) { return {a.x - b.x, a.y - b.y}; }
float len(V v) { return std::sqrt(v.x * v.x + v.y * v.y); }

/// Removes repeated points (and the closing duplicate of a closed contour).
std::vector<Pt> clean(const std::vector<Pt>& in, bool closed) {
    std::vector<Pt> out;
    out.reserve(in.size());
    for (const Pt& p : in)
        if (out.empty() || std::fabs(p.x - out.back().x) > 1e-4f || std::fabs(p.y - out.back().y) > 1e-4f)
            out.push_back(p);
    if (closed && out.size() > 1 && std::fabs(out.front().x - out.back().x) <= 1e-4f &&
        std::fabs(out.front().y - out.back().y) <= 1e-4f)
        out.pop_back();
    return out;
}

/// One side of a stroke: the points offset by `hw` along the left normal of
/// travel, miter joins (limit 4) or bevels.
void offset_side(const std::vector<Pt>& p, bool closed, float hw, std::vector<Pt>& out) {
    const size_t n = p.size();
    auto normal = [&](size_t i, size_t j) {
        V d = sub(p[j], p[i]);
        float l = len(d);
        return V{-d.y / l, d.x / l};
    };
    for (size_t i = 0; i < n; ++i) {
        const bool first = i == 0, last = i + 1 == n;
        if (!closed && (first || last)) {
            V nn = first ? normal(0, 1) : normal(n - 2, n - 1);
            out.push_back({p[i].x + nn.x * hw, p[i].y + nn.y * hw});
            continue;
        }
        V n0 = normal((i + n - 1) % n, i), n1 = normal(i, (i + 1) % n);
        V m{n0.x + n1.x, n0.y + n1.y};
        float ml = len(m);
        float cosh = ml > 1e-6f ? (m.x * n0.x + m.y * n0.y) / ml : 0;
        if (cosh > 0.25f) {  // miter length / half width = 1 / cosh <= 4
            float k = hw / (cosh * ml);
            out.push_back({p[i].x + m.x * k, p[i].y + m.y * k});
        } else {
            out.push_back({p[i].x + n0.x * hw, p[i].y + n0.y * hw});
            out.push_back({p[i].x + n1.x * hw, p[i].y + n1.y * hw});
        }
    }
}

void round_cap(Pt c, V from, float hw, std::vector<Pt>& out) {
    // Half circle from `c + from*hw` turning towards the travel direction.
    const float a0 = std::atan2(from.y, from.x);
    const int steps = std::max(4, int(std::ceil(hw * 3.0f)));
    for (int i = 1; i < steps; ++i) {
        float a = a0 - kPi * float(i) / float(steps);
        out.push_back({c.x + std::cos(a) * hw, c.y + std::sin(a) * hw});
    }
}

}  // namespace

// ---- Path -----------------------------------------------------------------

Path::Contour& Path::current() {
    if (!open_) {
        contours_.push_back({{cur_}, false});
        start_ = cur_;
        open_ = true;
    }
    return contours_.back();
}

Path& Path::move_to(float x, float y) {
    open_ = false;
    cur_ = {x, y};
    return *this;
}

Path& Path::line_to(float x, float y) {
    current().pts.push_back({x, y});
    cur_ = {x, y};
    return *this;
}

Path& Path::cubic_to(float x1, float y1, float x2, float y2, float x, float y) {
    Contour& c = current();
    const Pt p0 = cur_;
    const float ddx = std::max(std::fabs(p0.x - 2 * x1 + x2), std::fabs(x1 - 2 * x2 + x));
    const float ddy = std::max(std::fabs(p0.y - 2 * y1 + y2), std::fabs(y1 - 2 * y2 + y));
    const float dd = std::sqrt(ddx * ddx + ddy * ddy);
    const int n = std::clamp(int(std::ceil(std::sqrt(0.75f * dd / kFlatness))), 1, 256);
    for (int i = 1; i <= n; ++i) {
        const float t = float(i) / float(n), u = 1 - t;
        const float b0 = u * u * u, b1 = 3 * u * u * t, b2 = 3 * u * t * t, b3 = t * t * t;
        c.pts.push_back({b0 * p0.x + b1 * x1 + b2 * x2 + b3 * x, b0 * p0.y + b1 * y1 + b2 * y2 + b3 * y});
    }
    cur_ = {x, y};
    return *this;
}

Path& Path::quad_to(float x1, float y1, float x, float y) {
    const Pt p0 = cur_;
    return cubic_to(p0.x + 2.0f / 3 * (x1 - p0.x), p0.y + 2.0f / 3 * (y1 - p0.y), x + 2.0f / 3 * (x1 - x),
                    y + 2.0f / 3 * (y1 - y), x, y);
}

Path& Path::close() {
    if (open_) {
        contours_.back().closed = true;
        cur_ = start_;
        open_ = false;
    }
    return *this;
}

Path& Path::rect(Rect r) {
    return move_to(r.x, r.y).line_to(r.r(), r.y).line_to(r.r(), r.b()).line_to(r.x, r.b()).close();
}

Path& Path::rrect(Rect r, float radius) { return rrect4(r, radius, radius, radius, radius); }

Path& Path::rrect4(Rect r, float tl, float tr, float br, float bl) {
    const float lim = std::min(r.w, r.h) * 0.5f;
    tl = std::min(tl, lim), tr = std::min(tr, lim), br = std::min(br, lim), bl = std::min(bl, lim);
    move_to(r.x + tl, r.y);
    line_to(r.r() - tr, r.y);
    if (tr > 0) cubic_to(r.r() - tr * (1 - kKappa), r.y, r.r(), r.y + tr * (1 - kKappa), r.r(), r.y + tr);
    line_to(r.r(), r.b() - br);
    if (br > 0) cubic_to(r.r(), r.b() - br * (1 - kKappa), r.r() - br * (1 - kKappa), r.b(), r.r() - br, r.b());
    line_to(r.x + bl, r.b());
    if (bl > 0) cubic_to(r.x + bl * (1 - kKappa), r.b(), r.x, r.b() - bl * (1 - kKappa), r.x, r.b() - bl);
    line_to(r.x, r.y + tl);
    if (tl > 0) cubic_to(r.x, r.y + tl * (1 - kKappa), r.x + tl * (1 - kKappa), r.y, r.x + tl, r.y);
    return close();
}

Path& Path::ellipse(float cx, float cy, float rx, float ry) {
    const float kx = rx * kKappa, ky = ry * kKappa;
    move_to(cx + rx, cy);
    cubic_to(cx + rx, cy + ky, cx + kx, cy + ry, cx, cy + ry);
    cubic_to(cx - kx, cy + ry, cx - rx, cy + ky, cx - rx, cy);
    cubic_to(cx - rx, cy - ky, cx - kx, cy - ry, cx, cy - ry);
    cubic_to(cx + kx, cy - ry, cx + rx, cy - ky, cx + rx, cy);
    return close();
}

Path& Path::polygon(std::initializer_list<Pt> pts) {
    bool first = true;
    for (const Pt& p : pts) {
        if (first) move_to(p.x, p.y);
        else line_to(p.x, p.y);
        first = false;
    }
    return close();
}

Path Path::transformed(float a, float b, float c, float d, float e, float f) const {
    Path out;
    out.contours_ = contours_;
    for (Contour& ct : out.contours_)
        for (Pt& p : ct.pts) p = {a * p.x + c * p.y + e, b * p.x + d * p.y + f};
    return out;
}

// ---- Image ----------------------------------------------------------------

Image resize_area(const Image& src, int w, int h) {
    Image out;
    if (src.empty() || w <= 0 || h <= 0) return out;
    out.w = w, out.h = h;
    out.px.resize(size_t(w) * size_t(h));
    // Horizontal pass into floats, then vertical.
    std::vector<float> tmp(size_t(w) * size_t(src.h) * 4, 0.0f);
    const double sx = double(src.w) / w, sy = double(src.h) / h;
    for (int x = 0; x < w; ++x) {
        const double a = x * sx, b = (x + 1) * sx;
        for (int y = 0; y < src.h; ++y) {
            double acc[4] = {0, 0, 0, 0};
            for (int s = int(a); s < src.w && s < b; ++s) {
                const double wgt = std::min(b, double(s + 1)) - std::max(a, double(s));
                if (wgt <= 0) continue;
                const u32 p = src.px[size_t(y) * size_t(src.w) + size_t(s)];
                for (int ch = 0; ch < 4; ++ch) acc[ch] += wgt * double((p >> (8 * ch)) & 0xFF);
            }
            for (int ch = 0; ch < 4; ++ch) tmp[(size_t(y) * size_t(w) + size_t(x)) * 4 + size_t(ch)] = float(acc[ch] / sx);
        }
    }
    for (int y = 0; y < h; ++y) {
        const double a = y * sy, b = (y + 1) * sy;
        for (int x = 0; x < w; ++x) {
            double acc[4] = {0, 0, 0, 0};
            for (int s = int(a); s < src.h && s < b; ++s) {
                const double wgt = std::min(b, double(s + 1)) - std::max(a, double(s));
                if (wgt <= 0) continue;
                for (int ch = 0; ch < 4; ++ch) acc[ch] += wgt * tmp[(size_t(s) * size_t(w) + size_t(x)) * 4 + size_t(ch)];
            }
            out.px[size_t(y) * size_t(w) + size_t(x)] =
                pack(float(acc[0] / sy), float(acc[1] / sy), float(acc[2] / sy), float(acc[3] / sy));
        }
    }
    return out;
}

// ---- Canvas ---------------------------------------------------------------

Canvas::Canvas(int w, int h) { resize(w, h); }

void Canvas::resize(int w, int h) {
    w_ = std::max(0, w), h_ = std::max(0, h);
    px_.assign(size_t(w_) * size_t(h_), 0xFF000000u);
    clips_.clear();
}

void Canvas::push_clip(Rect r) {
    Rect c = clip();
    const float x0 = std::max(c.x, r.x), y0 = std::max(c.y, r.y);
    const float x1 = std::min(c.r(), r.r()), y1 = std::min(c.b(), r.b());
    clips_.push_back({x0, y0, std::max(0.0f, x1 - x0), std::max(0.0f, y1 - y0)});
}

void Canvas::pop_clip() {
    if (!clips_.empty()) clips_.pop_back();
}

Rect Canvas::clip() const {
    return clips_.empty() ? Rect{0, 0, float(w_), float(h_)} : clips_.back();
}

void Canvas::clear(Color c) {
    std::fill(px_.begin(), px_.end(), u32(c.r) | u32(c.g) << 8 | u32(c.b) << 16 | u32(c.a) << 24);
}

void Canvas::clear_rect(Rect r, Color c) {
    const Rect cl = clip();
    const int x0 = std::max({0, int(std::floor(r.x)), int(std::floor(cl.x))});
    const int y0 = std::max({0, int(std::floor(r.y)), int(std::floor(cl.y))});
    const int x1 = std::min({w_, int(std::ceil(r.r())), int(std::ceil(cl.r()))});
    const int y1 = std::min({h_, int(std::ceil(r.b())), int(std::ceil(cl.b()))});
    const u32 v = u32(c.r) | u32(c.g) << 8 | u32(c.b) << 16 | u32(c.a) << 24;
    for (int y = y0; y < y1; ++y)
        for (int x = x0; x < x1; ++x) px_[size_t(y) * size_t(w_) + size_t(x)] = v;
}

void Canvas::blend(int x, int y, Color c, float cov) {
    const float sa = cov * float(c.a) * (1.0f / 255);
    if (sa <= 1.0f / 512) return;
    u32& d = px_[size_t(y) * size_t(w_) + size_t(x)];
    if (sa >= 1.0f - 1.0f / 512) {
        d = u32(c.r) | u32(c.g) << 8 | u32(c.b) << 16 | 0xFF000000u;
        return;
    }
    const float da = float(d >> 24) * (1.0f / 255);
    const float oa = sa + da * (1 - sa);
    const float kd = da * (1 - sa) / oa, ks = sa / oa;
    d = pack(float(c.r) * ks + float(d & 0xFF) * kd, float(c.g) * ks + float((d >> 8) & 0xFF) * kd,
             float(c.b) * ks + float((d >> 16) & 0xFF) * kd, oa * 255);
}

void Canvas::fill_polys(const std::vector<std::vector<Pt>>& polys, Color c) {
    float bx0 = 1e30f, by0 = 1e30f, bx1 = -1e30f, by1 = -1e30f;
    for (const auto& p : polys)
        for (const Pt& q : p) {
            bx0 = std::min(bx0, q.x), by0 = std::min(by0, q.y);
            bx1 = std::max(bx1, q.x), by1 = std::max(by1, q.y);
        }
    const Rect cl = clip();
    const int x0 = std::max(int(std::floor(std::max(bx0, cl.x))), 0);
    const int y0 = std::max(int(std::floor(std::max(by0, cl.y))), 0);
    const int x1 = std::min(int(std::ceil(std::min(bx1, cl.r()))), w_);
    const int y1 = std::min(int(std::ceil(std::min(by1, cl.b()))), h_);
    if (x1 <= x0 || y1 <= y0) return;
    const int W = x1 - x0, H = y1 - y0, stride = W + 2;
    acc_.assign(size_t(stride) * size_t(H), 0.0f);
    for (const auto& p : polys) {
        const size_t n = p.size();
        if (n < 3) continue;
        for (size_t i = 0; i < n; ++i) {
            const Pt a = p[i], b = p[(i + 1) % n];
            accum_line(acc_.data(), stride, H, float(W), {a.x - float(x0), a.y - float(y0)},
                       {b.x - float(x0), b.y - float(y0)});
        }
    }
    for (int y = 0; y < H; ++y) {
        float sum = 0;
        const float* row = acc_.data() + size_t(y) * size_t(stride);
        for (int x = 0; x < W; ++x) {
            sum += row[x];
            const float cov = std::min(1.0f, std::fabs(sum));
            if (cov > 0) blend(x0 + x, y0 + y, c, cov);
        }
    }
}

void Canvas::fill(const Path& p, Color c) {
    std::vector<std::vector<Pt>> polys;
    for (const auto& ct : p.contours()) polys.push_back(ct.pts);
    fill_polys(polys, c);
}

void Canvas::stroke(const Path& p, float width, Color c, Cap cap) {
    const float hw = width * 0.5f;
    std::vector<std::vector<Pt>> polys;
    for (const auto& ct : p.contours()) {
        std::vector<Pt> pts = clean(ct.pts, ct.closed);
        if (pts.size() < 2) {
            if (!pts.empty() && cap == Cap::Round) {
                Path dot;
                dot.circle(pts[0].x, pts[0].y, hw);
                polys.push_back(dot.contours()[0].pts);
            }
            continue;
        }
        if (ct.closed && pts.size() >= 3) {
            std::vector<Pt> outer, inner;
            offset_side(pts, true, hw, outer);
            offset_side(pts, true, -hw, inner);
            std::reverse(inner.begin(), inner.end());
            polys.push_back(std::move(outer));
            polys.push_back(std::move(inner));
            continue;
        }
        std::vector<Pt> left, right, poly;
        offset_side(pts, false, hw, left);
        std::vector<Pt> rev(pts.rbegin(), pts.rend());
        offset_side(rev, false, hw, right);
        poly = left;
        if (cap == Cap::Round) {
            V d = sub(pts.back(), pts[pts.size() - 2]);
            float l = len(d);
            round_cap(pts.back(), {-d.y / l, d.x / l}, hw, poly);
        }
        poly.insert(poly.end(), right.begin(), right.end());
        if (cap == Cap::Round) {
            V d = sub(pts[0], pts[1]);
            float l = len(d);
            round_cap(pts[0], {-d.y / l, d.x / l}, hw, poly);
        }
        polys.push_back(std::move(poly));
    }
    fill_polys(polys, c);
}

void Canvas::fill_rect(Rect r, Color c) {
    const Rect cl = clip();
    const float rx0 = std::max(r.x, cl.x), ry0 = std::max(r.y, cl.y);
    const float rx1 = std::min(r.r(), cl.r()), ry1 = std::min(r.b(), cl.b());
    if (rx1 <= rx0 || ry1 <= ry0) return;
    const int x0 = std::max(0, int(std::floor(rx0))), x1 = std::min(w_, int(std::ceil(rx1)));
    const int y0 = std::max(0, int(std::floor(ry0))), y1 = std::min(h_, int(std::ceil(ry1)));
    for (int y = y0; y < y1; ++y) {
        const float cy = std::min(ry1, float(y + 1)) - std::max(ry0, float(y));
        for (int x = x0; x < x1; ++x) {
            const float cx = std::min(rx1, float(x + 1)) - std::max(rx0, float(x));
            blend(x, y, c, cx * cy);
        }
    }
}

void Canvas::stroke_rect(Rect r, float width, Color c) {
    if (width * 2 >= r.w || width * 2 >= r.h) {
        fill_rect(r, c);
        return;
    }
    fill_rect({r.x, r.y, r.w, width}, c);
    fill_rect({r.x, r.b() - width, r.w, width}, c);
    fill_rect({r.x, r.y + width, width, r.h - 2 * width}, c);
    fill_rect({r.r() - width, r.y + width, width, r.h - 2 * width}, c);
}

void Canvas::line(float x0, float y0, float x1, float y1, float width, Color c, Cap cap) {
    Path p;
    p.move_to(x0, y0).line_to(x1, y1);
    stroke(p, width, c, cap);
}

void Canvas::image(const Image& img0, Rect dst, const ImageOpts& o) {
    if (img0.empty() || dst.w <= 0 || dst.h <= 0) return;
    Image scaled;
    const Image* img = &img0;
    if (dst.w < float(img0.w) * 0.5f || dst.h < float(img0.h) * 0.5f) {
        scaled = resize_area(img0, std::max(1, int(std::lround(dst.w))), std::max(1, int(std::lround(dst.h))));
        img = &scaled;
    }
    const float rad = o.degrees * kPi / 180.0f;
    const float cs = std::cos(rad), sn = std::sin(rad);
    const float cx = dst.cx(), cy = dst.cy();
    // Bounding box of the rotated rect.
    const float hw = dst.w * 0.5f, hh = dst.h * 0.5f;
    const float ex = std::fabs(hw * cs) + std::fabs(hh * sn), ey = std::fabs(hw * sn) + std::fabs(hh * cs);
    const Rect cl = clip();
    const int x0 = std::max({0, int(std::floor(cx - ex - 1)), int(std::floor(cl.x))});
    const int y0 = std::max({0, int(std::floor(cy - ey - 1)), int(std::floor(cl.y))});
    const int x1 = std::min({w_, int(std::ceil(cx + ex + 1)), int(std::ceil(cl.r()))});
    const int y1 = std::min({h_, int(std::ceil(cy + ey + 1)), int(std::ceil(cl.b()))});
    const float su = float(img->w) / dst.w, sv = float(img->h) / dst.h;
    auto at = [&](int x, int y) {
        x = std::clamp(x, 0, img->w - 1), y = std::clamp(y, 0, img->h - 1);
        return img->px[size_t(y) * size_t(img->w) + size_t(x)];
    };
    for (int y = y0; y < y1; ++y) {
        for (int x = x0; x < x1; ++x) {
            const float qx = float(x) + 0.5f - cx, qy = float(y) + 0.5f - cy;
            // Inverse rotation into the rect's frame.
            const float lx = qx * cs + qy * sn + hw, ly = -qx * sn + qy * cs + hh;
            float cov = clampf(std::min({lx, dst.w - lx, ly, dst.h - ly}) + 0.5f, 0, 1);
            if (cov <= 0) continue;
            if (o.circle_r > 0) {
                const float dx = float(x) + 0.5f - o.circle_c.x, dy = float(y) + 0.5f - o.circle_c.y;
                cov *= clampf(o.circle_r - std::sqrt(dx * dx + dy * dy) + 0.5f, 0, 1);
                if (cov <= 0) continue;
            }
            const float u = lx * su, v = ly * sv;
            float ch[4];
            if (!o.smooth) {
                const u32 p = at(int(std::floor(u)), int(std::floor(v)));
                for (int k = 0; k < 4; ++k) ch[k] = float((p >> (8 * k)) & 0xFF);
            } else {
                const float fu = u - 0.5f, fv = v - 0.5f;
                const int iu = int(std::floor(fu)), iv = int(std::floor(fv));
                const float tu = fu - float(iu), tv = fv - float(iv);
                const u32 p00 = at(iu, iv), p10 = at(iu + 1, iv), p01 = at(iu, iv + 1), p11 = at(iu + 1, iv + 1);
                for (int k = 0; k < 4; ++k) {
                    const float a = float((p00 >> (8 * k)) & 0xFF), b = float((p10 >> (8 * k)) & 0xFF);
                    const float c2 = float((p01 >> (8 * k)) & 0xFF), d = float((p11 >> (8 * k)) & 0xFF);
                    ch[k] = (a * (1 - tu) + b * tu) * (1 - tv) + (c2 * (1 - tu) + d * tu) * tv;
                }
            }
            const Color c{u8(clampf(ch[0] * o.dim, 0, 255) + 0.5f), u8(clampf(ch[1] * o.dim, 0, 255) + 0.5f),
                          u8(clampf(ch[2] * o.dim, 0, 255) + 0.5f), u8(clampf(ch[3], 0, 255) + 0.5f)};
            blend(x, y, c, cov * o.opacity);
        }
    }
}

void Canvas::mask(const Mask& m, int x, int y, Color c, bool rot90) {
    const Rect cl = clip();
    const int cx0 = std::max(0, int(std::floor(cl.x))), cy0 = std::max(0, int(std::floor(cl.y)));
    const int cx1 = std::min(w_, int(std::ceil(cl.r()))), cy1 = std::min(h_, int(std::ceil(cl.b())));
    for (int j = 0; j < m.h; ++j)
        for (int i = 0; i < m.w; ++i) {
            const u8 a = m.a[size_t(j) * size_t(m.w) + size_t(i)];
            if (!a) continue;
            const int dx = rot90 ? x + (m.h - 1 - j) : x + i;
            const int dy = rot90 ? y + i : y + j;
            if (dx < cx0 || dy < cy0 || dx >= cx1 || dy >= cy1) continue;
            blend(dx, dy, c, float(a) * (1.0f / 255));
        }
}

void Canvas::dim(Rect r, float factor) {
    const Rect cl = clip();
    const int x0 = std::max({0, int(std::floor(r.x)), int(std::floor(cl.x))});
    const int y0 = std::max({0, int(std::floor(r.y)), int(std::floor(cl.y))});
    const int x1 = std::min({w_, int(std::ceil(r.r())), int(std::ceil(cl.r()))});
    const int y1 = std::min({h_, int(std::ceil(r.b())), int(std::ceil(cl.b()))});
    for (int y = y0; y < y1; ++y)
        for (int x = x0; x < x1; ++x) {
            u32& d = px_[size_t(y) * size_t(w_) + size_t(x)];
            d = pack(float(d & 0xFF) * factor, float((d >> 8) & 0xFF) * factor, float((d >> 16) & 0xFF) * factor,
                     float(d >> 24));
        }
}

}  // namespace ps2::ui
