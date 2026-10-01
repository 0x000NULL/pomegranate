#include "ui/widgets.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ps2::ui {

using namespace tok::comp;

namespace {

constexpr float kBtnGap = 6;   // between buttons of one hint
constexpr float kVerbGap = 9;  // between the last button and the verb

TextStyle key_text() { return data(tok::font::kDataKey, Face::MonoSemi); }
TextStyle pill_text() { return data(10, Face::MonoSemi); }
TextStyle verb_text() { return ui_text(tok::font::kUiBody); }

float btn_width(Painter& p, const Btn& b) {
    switch (b.kind) {
    case Btn::Kind::Key:
        return std::max(kKeyMinW, std::ceil(p.text_w(key_text(), b.label)) + 2 * kKeyPadX);
    case Btn::Kind::Pad:
        return kPadSize;
    case Btn::Kind::Pill:
        return std::max(kShoulderMinW, std::ceil(p.text_w(pill_text(), b.label)) + 2 * kShoulderPadX);
    }
    return 0;
}

float hint_width(Painter& p, const Hint& h) {
    float w = 0;
    for (size_t i = 0; i < h.btns.size(); ++i) w += (i ? kBtnGap : 0) + btn_width(p, h.btns[i]);
    if (!h.verb.empty()) w += (h.btns.empty() ? 0 : kVerbGap) + p.text_w(verb_text(), h.verb);
    return w;
}

float lin(u8 c) {
    const float v = float(c) / 255;
    return v <= 0.03928f ? v / 12.92f : std::pow((v + 0.055f) / 1.055f, 2.4f);
}
float luminance(Color c) { return 0.2126f * lin(c.r) + 0.7152f * lin(c.g) + 0.0722f * lin(c.b); }

}  // namespace

float keycap(Painter& p, float x, float y, std::string_view label, bool active) {
    const tok::Theme& t = p.theme();
    const Color edge = active ? t.spot : t.fg;
    const float w = btn_width(p, Btn::key(std::string(label)));
    Path outer, inner;
    outer.rrect({x, y, w, kKeyH}, kKeyRadius);
    inner.rrect({x + kKeyBorder, y + kKeyBorder, w - 2 * kKeyBorder, kKeyH - kKeyBorder - kKeyBorderBottom},
                kKeyRadius - kKeyBorder);
    p.fill(outer, edge);
    p.fill(inner, t.bg);
    const TextStyle ts = key_text();
    const float inner_h = kKeyH - kKeyBorder - kKeyBorderBottom;
    p.text_center(ts, x + w / 2, p.cap_baseline(ts, y + kKeyBorder, inner_h), edge, label);
    return w;
}

void pad_glyph(Painter& p, float cx, float cy, float size, float sw, PadGlyph g, Color c) {
    const float h = size / 2;
    Path path;
    switch (g) {
    case PadGlyph::Cross:
        path.move_to(cx - h * 0.8f, cy - h * 0.8f).line_to(cx + h * 0.8f, cy + h * 0.8f);
        path.move_to(cx + h * 0.8f, cy - h * 0.8f).line_to(cx - h * 0.8f, cy + h * 0.8f);
        p.stroke(path, sw, c, Cap::Butt);
        return;
    case PadGlyph::Circle:
        path.circle(cx, cy, h * 0.85f);
        break;
    case PadGlyph::Square:
        path.rect({cx - h * 0.8f, cy - h * 0.8f, h * 1.6f, h * 1.6f});
        break;
    case PadGlyph::Triangle:
        path.polygon({{cx, cy - h * 0.95f}, {cx + h * 0.95f, cy + h * 0.7f}, {cx - h * 0.95f, cy + h * 0.7f}});
        break;
    }
    p.stroke(path, sw, c);
}

void pad_button(Painter& p, float x, float y, PadGlyph g, Color c) {
    Path ring;
    ring.circle(x + kPadSize / 2, y + kPadSize / 2, (kPadSize - kPadBorder) / 2);
    p.stroke(ring, kPadBorder, c);
    pad_glyph(p, x + kPadSize / 2, y + kPadSize / 2, kPadGlyph, kPadGlyphStroke, g, c);
}

float pill(Painter& p, float x, float y, std::string_view label) {
    const tok::Theme& t = p.theme();
    const float w = btn_width(p, Btn::pill(std::string(label)));
    const float b = kShoulderBorder;
    Path outer, inner;
    outer.rrect4({x, y, w, kShoulderH}, kShoulderRadius[0], kShoulderRadius[1], kShoulderRadius[2],
                 kShoulderRadius[3]);
    inner.rrect4({x + b, y + b, w - 2 * b, kShoulderH - 2 * b}, kShoulderRadius[0] - b, kShoulderRadius[1] - b,
                 kShoulderRadius[2] - b, kShoulderRadius[3] - b);
    p.fill(outer, t.fg);
    p.fill(inner, t.bg);
    const TextStyle ts = pill_text();
    p.text_center(ts, x + w / 2, p.cap_baseline(ts, y, kShoulderH), t.fg, label);
    return w;
}

float btn(Painter& p, float x, float yc, const Btn& b) {
    switch (b.kind) {
    case Btn::Kind::Key:
        return keycap(p, x, std::round(yc - kKeyH / 2), b.label);
    case Btn::Kind::Pad:
        pad_button(p, x, yc - kPadSize / 2, b.glyph, p.theme().fg);
        return kPadSize;
    case Btn::Kind::Pill:
        return pill(p, x, std::round(yc - kShoulderH / 2), b.label);
    }
    return 0;
}

float hints_width(Painter& p, const std::vector<Hint>& h, float gap) {
    float w = 0;
    for (size_t i = 0; i < h.size(); ++i) w += (i ? gap : 0) + hint_width(p, h[i]);
    return w;
}

float hints(Painter& p, float x, float yc, const std::vector<Hint>& hs, float gap) {
    const float x0 = x;
    const TextStyle vt = verb_text();
    for (size_t i = 0; i < hs.size(); ++i) {
        if (i) x += gap;
        const Hint& h = hs[i];
        for (size_t k = 0; k < h.btns.size(); ++k) {
            if (k) x += kBtnGap;
            x += btn(p, x, yc, h.btns[k]);
        }
        if (!h.verb.empty()) {
            if (!h.btns.empty()) x += kVerbGap;
            x += p.text(vt, x, p.cap_baseline(vt, yc - 11, 22), p.theme().fg2, h.verb);
        }
    }
    return x - x0;
}

void tick(Painter& p, float x, float y, bool checked) {
    const tok::Theme& t = p.theme();
    p.fill_rect({x, y, kTickSize, kTickSize}, t.fg);
    p.fill_rect({x + kTickBorder, y + kTickBorder, kTickSize - 2 * kTickBorder, kTickSize - 2 * kTickBorder}, t.bg);
    if (checked) {
        const float in = kTickBorder + kTickInset;
        p.fill_rect({x + in, y + in, kTickSize - 2 * in, kTickSize - 2 * in}, t.fg);
    }
}

float tick_option(Painter& p, float x, float yc, bool checked, std::string_view text) {
    tick(p, x, std::round(yc - kTickSize / 2), checked);
    const TextStyle ts = ui_text(tok::font::kUiBody);
    const float w = p.text(ts, x + kTickSize + 7, p.cap_baseline(ts, yc - 7, 14), p.theme().fg, text);
    return kTickSize + 7 + w;
}

void button(Painter& p, Rect r, ButtonKind k, std::string_view label, std::string_view key) {
    const tok::Theme& t = p.theme();
    Color text = t.fg;
    if (k == ButtonKind::Primary) {
        p.fill_rect(r, t.fg);
        text = t.bg;
    } else {
        p.stroke_rect(r, kButtonOutline, t.fg);
    }
    const TextStyle lt = ui_text(tok::font::kUiButton, true);
    const TextStyle kt = data(tok::font::kDataKey);
    const float lw = p.text_w(lt, label), kw = key.empty() ? 0 : p.text_w(kt, key);
    const float gap = key.empty() ? 0 : 10;
    float x = r.cx() - (lw + gap + kw) / 2;
    const float base = p.cap_baseline(lt, r.y, r.h);
    x += p.text(lt, x, base, text, label);
    if (!key.empty()) p.text(kt, x + gap, base, with_alpha(text, 0.65f), key);
}

float destructive(Painter& p, float x, float baseline, std::string_view label) {
    const TextStyle ts = ui_text(tok::font::kUiBody, true);
    const float w = p.text(ts, x, baseline, p.theme().spot, label);
    p.fill_rect({x, baseline + 2.5f, w, 1}, p.theme().spot);
    return w;
}

void head(Painter& p, const ScreenFrame& f, std::string_view number, std::string_view title,
          std::string_view context, std::string_view right, bool right_mono) {
    const tok::Theme& t = p.theme();
    const TextStyle nt = display(tok::font::kHeadNumber), tt = display(tok::font::kHeadTitle);
    const float base = p.cap_baseline(nt, f.head.y, f.head.h);
    float x = f.head.x;
    x += p.text(nt, x, base, t.spot, number) + tok::layout::kHeadGap;
    x += p.text(tt, x, base, t.fg, title);
    if (!context.empty()) {
        x += 18;
        const TextStyle lt = label_text();
        p.text(lt, x, base - 1, t.fg2, p.elide(lt, context, f.head.r() - x - 300, Elide::Middle));
    }
    if (!right.empty()) {
        const TextStyle rt = right_mono ? data(tok::font::kDataSmall) : label_text();
        p.text_right(rt, f.head.r(), base - 1, right_mono ? t.fg2 : t.fg2, right);
    }
    p.hrule(f.head.x, f.head.r(), f.head.b() - tok::layout::kHeadRule, tok::layout::kHeadRule, t.fg);
}

void foot(Painter& p, const ScreenFrame& f, const std::vector<Hint>& left, const Hint& back) {
    const tok::Theme& t = p.theme();
    p.hrule(f.foot.x, f.foot.r(), f.foot.y, tok::layout::kFootRule, t.line);
    const float yc = f.foot.y + f.foot.h / 2;
    hints(p, f.foot.x, yc, left);
    if (!back.btns.empty() || !back.verb.empty()) {
        const float w = hints_width(p, {back});
        hints(p, f.foot.r() - w, yc, {back});
    }
}

void spine(Painter& p, float x, float bottom, const SpineModel& s, float lift) {
    const float top = bottom - kSpineH - lift;
    const Rect r{x, top, kSpineW, kSpineH};
    const tok::Theme& t = p.theme();
    p.fill_rect(r, tok::obj::kSpineEdge);
    p.fill_rect(r.inset(kSpineEdge), s.unreadable ? t.bg : s.color);
    p.fill_rect({x, top, kSpineW, kSpineBand}, tok::obj::kSpineBand);
    const TextStyle bt = data(tok::font::kDataSpineBand);
    const std::string band = s.unreadable ? "CAN'T READ" : s.format;
    p.text_center(bt, x + kSpineW / 2, top + kSpineBand / 2 + p.cap(bt) / 2, tok::obj::kSpineBandText,
                  p.elide(bt, band, kSpineW - 4));
    const Color txt = s.unreadable ? t.fg : tok::obj::kSpineText;
    // Serial at the foot, reading down, its end 8 px above the bottom.
    const TextStyle st = data(tok::font::kDataSpineSerial);
    const float sw = p.text_w(st, s.serial);
    const float serial_top = top + kSpineH - 8 - sw;
    p.text_down(st, x + kSpineW / 2 - p.cap(st) / 2, serial_top, s.unreadable ? t.fg2 : tok::obj::kSpineBandText,
                s.serial);
    // Title from below the band down to above the serial.
    const float avail = serial_top - 14 - (top + kSpineBand + 12);
    TextStyle tt = display(tok::font::kSpineTitle);
    tt.size = fit_size(p.px(tt), s.title, p.px(avail), {p.px(12.5f), p.px(11.5f)}) / p.scale();
    const std::string title = p.elide(tt, s.title, avail);
    p.text_down(tt, x + kSpineW / 2 - p.cap(tt) / 2, top + kSpineBand + 12, txt, title);
}

void memory_card(Painter& p, const Svg& drawing, float x, float y, int slot) {
    p.svg(drawing, x, y);
    const TextStyle nt = display(20), mt = data(9);
    char num[4];
    std::snprintf(num, sizeof num, "%d", slot);
    const float cx = x + 14 + 74.0f / 2;
    p.text_center(nt, cx, y + 40 + 40, tok::kPaper.fg, num);
    p.text_center(mt, cx, y + 40 + 56, tok::kPaper.fg2, "8 MB");
}

void panel(Canvas& c, Rect r, float unit) {
    using namespace tok::panelc;
    c.fill_rect(r, tok::panel::kInk);
    c.fill_rect(r.inset(kBorderInk * unit), tok::panel::kCream);
    c.fill_rect(r.inset((kBorderInk + kBorderCream) * unit), tok::panel::kShade);
    c.fill_rect(r.inset((kBorderInk + kBorderCream + kBorderShade) * unit), tok::panel::kCream);
}

std::string frame_number(u64 frame) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%06llu", static_cast<unsigned long long>(frame));
    std::string digits = buf, out;
    const size_t n = digits.size();
    for (size_t i = 0; i < n; ++i) {
        if (i && (n - i) % 3 == 0) out += ' ';
        out += digits[i];
    }
    return out;
}

std::string play_time(u64 s) {
    char buf[32];
    if (s >= 3600)
        std::snprintf(buf, sizeof buf, "%llu:%02llu:%02llu", static_cast<unsigned long long>(s / 3600),
                      static_cast<unsigned long long>(s / 60 % 60), static_cast<unsigned long long>(s % 60));
    else
        std::snprintf(buf, sizeof buf, "%llu:%02llu", static_cast<unsigned long long>(s / 60),
                      static_cast<unsigned long long>(s % 60));
    return buf;
}

float contrast(Color a, Color b) {
    float la = luminance(a), lb = luminance(b);
    if (la < lb) std::swap(la, lb);
    return (la + 0.05f) / (lb + 0.05f);
}

Color spine_color_from(Color c) {
    for (int i = 0; i < 64 && contrast(tok::obj::kSpineText, c) < 4.5f; ++i)
        c = {u8(float(c.r) * 0.92f), u8(float(c.g) * 0.92f), u8(float(c.b) * 0.92f), 255};
    return c;
}

Color spine_fallback(std::string_view serial) {
    u32 h = 2166136261u;
    for (char ch : serial) h = (h ^ u8(ch)) * 16777619u;
    return rgb(tok::kSpineFallback[h % 16]);
}

}  // namespace ps2::ui
