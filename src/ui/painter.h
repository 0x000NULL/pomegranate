// Drawing in design px: a Canvas plus the window scale and the palette in
// use. Screens and widgets work in the 1280x800 design units of
// tokens.json; the Painter turns every length and text size into canvas
// pixels, so text is rasterized at its final size (DESIGN.md rule 6) and
// nothing is ever upscaled.
#pragma once
#include <cmath>
#include <string>
#include <string_view>

#include "ui/canvas.h"
#include "ui/font.h"
#include "ui/svg.h"
#include "ui/tokens.h"

namespace ps2::ui {

/// The type roles of DESIGN.md, sizes in design px.
inline TextStyle display(float size) { return {Face::Display, size, tok::font::kDisplayTracking, true}; }
inline TextStyle ui_text(float size, bool bold = false) { return {bold ? Face::UiBold : Face::Ui, size, 0, false}; }
inline TextStyle label_text() { return {Face::UiBold, tok::font::kLabel, tok::font::kLabelTracking, true}; }
inline TextStyle reading(float size = tok::font::kReadingBody) { return {Face::Reading, size, 0, false}; }
inline TextStyle data(float size = tok::font::kDataBody, Face f = Face::Mono) { return {f, size, 0, false}; }

class Painter {
public:
    Painter(Canvas& c, float scale, const tok::Theme& theme) : c_(c), s_(scale), th_(theme) {}

    Canvas& canvas() { return c_; }
    float scale() const { return s_; }
    const tok::Theme& theme() const { return th_; }
    void set_theme(const tok::Theme& t) { th_ = t; }

    float px(float v) const { return v * s_; }
    Rect px(Rect r) const { return {r.x * s_, r.y * s_, r.w * s_, r.h * s_}; }
    TextStyle px(TextStyle t) const {
        t.size *= s_;
        t.tracking *= s_;
        return t;
    }
    /// A path built in design px, in canvas pixels.
    Path px(const Path& p) const { return p.transformed(s_, 0, 0, s_, 0, 0); }

    void push_clip(Rect r) { c_.push_clip(px(r)); }
    void pop_clip() { c_.pop_clip(); }

    void fill_rect(Rect r, Color c) { c_.fill_rect(px(r), c); }
    void stroke_rect(Rect r, float w, Color c) { c_.stroke_rect(px(r), px(w), c); }
    void fill(const Path& p, Color c) { c_.fill(px(p), c); }
    void stroke(const Path& p, float w, Color c, Cap cap = Cap::Butt) { c_.stroke(px(p), px(w), c, cap); }
    void line(float x0, float y0, float x1, float y1, float w, Color c, Cap cap = Cap::Butt) {
        c_.line(px(x0), px(y0), px(x1), px(y1), px(w), c, cap);
    }
    /// A horizontal rule of thickness `w` with its top at y.
    void hrule(float x0, float x1, float y, float w, Color c) { fill_rect({x0, y, x1 - x0, w}, c); }

    void image(const Image& img, Rect dst, Canvas::ImageOpts o = {}) {
        o.circle_r *= s_;
        o.circle_c = {o.circle_c.x * s_, o.circle_c.y * s_};
        c_.image(img, px(dst), o);
    }
    void svg(const Svg& s, float x, float y, float scale = 1) { draw_svg(c_, s, px(x), px(y), s_ * scale); }

    float text_w(const TextStyle& t, std::string_view s) const { return text_width(px(t), s) / s_; }
    float cap(const TextStyle& t) const { return cap_height(px(t)) / s_; }
    /// Draws on the baseline; returns the advance in design px.
    float text(const TextStyle& t, float x, float baseline, Color col, std::string_view s) {
        return draw_text(c_, px(t), px(x), px(baseline), col, s) / s_;
    }
    float text_right(const TextStyle& t, float right, float baseline, Color col, std::string_view s) {
        const float w = text_w(t, s);
        text(t, right - w, baseline, col, s);
        return w;
    }
    float text_center(const TextStyle& t, float cx, float baseline, Color col, std::string_view s) {
        const float w = text_w(t, s);
        text(t, cx - w / 2, baseline, col, s);
        return w;
    }
    /// Baseline that centres capitals vertically in [top, top + h].
    float cap_baseline(const TextStyle& t, float top, float h) const { return top + (h + cap(t)) / 2; }
    std::string elide(const TextStyle& t, std::string_view s, float max_w, Elide where = Elide::End) const {
        return ui::elide(px(t), s, px(max_w), where);
    }
    /// Text turned a quarter clockwise (reading top to bottom) with the
    /// first glyph's baseline-left at the top: (x, y) is where the left
    /// end of the baseline lands, i.e. the right side of the text column.
    void text_down(const TextStyle& t, float x, float y, Color col, std::string_view s) {
        int base = 0;
        const Mask m = text_mask(px(t), s, base);
        // After rotation the mask is m.h wide; its baseline column sits
        // m.h - 1 - base from the left edge.
        c_.mask(m, int(std::lround(px(x))) - (m.h - 1 - base), int(std::lround(px(y))), col, true);
    }

private:
    Canvas& c_;
    float s_;
    tok::Theme th_;
};

}  // namespace ps2::ui
