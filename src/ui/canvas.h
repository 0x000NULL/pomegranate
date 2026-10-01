// The GUI's drawing surface (DECISIONS #94): an RGBA8 image the SDL
// frontend uploads as one texture. Everything the interface draws goes
// through here, at window resolution, anti-aliased by exact area coverage.
//
// Pixels are straight (not premultiplied) RGBA, laid out like gs::Frame
// (R | G << 8 | B << 16 | A << 24), so a canvas can be PNG-encoded or
// compared against a golden the same way a game frame is. Compositing is
// source-over. Coordinates are float pixels; (0,0) is the top-left corner
// of the top-left pixel, so a pixel's centre is at (x + 0.5, y + 0.5).
//
// Fill rule: nonzero, approximated by accumulating signed coverage and
// clamping |sum| to 1 (exact for shapes whose overlapping parts wind the
// same way, which is how every path here is built, strokes included).
// Nothing here reads the clock or depends on the host beyond IEEE float
// arithmetic, so a drawing is the same on every run.
#pragma once
#include <string_view>
#include <vector>

#include "common/types.h"

namespace ps2::ui {

struct Color {
    u8 r = 0, g = 0, b = 0, a = 255;
    constexpr bool operator==(const Color&) const = default;
};
/// 0xRRGGBB, opaque.
constexpr Color rgb(u32 hex) {
    return {u8(hex >> 16), u8(hex >> 8), u8(hex), 255};
}
constexpr Color with_alpha(Color c, float a) {
    return {c.r, c.g, c.b, u8(a <= 0 ? 0 : a >= 1 ? 255 : a * 255.0f + 0.5f)};
}

struct Pt {
    float x = 0, y = 0;
};
struct Rect {
    float x = 0, y = 0, w = 0, h = 0;
    float r() const { return x + w; }
    float b() const { return y + h; }
    float cx() const { return x + w * 0.5f; }
    float cy() const { return y + h * 0.5f; }
    Rect inset(float d) const { return {x + d, y + d, w - 2 * d, h - 2 * d}; }
    bool contains(Pt p) const { return p.x >= x && p.x < x + w && p.y >= y && p.y < y + h; }
};

/// A path flattened to polygons as it is built. Curves are subdivided to
/// within `kFlatness` pixels, so build paths in pixel coordinates (after any
/// scaling), not in design units.
class Path {
public:
    static constexpr float kFlatness = 0.1f;
    Path& move_to(float x, float y);
    Path& line_to(float x, float y);
    Path& cubic_to(float x1, float y1, float x2, float y2, float x, float y);
    Path& quad_to(float x1, float y1, float x, float y);
    Path& close();
    /// Closed shapes, wound clockwise on screen (y down).
    Path& rect(Rect r);
    Path& rrect(Rect r, float radius);
    /// Corner radii top-left, top-right, bottom-right, bottom-left.
    Path& rrect4(Rect r, float tl, float tr, float br, float bl);
    Path& ellipse(float cx, float cy, float rx, float ry);
    Path& circle(float cx, float cy, float r) { return ellipse(cx, cy, r, r); }
    Path& polygon(std::initializer_list<Pt> pts);

    struct Contour {
        std::vector<Pt> pts;
        bool closed = false;
    };
    const std::vector<Contour>& contours() const { return contours_; }
    bool empty() const { return contours_.empty(); }
    /// Applies `p' = (a*x + c*y + e, b*x + d*y + f)` to every point.
    Path transformed(float a, float b, float c, float d, float e, float f) const;

private:
    std::vector<Contour> contours_;
    Pt cur_{}, start_{};
    bool open_ = false;
    Contour& current();
};

enum class Cap { Butt, Round };

/// An image to draw (game frames, thumbnails, covers). Same pixel layout
/// as the canvas.
struct Image {
    int w = 0, h = 0;
    std::vector<u32> px;
    bool empty() const { return w <= 0 || h <= 0; }
};

/// Area-average resample (the thumbnail method in tokens.json).
Image resize_area(const Image& src, int w, int h);

/// A one-channel coverage bitmap (text is rendered into these).
struct Mask {
    int w = 0, h = 0;
    std::vector<u8> a;
};

class Canvas {
public:
    Canvas() = default;
    Canvas(int w, int h);
    void resize(int w, int h);
    int width() const { return w_; }
    int height() const { return h_; }
    const std::vector<u32>& pixels() const { return px_; }
    std::vector<u32>& pixels() { return px_; }

    /// Axis-aligned clip, intersected with the current one.
    void push_clip(Rect r);
    void pop_clip();
    Rect clip() const;

    void clear(Color c);
    /// Sets every pixel of `r` (whole pixels, clipped) to `c` without
    /// blending - e.g. a transparent hole for a texture drawn underneath.
    void clear_rect(Rect r, Color c);
    void fill(const Path& p, Color c);
    /// Strokes every contour as SVG does by default: miter joins with a
    /// miter limit of 4 (bevel beyond it); ends use `cap` (closed contours
    /// have no ends).
    void stroke(const Path& p, float width, Color c, Cap cap = Cap::Butt);
    void fill_rect(Rect r, Color c);
    /// A rect outline drawn inside `r` (the CSS border box convention).
    void stroke_rect(Rect r, float width, Color c);
    void line(float x0, float y0, float x1, float y1, float width, Color c, Cap cap = Cap::Butt);

    /// Draws `img` into `dst` (scaled; nearest or bilinear), rotated by
    /// `degrees` about the centre of `dst`, with anti-aliased outer edges.
    /// A large downscale is area-averaged first.
    struct ImageOpts {
        bool smooth = true;
        float degrees = 0;
        float opacity = 1;
        /// When > 0, only the inside of this circle is drawn (the loupe).
        float circle_r = 0;
        Pt circle_c{};
        /// Multiplies R, G, B (the paused-game dim, tokens picture.dim).
        float dim = 1;
    };
    void image(const Image& img, Rect dst, const ImageOpts& o);
    void image(const Image& img, Rect dst) { image(img, dst, ImageOpts{}); }

    /// Composites a coverage mask with its top-left at integer (x, y).
    /// `rot90` turns it a quarter clockwise first (spine titles read top
    /// to bottom).
    void mask(const Mask& m, int x, int y, Color c, bool rot90 = false);

    /// Multiplies R, G and B inside `r` by `factor`.
    void dim(Rect r, float factor);

private:
    int w_ = 0, h_ = 0;
    std::vector<u32> px_;
    std::vector<Rect> clips_;
    std::vector<float> acc_;
    void blend(int x, int y, Color c, float cov);
    void fill_polys(const std::vector<std::vector<Pt>>& polys, Color c);
};

}  // namespace ps2::ui
