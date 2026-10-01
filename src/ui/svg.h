// The SVG subset the GUI's drawings use (docs/gui/drawings/*.svg): the
// root's fill / stroke / stroke-width defaults, and `rect` (x, y, width,
// height, rx), `circle` (cx, cy, r) and `path` (d with M L H V C S Q A Z in
// both cases), each with its own fill, stroke, stroke-width and
// stroke-linecap. Colours are #RRGGBB or "none". No transforms, groups,
// gradients or text: a drawing that needs more is drawn in code instead.
#pragma once
#include <string>
#include <string_view>
#include <vector>

#include "ui/canvas.h"

namespace ps2::ui {

struct SvgShape {
    enum class Kind { Rect, Circle, Path } kind = Kind::Path;
    float x = 0, y = 0, w = 0, h = 0, rx = 0;  // rect; circle uses x, y, rx
    std::string d;                              // path
    bool has_fill = false, has_stroke = false;
    Color fill{}, stroke{};
    float stroke_width = 1;
    Cap cap = Cap::Butt;
};

struct Svg {
    float width = 0, height = 0;
    std::vector<SvgShape> shapes;
    bool ok() const { return width > 0 && height > 0; }
};

Svg parse_svg(std::string_view text);

/// Appends path data `d` to `out`, mapping each point p to p * scale + (ox, oy).
/// Returns false on a syntax error (the path so far is kept).
bool svg_path(std::string_view d, float scale, float ox, float oy, Path& out);

/// Draws the drawing with its top-left at (x, y), `scale` canvas pixels per
/// SVG unit. Stroke widths scale too.
void draw_svg(Canvas& c, const Svg& svg, float x, float y, float scale);

}  // namespace ps2::ui

namespace ps2::ui {
/// One of the embedded drawings (ui/assets.h) by file name, parsed once.
const Svg& embedded_svg(std::string_view name);
}  // namespace ps2::ui
