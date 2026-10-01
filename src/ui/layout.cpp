#include "ui/layout.h"

#include <algorithm>
#include <cmath>

#include "ui/tokens.h"

namespace ps2::ui {

namespace {

Rect centred(Rect area, float w, float h) {
    w = std::round(w), h = std::round(h);
    return {std::round(area.x + (area.w - w) / 2), std::round(area.y + (area.h - h) / 2), w, h};
}

}  // namespace

Rect picture_rect(Rect area, PicSize size, PicShape shape, int frame_w, int frame_h) {
    if (frame_w <= 0 || frame_h <= 0) frame_w = 640, frame_h = 448;
    if (area.w <= 0 || area.h <= 0) return {area.x, area.y, 0, 0};
    // The frame's size once shaped: its height kept, its width set by the shape.
    float bw = float(frame_w), bh = float(frame_h);
    if (shape == PicShape::R4x3) bw = bh * 4 / 3;
    if (shape == PicShape::R16x9) bw = bh * 16 / 9;
    if (size == PicSize::Whole) {
        const float k = std::floor(std::min(area.w / bw, area.h / bh));
        if (k >= 1) return centred(area, bw * k, bh * k);
    }
    if (shape == PicShape::Stretch) return {std::round(area.x), std::round(area.y), std::round(area.w), std::round(area.h)};
    const float s = std::min(area.w / bw, area.h / bh);
    return centred(area, bw * s, bh * s);
}

PictureUnits picture_units(Rect pic) {
    PictureUnits u;
    u.unit = pic.h / tok::picture::kUnitsH;
    const float w = tok::picture::kUnitsW * u.unit;
    u.box = {pic.cx() - w / 2, pic.y, w, pic.h};
    return u;
}

ScreenFrame screen_frame(int px_w, int px_h, float scale) {
    using namespace tok::layout;
    ScreenFrame f;
    f.scale = scale > 0 ? scale : 1;
    f.w = std::max(kMinW, float(px_w) / f.scale);
    f.h = std::max(kMinH, float(px_h) / f.scale);
    f.head = {kMargin, 0, f.w - 2 * kMargin, kHeadH};
    f.foot = {kMargin, f.h - kFootH, f.w - 2 * kMargin, kFootH};
    f.body = {kMargin, kHeadH, f.w - 2 * kMargin, f.h - kHeadH - kFootH};
    return f;
}

}  // namespace ps2::ui
