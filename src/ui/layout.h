// Layout maths for the GUI (docs/gui/DESIGN.md rules 4 and 6, "Frame of
// every screen"; tokens.json `picture`, `layout`). Pure functions.
#pragma once
#include "ui/canvas.h"

namespace ps2::ui {

enum class PicSize : u8 { Fill, Whole };
enum class PicShape : u8 { R4x3, R16x9, Stretch };

/// Where the game picture goes inside `area` (pixels): the largest rect of
/// the shape that fits (Fill), or the largest whole multiple of the frame
/// shaped to it (Whole; Fill when not even 1x fits). Stretch fills `area`
/// (Whole + Stretch: whole multiples of the raw frame, centred). The result
/// is centred and snapped to whole pixels. Frames come in many sizes
/// (640x448, 512x448, 640x224 fields...); a 0x0 frame is treated as 640x448.
Rect picture_rect(Rect area, PicSize size, PicShape shape, int frame_w, int frame_h);

/// The 640x480-unit box panels are laid out in over a picture rect: as tall
/// as the picture, 4:3, centred on it (so panels keep their proportions on
/// a 16:9 or stretched picture). `unit` is pixels per picture unit.
struct PictureUnits {
    Rect box;
    float unit = 1;
    Rect map(Rect r) const { return {box.x + r.x * unit, box.y + r.y * unit, r.w * unit, r.h * unit}; }
    float len(float v) const { return v * unit; }
};
PictureUnits picture_units(Rect pic);

/// A screen's frame at a window size in pixels and a scale (pixels per
/// design px: 1 normally, the display's scale on high-DPI). Everything is in
/// design px; the canvas is drawn with `scale` applied. Below the minimum
/// size (960x640) the layout keeps the minimum and is clipped.
struct ScreenFrame {
    float scale = 1;
    float w = 0, h = 0;  // design px
    Rect head, body, foot;
};
ScreenFrame screen_frame(int px_w, int px_h, float scale);

}  // namespace ps2::ui
