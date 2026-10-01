// The components of docs/gui/DESIGN.md "Components", drawn with a Painter
// in design px. Positions are top-left unless a name says otherwise; each
// function returns the width it used where a caller lays things out in a
// row.
#pragma once
#include <string>
#include <string_view>
#include <vector>

#include "ui/layout.h"
#include "ui/painter.h"

namespace ps2::ui {

enum class PadGlyph : u8 { Cross, Circle, Square, Triangle };

/// One button in a hint: a keycap, a round pad button, or a pill (L1, R1,
/// START, SELECT...).
struct Btn {
    enum class Kind : u8 { Key, Pad, Pill } kind = Kind::Key;
    std::string label;  // Key / Pill
    PadGlyph glyph = PadGlyph::Cross;
    static Btn key(std::string l) { return {Kind::Key, std::move(l), PadGlyph::Cross}; }
    static Btn pad(PadGlyph g) { return {Kind::Pad, {}, g}; }
    static Btn pill(std::string l) { return {Kind::Pill, std::move(l), PadGlyph::Cross}; }
};
/// Buttons + verb, as in a screen's foot ("← → Choose").
struct Hint {
    std::vector<Btn> btns;
    std::string verb;
};

float keycap(Painter& p, float x, float y, std::string_view label, bool active = false);
void pad_button(Painter& p, float x, float y, PadGlyph g, Color c);
/// Just the stroked glyph centred at (cx, cy), `size` design px across.
void pad_glyph(Painter& p, float cx, float cy, float size, float stroke, PadGlyph g, Color c);
float pill(Painter& p, float x, float y, std::string_view label);
float btn(Painter& p, float x, float y_center, const Btn& b);
/// A row of hints starting at x, vertically centred on y_center; returns the
/// width used. `gap` is the space between hints.
float hints(Painter& p, float x, float y_center, const std::vector<Hint>& h, float gap = tok::layout::kFootGap);
float hints_width(Painter& p, const std::vector<Hint>& h, float gap = tok::layout::kFootGap);

void tick(Painter& p, float x, float y, bool checked);
/// A tick box and its option text; returns the width used.
float tick_option(Painter& p, float x, float y_center, bool checked, std::string_view text);

enum class ButtonKind : u8 { Primary, Secondary };
/// 44 px high; `key` is drawn after the label in Data at 65 % opacity.
void button(Painter& p, Rect r, ButtonKind k, std::string_view label, std::string_view key = {});
/// Destructive action: spot text, underlined, no box. Returns the width.
float destructive(Painter& p, float x, float baseline, std::string_view label);

/// The head: section number in spot, title, context, right-aligned context.
void head(Painter& p, const ScreenFrame& f, std::string_view number, std::string_view title,
          std::string_view context, std::string_view right, bool right_mono = false);
/// The foot: hints left to right; `back` alone at the right.
void foot(Painter& p, const ScreenFrame& f, const std::vector<Hint>& left, const Hint& back);

/// A disc-case spine with its bottom-left at (x, bottom); `lift` raises it.
struct SpineModel {
    std::string title, serial, format;  // format: "CHD", "ISO", "BIN"
    Color color = rgb(0x2D4F45);
    bool unreadable = false;
};
void spine(Painter& p, float x, float bottom, const SpineModel& s, float lift = 0);

/// A memory-card drawing (05) with its slot number and "8 MB" on the label.
void memory_card(Painter& p, const Svg& drawing, float x, float y, int slot);

/// The pixel-window panel drawn over a paused game, in pixels of `r`
/// (already mapped from picture units). `unit` is pixels per unit for the
/// border widths.
void panel(Canvas& c, Rect r, float unit);

/// The film strip's edge print text "▸ 3   FR 027 400   12:43".
std::string frame_number(u64 frame);  // "027 400"
std::string play_time(u64 seconds);   // "m:ss" or "h:mm:ss"

/// Contrast ratio between two colours (WCAG relative luminance).
float contrast(Color a, Color b);
/// The spine colour rule (tokens color.spineRule): `c` darkened until the
/// spine text on it is at least 4.5:1.
Color spine_color_from(Color mean);
Color spine_fallback(std::string_view serial);

}  // namespace ps2::ui
