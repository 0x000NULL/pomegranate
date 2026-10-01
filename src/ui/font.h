// Text for the GUI (docs/gui/DESIGN.md "Type"): the three OFL families as
// static instances (assets/fonts), rasterized with stb_truetype at the
// exact pixel size and cached per glyph, size and quarter-pixel offset.
//
// Sizes are pixels of the canvas (callers multiply design px by the window
// scale). `tracking` is extra advance in pixels after every glyph but the
// last (CSS letter-spacing without the trailing space). Text is UTF-8;
// `upper` maps ASCII a-z to A-Z (the Display and Label styles).
#pragma once
#include <string>
#include <string_view>

#include "ui/canvas.h"

namespace ps2::ui {

enum class Face : u8 {
    Display,     // Archivo ExtraCondensed Black
    Ui,          // Archivo SemiBold
    UiBold,      // Archivo Bold
    Reading,     // Source Serif 4 Regular
    Mono,        // IBM Plex Mono Regular
    MonoMedium,  // IBM Plex Mono Medium
    MonoSemi,    // IBM Plex Mono SemiBold
    Count,
};

struct TextStyle {
    Face face = Face::Ui;
    float size = 13;
    float tracking = 0;
    bool upper = false;
};

enum class Elide { End, Middle };

/// Advance width of the text in pixels.
float text_width(const TextStyle& s, std::string_view text);
/// Pixels above / below the baseline for the face at this size (from the
/// font's hhea metrics; descent is positive).
float text_ascent(const TextStyle& s);
float text_descent(const TextStyle& s);
/// Height of a capital H above the baseline, for centring UPPERCASE text.
float cap_height(const TextStyle& s);
/// Height of a lowercase x above the baseline.
float x_height(const TextStyle& s);

/// Draws with the pen starting at `x` on the baseline `baseline` (rounded to
/// a whole pixel so stems stay sharp). Returns the advance.
float draw_text(Canvas& c, const TextStyle& s, float x, float baseline, Color col, std::string_view text);

/// The text as a coverage mask with its baseline at `baseline_px` rows
/// from the top (for rotated text: Canvas::mask(..., rot90)).
Mask text_mask(const TextStyle& s, std::string_view text, int& baseline_px);

/// The text shortened with an ellipsis so it fits `max_w`; unchanged if it
/// already fits. Middle elision keeps both ends (file names).
std::string elide(const TextStyle& s, std::string_view text, float max_w, Elide where = Elide::End);

/// Tries each size in `sizes` (largest first) and returns the first at which
/// the text fits `max_w`; failing all, the last size. DESIGN.md "Text that
/// does not fit".
float fit_size(TextStyle s, std::string_view text, float max_w, std::initializer_list<float> sizes);

/// Breaks text into at most `max_lines` lines of at most `max_w`, at spaces;
/// false if it does not fit (callers then step the size down or elide).
bool wrap(const TextStyle& s, std::string_view text, float max_w, int max_lines, std::vector<std::string>& out);

/// Decodes one UTF-8 code point at `i` and advances it; U+FFFD on bad input.
u32 next_codepoint(std::string_view s, size_t& i);

}  // namespace ps2::ui
