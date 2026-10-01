#include "ui/screens/system.h"

#include <cstdio>
#include <string>
#include <vector>

#include "ui/widgets.h"

namespace ps2::ui {

namespace {

struct Swatch {
    const char* name;
    Color c;
};

void swatches(Painter& p, float x, float y, const std::vector<Swatch>& sw) {
    const tok::Theme& t = p.theme();
    for (const Swatch& s : sw) {
        p.fill_rect({x, y, 74, 44}, s.c);
        if (contrast(s.c, t.bg) < 1.2f) p.stroke_rect({x, y, 74, 44}, 1, t.line);
        p.text(ui_text(11, true), x, y + 60, t.fg, s.name);
        char hex[8];
        std::snprintf(hex, sizeof hex, "%02X%02X%02X", s.c.r, s.c.g, s.c.b);
        p.text(data(9), x, y + 72, t.fg2, hex);
        x += 82;
    }
}

/// Wrapped Reading text; returns the y of the next line's top.
float paragraph(Painter& p, const TextStyle& ts, float x, float y, float w, Color c, std::string_view text) {
    std::vector<std::string> lines;
    wrap(p.px(ts), text, p.px(w), 99, lines);
    const float lh = ts.size * tok::font::kReadingLineHeight;
    for (const std::string& l : lines) {
        p.text(ts, x, y + lh * 0.75f, c, l);
        y += lh;
    }
    return y;
}

}  // namespace

void draw_system(Painter& p, const ScreenFrame& f) {
    const tok::Theme& t = p.theme();
    p.canvas().clear(t.bg);
    head(p, f, "00", "SYSTEM", "PS2EMU \xC2\xB7 DESIGN LANGUAGE", "SCREENS 01\xE2\x80\x93" "05 \xC2\xB7 D");

    // Left column: the idea and the rules.
    const float lx = f.body.x, lw = 340;
    const TextStyle hero = display(tok::font::kHero);
    p.text(hero, lx, 131, t.fg, "PAPER, INK,");
    p.text(hero, lx, 131 + tok::font::kHero * tok::font::kDisplayLineHeight, t.fg, "ONE RED.");
    float y = paragraph(p, reading(tok::font::kReadingIntro), lx, 206, lw, t.fg,
                        "The interface is the printed matter that came with a game in 2004: the case, the disc, "
                        "the manual, the memory card. It never competes with the game. Colour belongs to the "
                        "games.");
    static const char* kRules[] = {
        "Chrome uses paper, ink and the spot red only. Every other colour comes from a game: its frames, its "
        "state thumbnails, the spine colour taken from its picture.",
        "Red points. It marks section numbers, the current selection and callouts. It is never a fill or a "
        "decoration.",
        "Every action shows its button: a keycap for the keyboard, a pad button for the controller, whichever "
        "was used last.",
        "The picture keeps its shape. 4:3 or 16:9, letterboxed, never cropped or squeezed.",
        "Around a running game the paper goes dark, so the picture stays the brightest thing on screen.",
    };
    y += 16;
    for (int i = 0; i < 5; ++i) {
        char n[4];
        std::snprintf(n, sizeof n, "%d", i + 1);
        p.text(ui_text(13, true), lx, y + 10, t.spot, n);
        y = paragraph(p, reading(), lx + 21, y, lw - 21, t.fg, kRules[i]) + 9;
    }

    // Right column: palettes.
    const float rx = 448;
    const TextStyle lt = label_text();
    p.text(lt, rx, 95, t.fg2, "PAPER \xC2\xB7 MENUS");
    swatches(p, rx, 105,
             {{"Paper", t.bg}, {"Desk", t.bg2}, {"Ink", t.fg}, {"Ink 2", t.fg2}, {"Spot", t.spot}});
    p.text(lt, 890, 95, t.fg2, "NIGHT \xC2\xB7 IN GAME");
    swatches(p, 890, 105, {{"Night", tok::kNight.bg}, {"Cream", tok::kNight.fg}, {"Spot", tok::kNight.spot}});
    p.text(lt, rx, 207, t.fg2, "PANEL \xC2\xB7 DRAWN OVER A RUNNING GAME, AT WINDOW RESOLUTION");
    swatches(p, rx, 217,
             {{"Cream", tok::panel::kCream}, {"Shade", tok::panel::kShade}, {"Ink", tok::panel::kInk},
              {"Red", tok::panel::kRed}});
    paragraph(p, reading(), 794, 214, 250, t.fg2,
              "The same values as the GBA overlay, so the two emulators read as one family. Here they are drawn "
              "sharp at any size, never as pixel art.");

    // Type roles.
    struct Row {
        const char* label;
        TextStyle style;
        const char* sample;
    };
    const Row rows[] = {
        {"DISPLAY", display(32), "Kingdom Hearts II"},
        {"INTERFACE", ui_text(tok::font::kUiEmphasis, true), "Load state \xC2\xB7 Resume \xC2\xB7 Picture size"},
        {"READING", reading(tok::font::kReadingIntro), "The picture keeps its shape at any window size."},
        {"DATA", data(), "SLUS-21005 \xC2\xB7 FR 027 400 \xC2\xB7 12:43 \xC2\xB7 8,000 KB"},
    };
    const float row_y[] = {328, 374, 412, 450, 488};
    for (int i = 0; i < 4; ++i) {
        p.hrule(rx, f.body.r(), row_y[i], 1, t.line);
        const float yc = (row_y[i] + row_y[i + 1]) / 2;
        p.text(lt, rx, p.cap_baseline(lt, yc - 10, 20), t.fg2, rows[i].label);
        p.text(rows[i].style, 566, p.cap_baseline(rows[i].style, yc - 15, 30), t.fg, rows[i].sample);
    }
    p.hrule(rx, f.body.r(), row_y[4], 1, t.line);

    // Components.
    float x = rx;
    const float yc = 529;
    x += keycap(p, x, yc - 11, "Enter") + 6;
    x += keycap(p, x, yc - 11, "F5") + 6;
    x += keycap(p, x, yc - 11, "Esc") + 16;
    for (PadGlyph g : {PadGlyph::Cross, PadGlyph::Circle, PadGlyph::Square, PadGlyph::Triangle}) {
        pad_button(p, x, yc - 11, g, t.fg);
        x += 28;
    }
    x += pill(p, x, yc - 10, "L1") + 6;
    x += pill(p, x, yc - 10, "R1") + 16;
    x += tick_option(p, x, yc, true, "4:3") + 22;
    button(p, {834, 507, 101, 44}, ButtonKind::Primary, "Load", "F7");
    button(p, {951, 507, 108, 44}, ButtonKind::Secondary, "Save over");
    destructive(p, 1075, p.cap_baseline(ui_text(13, true), 507, 44), "Delete this state");

    // Film edge print.
    const Rect film{rx, 594, 204, 28};
    p.fill_rect(film, tok::obj::kFilm);
    Path tri;
    tri.polygon({{rx + 14, 604.5f}, {rx + 19, 608}, {rx + 14, 611.5f}});
    p.fill(tri, tok::kNight.spot);
    const TextStyle et = data(tok::font::kDataSmall);
    const float eb = p.cap_baseline(et, film.y, film.h);
    p.text(et, rx + 26, eb, tok::obj::kFilmEdgeText, "3");
    p.text(et, rx + 60, eb, tok::obj::kFilmEdgeText, "FR " + frame_number(27400));
    p.text_right(et, film.r() - 10, eb, tok::obj::kFilmEdgeText, "12:43");

    // A panel item.
    const Rect pr{678, 589, 150, 39};
    panel(p.canvas(), p.px(pr), p.scale() * 0.75f);
    Path cur;
    const TextStyle it = display(17);
    const float ib = p.cap_baseline(it, pr.y, pr.h);
    cur.polygon({{pr.x + 13, ib - 13}, {pr.x + 22, ib - 6.5f}, {pr.x + 13, ib}});
    p.fill(cur, tok::panel::kRed);
    p.text(it, pr.x + 34, ib, tok::panel::kRed, "SAVE STATE");

    // Three short spines.
    const Color sc[] = {rgb(0x24305E), rgb(0x6E1A1A), rgb(0x1F4D3C)};
    for (int i = 0; i < 3; ++i) {
        const float sx = 854 + float(i) * 33, top = i == 1 ? 565 : 572, h = i == 1 ? 77 : 70;
        p.fill_rect({sx, top, 30, h}, tok::obj::kSpineEdge);
        p.fill_rect({sx + 2, top + 2, 26, h - 4}, sc[i]);
        p.fill_rect({sx, top, 30, 10}, tok::obj::kSpineBand);
    }
    paragraph(p, lt, 975, 576, 225, t.fg2,
              "SPINES FOR THE LIBRARY \xC2\xB7 FILM EDGE FOR SAVED MOMENTS \xC2\xB7 PANELS FOR ANYTHING OVER A GAME");

    foot(p, f, {{{}, "Archivo \xC2\xB7 Source Serif 4 \xC2\xB7 IBM Plex Mono"}},
         {{}, "01 Library \xE2\x86\x92 02 Paused \xE2\x86\x92 03 Save states \xC2\xB7 04 Settings \xC2\xB7 05 Memory "
              "cards \xC2\xB7 D Bench (developer view)"});
}

}  // namespace ps2::ui
