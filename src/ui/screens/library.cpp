#include "ui/screens/library.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>

namespace ps2::ui {

using namespace tok::comp;

namespace {

constexpr float kShelfW = 500;          // 15 spines at a 32 px pitch plus the bookends
constexpr float kShelfTop = 40;         // first spine row's top, below the head
constexpr float kRowPitch = kSpineH + kSpinePlank + 64;
constexpr float kPanelGap = 46;         // between the shelf and the details
constexpr float kPitch = kSpineW + kSpineGap;

std::string lower(std::string_view s) {
    std::string out(s);
    for (char& c : out) c = char(std::tolower(u8(c)));
    return out;
}

int rows_visible(const ScreenFrame& f) {
    return std::max(1, int((f.body.h - kShelfTop - kSpineH - kSpinePlank) / kRowPitch) + 1);
}

Color darker(Color c, float k) { return {u8(float(c.r) * k), u8(float(c.g) * k), u8(float(c.b) * k), 255}; }

/// The disc: silver, the cover (or the spine colour) on the label, a clear hub.
void disc(Painter& p, float cx, float cy, const LibraryItem& it) {
    Path rim;
    rim.circle(cx, cy, kDisc / 2);
    p.fill(rim, tok::obj::kDiscSilver);
    p.stroke(rim, 2, tok::obj::kDiscRim);
    const float lr = kDiscLabel / 2;
    if (it.cover) {
        // The cover's middle, cropped square, inside the label circle.
        const float side = lr * 2;
        const float aspect = float(it.cover->w) / float(std::max(1, it.cover->h));
        const float w = aspect >= 1 ? side * aspect : side, h = aspect >= 1 ? side : side / aspect;
        Canvas::ImageOpts o;
        o.circle_r = lr;
        o.circle_c = {cx, cy};
        p.image(*it.cover, {cx - w / 2, cy - h / 2, w, h}, o);
    } else {
        Path label;
        label.circle(cx, cy, lr);
        p.fill(label, it.spine.color);
    }
    const float hubs[3] = {kDiscHub[0] / 2, kDiscHub[1] / 2, kDiscHub[2] / 2};
    Path h0, h1, h2;
    h0.circle(cx, cy, hubs[0]);
    h1.circle(cx, cy, hubs[1]);
    h2.circle(cx, cy, hubs[2]);
    p.fill(h0, with_alpha(tok::obj::kDiscHubOuter, 0.85f));
    p.stroke(h0, 1, tok::obj::kDiscRim);
    p.fill(h1, tok::obj::kDiscHubInner);
    p.fill(h2, tok::obj::kDiscHole);
    TextStyle t = display(14);
    t.size = fit_size(p.px(t), it.title, p.px(lr * 1.3f), {p.px(14), p.px(12), p.px(10)}) / p.scale();
    p.text_center(t, cx, cy + lr * 0.72f, tok::obj::kSpineText, p.elide(t, it.title, lr * 1.3f));
}

/// The case's cover: a band (serial · region), the picture, the title over
/// the spine colour.
void cover(Painter& p, float x, float y, const LibraryItem& it) {
    const Rect r{x, y, kCoverW, kCoverH};
    p.fill_rect(r, it.spine.color);
    p.fill_rect({x, y, kCoverW, kCoverBand}, tok::obj::kSpineBand);
    const TextStyle bt = data(9);
    std::string band = it.serial;
    if (!it.region.empty()) band += (band.empty() ? "" : " \xC2\xB7 ") + it.region;
    p.text(bt, x + 8, p.cap_baseline(bt, y, kCoverBand), tok::obj::kSpineBandText, band);
    const Rect art{x, y + kCoverBand, kCoverArtW, kCoverArtH};
    if (it.cover) {
        p.push_clip(art);
        const float aspect = float(it.cover->w) / float(std::max(1, it.cover->h));
        const float w = std::max(art.w, art.h * aspect), h = w / aspect;
        p.image(*it.cover, {art.cx() - w / 2, art.cy() - h / 2, w, h});
        p.pop_clip();
    } else {
        // Typographic cover: the spine colour, darker, with the title large.
        p.fill_rect(art, darker(it.spine.color, 0.78f));
        TextStyle big = display(44);
        std::vector<std::string> lines;
        for (float z : {44.0f, 36.0f, 30.0f}) {
            big.size = z;
            if (wrap(p.px(big), it.title, p.px(art.w - 24), 3, lines)) break;
        }
        float by = art.y + 14 + big.size * 0.8f;
        for (const std::string& l : lines) {
            p.text(big, art.x + 12, by, with_alpha(tok::obj::kSpineText, 0.22f), l);
            by += big.size * tok::font::kDisplayLineHeight;
        }
    }
    // Title: up to 3 lines at 24, then 20, then ellipsis.
    const float ty = art.b() + 12;
    TextStyle tt = display(tok::font::kCoverTitle);
    std::vector<std::string> lines;
    bool fits = wrap(p.px(tt), it.title, p.px(kCoverW - 20), 3, lines);
    if (!fits) {
        tt.size = 20;
        fits = wrap(p.px(tt), it.title, p.px(kCoverW - 20), 3, lines);
        if (!fits) {
            lines.resize(std::min<size_t>(lines.size(), 3));
            if (!lines.empty()) lines.back() = p.elide(tt, lines.back() + "\xE2\x80\xA6", kCoverW - 20);
        }
    }
    const float lh = tt.size * tok::font::kDisplayLineHeight;
    float by = ty + p.cap(tt);
    for (const std::string& l : lines) {
        p.text(tt, x + 10, by, tok::obj::kSpineText, l);
        by += lh;
    }
    const TextStyle dt = data(9);
    p.text(dt, x + 10, r.b() - 12, tok::obj::kSpineBandText, it.disc.empty() ? std::string("?") : it.disc);
}

void shelf(Painter& p, const ScreenFrame& f, const LibraryModel& m, const std::vector<int>& vis,
           const LibraryState& s) {
    const tok::Theme& t = p.theme();
    const float x0 = f.body.x, top = f.body.y + kShelfTop;
    const int rows = rows_visible(f);
    p.push_clip({f.body.x - 1, f.body.y, kShelfW + 2, f.body.h});
    for (int r = 0; r < rows; ++r) {
        const int row = s.first_row + r;
        const float rt = top + float(r) * kRowPitch;
        const float bottom = rt + kSpineH;
        // Bookends and the plank.
        p.fill_rect({x0, rt - 18, 1.5f, kSpineH + 18}, t.fg);
        p.fill_rect({x0 + kShelfW - 1.5f, rt - 18, 1.5f, kSpineH + 18}, t.fg);
        p.fill_rect({x0, bottom, kShelfW, kSpinePlank}, t.fg);
        for (int c = 0; c < kSpinePerRow; ++c) {
            const int i = row * kSpinePerRow + c;
            if (i >= int(vis.size())) break;
            const float sx = x0 + 10 + float(c) * kPitch;
            const bool sel = i == s.selected;
            spine(p, sx, bottom, m.items[size_t(vis[size_t(i)])].spine, sel ? kSpineSelectedLift : 0);
            if (sel) {
                Path tri;
                const float cx = sx + kSpineW / 2, ty = bottom + kSpinePlank + 18;
                tri.polygon({{cx - 6, ty + 9}, {cx, ty}, {cx + 6, ty + 9}});
                p.fill(tri, t.spot);
            }
        }
    }
    p.pop_clip();
}

void empty_shelf(Painter& p, const ScreenFrame& f, const LibraryModel& m) {
    const tok::Theme& t = p.theme();
    const float x0 = f.body.x, top = f.body.y + kShelfTop;
    p.stroke_rect({x0, top - 18, kShelfW, kSpineH + 18 + kSpinePlank}, 1.5f, t.line);
    const TextStyle r = reading(tok::font::kReadingIntro);
    p.text(r, x0 + 24, top + 60, t.fg, "No games in " + m.folder);
    p.text(reading(), x0 + 24, top + 88, t.fg2, "Drop a disc image or a folder on this window,");
    p.text(reading(), x0 + 24, top + 108, t.fg2, "or choose the games folder in Settings (F2).");
}

void details(Painter& p, const ScreenFrame& f, const LibraryItem& it, Device dev) {
    const tok::Theme& t = p.theme();
    const float x = f.body.x + kShelfW + kPanelGap, w = f.body.r() - x;
    const float top = f.body.y + 22;
    // The open case.
    // At the design size the case is 654 x 300; a smaller window shrinks
    // the case's contents as one drawing (k) so the disc and cover keep
    // their proportions and the details below still fit.
    const float case_h = std::clamp(f.body.h - 400, 160.0f, kCaseH);
    const float k = std::min({1.0f, case_h / kCaseH, w / 654});
    const Rect shell{x, top, w, case_h};
    Path sp;
    sp.rrect(shell, kCaseRadius);
    p.fill(sp, tok::obj::kCaseShell);
    p.stroke(sp, 1, tok::obj::kCaseShellEdge);
    {
        Painter q(p.canvas(), p.scale() * k, t);
        const float cx = shell.cx() / k, cy = shell.cy() / k;  // the 654 x 300 layout, centred
        disc(q, cx - 327 + 59 + kDisc / 2, cy, it);
        cover(q, cx + 327 - 61 - kCoverW, cy - kCoverH / 2, it);
    }

    // Title and serial.
    TextStyle tt = display(tok::font::kTitle);
    const float tw = w - 120;
    tt.size = fit_size(p.px(tt), it.title, p.px(tw), {p.px(38), p.px(32), p.px(28)}) / p.scale();
    const float tb = shell.b() + 50;
    p.text(tt, x, tb, t.fg, p.elide(tt, it.title, tw));
    p.text_right(data(tok::font::kDataBody), f.body.r(), tb, t.fg2, it.serial);

    // Rows.
    struct Row {
        const char* label;
        std::string value;
        bool reading;
    };
    const Row rows[] = {
        {"DISC", it.readable ? it.disc : "Can't read: " + it.error, false},
        {"LAST STATE", it.last_state.empty() ? "None yet" : it.last_state, false},
        {"MEMORY CARD", it.card.empty() ? "No saves for this game" : it.card, false},
        {"TESTED", it.tested, true},
    };
    float y = tb + 31;
    for (const Row& r : rows) {
        p.text(label_text(), x, y - 1, t.fg2, r.label);
        const TextStyle vt = r.reading ? reading() : data(tok::font::kDataBody);
        p.text(vt, x + 118, y, t.fg, p.elide(vt, r.value, w - 118));
        y += 24;
    }
    // Buttons.
    const float by = y + 1;
    const float rw = 157;
    const bool pad = dev == Device::Pad;
    button(p, {x, by, w - rw - 14, kButtonH}, ButtonKind::Primary, "Play", pad ? "" : "Enter");
    if (!it.last_state.empty())
        button(p, {f.body.r() - rw, by, rw, kButtonH}, ButtonKind::Secondary, "Resume state", pad ? "" : "F7");
}

void find_field(Painter& p, const ScreenFrame& f, const LibraryState& s) {
    const tok::Theme& t = p.theme();
    const float x = f.head.r() - 227, base = p.cap_baseline(display(tok::font::kHeadNumber), f.head.y, f.head.h);
    p.text(label_text(), x, base - 1, t.fg2, "FIND");
    const TextStyle it = ui_text(tok::font::kUiBody);
    if (s.find.empty())
        p.text(it, x + 45, base, t.fg2, "Title or serial");
    else
        p.text(it, x + 45, base, t.fg, p.elide(it, s.find + "_", 180));
    p.hrule(x, f.head.r(), base + 9, 1, t.fg);
}

}  // namespace

std::vector<int> library_visible(const LibraryModel& m, const std::string& find) {
    std::vector<int> out;
    const std::string q = lower(find);
    for (size_t i = 0; i < m.items.size(); ++i) {
        const LibraryItem& it = m.items[i];
        if (q.empty() || lower(it.title).find(q) != std::string::npos || lower(it.serial).find(q) != std::string::npos)
            out.push_back(int(i));
    }
    return out;
}

int library_selected(const LibraryModel& m, const LibraryState& s) {
    const std::vector<int> vis = library_visible(m, s.find);
    if (vis.empty()) return -1;
    return vis[size_t(std::clamp(s.selected, 0, int(vis.size()) - 1))];
}

LibraryCmd library_handle(LibraryState& s, const LibraryModel& m, const InputEv& ev) {
    s.device = ev.dev;
    const int n = int(library_visible(m, s.find).size());
    auto move = [&](int d) {
        if (n) s.selected = std::clamp(s.selected + d, 0, n - 1);
    };
    const bool has = n > 0 && library_selected(m, s) >= 0;
    switch (ev.act) {
    case Act::Left: move(-1); break;
    case Act::Right: move(1); break;
    case Act::Up: move(-kSpinePerRow); break;
    case Act::Down: move(kSpinePerRow); break;
    case Act::Confirm: return has ? LibraryCmd::Play : LibraryCmd::None;
    case Act::F7:
    case Act::Square:
        if (has && !m.items[size_t(library_selected(m, s))].last_state.empty()) return LibraryCmd::Resume;
        break;
    case Act::Tab: return LibraryCmd::Cards;
    case Act::F2:
    case Act::Start: return LibraryCmd::Settings;
    case Act::Back:
        if (!s.find.empty()) {
            s.find.clear();
            s.selected = 0;
            break;
        }
        return LibraryCmd::Quit;
    case Act::Text:
        s.find += ev.text;
        s.selected = 0;
        break;
    case Act::Backspace:
        if (!s.find.empty()) {
            s.find.pop_back();
            while (!s.find.empty() && (u8(s.find.back()) & 0xC0) == 0x80) s.find.pop_back();
            s.selected = 0;
        }
        break;
    default:
        break;
    }
    return LibraryCmd::None;
}

void draw_library(Painter& p, const ScreenFrame& f, const LibraryModel& m, LibraryState& s) {
    const tok::Theme& t = p.theme();
    p.canvas().clear(t.bg);
    const std::vector<int> vis = library_visible(m, s.find);
    if (!vis.empty()) s.selected = std::clamp(s.selected, 0, int(vis.size()) - 1);
    // Keep the selected row on the shelf.
    const int rows = rows_visible(f), sel_row = vis.empty() ? 0 : s.selected / kSpinePerRow;
    if (sel_row < s.first_row) s.first_row = sel_row;
    if (sel_row >= s.first_row + rows) s.first_row = sel_row - rows + 1;

    char ctx[96];
    std::snprintf(ctx, sizeof ctx, "%zu DISC%s \xC2\xB7 %s", m.items.size(), m.items.size() == 1 ? "" : "S",
                  m.folder.c_str());
    head(p, f, "01", "LIBRARY", ctx, "");
    find_field(p, f, s);

    if (m.items.empty()) {
        empty_shelf(p, f, m);
    } else {
        shelf(p, f, m, vis, s);
        if (vis.empty())
            p.text(reading(tok::font::kReadingIntro), f.body.x + kShelfW + kPanelGap, f.body.y + 60, t.fg2,
                   "Nothing matches \xE2\x80\x9C" + s.find + "\xE2\x80\x9D.");
        else
            details(p, f, m.items[size_t(vis[size_t(s.selected)])], s.device);
    }
    if (!m.notice.empty())
        p.text(reading(), f.body.x + kShelfW + kPanelGap, f.body.b() - 14, t.spot,
               p.elide(reading(), m.notice, f.body.r() - f.body.x - kShelfW - kPanelGap));

    const bool pad = s.device == Device::Pad;
    std::vector<Hint> h;
    if (m.items.empty()) {
        // Only what works on an empty shelf.
        if (pad)
            h = {{{Btn::pad(PadGlyph::Triangle)}, "Memory cards"}, {{Btn::pill("START")}, "Settings"}};
        else
            h = {{{Btn::key("Tab")}, "Memory cards"}, {{Btn::key("F2")}, "Settings"}};
        foot(p, f, h, pad ? Hint{{Btn::pad(PadGlyph::Circle)}, "Quit"} : Hint{{Btn::key("Esc")}, "Quit"});
    } else if (pad) {
        h = {{{Btn::pill("D-PAD")}, "Choose"},
             {{Btn::pad(PadGlyph::Cross)}, "Play"},
             {{Btn::pad(PadGlyph::Square)}, "Resume last state"},
             {{Btn::pad(PadGlyph::Triangle)}, "Memory cards"},
             {{Btn::pill("START")}, "Settings"}};
        foot(p, f, h, {{Btn::pad(PadGlyph::Circle)}, "Quit"});
    } else {
        h = {{{Btn::key("\xE2\x86\x90"), Btn::key("\xE2\x86\x92"), Btn::key("\xE2\x86\x91"), Btn::key("\xE2\x86\x93")},
              "Choose"},
             {{Btn::key("Enter")}, "Play"},
             {{Btn::key("F7")}, "Resume last state"},
             {{Btn::key("Tab")}, "Memory cards"},
             {{Btn::key("F2")}, "Settings"}};
        foot(p, f, h, {{Btn::key("Esc")}, "Quit"});
    }
}

}  // namespace ps2::ui
