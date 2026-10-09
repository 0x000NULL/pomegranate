#include "ui/screens/settings.h"

#include <algorithm>
#include <cstdio>
#include <vector>

#include "ui/widgets.h"

namespace ps2::ui {

namespace {

constexpr float kLeftW = 500;   // the picture / speed / sound column
constexpr float kRightX = 556;  // the controller column, from the body's left
constexpr float kRowH = tok::layout::kSettingsRow;
constexpr float kOptX = 124;  // option ticks, from the column's left

/// A keycap on the controller drawing: its place (tokens: the drawing's
/// own comment) and the controls it binds (sticks take four keys).
struct CapDef {
    float x, y;
    Control first;
    int count;
};
constexpr CapDef kCaps[] = {
    {99, 60, Control::Up, 1},       {58, 101, Control::Left, 1},     {140, 101, Control::Right, 1},
    {99, 142, Control::Down, 1},    {428, 64, Control::Triangle, 1}, {457, 124, Control::Circle, 1},
    {426, 154, Control::Cross, 1},  {344, 79, Control::Square, 1},   {148, 7, Control::L2, 1},
    {154, 29, Control::L1, 1},      {350, 7, Control::R2, 1},        {344, 29, Control::R1, 1},
    {206, 113, Control::Select, 1}, {268, 113, Control::Start, 1},   {220, 148, Control::L3, 1},
    {278, 148, Control::R3, 1},     {172, 193, Control::LUp, 4},     {302, 193, Control::RUp, 4},
};
constexpr int kCapCount = int(sizeof kCaps / sizeof kCaps[0]);

std::string cap_label(const KeyMap& k, const CapDef& c) {
    if (c.count == 1) return key_label(k[c.first]);
    // A stick: four keys. Letters read up, left, down, right ("IJKL", the
    // order they sit on the keyboard); keypad digits up, left, right, down
    // ("Num 8462", the mockup's spelling).
    std::string letters, digits;
    bool all_letters = true, all_keypad = true;
    static constexpr int kDigitOrder[4] = {0, 1, 3, 2};
    for (int i = 0; i < 4; ++i) {
        const std::string& s = k[Control(int(c.first) + i)];
        if (s.size() == 1) letters += s;
        else all_letters = false;
        const std::string& d = k[Control(int(c.first) + kDigitOrder[i])];
        if (d.size() == 8 && d.substr(0, 7) == "Keypad ") digits += d[7];
        else all_keypad = false;
    }
    if (all_letters) return letters;
    if (all_keypad) return "Num " + digits;
    return "4 keys";
}

/// The control's name in a sentence. Pad glyphs are never taken from a font
/// (DESIGN.md "Type"), so the sentence names the button in words.
const char* glyph_word(Control c) { return control_info(c).name; }

std::string drawing_text(int d, unsigned hw) {
    char buf[48];
    if (d < 0) std::snprintf(buf, sizeof buf, "auto \xC2\xB7 %d threads", auto_drawing_threads(hw));
    else if (d == 0) std::snprintf(buf, sizeof buf, "0 \xC2\xB7 on the game thread");
    else std::snprintf(buf, sizeof buf, "%d thread%s", d, d == 1 ? "" : "s");
    return buf;
}

bool path_row(SettingsRow r) { return r == SettingsRow::Card1 || r == SettingsRow::Card2 || r == SettingsRow::Games; }

}  // namespace

SettingsCmd settings_handle(SettingsState& st, SettingsModel& m, const InputEv& ev) {
    st.device = ev.dev;
    Settings& s = m.s;
    if (st.rebinding) {
        if (ev.act == Act::Back) {
            st.rebinding = false;
            return SettingsCmd::None;
        }
        if (ev.act != Act::Text || ev.text.empty()) return SettingsCmd::None;
        const CapDef& c = kCaps[st.cap];
        s.keys.assign(Control(int(c.first) + st.rebind_step), ev.text);
        if (++st.rebind_step >= c.count) st.rebinding = false;
        return SettingsCmd::Changed;
    }
    if (st.editing) {
        switch (ev.act) {
        case Act::Text: st.edit += ev.text; break;
        case Act::Backspace:
            if (!st.edit.empty()) st.edit.pop_back();
            while (!st.edit.empty() && (u8(st.edit.back()) & 0xC0) == 0x80) st.edit.pop_back();
            break;
        case Act::Back: st.editing = false; break;
        case Act::Confirm:
            st.editing = false;
            if (st.row == SettingsRow::Card1) s.card[0] = st.edit;
            else if (st.row == SettingsRow::Card2) s.card[1] = st.edit;
            else s.games_dir = st.edit;
            return SettingsCmd::Changed;
        default: break;
        }
        return SettingsCmd::None;
    }
    if (st.confirm_defaults) {
        st.confirm_defaults = false;
        if (ev.act == Act::F9 || ev.act == Act::Confirm) {
            s = Settings{};
            return SettingsCmd::Changed;
        }
        return SettingsCmd::None;
    }
    const int nrows = int(SettingsRow::Count);
    auto change = [&](int d) -> SettingsCmd {
        switch (st.row) {
        case SettingsRow::Size: s.size = s.size == PicSize::Fill ? PicSize::Whole : PicSize::Fill; break;
        case SettingsRow::Shape: s.shape = PicShape((int(s.shape) + 3 + d) % 3); break;
        case SettingsRow::Edges: s.sharp = !s.sharp; break;
        case SettingsRow::Window: s.fullscreen = !s.fullscreen; break;
        case SettingsRow::Pacing: s.vsync = !s.vsync; break;
        case SettingsRow::Processor: s.recompiler = !s.recompiler; break;
        case SettingsRow::Renderer: s.renderer = Renderer((int(s.renderer) + 3 + d) % 3); break;
        case SettingsRow::Drawing: s.drawing = std::clamp(s.drawing + d, -1, 64); break;
        case SettingsRow::Volume: s.volume = std::clamp(s.volume + 5 * d, 0, 100); break;
        case SettingsRow::Delay: s.delay_ms = std::clamp(s.delay_ms + 40 * d, 40, 120); break;
        case SettingsRow::Controller: st.cap = (st.cap + kCapCount + d) % kCapCount; return SettingsCmd::None;
        default: return SettingsCmd::None;
        }
        return SettingsCmd::Changed;
    };
    switch (ev.act) {
    case Act::Up: st.row = SettingsRow((int(st.row) + nrows - 1) % nrows); break;
    case Act::Down: st.row = SettingsRow((int(st.row) + 1) % nrows); break;
    case Act::Left:
    case Act::L1: return change(-1);
    case Act::Right:
    case Act::R1: return change(1);
    case Act::Confirm:
        if (st.row == SettingsRow::Controller) {
            st.rebinding = true;
            st.rebind_step = 0;
        } else if (path_row(st.row)) {
            st.editing = true;
            st.edit = st.row == SettingsRow::Card1 ? s.card[0] : st.row == SettingsRow::Card2 ? s.card[1] : s.games_dir;
        } else {
            return change(1);
        }
        break;
    case Act::F9: st.confirm_defaults = true; break;
    case Act::Back: return SettingsCmd::Back;
    default: break;
    }
    return SettingsCmd::None;
}

void draw_settings(Painter& po, const ScreenFrame& f, const SettingsModel& m, const SettingsState& st) {
    const tok::Theme& t = po.theme();
    po.canvas().clear(t.bg);
    head(po, f, "04", "SETTINGS", "FOR EVERY GAME", "ps2emu.toml", true);
    // A form, not a flow: below a 1200 x 650 body it shrinks as one drawing
    // (head and foot keep their size).
    const float bk = std::min({1.0f, f.body.w / 1200, f.body.h / 650});
    Painter p(po.canvas(), po.scale() * bk, t);
    const Rect B{f.body.x / bk, f.body.y / bk, f.body.w / bk, f.body.h / bk};
    const Settings& s = m.s;
    const float lx = B.x;
    const TextStyle sec = display(tok::font::kSection);
    const TextStyle lab = label_text();
    const float ty = 4;  // tick vertical nudge to the label's centre

    auto section = [&](float x, float w, float base, const char* name) {
        p.text(sec, x, base, t.fg, name);
        p.hrule(x, x + w, base + 11, 1, t.fg);
    };
    auto row_label = [&](SettingsRow r, float x, float yc, const char* name) {
        const bool sel = st.row == r;
        p.text(lab, x + 16, p.cap_baseline(lab, yc - 10, 20), sel ? t.spot : t.fg2, name);
        if (sel) {
            Path tri;
            tri.polygon({{x, yc - 6.5f}, {x + 8, yc}, {x, yc + 6.5f}});
            p.fill(tri, t.spot);
        }
    };
    auto ticks = [&](float x, float yc, std::initializer_list<std::pair<const char*, bool>> opts) {
        for (const auto& [name, on] : opts) x += tick_option(p, x, yc + ty - 4, on, name) + 20;
        return x;
    };
    auto note = [&](float x, float y, float w, std::string_view text) {
        std::vector<std::string> lines;
        wrap(p.px(reading()), text, p.px(w), 3, lines);
        for (const std::string& l : lines) {
            p.text(reading(), x, y, t.fg2, l);
            y += reading().size * tok::font::kReadingLineHeight;
        }
    };

    // ---- Picture --------------------------------------------------------------
    float y = B.y + 40;
    section(lx, kLeftW, y, "PICTURE");
    float yc = y + 32;
    row_label(SettingsRow::Size, lx, yc, "SIZE");
    ticks(lx + kOptX, yc, {{"Fill the window", s.size == PicSize::Fill}, {"Whole multiples", s.size == PicSize::Whole}});
    yc += kRowH;
    row_label(SettingsRow::Shape, lx, yc, "SHAPE");
    ticks(lx + kOptX, yc,
          {{"4:3", s.shape == PicShape::R4x3}, {"16:9", s.shape == PicShape::R16x9}, {"Stretch", s.shape == PicShape::Stretch}});
    yc += kRowH;
    row_label(SettingsRow::Edges, lx, yc, "EDGES");
    ticks(lx + kOptX, yc, {{"Smooth", !s.sharp}, {"Sharp", s.sharp}});
    yc += kRowH;
    row_label(SettingsRow::Window, lx, yc, "WINDOW");
    const float wx = ticks(lx + kOptX, yc, {{"Full screen", s.fullscreen}});
    keycap(p, wx - 4, yc + ty - 15, "Alt+Enter");
    yc += kRowH;
    row_label(SettingsRow::Pacing, lx, yc, "PACING");
    ticks(lx + kOptX, yc, {{"Wait for the display (vsync)", s.vsync}});
    note(lx + kOptX, yc + 36, kLeftW - kOptX, "16:9 is for games that offer a widescreen option in their own menus.");

    // ---- Speed ----------------------------------------------------------------
    y = yc + 96;
    section(lx, kLeftW, y, "SPEED");
    yc = y + 32;
    row_label(SettingsRow::Processor, lx, yc, "PROCESSOR");
    ticks(lx + kOptX, yc, {{"Fast (recompiler)", s.recompiler}});
    yc += kRowH;
    row_label(SettingsRow::Renderer, lx, yc, "RENDERER");
    ticks(lx + kOptX, yc,
          {{"Automatic", s.renderer == Renderer::Auto},
           {"Graphics card", s.renderer == Renderer::Gpu},
           {"Software", s.renderer == Renderer::Software}});
    yc += kRowH;
    row_label(SettingsRow::Drawing, lx, yc, "DRAWING");
    float dx = lx + kOptX;
    dx += keycap(p, dx, yc + ty - 15, "\xE2\x88\x92") + 10;
    const TextStyle dt = data(tok::font::kDataBody);
    dx += p.text(dt, dx, yc + ty, t.fg, drawing_text(s.drawing, m.hw_threads)) + 10;
    keycap(p, dx, yc + ty - 15, "+");
    std::string speed_note = m.game_running ? "Games play exactly the same either way. Changes here start with "
                                              "the next game."
                                            : "Games play exactly the same either way.";
    if (m.gpu_name.empty())
        speed_note += " No graphics card found.";
    else
        speed_note += " Graphics card: " + m.gpu_name + (m.gpu_auto ? "." : " (Automatic draws in software on it).");
    note(lx + kOptX, yc + 36, kLeftW - kOptX, speed_note);

    // ---- Sound ----------------------------------------------------------------
    y = yc + 108;  // room for a three-line note
    section(lx, kLeftW, y, "SOUND");
    yc = y + 32;
    row_label(SettingsRow::Volume, lx, yc, "VOLUME");
    const float sx = lx + kOptX, sw = 220;
    p.hrule(sx, sx + sw, yc + ty - 4.75f, 1.5f, t.fg);
    const float kx = sx + sw * float(s.volume) / 100.0f;
    p.fill_rect({kx - 5, yc + ty - 11, 10, 14}, st.row == SettingsRow::Volume ? t.spot : t.fg);
    char vol[16];
    std::snprintf(vol, sizeof vol, "%d %%", s.volume);
    p.text(dt, sx + sw + 14, yc + ty, t.fg, vol);
    yc += kRowH;
    row_label(SettingsRow::Delay, lx, yc, "DELAY");
    ticks(lx + kOptX, yc, {{"40 ms", s.delay_ms == 40}, {"80 ms", s.delay_ms == 80}, {"120 ms", s.delay_ms == 120}});

    // ---- Controller -----------------------------------------------------------
    const float rx = lx + kRightX, rw = B.r() - rx;
    y = B.y + 40;
    section(rx, rw, y, "CONTROLLER");
    p.text_right(lab, B.r(), y - 1, t.fg2, "PORT 1 \xC2\xB7 KEYBOARD \xC2\xB7 ENTER CHANGES A KEY");
    const float cx0 = rx + (rw - tok::comp::kControllerW) / 2, cy0 = y + 24;
    if (m.controller) p.svg(*m.controller, cx0, cy0);
    for (int i = 0; i < kCapCount; ++i) {
        const CapDef& c = kCaps[i];
        const bool marked = st.row == SettingsRow::Controller && st.cap == i;
        keycap(p, cx0 + c.x, cy0 + c.y, cap_label(s.keys, c), marked);
    }
    // The sentence under the drawing.
    const CapDef& mc = kCaps[std::clamp(st.cap, 0, kCapCount - 1)];
    std::string sent;
    if (st.rebinding) {
        const Control c = Control(int(mc.first) + st.rebind_step);
        sent = std::string("Press the new key for ") + glyph_word(c) + ", or Esc to keep " + key_label(s.keys[c]) +
               ". A plugged-in controller works as it is.";
    } else if (st.row == SettingsRow::Controller) {
        sent = std::string("Enter changes the key for ") + glyph_word(mc.first) + (mc.count > 1 ? " (four keys)" : "") +
               ". A plugged-in controller works as it is.";
    } else {
        sent = "Choose a key with \xE2\x86\x90 \xE2\x86\x92 on this row. A plugged-in controller works as it is.";
    }
    std::vector<std::string> lines;
    wrap(p.px(reading()), sent, p.px(rw), 2, lines);
    float sy = cy0 + tok::comp::kControllerH + 20;
    for (const std::string& l : lines) {
        p.text_center(reading(), rx + rw / 2, sy, st.rebinding ? t.spot : t.fg2, l);
        sy += 20;
    }
    // Files.
    struct FileRow {
        SettingsRow row;
        const char* label;
        std::string value;
    };
    const FileRow rows[] = {
        {SettingsRow::Card1, "MEMORY CARD 1", m.card_shown[0]},
        {SettingsRow::Card2, "MEMORY CARD 2", m.card_shown[1]},
        {SettingsRow::Games, "GAMES FOLDER", m.games_shown},
    };
    float fy = cy0 + tok::comp::kControllerH + 62;
    for (const FileRow& r : rows) {
        p.hrule(rx, B.r(), fy, 1, t.line);
        const float c = fy + 19.5f;
        const bool sel = st.row == r.row;
        if (sel) {
            Path tri;
            tri.polygon({{rx - 16, c - 6.5f}, {rx - 8, c}, {rx - 16, c + 6.5f}});
            p.fill(tri, t.spot);
        }
        p.text(lab, rx, p.cap_baseline(lab, c - 10, 20), sel ? t.spot : t.fg2, r.label);
        const TextStyle vt = data(tok::font::kDataBody);
        if (sel && st.editing) {
            p.text(vt, rx + 150, c + 4, t.fg, p.elide(vt, st.edit + "_", rw - 240, Elide::Middle));
            p.text_right(ui_text(13, true), B.r(), c + 4, t.fg2, "Enter keeps \xC2\xB7 Esc cancels");
        } else {
            p.text(vt, rx + 150, c + 4, t.fg, p.elide(vt, r.value, rw - 230, Elide::Middle));
            const TextStyle ct = ui_text(13, true);
            const float w = p.text_right(ct, B.r(), c + 4, t.fg, "Change");
            p.fill_rect({B.r() - w, c + 6.5f, w, 1}, t.fg);
        }
        fy += 39;
    }
    p.hrule(rx, B.r(), fy, 1, t.line);
    p.text(lab, rx, p.cap_baseline(lab, fy + 9.5f, 20), t.fg2, "SYSTEM PROGRAM");
    p.text(reading(), rx + 150, fy + 23.5f, t.fg, "Not needed. Games start without a PS2 BIOS.");
    p.hrule(rx, B.r(), fy + 39, 1, t.line);

    // Foot.
    const bool pad = st.device == Device::Pad;
    std::vector<Hint> h;
    if (st.confirm_defaults) {
        h = {{{}, "Put every setting back to its default?"},
             {{pad ? Btn::pad(PadGlyph::Cross) : Btn::key("F9")}, "Defaults"},
             {{pad ? Btn::pad(PadGlyph::Circle) : Btn::key("Esc")}, "Keep"}};
        foot(po, f, h, {});
        return;
    }
    if (pad)
        h = {{{Btn::pill("D-PAD")}, "Choose"}, {{Btn::pill("L1"), Btn::pill("R1")}, "Change"},
             {{Btn::pad(PadGlyph::Cross)}, "Change a key"}};
    else
        h = {{{Btn::key("\xE2\x86\x91"), Btn::key("\xE2\x86\x93")}, "Choose"},
             {{Btn::key("\xE2\x86\x90"), Btn::key("\xE2\x86\x92")}, "Change"},
             {{Btn::key("Enter")}, "Change a key"},
             {{Btn::key("F9")}, "Defaults"}};
    foot(po, f, h, {{pad ? Btn::pad(PadGlyph::Circle) : Btn::key("Esc")}, "Back"});
}

}  // namespace ps2::ui
