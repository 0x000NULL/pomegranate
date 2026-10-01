#include "ui/screens/save_states.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numbers>

namespace ps2::ui {

using namespace tok::comp;

namespace {

constexpr float kStripW = kFilmPadX * 2 + kFilmPerStrip * kFilmFrameW + (kFilmPerStrip - 1) * kFilmFrameGap;
constexpr float kFrameTop = kFilmSprocket + 2;
constexpr float kPrintH = 22;
constexpr float kStripH = kFrameTop + kFilmFrameH + kPrintH + kFilmSprocket;
constexpr float kStripY[2] = {32, 234};  // below the head
constexpr float kSideW = 324;            // the details column

Rect frame_rect(int i) {  // in strip coordinates
    const int c = i % kFilmPerStrip;
    return {kFilmPadX + float(c) * (kFilmFrameW + kFilmFrameGap), kFrameTop, kFilmFrameW, kFilmFrameH};
}

/// One strip (five slots from `first`) drawn flat into `q`'s canvas.
void strip(Painter& q, const StatesModel& m, int first, int first_empty) {
    q.fill_rect({0, 0, kStripW, kStripH}, tok::obj::kFilm);
    // Sprocket holes, top and bottom.
    const Color hole = tok::kPaper.bg;
    for (float x = 9; x + kFilmHoleW < kStripW; x += kFilmHolePitch) {
        Path a, b;
        a.rrect({x, (kFilmSprocket - kFilmHoleH) / 2, kFilmHoleW, kFilmHoleH}, 1.5f);
        b.rrect({x, kStripH - kFilmSprocket + (kFilmSprocket - kFilmHoleH) / 2, kFilmHoleW, kFilmHoleH}, 1.5f);
        q.fill(a, hole);
        q.fill(b, hole);
    }
    const TextStyle et = data(tok::font::kDataSmall);
    for (int c = 0; c < kFilmPerStrip; ++c) {
        const int i = first + c;
        const StateSlot& s = m.slots[size_t(i)];
        const Rect r = frame_rect(i);
        if (s.used && s.thumb) {
            q.image(*s.thumb, r);
        } else {
            q.fill_rect(r, tok::obj::kFilmEmpty);
            q.stroke_rect(r, 1, rgb(0x2A2825));
            const TextStyle big = display(16);
            q.text_center(big, r.cx(), r.cy() + (i == first_empty ? 0 : 6), tok::obj::kFilmEmptyText, "EMPTY");
            if (i == first_empty && m.can_save)
                q.text_center(data(9), r.cx(), r.cy() + 18, tok::obj::kFilmEmptyText, "F5 saves here");
        }
        const float base = r.b() + 16;
        Path tri;
        tri.polygon({{r.x + 2, base - 7}, {r.x + 7, base - 3.5f}, {r.x + 2, base}});
        q.fill(tri, tok::kNight.spot);
        char n[4];
        std::snprintf(n, sizeof n, "%d", i);
        q.text(et, r.x + 14, base, tok::obj::kFilmEdgeText, n);
        const std::string fr = s.used ? "FR " + frame_number(s.frame) : std::string("FR \xE2\x80\x94");
        q.text_center(et, r.cx() + 4, base, tok::obj::kFilmEdgeText, fr);
        q.text_right(et, r.r(), base, tok::obj::kFilmEdgeText, s.used ? s.time : std::string("\xE2\x80\x94"));
    }
}

}  // namespace

StatesCmd states_handle(StatesState& s, const StatesModel& m, const InputEv& ev) {
    using K = StatesCmd::Kind;
    s.device = ev.dev;
    const StateSlot& cur = m.slots[size_t(s.slot)];
    if (s.confirm_delete || s.confirm_load) {
        const bool del = s.confirm_delete;
        s.confirm_delete = s.confirm_load = false;
        if (ev.act == Act::Confirm || (del && ev.act == Act::Delete)) return {del ? K::Delete : K::Load, s.slot};
        return {};
    }
    switch (ev.act) {
    case Act::Left:
    case Act::L1: s.slot = (s.slot + kSlots - 1) % kSlots; break;
    case Act::Right:
    case Act::R1: s.slot = (s.slot + 1) % kSlots; break;
    case Act::Up:
    case Act::Down: s.slot = (s.slot + kFilmPerStrip) % kSlots; break;
    case Act::Confirm:
    case Act::F7:
        if (cur.used) {
            if (cur.card_newer) {
                s.confirm_load = true;
                break;
            }
            return {K::Load, s.slot};
        }
        break;
    case Act::F5:
    case Act::Square:
        if (m.can_save) return {K::Save, s.slot};
        break;
    case Act::Delete:
    case Act::Tab:
        if (cur.used) s.confirm_delete = true;
        break;
    case Act::Back: return {K::Back, -1};
    default: break;
    }
    return {};
}

void draw_states(Painter& p, const ScreenFrame& f, const StatesModel& m, const StatesState& s) {
    const tok::Theme& t = p.theme();
    p.canvas().clear(t.bg);
    int used = 0, first_empty = -1;
    for (int i = 0; i < kSlots; ++i) {
        used += m.slots[size_t(i)].used;
        if (!m.slots[size_t(i)].used && first_empty < 0) first_empty = i;
    }
    char right[64];
    std::snprintf(right, sizeof right, "%d of %d slots \xC2\xB7 %s", used, kSlots, m.folder.c_str());
    head(p, f, "03", "SAVE STATES", m.title, right, true);

    // The strips, drawn flat off-canvas and laid down tilted.
    const float sx = f.body.x;
    const float avail = f.body.r() - kSideW - 40 - sx;
    const float k = std::min(1.0f, avail / kStripW);  // narrow windows shrink the strips
    for (int st = 0; st < 2; ++st) {
        Canvas off(int(std::ceil(p.px(kStripW * k))), int(std::ceil(p.px(kStripH * k))));
        off.clear({0, 0, 0, 0});
        Painter q(off, p.scale() * k, t);
        strip(q, m, st * kFilmPerStrip, first_empty);
        const Image img{off.width(), off.height(), off.pixels()};
        const Rect dst{sx, f.body.y + kStripY[st] * k, kStripW * k, kStripH * k};
        // Shadow, then the strip.
        Canvas::ImageOpts o;
        o.degrees = kFilmTilt[st];
        Path sh;
        sh.rect({dst.x + 3, dst.y + 6, dst.w, dst.h});
        p.fill(sh, with_alpha(rgb(0x000000), 0.12f));
        p.image(img, dst, o);
        // The grease-pencil ring around the selected frame, following the tilt.
        if (s.slot / kFilmPerStrip == st && m.pencil) {
            const Rect fr = frame_rect(s.slot);
            const float rad = kFilmTilt[st] * std::numbers::pi_v<float> / 180;
            const float dx = (fr.cx() - kStripW / 2) * k, dy = (fr.cy() - kStripH / 2) * k;
            const float cx = dst.cx() + dx * std::cos(rad) - dy * std::sin(rad);
            const float cy = dst.cy() + dx * std::sin(rad) + dy * std::cos(rad);
            p.svg(*m.pencil, cx - 107 * k, cy - 84 * k, k);
        }
    }
    const float note_y = f.body.y + (kStripY[1] + kStripH) * k + 40;
    const TextStyle rt = reading();
    std::vector<std::string> lines;
    wrap(p.px(rt), "A state holds the whole console, memory cards included. Loading one puts the cards back exactly "
         "as they were at that moment.", p.px(std::min(600.0f, avail)), 4, lines);
    float ly = note_y;
    for (const std::string& l : lines) {
        p.text(rt, sx, ly, t.fg2, l);
        ly += rt.size * tok::font::kReadingLineHeight;
    }

    // Details column: scaled down as one drawing when the window is short.
    const float k2 = std::min(1.0f, (f.body.h - 24) / 600);
    Painter d(p.canvas(), p.scale() * k2, t);
    const float top = f.body.y / k2;
    const float x = f.body.r() / k2 - kSideW;
    const bool pad = s.device == Device::Pad;
    {
    const StateSlot& cur = m.slots[size_t(s.slot)];
    const float lcx = x + kSideW / 2, lcy = top + 166;
    Path ring;
    ring.circle(lcx, lcy, kLoupe / 2);
    d.fill(ring, tok::obj::kLoupeRing);
    const float inner = kLoupe / 2 - kLoupeRing;
    if (cur.used && cur.full) {
        // 1:1 picture units: the frame at 640x480 design px, its centre in the loupe.
        Canvas::ImageOpts o;
        o.circle_r = inner;
        o.circle_c = {lcx, lcy};
        d.image(*cur.full, {lcx - 320, lcy - 240, 640, 480}, o);
    } else {
        Path in;
        in.circle(lcx, lcy, inner);
        d.fill(in, tok::obj::kFilmEmpty);
        d.text_center(display(22), lcx, lcy + 8, tok::obj::kFilmEmptyText, "EMPTY");
    }
    const float tb = top + 349;
    char head_s[16];
    std::snprintf(head_s, sizeof head_s, "SLOT %d", s.slot);
    d.text(display(tok::font::kSlot), x, tb, t.fg, head_s);
    if (cur.used) d.text_right(data(tok::font::kDataSmall), (x + kSideW), tb, t.fg2, cur.saved);
    d.hrule(x, (x + kSideW), tb + 12, 1.5f, t.fg);
    struct Row {
        const char* label;
        std::string value;
    };
    const Row rows[] = {
        {"FRAME", cur.used ? frame_number(cur.frame) : std::string("\xE2\x80\x94")},
        {"PLAY TIME", cur.used ? cur.time : std::string("\xE2\x80\x94")},
        {"CARDS", cur.used ? cur.cards : std::string("\xE2\x80\x94")},
        {"FILE", cur.used ? cur.file : std::string("\xE2\x80\x94")},
    };
    float y = tb + 37;
    for (const Row& r : rows) {
        d.text(label_text(), x, y - 1, t.fg2, r.label);
        const TextStyle vt = data(tok::font::kDataBody);
        d.text(vt, x + 96, y, t.fg, d.elide(vt, r.value, kSideW - 96, Elide::Middle));
        y += 23;
    }
    const float by = y + 2;
    if (s.confirm_delete || s.confirm_load) {
        char q[64];
        std::snprintf(q, sizeof q, s.confirm_delete ? "Delete slot %d?" : "Load slot %d?", s.slot);
        d.text(ui_text(tok::font::kUiEmphasis, true), x, by + 18, s.confirm_delete ? t.spot : t.fg, q);
        if (s.confirm_load) {
            std::vector<std::string> warn;
            wrap(d.px(reading()), "Loading it also puts " + cur.cards + " back as it was " + cur.saved +
                 ". Game saves made after that will be lost.", d.px(kSideW), 3, warn);
            float wy = by + 40;
            for (const std::string& l : warn) {
                d.text(reading(), x, wy, t.fg, l);
                wy += 19;
            }
        }
        const float hy = by + (s.confirm_load ? 112 : 50);
        hints(d, x, hy, {{{pad ? Btn::pad(PadGlyph::Cross) : Btn::key(s.confirm_delete ? "Del" : "Enter")},
                           s.confirm_delete ? "Delete" : "Load"},
                          {{pad ? Btn::pad(PadGlyph::Circle) : Btn::key("Esc")}, "Keep"}});
    } else {
        const float bw = m.can_save ? 198 : kSideW;
        if (cur.used) button(d, {x, by, bw, kButtonH}, ButtonKind::Primary, "Load", pad ? "" : "F7");
        if (m.can_save)
            button(d, {x + (cur.used ? bw + 18 : 0), by, cur.used ? kSideW - bw - 18 : kSideW, kButtonH},
                   ButtonKind::Secondary, cur.used ? "Save over" : "Save here", pad ? "" : "F5");
        if (cur.used) destructive(d, x, by + kButtonH + 28, "Delete this state");
    }
    }

    std::vector<Hint> h;
    if (pad)
        h = {{{Btn::pill("L1"), Btn::pill("R1")}, "Choose"},
             {{Btn::pad(PadGlyph::Cross)}, "Load"},
             {{Btn::pad(PadGlyph::Square)}, "Save over"},
             {{Btn::pad(PadGlyph::Triangle)}, "Delete"}};
    else
        h = {{{Btn::key("\xE2\x86\x90"), Btn::key("\xE2\x86\x92")}, "Choose"},
             {{Btn::key("F7")}, "Load"},
             {{Btn::key("F5")}, "Save over"},
             {{Btn::key("Del")}, "Delete"}};
    if (!m.can_save) h.erase(h.begin() + 2);
    foot(p, f, h, {{pad ? Btn::pad(PadGlyph::Circle) : Btn::key("Esc")}, "Back"});
}

}  // namespace ps2::ui
