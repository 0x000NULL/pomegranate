#include "ui/screens/paused.h"

#include <algorithm>
#include <cstdio>

namespace ps2::ui {

using namespace tok::panelc;

namespace {

constexpr const char* kItems[] = {"RESUME", "SAVE STATE", "LOAD STATE", "MEMORY CARDS", "SETTINGS", "RESET", "QUIT"};

/// Picture units -> design px for one paused layout.
struct Units {
    PictureUnits u;
    float X(float x) const { return u.box.x + x * u.unit; }
    float Y(float y) const { return u.box.y + y * u.unit; }
    float L(float v) const { return v * u.unit; }
    Rect R(Rect r) const { return u.map(r); }
    TextStyle T(TextStyle t) const {
        t.size *= u.unit;
        t.tracking *= u.unit;
        return t;
    }
};

bool slot_mode(PausedMode m) { return m == PausedMode::Save || m == PausedMode::Load || m == PausedMode::ConfirmLoad; }

void menu(Painter& p, const Units& k, const PausedModel& m, const PausedState& s) {
    panel(p.canvas(), p.px(k.R(kMenu)), p.px(k.L(1)));
    const TextStyle it = k.T(display(tok::font::kPanelItem));
    for (int i = 0; i < int(PausedItem::Count); ++i) {
        const float base = k.Y(kMenu.y + 46 + float(i) * kItemPitch);
        const bool sel = i == int(s.item);
        const bool on = paused_enabled(m, PausedItem(i));
        const Color c = !on ? tok::panel::kShade : sel ? tok::panel::kRed : tok::panel::kInk;
        p.text(it, k.X(kMenu.x + 41), base, c, kItems[i]);
        if (sel) {
            Path tri;
            const float x = k.X(kMenu.x + 22), h = k.L(14), w = k.L(9);
            const float cy = base - p.cap(it) / 2;
            tri.polygon({{x, cy - h / 2}, {x + w, cy}, {x, cy + h / 2}});
            p.fill(tri, tok::panel::kRed);
        }
    }
}

void slots(Painter& p, const Units& k, const PausedModel& m, const PausedState& s) {
    panel(p.canvas(), p.px(k.R(kSlotsRect)), p.px(k.L(1)));
    const char* title = s.item == PausedItem::Load ? "LOAD FROM SLOT" : "SAVE TO SLOT";
    p.text(k.T(display(tok::font::kPanelTitle)), k.X(kSlotsRect.x + 15), k.Y(kSlotsRect.y + 30), tok::panel::kDim, title);
    int used = 0;
    for (const PausedSlot& sl : m.slots) used += sl.used;
    char cnt[24];
    std::snprintf(cnt, sizeof cnt, "%d of %d used", used, kSlots);
    p.text_right(k.T(data(9)), k.X(kSlotsRect.r() - 15), k.Y(kSlotsRect.y + 30), tok::panel::kDim, cnt);
    const bool active = slot_mode(s.mode);
    const TextStyle lt = k.T(data(9, Face::MonoSemi));
    for (int i = 0; i < kSlots; ++i) {
        const int col = i % kSlotCols, row = i / kSlotCols;
        const Rect t{kSlotsRect.x + 15.5f + float(col) * 66, kSlotsRect.y + 47 + float(row) * 72, kThumbW, kThumbH};
        const Rect r = k.R(t);
        const PausedSlot& sl = m.slots[size_t(i)];
        const bool sel = active && i == s.slot;
        if (sl.used && sl.thumb)
            p.image(*sl.thumb, r);
        else
            p.fill_rect(r, tok::panel::kEmpty);
        p.stroke_rect(r, k.L(1), sl.used ? tok::panel::kInk : tok::panel::kShade);
        if (sel) {
            const float o = k.L(kSelectedOutline);
            p.stroke_rect({r.x - o, r.y - o, r.w + 2 * o, r.h + 2 * o}, o, tok::panel::kRed);
        }
        const Color lc = sel ? tok::panel::kRed : tok::panel::kInk;
        const float lb = k.Y(t.b() + 14);
        char n[4];
        std::snprintf(n, sizeof n, "%d", i);
        p.text(lt, r.x, lb, lc, n);
        p.text_right(lt, r.r(), lb, sel ? lc : tok::panel::kDim, sl.used ? sl.time : std::string("\xE2\x80\x94"));
    }
}

/// A pad-or-key button and a verb in the bar, right-aligned at `right`;
/// returns the left edge used.
float bar_action(Painter& p, const Units& k, float right, float yc, const Btn& b, const char* verb, Color c) {
    const TextStyle vt = k.T(display(tok::font::kPanelBar));
    const float vw = p.text_w(vt, verb);
    const float x = right - vw;
    p.text(vt, x, yc + p.cap(vt) / 2, c, verb);
    const float d = k.L(22);
    const float bx = x - k.L(10) - d;
    if (b.kind == Btn::Kind::Pad) {
        Path ring;
        ring.circle(bx + d / 2, yc, (d - k.L(1.5f)) / 2);
        p.stroke(ring, k.L(1.5f), c);
        pad_glyph(p, bx + d / 2, yc, k.L(10), k.L(1.7f), b.glyph, c);
        return bx;
    }
    // A keycap at panel scale.
    const TextStyle kt = k.T(data(tok::font::kDataKey, Face::MonoSemi));
    const float kw = std::max(k.L(22), p.text_w(kt, b.label) + k.L(12));
    const float kx = right - vw - k.L(10) - kw;
    Path outer, inner;
    outer.rrect({kx, yc - k.L(11), kw, k.L(22)}, k.L(3));
    inner.rrect({kx + k.L(1.5f), yc - k.L(9.5f), kw - k.L(3), k.L(17.5f)}, k.L(1.5f));
    p.fill(outer, c);
    p.fill(inner, tok::panel::kCream);
    p.text_center(kt, kx + kw / 2, yc - k.L(11) + k.L(1.5f) + (k.L(17.5f) + p.cap(kt)) / 2, c, b.label);
    return kx;
}

void bar(Painter& p, const Units& k, const PausedModel& m, const PausedState& s) {
    const bool confirm = s.mode == PausedMode::ConfirmReset || s.mode == PausedMode::ConfirmQuit ||
                         s.mode == PausedMode::ConfirmLoad;
    Rect b = kBar;
    if (confirm) b = {kBar.x, kBar.y - 24, kBar.w, kBar.h + 24};
    const Rect r = k.R(b);
    panel(p.canvas(), p.px(r), p.px(k.L(1)));
    const bool pad = s.device == Device::Pad;
    const Btn ok = pad ? Btn::pad(PadGlyph::Cross) : Btn::key("Enter");
    const Btn back = pad ? Btn::pad(PadGlyph::Circle) : Btn::key("Esc");
    const TextStyle tt = k.T(display(tok::font::kPanelBar));
    const TextStyle st = k.T(data(9));
    const float yc = r.y + r.h / 2;
    float right = k.X(b.r() - 20);
    auto actions = [&](const char* verb) {
        right = bar_action(p, k, right, yc, back, "BACK", tok::panel::kInk) - k.L(26);
        right = bar_action(p, k, right, yc, ok, verb, tok::panel::kRed);
    };
    const float lx = k.X(b.x + 22);
    if (confirm) {
        std::string q, why;
        const char* verb = "OK";
        if (s.mode == PausedMode::ConfirmQuit) {
            q = "QUIT " + m.title + "?";
            why = "Unsaved progress since the last save is lost.";
            verb = "QUIT";
        } else if (s.mode == PausedMode::ConfirmReset) {
            q = "RESET " + m.title + "?";
            why = "The game starts again from the disc. Unsaved progress is lost.";
            verb = "RESET";
        } else {
            const PausedSlot& sl = m.slots[size_t(s.slot)];
            char head[32];
            std::snprintf(head, sizeof head, "LOAD SLOT %d?", s.slot);
            q = head;
            why = "Loading slot " + std::to_string(s.slot) + " also puts " +
                  (sl.cards.empty() ? std::string("the memory cards") : sl.cards) + " back as " +
                  (sl.saved.empty() ? std::string("they were") : "it was " + sl.saved) +
                  ". Game saves made after that will be lost.";
            verb = "LOAD";
        }
        actions(verb);
        const float maxw = right - lx - k.L(16);
        p.text(tt, lx, r.y + k.L(28), tok::panel::kInk, p.elide(tt, q, maxw));
        std::vector<std::string> lines;
        wrap(p.px(st), why, p.px(maxw), 2, lines);
        float y = r.y + k.L(46);
        for (const std::string& l : lines) {
            p.text(st, lx, y, tok::panel::kDim, l);
            y += k.L(13);
        }
        return;
    }
    if (!m.stopped.empty() && s.mode == PausedMode::Menu) {
        p.text(tt, lx, yc + p.cap(tt) / 2, tok::panel::kRed, p.elide(tt, m.stopped, r.w * 0.6f));
        bar_action(p, k, right, yc, ok, "SELECT", tok::panel::kRed);  // no Back: there is nothing to resume
        return;
    }
    if (slot_mode(s.mode)) {
        const PausedSlot& sl = m.slots[size_t(s.slot)];
        char head[48];
        if (sl.used)
            std::snprintf(head, sizeof head, "SLOT %d \xC2\xB7 %s", s.slot, sl.time.c_str());
        else
            std::snprintf(head, sizeof head, "SLOT %d \xC2\xB7 EMPTY", s.slot);
        const float w = p.text(tt, lx, yc + p.cap(tt) / 2, tok::panel::kInk, head);
        if (sl.used && !sl.saved.empty())
            p.text(st, lx + w + k.L(18), yc + p.cap(st) / 2, tok::panel::kDim, "saved " + sl.saved);
        if (s.mode == PausedMode::Save)
            actions(sl.used ? "OVERWRITE" : "SAVE");
        else
            actions(sl.used ? "LOAD" : "\xE2\x80\x94");
        return;
    }
    p.text(tt, lx, yc + p.cap(tt) / 2, tok::panel::kInk, p.elide(tt, m.title, r.w * 0.55f));
    right = bar_action(p, k, right, yc, back, "RESUME", tok::panel::kInk) - k.L(26);
    bar_action(p, k, right, yc, ok, "SELECT", tok::panel::kRed);
}

}  // namespace


bool paused_enabled(const PausedModel& m, PausedItem it) {
    if (m.stopped.empty()) return true;
    return it == PausedItem::Load || it == PausedItem::Reset || it == PausedItem::Quit;
}

Rect paused_picture(const ScreenFrame& f, const PausedModel& m) {
    const Rect area{0, f.head.b() + 29, f.w, f.foot.y - f.head.b() - 58};
    const int fw = m.frame ? m.frame->w : 640, fh = m.frame ? m.frame->h : 448;
    return picture_rect(area, PicSize::Fill, m.shape, fw, fh);
}

PausedCmd paused_handle(PausedState& s, const PausedModel& m, const InputEv& ev) {
    using K = PausedCmd::Kind;
    s.device = ev.dev;
    const int n = int(PausedItem::Count);
    auto step_item = [&](int d) {
        int i = int(s.item);
        for (int k = 0; k < n; ++k) {
            i = (i + d + n) % n;
            if (paused_enabled(m, PausedItem(i))) break;
        }
        s.item = PausedItem(i);
    };
    if (!paused_enabled(m, s.item)) step_item(1);
    if (ev.act == Act::F10) return {K::Bench, -1};
    switch (s.mode) {
    case PausedMode::Menu:
        switch (ev.act) {
        case Act::Up: step_item(-1); break;
        case Act::Down: step_item(1); break;
        case Act::Start:
            if (m.stopped.empty()) return {K::Resume, -1};
            break;
        case Act::Back:
            if (m.stopped.empty()) return {K::Resume, -1};
            break;
        case Act::Tab: return {K::States, -1};
        case Act::Confirm:
            switch (s.item) {
            case PausedItem::Resume: return {K::Resume, -1};
            case PausedItem::Save: s.mode = PausedMode::Save; break;
            case PausedItem::Load: s.mode = PausedMode::Load; break;
            case PausedItem::Cards: return {K::Cards, -1};
            case PausedItem::Settings: return {K::Settings, -1};
            case PausedItem::Reset: s.mode = PausedMode::ConfirmReset; break;
            case PausedItem::Quit: s.mode = PausedMode::ConfirmQuit; break;
            default: break;
            }
            break;
        default: break;
        }
        break;
    case PausedMode::Save:
    case PausedMode::Load:
        switch (ev.act) {
        case Act::Left:
        case Act::L1: s.slot = (s.slot + kSlots - 1) % kSlots; break;
        case Act::Right:
        case Act::R1: s.slot = (s.slot + 1) % kSlots; break;
        case Act::Up:
        case Act::Down: s.slot = (s.slot + kSlotCols) % kSlots; break;
        case Act::Back: s.mode = PausedMode::Menu; break;
        case Act::Confirm:
            if (s.mode == PausedMode::Save) {
                s.mode = PausedMode::Menu;
                return {K::Save, s.slot};
            }
            if (m.slots[size_t(s.slot)].used) {
                if (m.slots[size_t(s.slot)].card_newer) {
                    s.mode = PausedMode::ConfirmLoad;
                    break;
                }
                s.mode = PausedMode::Menu;
                return {K::Load, s.slot};
            }
            break;
        default: break;
        }
        break;
    case PausedMode::ConfirmReset:
    case PausedMode::ConfirmQuit:
    case PausedMode::ConfirmLoad:
        if (ev.act == Act::Back) {
            s.mode = s.mode == PausedMode::ConfirmLoad ? PausedMode::Load : PausedMode::Menu;
        } else if (ev.act == Act::Confirm) {
            const PausedMode was = s.mode;
            s.mode = PausedMode::Menu;
            if (was == PausedMode::ConfirmReset) return {K::Reset, -1};
            if (was == PausedMode::ConfirmQuit) return {K::Quit, -1};
            return {K::Load, s.slot};
        }
        break;
    }
    return {};
}

void draw_paused(Painter& p, const ScreenFrame& f, const PausedModel& m, const PausedState& s) {
    const tok::Theme& t = p.theme();
    p.canvas().clear(t.bg);
    head(p, f, "02", "PAUSED", m.title, m.head_right, true);
    const Rect pic = paused_picture(f, m);
    if (m.frame) {
        Canvas::ImageOpts o;
        o.dim = tok::picture::kDim;
        p.image(*m.frame, pic, o);
    }
    const Units k{picture_units(pic)};
    menu(p, k, m, s);
    if (s.item == PausedItem::Save || s.item == PausedItem::Load || slot_mode(s.mode)) slots(p, k, m, s);
    bar(p, k, m, s);

    const bool pad = s.device == Device::Pad;
    std::vector<Hint> h;
    if (pad)
        h = {{{Btn::pad(PadGlyph::Cross)}, "Select"},
             {{Btn::pad(PadGlyph::Circle)}, "Back"},
             {{Btn::pill("L1"), Btn::pill("R1")}, "Change slot"},
             {{Btn::pill("START")}, "Resume"}};
    else
        h = {{{Btn::key("Enter")}, "Select"},
             {{Btn::key("Esc")}, "Back"},
             {{Btn::key("\xE2\x86\x90"), Btn::key("\xE2\x86\x92")}, "Change slot"},
             {{Btn::key("Tab")}, "All states"}};
    foot(p, f, h, {{Btn::key("F10")}, "Bench"});
}

}  // namespace ps2::ui
