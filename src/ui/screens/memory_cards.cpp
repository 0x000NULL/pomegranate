#include "ui/screens/memory_cards.h"

#include <algorithm>
#include <cstdio>

namespace ps2::ui {

namespace {

constexpr float kLeftW = 340;   // the cards column
constexpr float kTableX = 388;  // the saves table, from the body's left
constexpr float kRowH = tok::layout::kListRow + 1;
constexpr u32 kCardKb = 8000;  // allocatable space of an 8 MB card, for the bar (8001 clusters)

}  // namespace

CardsCmd cards_handle(CardsState& s, const CardsModel& m, const InputEv& ev) {
    using K = CardsCmd::Kind;
    s.device = ev.dev;
    const CardInfo& c = m.cards[s.card];
    const int n = int(c.rows.size());
    if (s.naming) {
        switch (ev.act) {
        case Act::Text: s.name += ev.text; break;
        case Act::Backspace:
            if (!s.name.empty()) s.name.pop_back();
            while (!s.name.empty() && (u8(s.name.back()) & 0xC0) == 0x80) s.name.pop_back();
            break;
        case Act::Back: s.naming = false; break;
        case Act::Confirm:
            s.naming = false;
            if (!s.name.empty()) return {K::New, s.card, -1, s.name};
            break;
        default: break;
        }
        return {};
    }
    if (s.confirm_delete) {
        s.confirm_delete = false;
        if (ev.act == Act::Delete || ev.act == Act::Confirm) return {K::Delete, s.card, s.row, {}};
        return {};
    }
    switch (ev.act) {
    case Act::Up:
        if (n) s.row = (s.row + n - 1) % n;
        break;
    case Act::Down:
        if (n) s.row = (s.row + 1) % n;
        break;
    case Act::Tab:
    case Act::Left:
    case Act::Right:
    case Act::L1:
    case Act::R1:
        s.card ^= 1;
        s.row = 0;
        break;
    case Act::Copy:
    case Act::Square:
        if (!m.read_only && n && m.cards[s.card ^ 1].present) return {K::Copy, s.card, s.row, {}};
        break;
    case Act::Delete:
        if (!m.read_only && n) s.confirm_delete = true;
        break;
    case Act::F5:  // Check card (no key in the mockup; F5 is free here)
        return {K::Check, s.card, -1, {}};
    case Act::F9:  // New card
        if (!m.read_only) {
            s.naming = true;
            s.name = "Memory card " + std::to_string(s.card + 1) + " (new).ps2";
        }
        break;
    case Act::Back: return {K::Back, 0, -1, {}};
    default: break;
    }
    return {};
}

void draw_cards(Painter& p, const ScreenFrame& f, const CardsModel& m, const CardsState& s) {
    const tok::Theme& t = p.theme();
    p.canvas().clear(t.bg);
    head(p, f, "05", "MEMORY CARDS", "2 CARDS \xC2\xB7 8 MB EACH",
         m.read_only ? "GAME RUNNING \xC2\xB7 CARDS ARE READ-ONLY" : "NO GAME RUNNING \xC2\xB7 CARDS CAN BE CHANGED");
    const float x = f.body.x;
    const TextStyle dt = data(tok::font::kDataSmall);
    // The two cards.
    for (int i = 0; i < 2; ++i) {
        const CardInfo& c = m.cards[i];
        const float y = f.body.y + 30 + float(i) * 156;
        if (m.drawing) memory_card(p, *m.drawing, x, y, i + 1);
        const bool sel = s.card == i;
        const float tx = x + 124;
        const TextStyle ct = display(tok::font::kSection);
        if (sel) {
            Path tri;
            tri.polygon({{tx, y + 9}, {tx + 9, y + 15.5f}, {tx, y + 22}});
            p.fill(tri, t.spot);
        }
        char name[16];
        std::snprintf(name, sizeof name, "CARD %d", i + 1);
        p.text(ct, tx + (sel ? 17 : 0), y + 24, sel ? t.spot : t.fg, name);
        p.text(dt, tx, y + 42, t.fg2, p.elide(dt, c.file.empty() ? std::string("(none)") : c.file, kLeftW - 124,
                                                 Elide::Middle));
        const float bw = kLeftW - 124;
        p.fill_rect({tx, y + 63, bw, tok::comp::kCardFreeBar}, t.line);
        if (c.present) {
            const float used = std::clamp(1.0f - float(c.free_kb) / float(kCardKb), 0.0f, 1.0f);
            p.fill_rect({tx, y + 63, std::max(2.0f, bw * used), tok::comp::kCardFreeBar}, t.fg);
            char saves[24], free_kb[32];
            std::snprintf(saves, sizeof saves, "%zu save%s", c.rows.size(), c.rows.size() == 1 ? "" : "s");
            std::snprintf(free_kb, sizeof free_kb, "%s free", kb_text(u64(c.free_kb) * 1024).c_str());
            p.text(dt, tx, y + 87, t.fg, saves);
            p.text_right(dt, tx + bw, y + 87, t.fg, free_kb);
        } else {
            p.text(dt, tx, y + 87, t.fg2, c.file.empty() ? "no file" : "not a memory card yet");
        }
    }
    const float by = f.body.y + 348;
    const bool pad = s.device == Device::Pad;
    button(p, {x, by, 117, tok::comp::kButtonH}, ButtonKind::Secondary, "Check card", pad ? "" : "F5");
    if (!m.read_only) button(p, {x + 127, by, 125, tok::comp::kButtonH}, ButtonKind::Secondary, "New card", pad ? "" : "F9");
    std::vector<std::string> lines;
    wrap(p.px(reading()), "Each card is one file in the standard 8 MB format, so other memory card tools can open it.",
         p.px(kLeftW), 3, lines);
    float ly = by + 80;
    for (const std::string& l : lines) {
        p.text(reading(), x, ly, t.fg2, l);
        ly += 19.5f;
    }
    if (s.naming) {
        p.text(label_text(), x, ly + 18, t.spot, "NEW CARD FILE");
        p.text(data(tok::font::kDataBody), x, ly + 40, t.fg, p.elide(data(), s.name + "_", kLeftW, Elide::Middle));
        p.text(reading(), x, ly + 62, t.fg2, "Enter creates it as card " + std::to_string(s.card + 1) + ", Esc cancels.");
    }

    // The saves table.
    const float tx0 = x + kTableX, tr = f.body.r();
    // The folder column (54 % across, as in the mockup) only when there is room.
    const bool show_folder = tr - tx0 >= 700;
    const float sizer = tr - 123, folderx = show_folder ? tx0 + (tr - tx0) * 0.54f : sizer - 90;
    const TextStyle lab = label_text();
    const float hy = f.body.y + 39;
    p.text(lab, tx0 + 88, hy, t.fg2, "SAVE");
    if (show_folder) p.text(lab, folderx, hy, t.fg2, "FOLDER");
    p.text_right(lab, sizer, hy, t.fg2, "SIZE");
    p.text_right(lab, tr, hy, t.fg2, "CHANGED");
    p.hrule(tx0, tr, hy + 11, 1.5f, t.fg);
    const CardInfo& c = m.cards[s.card];
    // Rows that fit above the actions; the list scrolls to keep the selection.
    const int fit = std::max(1, int((f.body.h - 200) / kRowH));
    const int first = std::clamp(s.row - fit + 1, 0, std::max(0, int(c.rows.size()) - fit));
    float ry = hy + 12.5f;
    if (c.rows.empty())
        p.text(reading(tok::font::kReadingIntro), tx0 + 88, ry + 40, t.fg2,
               c.present ? "No saves on this card." : "There is no card in this slot yet.");
    for (int i = first; i < int(c.rows.size()) && i < first + fit; ++i) {
        const CardRow& r = c.rows[size_t(i)];
        const bool sel = i == s.row;
        if (sel) {
            p.fill_rect({tx0, ry, tr - tx0, kRowH - 1}, t.bg2);
            Path tri;
            tri.polygon({{tx0 + 6, ry + 21}, {tx0 + 15, ry + 27.5f}, {tx0 + 6, ry + 34}});
            p.fill(tri, t.spot);
        }
        p.fill_rect({tx0 + 32, ry + 10, 36, 36}, r.chip);
        p.text(display(17), tx0 + 88, ry + 26, t.fg, p.elide(display(17), r.title1, folderx - tx0 - 100));
        p.text(ui_text(12.5f), tx0 + 88, ry + 42, t.fg2, p.elide(ui_text(12.5f), r.title2, folderx - tx0 - 100));
        if (show_folder)
            p.text(data(11), folderx, ry + 33, t.fg2, p.elide(data(11), r.folder, sizer - folderx - 70, Elide::Middle));
        p.text_right(data(tok::font::kDataBody), sizer, ry + 33, t.fg, r.size);
        p.text_right(data(tok::font::kDataBody), tr, ry + 33, t.fg, r.changed);
        ry += kRowH;
        p.hrule(tx0, tr, ry - 1, 1, t.line);
    }
    // Actions under the table.
    const float ay = ry + 20;
    if (s.confirm_delete && !c.rows.empty()) {
        const CardRow& r = c.rows[size_t(std::clamp(s.row, 0, int(c.rows.size()) - 1))];
        p.text(ui_text(tok::font::kUiEmphasis, true), tx0, ay + 18, t.spot,
               p.elide(ui_text(tok::font::kUiEmphasis, true), "Delete " + r.title1 + " (" + r.folder + ") from card " +
                                                            std::to_string(s.card + 1) + "?", tr - tx0));
        hints(p, tx0, ay + 48, {{{pad ? Btn::pad(PadGlyph::Cross) : Btn::key("Del")}, "Delete"},
                                {{pad ? Btn::pad(PadGlyph::Circle) : Btn::key("Esc")}, "Keep"}});
    } else if (!c.rows.empty() && !m.read_only) {
        char copy[40];
        std::snprintf(copy, sizeof copy, "Copy to card %d", (s.card ^ 1) + 1);
        if (m.cards[s.card ^ 1].present)
            button(p, {tx0, ay, 160, tok::comp::kButtonH}, ButtonKind::Secondary, copy, pad ? "" : "C");
        destructive(p, tx0 + 180, ay + 27, "Delete this save");
    }
    if (!m.notice.empty())
        p.text(reading(), tx0, f.body.b() - 14, t.fg, p.elide(reading(), m.notice, tr - tx0));

    std::vector<Hint> h;
    if (pad)
        h = {{{Btn::pill("D-PAD")}, "Choose"}, {{Btn::pill("L1"), Btn::pill("R1")}, "Other card"}};
    else
        h = {{{Btn::key("\xE2\x86\x91"), Btn::key("\xE2\x86\x93")}, "Choose"}, {{Btn::key("Tab")}, "Other card"}};
    if (!m.read_only) {
        h.push_back({{pad ? Btn::pad(PadGlyph::Square) : Btn::key("C")}, "Copy"});
        h.push_back({{pad ? Btn::pill("SELECT") : Btn::key("Del")}, "Delete"});
    }
    foot(p, f, h, {{pad ? Btn::pad(PadGlyph::Circle) : Btn::key("Esc")}, "Back"});
}

}  // namespace ps2::ui
