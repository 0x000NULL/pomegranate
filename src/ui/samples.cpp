#include "ui/samples.h"

#include <algorithm>
#include <cmath>

#include "ui/layout.h"
#include "ui/library.h"
#include "ui/painter.h"
#include "ui/cards.h"
#include "ui/screens/bench.h"
#include "ui/screens/library.h"
#include "ui/screens/memory_cards.h"
#include "ui/screens/paused.h"
#include "ui/screens/save_states.h"
#include "ui/screens/settings.h"
#include "ui/svg.h"
#include "ui/slots.h"
#include "ui/screens/system.h"

namespace ps2::ui {

namespace {

/// A generated stand-in for a game picture: a sky gradient, a sun and a
/// horizon in colours picked by `seed`. Never a game frame.
Image sample_picture(int seed, int w, int h) {
    Image img{w, h, std::vector<u32>(size_t(w) * size_t(h))};
    const u32 skies[][2] = {{0x2A1E4A, 0xC07A6A}, {0x3A78C8, 0xD8ECF8}, {0x5A8A60, 0xD0E4C0}, {0x141018, 0x3A2420}};
    const auto& sk = skies[size_t(seed) % 4];
    const float horizon = 0.62f + 0.08f * float(seed % 3);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            const float v = float(y) / float(h);
            const u32 a = sk[0], b = sk[1];
            float t = std::min(1.0f, v / horizon);
            float r = float((a >> 16) & 0xFF) * (1 - t) + float((b >> 16) & 0xFF) * t;
            float g = float((a >> 8) & 0xFF) * (1 - t) + float((b >> 8) & 0xFF) * t;
            float bl = float(a & 0xFF) * (1 - t) + float(b & 0xFF) * t;
            if (v > horizon) r *= 0.35f, g *= 0.35f, bl *= 0.4f;
            const float dx = float(x) / float(w) - 0.7f, dy = v - horizon + 0.08f;
            if (dx * dx + dy * dy < 0.006f && v <= horizon) r = 250, g = 220, bl = 160;
            img.px[size_t(y) * size_t(w) + size_t(x)] =
                u32(r) | u32(g) << 8 | u32(bl) << 16 | 0xFF000000u;
        }
    return img;
}

LibraryModel sample_library(std::vector<Image>& pics) {
    LibraryModel m;
    pics.clear();
    pics.reserve(4);
    for (int i = 0; i < 4; ++i) pics.push_back(sample_picture(i, 320, 224));
    std::vector<GameEntry> games;
    for (const CompatRow& r : compat_table()) {
        GameEntry g;
        g.serial = r.serial;
        g.file = std::string(r.title) + ".chd";
        g.media = "DVD";
        g.format = g.serial == "SLUS-20666" || g.serial == "SCUS-97105" ? "ISO" : "CHD";
        g.size = u64(2900) * 1024 * 1024 + u64(g.serial.back()) * 1000000;
        g.vmode = "NTSC";
        g.readable = true;
        derive(g);
        games.push_back(std::move(g));
    }
    std::sort(games.begin(), games.end(), [](const GameEntry& a, const GameEntry& b) { return a.title < b.title; });
    for (const GameEntry& g : games) {
        LibraryItem it;
        it.title = g.title;
        it.serial = g.serial;
        it.region = region_of(g.serial, g.vmode);
        it.disc = disc_line(g);
        it.tested = tier_sentence(g.tier);
        it.spine = {g.title, g.serial, g.format, spine_fallback(g.serial), false};
        if (g.serial == "SLUS-21005") {
            it.last_state = "Slot 3 \xC2\xB7 FR 027 400 \xC2\xB7 12:43 \xC2\xB7 today 21:40";
            it.card = "2 saves on card 1 \xC2\xB7 1,184 KB";
            it.cover = &pics[3];
        }
        m.items.push_back(std::move(it));
    }
    return m;
}

PausedModel sample_paused(std::vector<Image>& pics) {
    pics.clear();
    pics.reserve(8);
    pics.push_back(sample_picture(3, 640, 448));  // the paused frame
    for (int i = 0; i < 4; ++i) pics.push_back(thumbnail(sample_picture(i, 640, 448)));
    PausedModel m;
    m.frame = &pics[0];
    m.title = "Kingdom Hearts II";
    m.head_right = "FR 027 400 \xC2\xB7 12:43 \xC2\xB7 59.94 fps \xC2\xB7 100 %";
    const char* times[] = {"0:30", "2:10", "5:01", "12:43", "", "9:43"};
    const int pic_of[] = {1, 2, 3, 4, 0, 1};
    for (int i = 0; i < 6; ++i) {
        if (i == 4) continue;
        PausedSlot& s = m.slots[size_t(i)];
        s.used = true;
        s.time = times[i];
        s.saved = i == 3 ? "today 21:40" : "yesterday 20:15";
        s.cards = "memory card 1";
        s.thumb = &pics[size_t(pic_of[i])];
    }
    m.slots[3].card_newer = true;
    return m;
}

StatesModel sample_states(std::vector<Image>& pics) {
    pics.clear();
    pics.reserve(8);
    for (int i = 0; i < 4; ++i) pics.push_back(sample_picture(i, 640, 448));
    for (int i = 0; i < 4; ++i) pics.push_back(thumbnail(pics[size_t(i)]));
    StatesModel m;
    m.title = "Kingdom Hearts II";
    m.pencil = &embedded_svg("pencil-ring.svg");
    const u64 frames[] = {1800, 7800, 18050, 27400, 0, 34950};
    const char* times[] = {"0:30", "2:10", "5:01", "12:43", "", "9:43"};
    const int pic_of[] = {0, 1, 2, 3, 0, 0};
    for (int i = 0; i < 6; ++i) {
        if (i == 4) continue;
        StateSlot& s = m.slots[size_t(i)];
        s.used = true;
        s.frame = frames[i];
        s.time = times[i];
        s.saved = i == 3 ? "today 21:40" : "Sep 28 21:04";
        s.cards = "card 1 inside";
        s.file = "Kingdom Hearts II.s" + std::to_string(i) + ".state";
        s.full = &pics[size_t(pic_of[i])];
        s.thumb = &pics[size_t(pic_of[i]) + 4];
    }
    return m;
}

}  // namespace

const std::vector<std::string_view>& sample_screens() {
    static const std::vector<std::string_view> names = {"system",       "library",     "library_pad",
                                                        "library_empty", "paused",      "paused_menu",
                                                        "paused_quit",  "paused_load", "paused_stopped",
                                                        "states",       "states_delete", "settings",
                                                        "settings_rebind", "settings_edit", "cards", "cards_running",
                                                        "cards_delete", "bench"};
    return names;
}

bool render_sample(std::string_view name, int w, int h, float scale, Canvas& out) {
    const ScreenFrame f = screen_frame(w, h, scale);
    out.resize(w, h);
    Painter p(out, f.scale, tok::kPaper);
    if (name == "system") {
        draw_system(p, f);
        return true;
    }
    if (name == "library" || name == "library_pad" || name == "library_empty") {
        std::vector<Image> pics;
        LibraryModel m = sample_library(pics);
        LibraryState s;
        if (name == "library_empty") {
            m.items.clear();
        } else {
            for (size_t i = 0; i < m.items.size(); ++i)
                if (m.items[i].serial == "SLUS-21005") s.selected = int(i);
        }
        if (name == "library_pad") {
            s.device = Device::Pad;
            s.find = "kingdom";
            s.selected = 1;
        }
        draw_library(p, f, m, s);
        return true;
    }
    if (name.substr(0, 6) == "paused") {
        std::vector<Image> pics;
        PausedModel m = sample_paused(pics);
        PausedState s;
        p.set_theme(tok::kNight);
        if (name == "paused") {
            s.item = PausedItem::Save, s.mode = PausedMode::Save, s.slot = 3;
        } else if (name == "paused_menu") {
            s.device = Device::Pad;
        } else if (name == "paused_quit") {
            s.item = PausedItem::Quit, s.mode = PausedMode::ConfirmQuit;
        } else if (name == "paused_load") {
            s.item = PausedItem::Load, s.mode = PausedMode::ConfirmLoad, s.slot = 3;
        } else if (name == "paused_stopped") {
            m.stopped = "Stopped: Fatal";
            s.item = PausedItem::Load;
        } else {
            return false;
        }
        draw_paused(p, f, m, s);
        return true;
    }
    if (name == "settings" || name == "settings_rebind" || name == "settings_edit") {
        SettingsModel m;
        m.s.volume = 80;
        m.card_shown[0] = "Memory card 1.ps2";
        m.card_shown[1] = "Memory card 2.ps2";
        m.games_shown = "roms/";
        m.controller = &embedded_svg("dualshock-controls.svg");
        m.gpu_name = "NVIDIA GeForce RTX 5060 Ti";
        m.gpu_auto = true;
        SettingsState s;
        s.row = SettingsRow::Shape;
        if (name == "settings_rebind") {
            s.row = SettingsRow::Controller;
            s.cap = 5;  // circle
            s.rebinding = true;
        } else if (name == "settings_edit") {
            s.row = SettingsRow::Games;
            s.editing = true;
            s.edit = "D:/PS2/discs";
            m.game_running = true;
            m.gpu_name.clear();  // the note without a graphics card
        }
        draw_settings(p, f, m, s);
        return true;
    }
    if (name == "cards" || name == "cards_running" || name == "cards_delete") {
        CardsModel m;
        m.drawing = &embedded_svg("memory-card.svg");
        struct S {
            const char *t1, *t2, *folder, *serial;
            u32 kb;
            const char* when;
        };
        const S saves[] = {
            {"Kingdom Hearts II", "Save 01 \xC2\xB7 Twilight Town", "BASLUS-21005KH2-01", "SLUS-21005", 592, "today 21:12"},
            {"Kingdom Hearts II", "System data", "BASLUS-21005KH2-SYS", "SLUS-21005", 592, "today 21:12"},
            {"Disgaea", "Hour of Darkness \xC2\xB7 03", "BASLUS-20666DIS03", "SLUS-20666", 208, "Sep 29 18:40"},
            {"Final Fantasy X", "Save 02", "BASLUS-20312FFX02", "SLUS-20312", 64, "Sep 28 22:05"},
            {"Persona 4", "Save 01", "BASLUS-21782P4-01", "SLUS-21782", 384, "Sep 27 20:51"},
            {"We Love Katamari", "Prince data", "BASLUS-21230KATA", "SLUS-21230", 176, "Sep 26 19:30"},
            {"God of War", "Save 01", "BASCUS-97399GOW01", "SCUS-97399", 272, "Sep 25 23:14"},
        };
        m.cards[0].file = "Memory card 1.ps2";
        m.cards[0].present = true;
        m.cards[0].free_kb = 5312;
        for (const S& s : saves)
            m.cards[0].rows.push_back({s.t1, s.t2, s.folder, kb_text(u64(s.kb) * 1024), s.when, spine_fallback(s.serial)});
        m.cards[1].file = "Memory card 2.ps2";
        m.cards[1].present = true;
        m.cards[1].free_kb = 7936;
        m.cards[1].rows.push_back(m.cards[0].rows[2]);
        CardsState s;
        m.read_only = name == "cards_running";
        s.confirm_delete = name == "cards_delete";
        if (m.read_only) m.notice = "Card 1: 952 programmed pages, no ECC errors.";
        draw_cards(p, f, m, s);
        return true;
    }
    if (name == "bench") {
        p.set_theme(tok::kNight);
        const Image pic = sample_picture(3, 512, 384);
        BenchModel m;
        m.frame = &pic;
        m.title = "KINGDOM HEARTS II";
        m.head_right = "FR 008 800 \xC2\xB7 25.1 fps \xC2\xB7 42 % \xC2\xB7 recompiler on \xC2\xB7 6 GS threads";
        m.emu = {{"ee", 41.2f}, {"vu", 22.8f}, {"gs_wait", 14.1f}, {"iop", 8.6f},
                 {"other", 6.6f}, {"spu2", 3.1f}, {"events", 2.2f}, {"ee_idle", 1.4f}};
        m.front = {{"work", 61.0f}, {"idle", 23.0f}, {"wait_lanes", 12.0f}, {"serial_draw", 4.0f}};
        m.workers = {38, 41, 36, 39, 35, 37};
        for (int i = 0; i < 96; ++i) {
            const float wob = float((i * 37) % 11) - 5;
            m.frames.push_back({22 + wob, 9 + float((i * 13) % 5), 6 + float(i % 3) + (i % 31 == 7 ? 12 : 0)});
        }
        m.frames_summary = "avg 39.8 ms \xC2\xB7 1% low 10.6 fps";
        m.hot = {{"0012 8E40", "jit 11.2 %"}, {"0013 0A18", "jit 6.7 %"}, {"001F 4C00", "interp 3.9 %"},
                 {"0010 2D8C", "jit 3.1 %"}};
        m.counters = {{"unimplemented ops", 0}, {"STUB lines", 3}, {"IMPORT-MISSING", 0}, {"JIT blocks this frame", 214}};
        draw_bench(p, f, m);
        return true;
    }
    if (name == "states" || name == "states_delete") {
        std::vector<Image> pics;
        const StatesModel m = sample_states(pics);
        StatesState s;
        s.slot = 3;
        s.confirm_delete = name == "states_delete";
        draw_states(p, f, m, s);
        return true;
    }
    return false;
}

}  // namespace ps2::ui
