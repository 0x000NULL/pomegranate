// 02 Paused (docs/gui/mockups/02-paused.png, Night): the last frame,
// dimmed (a copy; the core's frame is never touched), with three panels laid
// out in picture units - the menu, the slot grid and the bar. The frontend
// does what the returned command says; nothing here runs the emulation.
#pragma once
#include <array>
#include <string>

#include "ui/input.h"
#include "ui/layout.h"
#include "ui/painter.h"
#include "ui/slots.h"
#include "ui/widgets.h"

namespace ps2::ui {

struct PausedSlot {
    bool used = false;
    std::string time;   // play time "12:43"
    std::string saved;  // "today 21:40"
    std::string cards;  // the state's cards, for the load warning
    bool card_newer = false;  // an inserted card changed after this state (load confirms)
    const Image* thumb = nullptr;
};

struct PausedModel {
    const Image* frame = nullptr;  // the last frame (undimmed; drawn dimmed)
    std::string title;             // "Kingdom Hearts II"
    std::string head_right;        // "FR 027 400 · 12:43 · 59.94 fps · 100 %"
    std::array<PausedSlot, kSlots> slots;
    std::string stopped;  // "" or "Stopped: Fatal" (only Load / Reset / Quit then)
    PicShape shape = PicShape::R4x3;
};

enum class PausedItem : u8 { Resume, Save, Load, Cards, Settings, Reset, Quit, Count };
enum class PausedMode : u8 { Menu, Save, Load, ConfirmReset, ConfirmQuit, ConfirmLoad };

struct PausedState {
    PausedItem item = PausedItem::Resume;
    PausedMode mode = PausedMode::Menu;
    int slot = 0;
    Device device = Device::Key;
};

struct PausedCmd {
    enum class Kind : u8 { None, Resume, Save, Load, Cards, Settings, Reset, Quit, Bench, States } kind = Kind::None;
    int slot = -1;
};

bool paused_enabled(const PausedModel& m, PausedItem it);
PausedCmd paused_handle(PausedState& s, const PausedModel& m, const InputEv& ev);
void draw_paused(Painter& p, const ScreenFrame& f, const PausedModel& m, const PausedState& s);
/// The picture rect Paused draws in (the same for every Night screen).
Rect paused_picture(const ScreenFrame& f, const PausedModel& m);

}  // namespace ps2::ui
