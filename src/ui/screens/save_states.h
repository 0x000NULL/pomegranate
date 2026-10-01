// 03 Save states (docs/gui/mockups/03-save-states.png, Paper): slots 0-9 as
// frames on two film strips, the selected one ringed in grease pencil and
// shown in the loupe, its details and actions on the right.
#pragma once
#include <array>
#include <string>

#include "ui/input.h"
#include "ui/layout.h"
#include "ui/painter.h"
#include "ui/slots.h"
#include "ui/svg.h"
#include "ui/widgets.h"

namespace ps2::ui {

struct StateSlot {
    bool used = false;
    u64 frame = 0;
    std::string time;   // "12:43"
    std::string saved;  // "today 21:40"
    std::string cards;  // "card 1 inside"
    std::string file;   // "Kingdom Hearts II.s3.state"
    bool card_newer = false;
    const Image* thumb = nullptr;  // 160x120
    const Image* full = nullptr;   // the full frame (loupe)
};

struct StatesModel {
    std::string title;           // the game
    std::string folder = "states/";
    std::array<StateSlot, kSlots> slots;
    bool can_save = true;        // a game is running
    const Svg* pencil = nullptr;  // drawings/pencil-ring.svg
};

struct StatesState {
    int slot = 0;
    bool confirm_delete = false;
    bool confirm_load = false;
    Device device = Device::Key;
};

struct StatesCmd {
    enum class Kind : u8 { None, Load, Save, Delete, Back } kind = Kind::None;
    int slot = -1;
};

StatesCmd states_handle(StatesState& s, const StatesModel& m, const InputEv& ev);
void draw_states(Painter& p, const ScreenFrame& f, const StatesModel& m, const StatesState& s);

}  // namespace ps2::ui
