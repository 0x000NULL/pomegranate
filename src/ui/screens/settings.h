// 04 Settings (docs/gui/mockups/04-settings.png, Paper): picture, speed and
// sound on the left; the controller drawing with its keycaps, the card
// files and the games folder on the right. Rows are chosen with up/down
// (the red triangle marks one) and changed with left/right; Enter rebinds
// the marked keycap or edits a path. The screen edits a Settings copy and
// says when it changed; the frontend applies and saves it.
#pragma once
#include <string>

#include "ui/input.h"
#include "ui/layout.h"
#include "ui/painter.h"
#include "ui/settings.h"
#include "ui/svg.h"

namespace ps2::ui {

enum class SettingsRow : u8 {
    Size, Shape, Edges, Window, Pacing, Processor, Renderer, Drawing, Volume, Delay, Controller, Card1, Card2, Games,
    Count
};

struct SettingsModel {
    Settings s;
    unsigned hw_threads = 12;  // for "auto · N threads"
    bool game_running = false;  // speed changes wait for the next game
    std::string gpu_name;       // the graphics card found ("" = none; M12 G6)
    bool gpu_auto = false;      // Renderer Automatic would use it (a real GPU that draws on it)
    std::string card_shown[2];  // what the card rows show (file names)
    std::string games_shown;    // "roms/"
    const Svg* controller = nullptr;  // drawings/dualshock-controls.svg
};

struct SettingsState {
    SettingsRow row = SettingsRow::Size;
    int cap = 0;  // the marked keycap on the Controller row (an index into the caps list)
    bool rebinding = false;
    int rebind_step = 0;  // stick caps take four keys in a row
    bool editing = false;  // a path row is being typed
    std::string edit;
    bool confirm_defaults = false;
    Device device = Device::Key;
};

enum class SettingsCmd : u8 { None, Changed, Back };

/// The frontend sends {Act::Text, text = SDL scancode name} for the next key
/// pressed while `rebinding` is set (Esc is Act::Back: keep the old key).
SettingsCmd settings_handle(SettingsState& st, SettingsModel& m, const InputEv& ev);
void draw_settings(Painter& p, const ScreenFrame& f, const SettingsModel& m, const SettingsState& st);

}  // namespace ps2::ui
