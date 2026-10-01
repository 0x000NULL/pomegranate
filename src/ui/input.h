// What a screen hears: the frontend turns keys and pad buttons into these
// (docs/gui/SCREENS.md lists each screen's keys), and remembers which
// device was used last so every foot shows that device's buttons
// (DESIGN.md rule 3).
#pragma once
#include <string>

#include "common/types.h"

namespace ps2::ui {

enum class Device : u8 { Key, Pad };

enum class Act : u8 {
    None,
    Up, Down, Left, Right,
    Confirm,    // Enter / cross
    Back,       // Esc / circle
    Tab,        // Tab / triangle (Library: memory cards)
    Square,     // square (Library: resume last state)
    Start,      // START
    L1, R1,
    F2, F5, F7, F8, F9, F10, F12,
    Delete,     // Del
    Backspace,
    Text,       // typed text (InputEv::text)
    Hash,       // H (Bench)
    Step,       // N (Bench)
    Pause,      // Space (Bench)
    Copy,       // C (Memory cards)
};

struct InputEv {
    Act act = Act::None;
    Device dev = Device::Key;
    std::string text;  // Act::Text: UTF-8
};

}  // namespace ps2::ui
