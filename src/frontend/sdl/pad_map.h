// Host keyboard / SDL gamepad -> input::PadState for the window.
// Polled once per emulated frame; the result goes through input::LiveInput,
// so a live session records to (and replays from) the common/input.h script
// grammar.
//
// Keyboard: the Settings key map (ui/settings.h KeyMap, SDL scancode names;
// rebindable in 04 Settings, saved in ps2emu.toml). The defaults:
//
//   Arrows            d-pad            X   cross      C   circle
//   Enter             start            Z   square     S   triangle
//   Backspace         select           Q   L1         W   R1
//   V                 L3               A   L2         D   R2
//   B                 R3
//   I / J / K / L     left stick up / left / down / right (full deflection)
//   Numpad 8/4/2/6    right stick up / left / down / right
//
// Gamepad (SDL standard mapping plus SDL_GameControllerDB, first gamepad
// found; SDL3 names the face buttons by position, DECISIONS #107):
//   south cross, east circle, west square, north triangle, LB L1, RB R1,
//   LT L2, RT R2
//   (trigger past half travel), Back select, Start start, stick clicks
//   L3/R3, d-pad, both sticks (small dead zone). Keyboard and controller
//   are OR'd; a deflected controller stick wins over the stick keys.
#pragma once
#include <SDL3/SDL.h>

#include <array>

#include "common/input.h"
#include "ui/settings.h"

namespace ps2::sdl {

/// The key map resolved to scancodes (once per change, not per frame).
struct ResolvedKeys {
    std::array<SDL_Scancode, ui::kControls> sc{};
    static ResolvedKeys from(const ui::KeyMap& m);
};

/// Current host state as a pad on port 0 (null `pad` = keyboard only).
input::PadState poll_pad(const bool* keys, SDL_Gamepad* pad, const ResolvedKeys& map);

}  // namespace ps2::sdl
