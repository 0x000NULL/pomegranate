// Host keyboard / SDL GameController -> input::PadState for `ps2emu play`.
// Polled once per emulated frame; the result goes through input::LiveInput,
// so a live session records to (and replays from) the common/input.h script
// grammar.
//
// Keyboard (physical positions, i.e. SDL scancodes, US QWERTY names):
//
//   Arrows            d-pad            X   cross      C   circle
//   Enter             start            Z   square     S   triangle
//   Backspace         select           Q   L1         W   R1
//   V                 L3               A   L2         D   R2
//   B                 R3
//   I / J / K / L     left stick up / left / down / right (full deflection)
//   Numpad 8/4/2/6    right stick up / left / down / right (5 = down too)
//
// GameController (SDL standard mapping, first controller found):
//   A cross, B circle, X square, Y triangle, LB L1, RB R1, LT L2, RT R2
//   (trigger past half travel), Back select, Start start, stick clicks
//   L3/R3, d-pad, both sticks (small dead zone). Keyboard and controller
//   are OR'd; a deflected controller stick wins over the stick keys.
#pragma once
#include <SDL.h>

#include "common/input.h"

namespace ps2::sdl {

/// Current host state as a pad on port 0 (null `pad` = keyboard only).
input::PadState poll_pad(const Uint8* keys, SDL_GameController* pad);

}  // namespace ps2::sdl
