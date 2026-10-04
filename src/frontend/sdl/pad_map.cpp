#include "pad_map.h"

namespace ps2::sdl {

namespace {

struct PadButton {
    SDL_GamepadButton b;
    const char* button;
};

constexpr PadButton kPadButtons[] = {
    {SDL_GAMEPAD_BUTTON_SOUTH, "cross"},
    {SDL_GAMEPAD_BUTTON_EAST, "circle"},
    {SDL_GAMEPAD_BUTTON_WEST, "square"},
    {SDL_GAMEPAD_BUTTON_NORTH, "triangle"},
    {SDL_GAMEPAD_BUTTON_LEFT_SHOULDER, "l1"},
    {SDL_GAMEPAD_BUTTON_RIGHT_SHOULDER, "r1"},
    {SDL_GAMEPAD_BUTTON_BACK, "select"},
    {SDL_GAMEPAD_BUTTON_START, "start"},
    {SDL_GAMEPAD_BUTTON_LEFT_STICK, "l3"},
    {SDL_GAMEPAD_BUTTON_RIGHT_STICK, "r3"},
    {SDL_GAMEPAD_BUTTON_DPAD_UP, "up"},
    {SDL_GAMEPAD_BUTTON_DPAD_DOWN, "down"},
    {SDL_GAMEPAD_BUTTON_DPAD_LEFT, "left"},
    {SDL_GAMEPAD_BUTTON_DPAD_RIGHT, "right"},
};

constexpr Sint16 kStickDeadZone = 8000;
constexpr Sint16 kTriggerPressed = 16384;

void press(input::PadState& st, const char* name) {
    st.buttons = static_cast<u16>(st.buttons & ~input::InputScript::button_bit(name));
}

bool down(const bool* keys, SDL_Scancode s) { return s != SDL_SCANCODE_UNKNOWN && keys[s]; }

/// Keyboard stick: -1/0/+1 per axis -> 0x00 / 0x80 / 0xFF.
u8 key_axis(const bool* keys, SDL_Scancode neg, SDL_Scancode pos) {
    const bool n = down(keys, neg), p = down(keys, pos);
    if (n == p) return 0x80;
    return n ? 0x00 : 0xFF;
}

/// SDL axis (-32768..32767, up/left negative) -> DS2 byte (0 up/left, 0xFF
/// down/right); false inside the dead zone.
bool pad_axis(SDL_Gamepad* pad, SDL_GamepadAxis a, u8& out) {
    const Sint16 v = SDL_GetGamepadAxis(pad, a);
    if (v > -kStickDeadZone && v < kStickDeadZone) return false;
    out = static_cast<u8>((static_cast<int>(v) + 32768) >> 8);
    return true;
}

}  // namespace

ResolvedKeys ResolvedKeys::from(const ui::KeyMap& m) {
    ResolvedKeys r;
    for (size_t i = 0; i < ui::kControls; ++i) r.sc[i] = SDL_GetScancodeFromName(m.keys[i].c_str());
    return r;
}

input::PadState poll_pad(const bool* keys, SDL_Gamepad* pad, const ResolvedKeys& map) {
    using ui::Control;
    input::PadState st;
    auto sc = [&](Control c) { return map.sc[size_t(c)]; };
    // Buttons: every control before the sticks is a button named by its id.
    for (size_t i = 0; i < size_t(Control::LUp); ++i)
        if (down(keys, map.sc[i])) press(st, ui::control_info(Control(i)).id);
    st.lx = key_axis(keys, sc(Control::LLeft), sc(Control::LRight));
    st.ly = key_axis(keys, sc(Control::LUp), sc(Control::LDown));
    st.rx = key_axis(keys, sc(Control::RLeft), sc(Control::RRight));
    st.ry = key_axis(keys, sc(Control::RUp), sc(Control::RDown));
    if (pad) {
        for (const PadButton& b : kPadButtons)
            if (SDL_GetGamepadButton(pad, b.b)) press(st, b.button);
        if (SDL_GetGamepadAxis(pad, SDL_GAMEPAD_AXIS_LEFT_TRIGGER) >= kTriggerPressed) press(st, "l2");
        if (SDL_GetGamepadAxis(pad, SDL_GAMEPAD_AXIS_RIGHT_TRIGGER) >= kTriggerPressed) press(st, "r2");
        pad_axis(pad, SDL_GAMEPAD_AXIS_LEFTX, st.lx);
        pad_axis(pad, SDL_GAMEPAD_AXIS_LEFTY, st.ly);
        pad_axis(pad, SDL_GAMEPAD_AXIS_RIGHTX, st.rx);
        pad_axis(pad, SDL_GAMEPAD_AXIS_RIGHTY, st.ry);
    }
    st.derive_pressure();
    return st;
}

}  // namespace ps2::sdl
