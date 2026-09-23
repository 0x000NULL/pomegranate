#include "pad_map.h"

namespace ps2::sdl {

namespace {

struct KeyButton {
    SDL_Scancode key;
    const char* button;  ///< common/input.h script name
};

constexpr KeyButton kKeys[] = {
    {SDL_SCANCODE_UP, "up"},         {SDL_SCANCODE_DOWN, "down"},     {SDL_SCANCODE_LEFT, "left"},
    {SDL_SCANCODE_RIGHT, "right"},   {SDL_SCANCODE_X, "cross"},       {SDL_SCANCODE_C, "circle"},
    {SDL_SCANCODE_Z, "square"},      {SDL_SCANCODE_S, "triangle"},    {SDL_SCANCODE_RETURN, "start"},
    {SDL_SCANCODE_KP_ENTER, "start"}, {SDL_SCANCODE_BACKSPACE, "select"}, {SDL_SCANCODE_Q, "l1"},
    {SDL_SCANCODE_W, "r1"},          {SDL_SCANCODE_A, "l2"},          {SDL_SCANCODE_D, "r2"},
    {SDL_SCANCODE_V, "l3"},          {SDL_SCANCODE_B, "r3"},
};

struct PadButton {
    SDL_GameControllerButton b;
    const char* button;
};

constexpr PadButton kPadButtons[] = {
    {SDL_CONTROLLER_BUTTON_A, "cross"},
    {SDL_CONTROLLER_BUTTON_B, "circle"},
    {SDL_CONTROLLER_BUTTON_X, "square"},
    {SDL_CONTROLLER_BUTTON_Y, "triangle"},
    {SDL_CONTROLLER_BUTTON_LEFTSHOULDER, "l1"},
    {SDL_CONTROLLER_BUTTON_RIGHTSHOULDER, "r1"},
    {SDL_CONTROLLER_BUTTON_BACK, "select"},
    {SDL_CONTROLLER_BUTTON_START, "start"},
    {SDL_CONTROLLER_BUTTON_LEFTSTICK, "l3"},
    {SDL_CONTROLLER_BUTTON_RIGHTSTICK, "r3"},
    {SDL_CONTROLLER_BUTTON_DPAD_UP, "up"},
    {SDL_CONTROLLER_BUTTON_DPAD_DOWN, "down"},
    {SDL_CONTROLLER_BUTTON_DPAD_LEFT, "left"},
    {SDL_CONTROLLER_BUTTON_DPAD_RIGHT, "right"},
};

constexpr Sint16 kStickDeadZone = 8000;
constexpr Sint16 kTriggerPressed = 16384;

void press(input::PadState& st, const char* name) {
    st.buttons = static_cast<u16>(st.buttons & ~input::InputScript::button_bit(name));
}

/// Keyboard stick: -1/0/+1 per axis -> 0x00 / 0x80 / 0xFF.
u8 key_axis(const Uint8* keys, SDL_Scancode neg, SDL_Scancode pos, SDL_Scancode pos2 = SDL_SCANCODE_UNKNOWN) {
    const bool n = keys[neg] != 0;
    const bool p = keys[pos] != 0 || (pos2 != SDL_SCANCODE_UNKNOWN && keys[pos2] != 0);
    if (n == p) return 0x80;
    return n ? 0x00 : 0xFF;
}

/// SDL axis (-32768..32767, up/left negative) -> DS2 byte (0 up/left, 0xFF
/// down/right); false inside the dead zone.
bool pad_axis(SDL_GameController* pad, SDL_GameControllerAxis a, u8& out) {
    const Sint16 v = SDL_GameControllerGetAxis(pad, a);
    if (v > -kStickDeadZone && v < kStickDeadZone) return false;
    out = static_cast<u8>((static_cast<int>(v) + 32768) >> 8);
    return true;
}

}  // namespace

input::PadState poll_pad(const Uint8* keys, SDL_GameController* pad) {
    input::PadState st;
    for (const KeyButton& k : kKeys)
        if (keys[k.key]) press(st, k.button);
    st.lx = key_axis(keys, SDL_SCANCODE_J, SDL_SCANCODE_L);
    st.ly = key_axis(keys, SDL_SCANCODE_I, SDL_SCANCODE_K);
    st.rx = key_axis(keys, SDL_SCANCODE_KP_4, SDL_SCANCODE_KP_6);
    st.ry = key_axis(keys, SDL_SCANCODE_KP_8, SDL_SCANCODE_KP_2, SDL_SCANCODE_KP_5);
    if (pad) {
        for (const PadButton& b : kPadButtons)
            if (SDL_GameControllerGetButton(pad, b.b)) press(st, b.button);
        if (SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_TRIGGERLEFT) >= kTriggerPressed) press(st, "l2");
        if (SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_TRIGGERRIGHT) >= kTriggerPressed) press(st, "r2");
        pad_axis(pad, SDL_CONTROLLER_AXIS_LEFTX, st.lx);
        pad_axis(pad, SDL_CONTROLLER_AXIS_LEFTY, st.ly);
        pad_axis(pad, SDL_CONTROLLER_AXIS_RIGHTX, st.rx);
        pad_axis(pad, SDL_CONTROLLER_AXIS_RIGHTY, st.ry);
    }
    st.derive_pressure();
    return st;
}

}  // namespace ps2::sdl
