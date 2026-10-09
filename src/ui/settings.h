// The GUI's settings (docs/gui/SCREENS.md "04 Settings"), typed, with their
// defaults and their `ps2emu.toml` keys. Every setting applies at once and
// is saved at once (the frontend writes the file through a temp file and a
// rename). Keys are SDL scancode names ("X", "Return", "Keypad 8") so this
// library needs no SDL; the frontend resolves them.
#pragma once
#include <array>
#include <string>
#include <string_view>

#include "ui/config.h"
#include "ui/layout.h"

namespace ps2::ui {

/// Every DualShock 2 control the keyboard can drive.
enum class Control : u8 {
    Up, Down, Left, Right,
    Cross, Circle, Square, Triangle,
    Start, Select,
    L1, R1, L2, R2, L3, R3,
    LUp, LLeft, LDown, LRight,  // left stick, full deflection
    RUp, RLeft, RDown, RRight,  // right stick
    Count
};
inline constexpr size_t kControls = size_t(Control::Count);

struct ControlInfo {
    const char* id;       // toml key and common/input.h button name ("cross", "lx-")
    const char* name;     // what Settings calls it ("Circle", "Left stick up")
    const char* key;      // default SDL scancode name
};
const ControlInfo& control_info(Control c);

struct KeyMap {
    std::array<std::string, kControls> keys;
    static KeyMap defaults();
    /// Gives `c` the key `key`; a control that had it gets `c`'s old key
    /// (conflicts swap, SCREENS.md).
    void assign(Control c, const std::string& key);
    const std::string& operator[](Control c) const { return keys[size_t(c)]; }
    bool operator==(const KeyMap&) const = default;
};

/// A keycap's label for an SDL scancode name: "Return" -> "Enter",
/// "Backspace" -> "Bksp", "Keypad 8" -> "Num 8", arrows -> arrow glyphs.
std::string key_label(std::string_view scancode_name);

/// Who draws (M12 G6, DECISIONS #138): Auto = the graphics card when the
/// frontend finds a real one that draws on the GPU (not a CPU Vulkan device
/// such as lavapipe, and with shaderInt64), else software; Gpu = the
/// graphics card whenever a Vulkan device opens; Software = the software
/// GS with `drawing` threads. Every choice gives the same bits.
enum class Renderer : u8 { Auto, Gpu, Software };

struct Settings {
    PicSize size = PicSize::Fill;
    PicShape shape = PicShape::R4x3;
    bool sharp = false;       // Edges: Sharp (nearest) instead of Smooth (linear)
    bool fullscreen = false;
    bool vsync = false;       // Pacing: wait for the display
    bool recompiler = true;   // Speed: the EE and VU1 JITs
    Renderer renderer = Renderer::Auto;  // Speed: who draws ([speed] renderer)
    int drawing = -1;         // GS threads; -1 auto (half the logical CPUs, at most 6)
    int volume = 100;         // percent
    int delay_ms = 80;        // 40 / 80 / 120
    KeyMap keys = KeyMap::defaults();
    std::string card[2];      // "" = <data dir>/cards/Memory card N.ps2 (exe dir, or --data)
    std::string games_dir;    // "" = <exe dir>/roms (not moved by --data)

    void load(const Config& c);
    void save(Config& c) const;
    bool operator==(const Settings&) const = default;
};

/// The drawing-thread count `auto` means on a machine with `hw` logical CPUs.
int auto_drawing_threads(unsigned hw);

}  // namespace ps2::ui
