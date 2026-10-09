#include "ui/settings.h"

#include <algorithm>

namespace ps2::ui {

namespace {

constexpr ControlInfo kInfo[kControls] = {
    {"up", "Up", "Up"},
    {"down", "Down", "Down"},
    {"left", "Left", "Left"},
    {"right", "Right", "Right"},
    {"cross", "Cross", "X"},
    {"circle", "Circle", "C"},
    {"square", "Square", "Z"},
    {"triangle", "Triangle", "S"},
    {"start", "Start", "Return"},
    {"select", "Select", "Backspace"},
    {"l1", "L1", "Q"},
    {"r1", "R1", "W"},
    {"l2", "L2", "A"},
    {"r2", "R2", "D"},
    {"l3", "L3", "V"},
    {"r3", "R3", "B"},
    {"ly-", "Left stick up", "I"},
    {"lx-", "Left stick left", "J"},
    {"ly+", "Left stick down", "K"},
    {"lx+", "Left stick right", "L"},
    {"ry-", "Right stick up", "Keypad 8"},
    {"rx-", "Right stick left", "Keypad 4"},
    {"ry+", "Right stick down", "Keypad 2"},
    {"rx+", "Right stick right", "Keypad 6"},
};

const char* renderer_name(Renderer r) { return r == Renderer::Gpu ? "gpu" : r == Renderer::Software ? "software" : "auto"; }

const char* shape_name(PicShape s) { return s == PicShape::R16x9 ? "16:9" : s == PicShape::Stretch ? "stretch" : "4:3"; }

}  // namespace

const ControlInfo& control_info(Control c) { return kInfo[size_t(c) < kControls ? size_t(c) : 0]; }

KeyMap KeyMap::defaults() {
    KeyMap m;
    for (size_t i = 0; i < kControls; ++i) m.keys[i] = kInfo[i].key;
    return m;
}

void KeyMap::assign(Control c, const std::string& key) {
    const size_t i = size_t(c);
    if (i >= kControls || key.empty()) return;
    for (size_t j = 0; j < kControls; ++j)
        if (j != i && keys[j] == key) keys[j] = keys[i];
    keys[i] = key;
}

std::string key_label(std::string_view k) {
    if (k == "Return") return "Enter";
    if (k == "Backspace") return "Bksp";
    if (k == "Up") return "\xE2\x86\x91";
    if (k == "Down") return "\xE2\x86\x93";
    if (k == "Left") return "\xE2\x86\x90";
    if (k == "Right") return "\xE2\x86\x92";
    if (k == "Space") return "Space";
    if (k.substr(0, 7) == "Keypad ") return "Num " + std::string(k.substr(7));
    if (k.substr(0, 5) == "Left ") return "L " + std::string(k.substr(5));
    if (k.substr(0, 6) == "Right ") return "R " + std::string(k.substr(6));
    return std::string(k);
}

int auto_drawing_threads(unsigned hw) { return std::clamp(int(hw / 2), 1, 6); }

void Settings::load(const Config& c) {
    const Settings d;
    const std::string sz = c.get("picture", "size", "fill");
    size = sz == "whole" ? PicSize::Whole : PicSize::Fill;
    const std::string sh = c.get("picture", "shape", "4:3");
    shape = sh == "16:9" ? PicShape::R16x9 : sh == "stretch" ? PicShape::Stretch : PicShape::R4x3;
    sharp = c.get("picture", "edges", "smooth") == "sharp";
    fullscreen = c.get_bool("picture", "fullscreen", d.fullscreen);
    vsync = c.get_bool("picture", "vsync", d.vsync);
    recompiler = c.get_bool("speed", "recompiler", d.recompiler);
    const std::string rn = c.get("speed", "renderer", "auto");
    renderer = rn == "gpu" ? Renderer::Gpu : rn == "software" ? Renderer::Software : Renderer::Auto;
    const std::string dr = c.get("speed", "drawing_threads", "auto");
    drawing = dr == "auto" ? -1 : int(std::clamp<s64>(c.get_int("speed", "drawing_threads", -1), -1, 64));
    volume = int(std::clamp<s64>(c.get_int("sound", "volume", d.volume), 0, 100));
    const s64 dl = c.get_int("sound", "delay_ms", d.delay_ms);
    delay_ms = dl <= 40 ? 40 : dl >= 120 ? 120 : 80;
    keys = KeyMap::defaults();
    for (size_t i = 0; i < kControls; ++i) {
        const std::string k = c.get("keys", kInfo[i].id, "");
        if (!k.empty()) keys.assign(Control(i), k);
    }
    card[0] = c.get("cards", "card1", "");
    card[1] = c.get("cards", "card2", "");
    games_dir = c.get("library", "games_dir", "");
}

void Settings::save(Config& c) const {
    c.set("picture", "size", size == PicSize::Whole ? "whole" : "fill");
    c.set("picture", "shape", shape_name(shape));
    c.set("picture", "edges", sharp ? "sharp" : "smooth");
    c.set_bool("picture", "fullscreen", fullscreen);
    c.set_bool("picture", "vsync", vsync);
    c.set_bool("speed", "recompiler", recompiler);
    c.set("speed", "renderer", renderer_name(renderer));
    if (drawing < 0) c.set("speed", "drawing_threads", "auto");
    else c.set_int("speed", "drawing_threads", drawing);
    c.set_int("sound", "volume", volume);
    c.set_int("sound", "delay_ms", delay_ms);
    for (size_t i = 0; i < kControls; ++i) c.set("keys", kInfo[i].id, keys.keys[i]);
    c.set("cards", "card1", card[0]);
    c.set("cards", "card2", card[1]);
    c.set("library", "games_dir", games_dir);
}

}  // namespace ps2::ui
