// ps2emu.toml and the Settings screen (src/ui, M11 G4): the TOML subset
// round trip (unknown keys and comments survive), typed settings with their
// defaults, key rebinding with swaps, and what each key does on 04.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <string>

#include "ui/config.h"
#include "ui/screens/settings.h"
#include "ui/settings.h"

using namespace ps2;
using namespace ps2::ui;

TEST_CASE("ui config: the TOML subset reads, writes and keeps what it does not know") {
    const std::string text =
        "# my settings\n"
        "[picture]\n"
        "shape = \"16:9\"   # widescreen hack\n"
        "fullscreen = true\n"
        "future_key = 3.5\n"
        "\n"
        "[sound]\n"
        "volume = 70\n"
        "[[weird]]\n"
        "list = [\"a\", \"b\\\"c\"]\n";
    Config c;
    c.load(text);
    CHECK(c.get("picture", "shape") == "16:9");
    CHECK(c.get_bool("picture", "fullscreen", false));
    CHECK(c.get_int("sound", "volume", 0) == 70);
    CHECK(c.get_int("sound", "missing", 5) == 5);
    CHECK(c.get_int("picture", "future_key", 9) == 9);  // not an integer: the default
    CHECK(c.save() == text.substr(0, text.find("   # widescreen")) + "\n" + text.substr(text.find("fullscreen")));
    // Lists, and setting new keys into existing and new sections.
    c.load("[a]\nlist = [\"x\", \"y z\", \"q\\\"\"]\n");
    const auto l = c.get_list("a", "list");
    REQUIRE(l.size() == 3);
    CHECK(l[1] == "y z");
    CHECK(l[2] == "q\"");
    c.set("a", "name", "Memory card 1.ps2");
    c.set_int("b", "n", 6);
    c.set_bool("a", "on", false);
    Config d;
    d.load(c.save());
    CHECK(d.get("a", "name") == "Memory card 1.ps2");
    CHECK(d.get_int("b", "n", 0) == 6);
    CHECK_FALSE(d.get_bool("a", "on", true));
    CHECK(d.get_list("a", "list").size() == 3);
    d.erase("a", "name");
    CHECK_FALSE(d.has("a", "name"));
    CHECK(toml_unquote(toml_quote("C:\\games\\\"ps2\"")) == "C:\\games\\\"ps2\"");
}

TEST_CASE("ui settings: defaults, load and save, keys swap") {
    Settings s;
    CHECK(s.size == PicSize::Fill);
    CHECK(s.shape == PicShape::R4x3);
    CHECK(s.recompiler);
    CHECK(s.renderer == Renderer::Auto);
    CHECK(s.drawing == -1);
    CHECK(s.volume == 100);
    CHECK(s.delay_ms == 80);
    CHECK(s.keys[Control::Cross] == "X");
    CHECK(s.keys[Control::RUp] == "Keypad 8");

    s.size = PicSize::Whole, s.shape = PicShape::Stretch, s.sharp = true, s.vsync = true;
    s.drawing = 4, s.renderer = Renderer::Software, s.volume = 35, s.delay_ms = 120, s.card[0] = "D:/cards/one.ps2", s.games_dir = "D:/PS2";
    s.keys.assign(Control::Circle, "X");  // cross had X: it gets circle's C
    CHECK(s.keys[Control::Circle] == "X");
    CHECK(s.keys[Control::Cross] == "C");
    Config c;
    s.save(c);
    Settings back;
    back.load(c);
    CHECK(back == s);
    // Out-of-range values come back clamped or as the default.
    Config bad;
    bad.load("[sound]\nvolume = 400\ndelay_ms = 7\n[speed]\ndrawing_threads = \"auto\"\nrenderer = \"vulkan\"\n");
    back.load(bad);
    CHECK(back.renderer == Renderer::Auto);  // an unknown renderer reads as Automatic
    CHECK(back.volume == 100);
    CHECK(back.delay_ms == 40);
    CHECK(back.drawing == -1);

    CHECK(key_label("Return") == "Enter");
    CHECK(key_label("Keypad 8") == "Num 8");
    CHECK(key_label("Up") == "\xE2\x86\x91");
    CHECK(key_label("X") == "X");
    CHECK(auto_drawing_threads(32) == 6);
    CHECK(auto_drawing_threads(2) == 1);
}

TEST_CASE("ui settings screen: rows, values, rebinding, paths, defaults") {
    SettingsModel m;
    SettingsState st;
    CHECK(settings_handle(st, m, {Act::Right, Device::Key, {}}) == SettingsCmd::Changed);
    CHECK(m.s.size == PicSize::Whole);
    settings_handle(st, m, {Act::Down, Device::Key, {}});
    settings_handle(st, m, {Act::Left, Device::Key, {}});
    CHECK(m.s.shape == PicShape::Stretch);  // wraps 4:3 -> Stretch
    // Volume in fives, delay in the three steps.
    st.row = SettingsRow::Volume;
    settings_handle(st, m, {Act::Left, Device::Key, {}});
    CHECK(m.s.volume == 95);
    st.row = SettingsRow::Delay;
    settings_handle(st, m, {Act::Right, Device::Key, {}});
    settings_handle(st, m, {Act::Right, Device::Key, {}});
    CHECK(m.s.delay_ms == 120);
    st.row = SettingsRow::Drawing;
    settings_handle(st, m, {Act::Right, Device::Key, {}});
    CHECK(m.s.drawing == 0);
    // Renderer (M12 G6) sits between Processor and Drawing and cycles.
    settings_handle(st, m, {Act::Up, Device::Key, {}});
    CHECK(st.row == SettingsRow::Renderer);
    CHECK(settings_handle(st, m, {Act::Right, Device::Key, {}}) == SettingsCmd::Changed);
    CHECK(m.s.renderer == Renderer::Gpu);
    settings_handle(st, m, {Act::Left, Device::Key, {}});
    settings_handle(st, m, {Act::Left, Device::Key, {}});
    CHECK(m.s.renderer == Renderer::Software);
    settings_handle(st, m, {Act::Up, Device::Key, {}});
    CHECK(st.row == SettingsRow::Processor);
    // Rebinding: Enter, then the next key (as a scancode name); Esc keeps.
    st.row = SettingsRow::Controller;
    st.cap = 5;  // circle
    settings_handle(st, m, {Act::Confirm, Device::Key, {}});
    CHECK(st.rebinding);
    CHECK(settings_handle(st, m, {Act::Text, Device::Key, "M"}) == SettingsCmd::Changed);
    CHECK_FALSE(st.rebinding);
    CHECK(m.s.keys[Control::Circle] == "M");
    settings_handle(st, m, {Act::Confirm, Device::Key, {}});
    CHECK(settings_handle(st, m, {Act::Back, Device::Key, {}}) == SettingsCmd::None);
    CHECK(m.s.keys[Control::Circle] == "M");
    // A stick takes four keys in a row.
    st.cap = 16;  // left stick
    settings_handle(st, m, {Act::Confirm, Device::Key, {}});
    for (const char* k : {"T", "F", "G", "H"}) settings_handle(st, m, {Act::Text, Device::Key, k});
    CHECK_FALSE(st.rebinding);
    CHECK(m.s.keys[Control::LUp] == "T");
    CHECK(m.s.keys[Control::LRight] == "H");
    // A path row: Enter edits, typing, Enter keeps, Esc cancels.
    st.row = SettingsRow::Games;
    settings_handle(st, m, {Act::Confirm, Device::Key, {}});
    CHECK(st.editing);
    settings_handle(st, m, {Act::Text, Device::Key, "D:/PS2x"});
    settings_handle(st, m, {Act::Backspace, Device::Key, {}});
    CHECK(settings_handle(st, m, {Act::Confirm, Device::Key, {}}) == SettingsCmd::Changed);
    CHECK(m.s.games_dir == "D:/PS2");
    settings_handle(st, m, {Act::Confirm, Device::Key, {}});
    settings_handle(st, m, {Act::Text, Device::Key, "zzz"});
    settings_handle(st, m, {Act::Back, Device::Key, {}});
    CHECK(m.s.games_dir == "D:/PS2");
    // F9 asks; F9 again restores the defaults.
    settings_handle(st, m, {Act::F9, Device::Key, {}});
    CHECK(st.confirm_defaults);
    CHECK(settings_handle(st, m, {Act::F9, Device::Key, {}}) == SettingsCmd::Changed);
    CHECK(m.s == Settings{});
    CHECK(settings_handle(st, m, {Act::Back, Device::Key, {}}) == SettingsCmd::Back);
}
