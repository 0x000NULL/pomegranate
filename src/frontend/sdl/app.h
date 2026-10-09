// The GUI (M11, docs/gui): one SDL window that is the Library when no game
// runs and the game picture (Night letterbox, toasts) when one does. The
// screens are drawn by src/ui on a CPU canvas and shown as a texture over
// the game; the emulation is only ever driven through Session::step.
#pragma once
#include <string>

#include "session.h"

namespace ps2::sdl {

struct AppOptions {
    SessionConfig game;        // game.image / game.boot_elf set: start in that game (`ps2emu play`)
    std::string games_dir;     // Library folder ("" = <exe dir>/roms, else ./roms)
    std::string record_input;  // --record-input (the first session only)
    std::string ui_script;     // --ui-script: scripted events, for gui_smoke
    std::string data_dir;      // --data: ps2emu.toml, cards/, states/, cache/, screenshots ("" = <exe dir>)
    int slot = -1;             // --slot: load <data>/states/<stem>.s<N>.state before the first frame
    s64 frames = -1;           // --frames: quit after this many frames of the first game
    s64 scale = 2;             // --scale: initial window size, picture units of 640x480
    bool mute = false;
    bool fullscreen = false;    // --fullscreen: this run only; never written to ps2emu.toml
    bool exit_on_quit = false;  // --exit-on-quit: Paused's Quit ends the process, not just the game
    std::string gs;             // --gs gpu|soft: this run's renderer ("" = the Renderer setting); never saved
};

/// Runs the window until it is closed. Returns a process exit code.
int run_app(const AppOptions& opt);

}  // namespace ps2::sdl
