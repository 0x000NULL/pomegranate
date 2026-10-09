// `ps2emu play <image>` and `ps2emu gui` (M6, DECISIONS #57d; M11 #94): the
// SDL3 window. Built only with PS2EMU_SDL=ON (the `win` and `check`
// presets); the headless release build stays the gate.
//
//   ps2emu [gui] [--data DIR] [--fullscreen] [--exit-on-quit] [--games DIR] [--ui-script F]
//                [--mute] [--quiet]
//   ps2emu play <image> [--slot N] [--input F | live keyboard/controller] [--record-input F]
//                       [--frames N] [--scale N] [--mute] [--wav F]
//                       [--boot-elf FILE] [--quiet] [--no-jit] [--no-vu-jit]
//                       [--gs-threads N] [--mc1 F] [--mc2 F] [--data DIR] [--games DIR] [--ui-script F]
//                       [--fullscreen] [--exit-on-quit] [--gs gpu|soft]
//
// --gs gpu|soft picks the renderer for this run (the graphics card or the
// software GS) over Settings' Renderer, without saving it (M12 G6).
// --data DIR keeps everything the window writes (ps2emu.toml, cards/,
// states/, cache/, F12 screenshots) under DIR, created if missing, instead
// of beside the exe (DECISIONS #101). --slot N (0-9) loads
// states/<image stem>.s<N>.state before the first frame; an empty or
// unloadable slot prints one line to stderr and the game boots fresh.
// --fullscreen opens the window full screen for this run without saving it;
// --exit-on-quit makes Paused's Quit end the process instead of going to the
// Library (DECISIONS #102; both for launchers driven by a controller).
//
// `gui` (and `ps2emu` with no arguments) opens the Library (src/ui); `play`
// starts in the named game and goes to the Library when it is left (Esc).
// The window (src/frontend/sdl/app.cpp) runs with the EE and VU1 JITs and
// the threaded GS by default - all bit-identical to the plain paths
// (DECISIONS #66/#67/#90); --no-jit / --gs-threads 0 give the plain paths.
//
// Pads: every frame the host state (pad_map.h) - or, with --input, the
// script's state for that frame - goes through an input::LiveInput stamped
// with the frame index the Machine samples next, so --record-input writes a
// script that `ps2emu run --input` replays to the same state hash. Pacing
// only ever delays between frames; nothing the host clock does reaches the
// emulation.
//
// In game: F5 quick save to a slot (<data dir>/states/<image stem>.s<N>.state,
// the slot last used, else the first empty one), F7 quick load, F12
// screenshot to <data dir>/<image stem>_<frame>.png, Esc (or the pad's Guide,
// or SELECT+START held for a second) opens Paused. The data dir is --data,
// else the exe's folder.
// Games started from the Library get the default memory cards
// (<data dir>/cards/Memory card 1.ps2 and 2, created formatted if missing);
// `play` inserts only the cards given with --mc1 / --mc2.
#include <cstdio>
#include <cstdlib>
#include <string>

#include "app.h"
#include "commands.h"
#include "common/log.h"

#if defined(_WIN32)
#include <windows.h>
#endif

using namespace ps2;

namespace {

int usage() {
    std::fputs(
        "usage: ps2emu [gui] [--data DIR] [--games DIR] [--mute] [--quiet]\n"
        "       ps2emu play <image> [--slot N] [--input F] [--record-input F] [--frames N] [--scale N]\n"
        "                   [--mute] [--wav F] [--boot-elf FILE] [--quiet] [--mc1 F] [--mc2 F]\n"
        "                   [--no-jit] [--no-vu-jit] [--gs-threads N] [--gs gpu|soft] [--data DIR] [--games DIR]\n"
        "--data DIR: settings, memory cards, save states, cache and screenshots go in DIR\n"
        "      (created if missing) instead of beside the program.\n"
        "--slot N: start from save-state slot N (0-9); an empty or unloadable slot boots normally.\n"
        "--fullscreen: full screen for this run (not saved). --exit-on-quit: Quit in the pause\n"
        "      menu closes ps2emu instead of going to the Library. Both work with play and gui.\n"
        "keys in game: arrows d-pad, X cross, C circle, Z square, S triangle, Enter start,\n"
        "      Backspace select, Q/W L1/R1, A/D L2/R2, V/B L3/R3, IJKL left stick,\n"
        "      numpad 8462 right stick; F5 save state, F7 load state, F12 screenshot,\n"
        "      Esc back to the Library. A game controller (SDL standard mapping) works too.\n",
        stderr);
    return 2;
}

bool parse_s64(const char* s, s64& out) {
    char* end = nullptr;
    long long v = std::strtoll(s, &end, 0);
    if (!end || *end != '\0' || end == s || v < 0) return false;
    out = static_cast<s64>(v);
    return true;
}

/// Shared by `play` and `gui`; `gui` refuses a game argument.
int parse_and_run(int argc, char** argv, bool want_game) {
    sdl::AppOptions opt;
    for (int i = 0; i < argc; ++i) {
        std::string a = argv[i];
        const bool more = i + 1 < argc;
        if (a == "--frames" && more) {
            if (!parse_s64(argv[++i], opt.frames)) return usage();
        } else if (a == "--scale" && more) {
            if (!parse_s64(argv[++i], opt.scale) || opt.scale < 1 || opt.scale > 8) return usage();
        } else if (a == "--input" && more) {
            opt.game.input = argv[++i];
        } else if (a == "--record-input" && more) {
            opt.record_input = argv[++i];
        } else if (a == "--mute") {
            opt.mute = true;
        } else if (a == "--wav" && more) {
            opt.game.wav = argv[++i];
        } else if (a == "--boot-elf" && more) {
            opt.game.boot_elf = argv[++i];
        } else if (a == "--no-jit") {
            opt.game.jit = false;
        } else if (a == "--no-vu-jit") {
            opt.game.vu_jit = false;
        } else if ((a == "--gs" && more) || a.rfind("--gs=", 0) == 0) {
            opt.gs = a == "--gs" ? argv[++i] : a.substr(5);
            if (opt.gs != "gpu" && opt.gs != "soft") return usage();
        } else if (a == "--gs-threads" && more) {
            if (!parse_s64(argv[++i], opt.game.gs_threads) || opt.game.gs_threads > 64) return usage();
        } else if ((a == "--mc1" || a == "--mc2") && more) {
            opt.game.mc[a[4] - '1'] = argv[++i];
        } else if (a == "--data" && more) {
            opt.data_dir = argv[++i];
            if (opt.data_dir.empty()) return usage();
        } else if (a == "--slot" && more) {
            s64 n = 0;
            if (!parse_s64(argv[++i], n) || n > 9) return usage();
            opt.slot = int(n);
        } else if (a == "--fullscreen") {
            opt.fullscreen = true;
        } else if (a == "--exit-on-quit") {
            opt.exit_on_quit = true;
        } else if (a == "--games" && more) {
            opt.games_dir = argv[++i];
        } else if (a == "--ui-script" && more) {
            opt.ui_script = argv[++i];
        } else if (a == "--quiet") {
            opt.game.quiet = true;
        } else if (!a.empty() && a[0] == '-') {
            return usage();
        } else if (want_game && opt.game.image.empty()) {
            opt.game.image = a;
        } else {
            return usage();
        }
    }
    const bool has_game = !opt.game.image.empty() || !opt.game.boot_elf.empty();
    if (want_game && !has_game) return usage();
    if (opt.slot >= 0 && (!want_game || !has_game)) return usage();  // --slot needs a game
    if (!opt.game.quiet) g_log.enable(LogCh::ee_stdout);
    return sdl::run_app(opt);
}

}  // namespace

int cmd_play(int argc, char** argv) { return parse_and_run(argc, argv, true); }

int cmd_gui(int argc, char** argv) {
#if defined(_WIN32)
    // The exe is a console program (every CLI command keeps its stdout). Opened
    // from Explorer, Windows gives it a console of its own: let that one go,
    // so the Library is the only window. From a terminal the console is
    // shared and stays.
    DWORD procs[2];
    if (GetConsoleProcessList(procs, 2) == 1) FreeConsole();
#endif
    return parse_and_run(argc, argv, false);
}
