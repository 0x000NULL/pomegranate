// ps2emu command line: info | run | elf | regress | bench | mc | ui-render | gpu, plus
// `play` and `gui` (the SDL3 window; `gui` is also what no arguments opens)
// when built with PS2EMU_SDL=ON. Headless by design otherwise.
#include <cstdio>
#include <cstring>

#include "commands.h"

static int usage() {
    std::fputs(
        "usage:\n"
        "  ps2emu info <image|elf>... [--rank] [--json DIR] [--manifest FILE] [--no-hash]\n"
        "  ps2emu run  <image>     [--frames N | --cycles N] [--input F] [--dump-frames DIR]\n"
        "                          [--trace ch,ch] [--save-state F] [--load-state F] [--stop-on-unimpl]\n"
        "                          [--summary F|-] [--quiet] [--boot-elf FILE] [--mc1 F] [--mc2 F]\n"
        "  ps2emu elf  <file.elf>  [same flags] [--expect F]\n"
        "  ps2emu regress <dir>    [--roms-dir DIR]\n"
        "  ps2emu bench <image>    [--frames N] [--warmup W] [--input F] [--load-state S] [--save-state S]\n"
        "                          [--mc1 F] [--mc2 F]\n"
        "  ps2emu mc create <file> [--force] | mc ls|check <file> | mc get <file> <path> <out>\n"
        "  ps2emu mc rm <file> <save> | mc cp <from> <to> <save>\n"
        "  ps2emu ui-render <screen> [--size WxH] [--scale S] [--crop X,Y,W,H [--zoom K]] --out F.png\n"
        "  ps2emu gpu              (the Vulkan device and a smoke check, M12)\n"
        "  ps2emu --version\n"
#ifdef PS2EMU_HAVE_SDL
        "  ps2emu [gui]            [--data DIR] [--games DIR] [--mute] [--quiet]   (the Library window)\n"
        "  ps2emu play <image>     [--slot N] [--data DIR] [--input F] [--record-input F] [--frames N]\n"
        "                          [--scale N] [--mute] [--wav F] [--boot-elf FILE] [--quiet] [--mc1 F] [--mc2 F]\n"
        "  (window options: --fullscreen, --exit-on-quit)\n"
#endif
        ,
        stderr);
    return 2;
}

int main(int argc, char** argv) {
#ifdef PS2EMU_HAVE_SDL
    if (argc < 2) return cmd_gui(0, argv + 1);
#else
    if (argc < 2) return usage();
#endif
    const char* cmd = argv[1];
    if (!std::strcmp(cmd, "--version") || !std::strcmp(cmd, "version")) {
        std::printf("ps2emu %s\n", PS2EMU_VERSION);
        return 0;
    }
    int rest = argc - 2;
    char** rest_argv = argv + 2;
    if (!std::strcmp(cmd, "info")) return cmd_info(rest, rest_argv);
    if (!std::strcmp(cmd, "run")) return cmd_run(rest, rest_argv);
    if (!std::strcmp(cmd, "elf")) return cmd_elf(rest, rest_argv);
    if (!std::strcmp(cmd, "regress")) return cmd_regress(rest, rest_argv);
    if (!std::strcmp(cmd, "bench")) return cmd_bench(rest, rest_argv);
    if (!std::strcmp(cmd, "mc")) return cmd_mc(rest, rest_argv);
    if (!std::strcmp(cmd, "ui-render")) return cmd_ui_render(rest, rest_argv);
    if (!std::strcmp(cmd, "gpu")) return cmd_gpu(rest, rest_argv);
#ifdef PS2EMU_HAVE_SDL
    if (!std::strcmp(cmd, "play")) return cmd_play(rest, rest_argv);
    if (!std::strcmp(cmd, "gui")) return cmd_gui(rest, rest_argv);
    // `ps2emu --data DIR ...`: options with no command are the Library's.
    if (cmd[0] == '-' && cmd[1] == '-') return cmd_gui(argc - 1, argv + 1);
#endif
    return usage();
}
