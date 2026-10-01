// ps2emu command line: info | run | elf | regress | bench | mc, plus `play` (the SDL2
// window) when built with PS2EMU_SDL=ON. Headless by design otherwise.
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
        "  ps2emu ui-render <screen> [--size WxH] [--scale S] --out F.png\n"
#ifdef PS2EMU_HAVE_SDL
        "  ps2emu play <image>     [--input F] [--record-input F] [--frames N] [--scale N]\n"
        "                          [--mute] [--wav F] [--boot-elf FILE] [--quiet] [--mc1 F] [--mc2 F]\n"
#endif
        ,
        stderr);
    return 2;
}

int main(int argc, char** argv) {
    if (argc < 2) return usage();
    const char* cmd = argv[1];
    int rest = argc - 2;
    char** rest_argv = argv + 2;
    if (!std::strcmp(cmd, "info")) return cmd_info(rest, rest_argv);
    if (!std::strcmp(cmd, "run")) return cmd_run(rest, rest_argv);
    if (!std::strcmp(cmd, "elf")) return cmd_elf(rest, rest_argv);
    if (!std::strcmp(cmd, "regress")) return cmd_regress(rest, rest_argv);
    if (!std::strcmp(cmd, "bench")) return cmd_bench(rest, rest_argv);
    if (!std::strcmp(cmd, "mc")) return cmd_mc(rest, rest_argv);
    if (!std::strcmp(cmd, "ui-render")) return cmd_ui_render(rest, rest_argv);
#ifdef PS2EMU_HAVE_SDL
    if (!std::strcmp(cmd, "play")) return cmd_play(rest, rest_argv);
#endif
    return usage();
}
