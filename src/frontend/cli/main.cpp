// ps2emu command line: info | run | elf | regress. Headless by design.
#include <cstdio>
#include <cstring>

static int usage() {
    std::fputs(
        "usage:\n"
        "  ps2emu info <image>...  [--rank] [--json DIR] [--manifest FILE] [--no-hash]\n"
        "  ps2emu run  <image>     [--frames N | --cycles N] [--input F] [--dump-frames DIR]\n"
        "                          [--trace ch,ch] [--save-state F] [--load-state F] [--stop-on-unimpl]\n"
        "  ps2emu elf  <file.elf>  [same flags] [--expect F]\n"
        "  ps2emu regress <dir>    [--roms-dir DIR]\n",
        stderr);
    return 2;
}

int main(int argc, char** argv) {
    if (argc < 2) return usage();
    const char* cmd = argv[1];
    if (!std::strcmp(cmd, "info") || !std::strcmp(cmd, "run") || !std::strcmp(cmd, "elf") ||
        !std::strcmp(cmd, "regress")) {
        std::fprintf(stderr, "ps2emu %s: not implemented yet (M0 skeleton)\n", cmd);
        return 2;
    }
    return usage();
}
