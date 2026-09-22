// Placeholders for the sub-commands that need the CPU cores (M1+). They exist
// now so the Makefile targets and CLI shape are frozen at M0.
#include <cstdio>

#include "commands.h"

int cmd_run(int, char**) {
    std::fputs("ps2emu run: not implemented until M2 (EE kernel HLE)\n", stderr);
    return 2;
}

int cmd_elf(int, char**) {
    std::fputs("ps2emu elf: not implemented until M1 (EE core)\n", stderr);
    return 2;
}

int cmd_regress(int, char**) {
    std::fputs("ps2emu regress: not implemented until M4 (first pixels)\n", stderr);
    return 2;
}
