// Placeholders for the sub-commands that need later milestones. They exist
// so the Makefile targets and CLI shape stay frozen (`run` moved to
// cmd_run.cpp at M2).
#include <cstdio>

#include "commands.h"

int cmd_regress(int, char**) {
    std::fputs("ps2emu regress: not implemented until M4 (first pixels)\n", stderr);
    return 2;
}
