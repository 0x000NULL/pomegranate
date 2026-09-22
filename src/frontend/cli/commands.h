// CLI sub-commands. Each takes the argv slice after the command word and
// returns a process exit code (0 ok, 1 runtime failure, 2 usage error).
#pragma once

int cmd_info(int argc, char** argv);
int cmd_run(int argc, char** argv);
int cmd_elf(int argc, char** argv);
int cmd_regress(int argc, char** argv);
