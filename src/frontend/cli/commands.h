// CLI sub-commands. Each takes the argv slice after the command word and
// returns a process exit code (0 ok, 1 runtime failure, 2 usage error).
#pragma once

int cmd_info(int argc, char** argv);
int cmd_run(int argc, char** argv);
int cmd_elf(int argc, char** argv);
int cmd_regress(int argc, char** argv);
/// Wall-clock speed of a headless run (M7; host time read in the frontend only).
int cmd_bench(int argc, char** argv);
/// Memory card image tools (M8): create / ls / check / get.
int cmd_mc(int argc, char** argv);
/// One GUI screen with sample models as a PNG (M11, src/ui).
int cmd_ui_render(int argc, char** argv);
/// The Vulkan device and the GPU smoke check (M12 G1, gpu/smoke.h).
int cmd_gpu(int argc, char** argv);
#ifdef PS2EMU_HAVE_SDL
/// SDL3 window (src/frontend/sdl/play.cpp); PS2EMU_SDL=ON builds only.
int cmd_play(int argc, char** argv);
/// The GUI's Library (M11); also `ps2emu` with no arguments.
int cmd_gui(int argc, char** argv);
#endif
