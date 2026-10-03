ps2emu @VERSION@ (@PLATFORM@)
A clean-room PlayStation 2 emulator. No BIOS is needed.

Start
  Windows: run ps2emu.exe (keep SDL2.dll and libwinpthread-1.dll beside it).
  Linux:   ./ps2emu   (needs the system SDL2: libsdl2-2.0-0 on Debian or
           Ubuntu, sdl2 on Arch/Fedora; built on Ubuntu 24.04, glibc 2.39).

  With no arguments ps2emu opens the Library. Set your games folder once in
  Settings (F2), or drop the folder on the window. Games are .chd, .iso or
  .bin/.cue images of discs you own; none are included.

  `ps2emu play <image>` starts one game directly; `ps2emu --version` prints
  the version, and `ps2emu help` lists every command (headless runs, memory
  card tools, benchmarks).

Requirements
  A 64-bit x86 CPU. SSE4.1 and AVX-512 are used when the CPU has them. A
  fast CPU matters: on a Ryzen 9 9950X3D Disgaea runs at full speed, but
  God of War II and Kingdom Hearts II do not yet.

Compatibility
  This is an early build. Of 30 tested games, 22 reach their title or menu,
  15 reach gameplay and 1 (Disgaea) has been played for 10 minutes with a
  save and a load. Expect games that stop, render wrongly, or run slowly.

Licenses
  THIRD-PARTY-NOTICES.txt and licenses/ list the components built into or
  shipped with ps2emu and their licenses.
