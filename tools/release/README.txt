ps2emu @VERSION@ (@PLATFORM@)
A clean-room PlayStation 2 emulator. No BIOS is needed.

Start
  Windows: run ps2emu.exe (keep SDL3.dll and libwinpthread-1.dll beside it).
  Linux:   ./ps2emu   (SDL3 is built in; the window uses the desktop's X11 or
           Wayland and PipeWire, PulseAudio or ALSA libraries; built on
           Ubuntu 24.04, glibc 2.39).

  With no arguments ps2emu opens the Library. Set your games folder once in
  Settings (F2), or drop the folder on the window. Games are .chd, .iso or
  .bin/.cue images of discs you own; none are included.

  `ps2emu play <image>` starts one game directly; `ps2emu --version` prints
  the version, and `ps2emu help` lists every command (headless runs, memory
  card tools, benchmarks).

Your files
  Settings (ps2emu.toml), memory cards (cards/), save states (states/), the
  Library's cache (cache/) and screenshots are kept beside the program.
  `--data DIR` keeps them in DIR instead (created if missing), so they
  outlive the program's folder:
    ps2emu --data DIR
    ps2emu play <image> --data DIR
  `ps2emu play <image> --slot N` starts the game from save-state slot N
  (0-9, as numbered on the Save states screen). If that slot is empty or
  will not load, one line says so and the game starts from boot.
  Save states made by v0.6.0 or earlier do not load in v0.6.1 and later;
  memory cards always carry over, so save in the game before updating.
  The two memory card slots cannot use the same card file.

For launchers
  `--fullscreen` opens the window full screen for that run only; your saved
  Settings choice is left as it is. `--exit-on-quit` makes Quit in the pause
  menu (Esc, or the controller's Guide button) close ps2emu instead of going
  back to the Library. Both work with `ps2emu play <image>` and `ps2emu`.
  The Fruit Basket launcher (v1.1.0 and later) shows the Library's cover
  pictures (cache/covers/<serial>.png, or <file name>.png for a disc with
  no serial) and the pictures saved beside your save states
  (states/<file name>.s<N>.png). It finds a cover by serial only when the
  serial (e.g. SLUS-20666) is in the disc image's file name; otherwise only
  the <file name>.png cover can match. ps2emu loads a save only when it is
  given --slot, so the launcher's Start fresh always boots the game.
  The launcher lists .chd, .iso and .cue files, as the Library does: a
  .bin/.cue disc appears once, by its .cue.

Graphics card
  Settings (F2) > Renderer picks who draws: Automatic (the default) uses
  the graphics card when one is found that can do the drawing, otherwise
  the processor; Graphics card always tries it; Software always uses the
  processor. Games look and play exactly the same either way; the card is
  only faster. The speed note in Settings names the card that was found.
  The card needs Vulkan 1.2 with 64-bit integers in shaders and a current
  driver. If it cannot be used, the game draws on the processor and a
  message says so. A change starts with the next game. If the card stops
  working mid-game (a driver reset or update), the game ends and the
  Library says so; load a save to go on.
  `ps2emu play <image> --gs gpu` or `--gs soft` picks the renderer for
  that run only, without changing Settings.

Requirements
  A 64-bit x86 CPU. SSE4.1 and AVX-512 are used when the CPU has them. A
  fast CPU matters: on a Ryzen 9 9950X3D Disgaea runs at full speed; with
  an RTX 5060 Ti drawing, Kingdom Hearts II runs at about full speed and
  God of War II at about two thirds.

Compatibility
  This is an early build. Of 32 tested games, 24 reach their title or menu,
  15 reach gameplay and 1 (Disgaea) has been played for 10 minutes with a
  save and a load. Expect games that stop, render wrongly, or run slowly.

Licenses
  THIRD-PARTY-NOTICES.txt and licenses/ list the components built into or
  shipped with ps2emu and their licenses.
