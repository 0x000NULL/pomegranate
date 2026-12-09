# Pomegranate (ps2emu)

A clean-room, BIOS-less, deterministic PlayStation 2 emulator in C++20, Fruit Basket No. 1. The
program and the CLI are `ps2emu`; the brand is **Pomegranate** (brand kit: docs/branding/).

No BIOS is needed: the EE kernel, the IOP kernel and the `rom0:` modules are high-level
emulated, and the IRX modules on a game's disc run on the emulated IOP. The same image and the
same input script give the same state hashes, run to run and host to host. There is an x86-64
JIT for the EE and VU1, a threaded software GS, and an optional bit-exact Vulkan compute GS
(`--gs gpu`). The SDL3 window has a game Library, save states, memory card management and
controller support.

## Status

Version 0.6.1 (Windows and Linux). `COMPAT.md` lists every game tested and the tier it reaches:
T1 title or main menu, T2 the player has control, T3 long scripted play; at the last sweep 32/32
reach T1 or better and 31/32 T2. Accuracy work (M10) is in progress. `DECISIONS.md` records
every design decision, numbered; source comments cite them as `DECISIONS #N`.

Games are disc images you own (`.chd`, `.iso`, `.bin`/`.cue`); none are included, and the
repository never holds one.

## Build

Every build runs in Docker. On the host, `make <target>` forwards to
`docker compose run --rm build make <target>` (on Windows use `mingw32-make`).

```sh
git submodule update --init
make check        # release + check (ASan/UBSan) builds and the tests
make build        # release build: build/release/ps2emu
make gui          # the Linux SDL3 window: build/gui/ps2emu
make win          # the Windows ps2emu.exe with SDL3 -> runs/win/
```

`CONTRIBUTING.md` has the project's rules, the layout, every make target and the test and
verification tools.

## Licence

MIT licensed (see `LICENSE`). Third-party code, data and fonts keep their own licences, and the
Fruit Basket and Pomegranate names, marks and artwork are not covered by the MIT License; see
`NOTICE`.
