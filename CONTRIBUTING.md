# Contributing to Pomegranate (ps2emu)

A clean-room, BIOS-less, deterministic PlayStation 2 emulator in C++20, Fruit Basket No. 1. The
program, the CLI and the code are `ps2emu`; the brand is **Pomegranate** (docs/branding/). It was
built milestone by milestone: M0-M7 (the original spec), then Phase 2: M8 (Compatibility I), M9
(Speed II), M11 (Frontend) and M12 (the GPU renderer, with Speed III interleaved, v0.6.0, tag
`m12-done`); then H1 (hardening, v0.6.1), C2 and C3 (Compatibility II and III). M10 (Accuracy) is
open.

- `COMPAT.md`: one row per ROM with its priority, tier target and tier reached. It is regenerated
  by `make sweep`; only the priority column is hand-edited. The GUI's sample Library is built from
  it, so a new row changes `tests/golden/ui/library*.png`: run `make check` after a sweep.
- `DECISIONS.md`: numbered decisions. Append to it and never rewrite it. A new dependency, a
  ledger change or a departure from these rules needs an entry.
- `docs/CAPTURE-REQUESTS.md`: questions only real hardware can settle, one sentence each.
- The Fruit Basket launcher ships ps2emu as "Pomegranate" (feed, launch templates, cover and slot
  paths: DECISIONS #105, #106, #108); its shared docs are
  https://github.com/0x000NULL/fruit-basket/tree/main/docs.

## Ground rules

- **Clean room.** Never read or paraphrase code from PCSX2, Play!, DobieStation or any other
  emulator, and never use a page's emulator-derived content (e.g. psdevwiki's "PCSX2 definition"
  column). Allowed sources: ps2tek; psdevwiki (pages saved by hand into `docs/refs/psdevwiki/`,
  gitignored); ps2sdk; ITU-T H.262 (the IPU); nocash psx-spx; ECMA-119 / ECMA-167; ps2dev-hosted
  homebrew such as gsKit, ps2gl and the samples; librw, OpenKh and frno7's PS2 Linux kernel for GS
  memory layout (DECISIONS #69) - all cloned into `runs/refs/` and grepped for emulator names
  before any file is opened; hardware captures; and the IRX modules games ship, which are the
  reference for the behaviour of Sony's own drivers (DECISIONS #68). ps2autotests'
  hardware-recorded `.expected` files are the ground truth for instruction semantics. A
  contribution derived from an emulator's code cannot be accepted.
- **No per-game behaviour.** No conditional on a game ID, boot path or ELF hash anywhere in
  `src/`. A global default tuned for one game stays `TODO(verify)` with the game named.
- **No BIOS.** The EE kernel, the IOP kernel and the `rom0:` IOP modules are HLE. Disc IRX
  modules run LLE on the IOP.
- **ROMs never enter git.** `roms/` is gitignored except `roms/MANIFEST.md` (hashes and notes
  only). The regress and ledger gates need your own copies of the images.
- **Never commit red.** `make quick` must pass before every commit (`make check` plus the short
  ledger rows and regress games); the full `make ledger` and `make regress` run at each stage
  close, before tags and for CPU/DMA/timing changes (DECISIONS #111). Never delete a test to make
  it pass.
- **Determinism and the bit-identical rule.** The same image plus the same input script gives the
  same state hashes, run to run and host to host. The core must not read the wall clock. Every
  speed change (JIT, block cache, GS threads, fast paths) must reproduce the determinism ledger
  exactly (`make ledger`). The ledger may change only through a DECISIONS entry.
- **Stubs are protocol-honest.** They log `STUB <dev> <what>` once and still complete the
  handshake the software expects (DMA completion, IRQ, RPC reply).
- **Unverified hardware guesses** are marked `TODO(verify)` in the source. If only hardware can
  settle one, add a one-sentence request to `docs/CAPTURE-REQUESTS.md`.
- **Branding.** Read `docs/branding/README.txt` and `docs/gui/DESIGN.md` before touching the
  window, an icon or the README. The names and marks are not MIT-licensed (see `NOTICE`).
- **Commits** are signed. Messages look like `<area>: <what> — <id>: T<n>@<frame> →
  T<n>@<frame>`, plus `ledger: unchanged` or `ledger: DECISIONS #k`.

## Build and test (Docker only)

All builds run in Docker. On the host, every top-level `make` target is forwarded to
`docker compose run --rm build make <target>`. On Windows, use `mingw32-make <target>`. Build
outputs live in named Docker volumes mounted at `/work/build`, not on the host.

| command | what it does |
|---|---|
| `make check` | release + check (clang ASan/UBSan, with the SDL window) builds, then ctest (incl. `gui_smoke`). Must end with "100% tests passed" |
| `make build` | release build only (`build/release/ps2emu`) |
| `make regress` | replays `tests/regress/<gameid>/input.txt` and diffs the frame CRCs in `checkpoints.json`; a missing ROM or an empty selection fails it (#142 group C) |
| `make quick` | the per-commit gate: `check`, then the ledger rows and regress games of <= 10,000 frames (`QUICK_FRAMES`) under `--jit` (DECISIONS #111) |
| `make ledger` | recomputes the state hashes in `tests/determinism/ledger.txt` (one row per T2 game at its second T2 checkpoint plus the M7 rows; also verify with `--jit` / `--gs-threads`) |
| `make bench` | Disgaea 3D-scene speed run |
| `make sweep` | boots every ROM headless for 1800 frames -> `runs/sweep/SUMMARY.md` (`tools/sweep/triage.py`), then regenerates COMPAT.md |
| `make run ID=<serial> [FRAMES=N]` | one COMPAT row with its `tests/regress/<id>/input.txt`, `--jit --gs-threads 6` -> `runs/run/<id>/`. `make run1` / `make run2` remain for Disgaea and Fantavision |
| `make info` | recon report over `roms/`, refreshes `roms/MANIFEST.md` |
| `make mips` | rebuilds the freestanding EE/IOP test programs in the `ps2dev` container. Outputs are committed to `tests/mips/bin/` so `check` never needs the cross toolchain |
| `make win` | cross-builds the Windows `ps2emu.exe` (mingw-w64 + SDL3) into `runs/win/` |
| `make gui` | the Linux SDL3 window (`gui` preset, SDL3 linked statically) -> `build/gui/ps2emu` |
| `make shell` | a bash shell in the build container |

Releases (DECISIONS #99): the version is CMake's `project(VERSION)` (`ps2emu --version`); tags
are signed `v<version>`. Build with `make win` and `BUILD_DIR=build/<name> make gui`, then run
`sh tools/release/package.sh <v> build/<name>/gui/ps2emu runs/win` in the build container. That
writes the Windows zip, the Linux tarball and SHA256SUMS to `runs/release/dist/`. Check a ledger
row with each binary (the Windows one also with `--jit --gs gpu` on a real GPU), the Linux one in
a stock `ubuntu:24.04` with nothing added (SDL3 is linked in, DECISIONS #107; there `--gs gpu`
must fail cleanly). There is no macOS build.

Heavy gates can run on another machine with `tools/remote/remote.sh` (DECISIONS #121(d)):
`tools/remote/remote.sh -H USER@HOST quick LEDGER_JOBS=16 REGRESS_JOBS=16` sends the working tree
(uncommitted changes included), runs the target in Docker there under a lock shared with that
machine's other heavy builds, and copies the log and runs/ results back (`--roms` sends the ROMs
once, over a local network only). Job counts are make arguments: environment variables do not
reach the container. A full `regress` needs `REGRESS_TIMEOUT=10800`: Beyond Good & Evil and
Viewtiful Joe take 65-80 minutes at 16 jobs, past the 3600 s default.

Inside the container, `BUILD_DIR=build/<name>` gives a private build tree.
Use a **fresh** `BUILD_DIR` when verifying; a stale one once produced
spurious crashes.

Running a subset of unit tests. `ps2emu_tests` is a doctest binary; test
cases are named like `"EE bus: ..."`:

```
docker compose run --rm build sh -c "make configure && ninja -C build/check ps2emu_tests && build/check/ps2emu_tests --test-case='EE bus:*'"
```

ctest defines these tests: `unit` (fast doctests), `elf` (test cases
`EE elf:*` / `IOP irx:*`, which run guest programs, ps2autotests and the GS
goldens in-process), `elf_hello` (the CLI end to end) and `vulkan` (test
cases `GPU *` on Mesa's lavapipe in the container; `ps2emu gpu` runs the same
smoke check on a real GPU, DECISIONS #113). The `gui_*` tests run with no
Vulkan driver (VK_DRIVER_FILES to nothing), as a computer without a
graphics card (#138). From Git Bash, set
`MSYS_NO_PATHCONV=1` when passing `/work/...` paths into
`docker compose run`.

CMake presets: `release` (gcc -O3 + LTO), `check` (clang -O1 ASan/UBSan,
defines `PS2EMU_CHECK=1`), `profile` (gprof; perf does not work under
Docker Desktop) and `win`. Every project target goes through
`ps2emu_strict()` in `cmake/strict.cmake`, which sets `-Werror`, no
exceptions, no RTTI and `-ffp-contract=off -frounding-math`. `third_party/`
is built with `-w`. Source lists are globbed with `CONFIGURE_DEPENDS`, so a
new `.cpp` under `src/<subsystem>/` or `tests/unit/` is picked up
automatically.


## Architecture

`src/machine/machine.{h,cpp}` assembles everything into one serializable
`Machine`. The CLI and the ELF-level tests drive it.

- **Time.** `common/scheduler` is the only clock. It is an event queue in EE
  cycles (294.912 MHz; bus = EE/2, IOP = EE/8, SPU2 sample = 6144 cycles).
  `Machine::run` runs VU1 ahead to the next deadline (its effects become
  events at its clock and can cut the slice), executes an EE slice to the
  deadline (an event the EE schedules inside it ends it there), then the
  IOP and VU0 up to the same time, then advances the scheduler, which
  dispatches each event at its own time. While a unit runs,
  `Scheduler::now()` is that unit's clock, so effects are stamped when
  they were made (DECISIONS #125). Periodic events use `Rational::nth` so
  they never drift.
- **Memory and I/O.** `common/bus` is a page table of direct host pointers,
  with MMIO handlers for device pages. Each CPU has an I/O hub
  (`ee_io_hub`, `iop_io_hub`) that routes register ranges to devices.
  VU1 micro memory's pages are host-backed for reads but have no
  PF_WRITE: every EE store to them goes through `write_slow`, which
  writes and calls the bus's vumem hook (`Vu::micro_written`), and
  host-pointer writers use `host_span_w` (DECISIONS #134).
- **EE** (`src/ee`). The R5900 interpreter is split into
  `ee_interp_{alu,branch,ls}`, `ee_mmi` and `ee_cop0/1/2`. There are three
  execution paths: the interpreter, a verified decoded-block cache
  (`ee_block`) and an x86-64 JIT (`ee/jit`, behind `--jit`,
  lockstep-tested). `ee_spin` fast-forwards idle loops exactly.
  `hle_kernel/` implements the syscall table, threads, semaphores,
  handlers, alarms, SIF DMA syscalls and ExecPS2/LoadExecPS2 (a new
  program over the running one, the IOP kept; DECISIONS #100). It
  calls guest code through a trampoline in the BIOS window
  (`hle_context`).
- **Floats.** `common/ps2float` is the only path for guest float math (COP1
  and both VUs). It has no NaN, Inf or denormals, truncates, and clamps to
  ±MAX. Never let a raw host float op touch guest state. The one exception
  (DECISIONS #86) is the VU FMAC's AVX-512 path in
  `common/ps2float_avx512`, proven lane for lane against scalar `ps2f`.
- **IOP** (`src/iop`). An R3000A interpreter, the IRX loader (`irx`), and
  `hle/` for the kernel and `rom0:` modules. Disc modules run LLE, so the
  register-level devices must be real: SIO2 + DualShock 2 (`sio2`,
  `ds2pad`), CDVD, and SPU2 (`iop/spu2`). Import stubs resolve by ordinal
  (from ps2sdk) to HLE traps or LLE jumps. Unresolved imports log
  `IMPORT-MISSING`.
- **SIF** (`src/sif`). SIF0/SIF1 DMA, SIFCMD and RPC in both directions,
  using ps2sdk's exact wire format. `SifIopReset` reboots the HLE IOP with
  the game's IOPRP image (`disc/romdir`).
- **Graphics.** DMAC (`ee_dmac`) -> GIF paths 1/2/3 (`gs/gif`) -> GS
  registers (`gs/gs`) -> swizzled 4 MB GS memory (`gs_mem`) -> software
  rasterizer (`gs_raster`) -> CRTC readback (`gs_crtc`). `gs_thread`
  optionally runs a front thread plus N band-parallel raster workers
  (`--gs-threads N`), which must stay bit-identical to the serial path.
  `play` and `bench` let it draw across `run()` calls
  (`RunBudget::sync_gs = false`, DECISIONS #93). M12: `Gs` hands GS
  memory work to a `GsBackend` (`gs_backend.h`): `GsThread`, `GsNull`
  (`bench --gs null`, a diagnostic that drops all GS work) or `GpuGs`
  (`gs/gpu/gpu_gs`, `--gs gpu`: GS memory in a Vulkan storage buffer,
  compute kernels in `src/gpu/shaders`, bit-identical to the software GS;
  uploads, copies and draws run on the GPU - draws through `draw.comp`,
  set up by `Rasterizer::*_setup`, batched into one dispatch over 8x8
  tiles in kick order, self-sampling prims read from a snapshot when
  `self_order_ok` proves it exact - CLUT loads where their source is
  current (`clut.comp`, per-slot CLUT versions for draws), captures by
  `capture.comp` over `Crtc::layout`, read back up to kCaptureLag frames
  later, order-bound draws on the CPU mirror, pages moved by ownership,
  self-sampling prims that read their own writes drawn in levels by
  `draw_wave.comp` when a schedule is proven - consecutive ones over one
  buffer as one group, #130 - submitted without waiting
  round a ring of 6 command buffers, DECISIONS
  #114, #117-#124; the device needs shaderInt64 for draws).
  `src/gpu/vk` opens the Vulkan loader at run time (nothing links it);
  `ps2emu gpu` checks a device. `--gs-verify[=N]` (run, regress, bench,
  with `--gs gpu`; gs/gs_verify) runs the software GS beside the GPU GS
  and compares the whole GS state every N frames and every captured frame
  (#137); `make regress REGRESS_EXTRA="--gs gpu --gs-verify"` /
  `LEDGER_EXTRA` pass flags through. A mismatch is chased with
  PS2EMU_GS_VERIFY_FRAME (the first diverging draw), PS2EMU_GS_VERIFY_DUMP
  and `ps2emu gpu --replay FILE` (#139). Lavapipe agreeing proves nothing
  about a real driver: NVIDIA's got `uint(n64) / uint(d64)` wrong, so the
  kernels use no integer divide of narrowed 64-bit values (#139).
  `gs_pages.h` holds the page-set helpers both backends use.
- **VIF/VU** (`src/vu`). One VU core parameterized for VU0/VU1, with
  upper/lower op halves (`vu_ops_upper`, `vu_ops_lower`). `vif` implements
  VIF0/VIF1 commands and unpacks. VU0 macro mode goes through `ee_cop2` into
  the shared VU ALU. VU1 also has a block JIT (`vu/jit`, behind `--jit`,
  lockstep-tested, DECISIONS #90; blocks chain to the next block and run
  every lower op but XGKICK, #126). A block checks one micro-memory epoch
  word on entry (`Vu::micro_epoch_`, bumped by every writer through
  `micro_written`; `VuJit::run` re-compares a version's bytes when it
  moved; the check build keeps the per-pair compare as a shadow, #134):
  a new writer of micro memory must call `micro_written`. VU0 and the IOP
  are interpreter-only, but the EE JIT emits VU0's macro FMAC ops inline
  with the VU1 JIT's emitters (#135).
- **Other devices.** `ipu/` is a real MPEG-2 decoder. `disc/` handles
  ISO/bin-cue/CHD images (libchdr), ISO9660, SYSTEM.CNF and ROMDIR; file
  offsets go through `common/file64.h` (images over 2 GB on Windows).
  `iop/memcard_write` creates, copies and deletes saves on card images that
  no running Machine owns (the GUI's 05 screen, `ps2emu mc rm|cp`).
  Crafted input is refused, not followed (#143): CHD codecs no disc uses,
  hunks over 1 MB, more than 99 tracks; libchdr's own fixes for crafted
  CHDs are upstream (rtissera/libchdr#198, DECISIONS #148), so the vendored
  tree is plain upstream at `UPSTREAM_COMMIT`.
- **Save states** (`common/savestate`). Versioned, tagged sections cover the
  whole machine. `Machine::state_hash()` over the same stream is the
  determinism oracle. Derived caches (blocks, JIT code, swizzle tables) are
  rebuilt on load, never saved. A load that fails part-way restores the
  machine as it was, and the card files are written only after a whole
  state loaded (`MemCard::flush`, #142). A loaded value that indexes,
  sizes or divides is checked and fails the load (#143). The scheduler's
  section is SCHD v2 (every slot's generation and the free stack as they
  were, so a load-then-run hashes like a straight run, #144); v1 states
  are refused. Files the user keeps (cards, states, `.elf` dumps) are
  written through `write_atomic` in `common/file_util.h` (a temporary file
  and a rename); little-endian reads go through `common/le.h`.
- **Tracing.** `common/log` provides per-subsystem channels (`--trace`).
  `common/counters` counts unimplemented ops, syscalls and imports
  (`--stop-on-unimpl`, `--summary`).
- **Frontends** (`src/frontend`). `cli/` has one `cmd_*.cpp` per command:
  `info`, `run`, `elf`, `regress`, `bench`, `mc`, `ui-render` and `gpu`. `sdl/` is
  the SDL3 window (`ps2emu` with no arguments or `gui` opens the Library; `play
  <image>` starts in a game), built only with `PS2EMU_SDL=ON` (the `win`,
  `gui` and `check` presets; `check` runs it as `gui_smoke` with SDL's dummy
  drivers). The release build is headless and is the correctness gate.
  `run` and `bench` default to the single-threaded interpreter; the window
  defaults to `--jit` plus Settings' Renderer (`[speed] renderer`, #138):
  Automatic draws on the graphics card when a real GPU that draws on it is
  found (not lavapipe), else GS threads; an unusable card falls back to GS
  threads with a toast; `play --gs gpu|soft` overrides it for one run
  (never saved). A device lost mid-game (`GpuGs::lost()`, #146) ends the
  game back to the Library with a notice; `run --gs gpu` exits with a host
  error. Two card slots on one file are refused (#142). The window writes its files
  (`ps2emu.toml`, `cards/`, `states/`, `cache/`, screenshots) beside the
  exe, or under `--data DIR`; `play <image> --slot N` (0-9) starts from a
  save slot (DECISIONS #101, used by the Fruit Basket launcher); `--fullscreen`
  (this run only, never saved) and `--exit-on-quit` (Paused's Quit ends the
  process) are for its couch mode (#102).
- **GUI** (`src/ui`, M11, DECISIONS #94). An SDL-free library linked into
  the exe and the tests: an anti-aliased CPU canvas, stb_truetype text with
  the embedded OFL fonts (`assets/fonts`), an SVG subset for
  `docs/gui/drawings`, `tokens.h` (checked against `docs/gui/tokens.json`)
  and one file per screen in `screens/` (a model struct, `draw_*`,
  `*_handle(input) -> command`). It never reads the clock and never sees a
  running Machine, so every screen renders headlessly
  (`ps2emu ui-render <screen>`) and has a golden in `tests/golden/ui/`. The
  design is `docs/gui/` (DESIGN.md wins over the mockups).

Headers carry doc comments with the hardware semantics and register bit
layouts. They are the spec for their subsystem, so read the header before
changing a device.

## Tests and verification assets

- `tests/unit/`: doctest files, including the frozen-reference diff tests
  `gs_raster_diff_test` and `ps2float_diff_test` and the JIT lockstep tests.
  A frozen copy of the old code is kept as the oracle for every
  optimisation.
- `tests/mips/{ee,iop}`: freestanding guest programs. They print via EE SIO
  TX (0x1000F180) and exit through the debug port 0x1000FFF0.
- `tests/golden/`: GS golden PNGs and CRCs (`ENABLED`); `ui/` the GUI screen
  goldens (PNG, compared with a small tolerance; `README.md` says which
  mockup each was checked against).
- `tests/ui/`: `smoke.txt`, the `gui_smoke` script (`--ui-script`).
- `tests/autotests/ENABLED*`: the ps2autotests rows that run, from the
  `third_party/ps2autotests` submodule, with 5 known EE xfails. Run
  `git submodule update --init` first.
- `tests/regress/<gameid>/`: `input.txt` (per-frame pad script) and
  `checkpoints.json`. Add a checkpoint only after looking at the PNG. A
  checkpoint tagged `"tier": "T1"|"T2"|"T3"` is what COMPAT.md counts.
  Extending a script: only append events after the last checkpoint, so
  existing CRCs never move. Iterate from save states (`run --save-state` /
  `--load-state`; a loaded state keeps the global frame index, so script
  frames stay absolute), keeping a copy of the `--mc1` card next to each
  state. Record the final CRCs with `"?"` from a full replay from boot,
  then confirm them on the plain interpreter. A new T2 game also gets a
  ledger row (DECISIONS #83, #98). The longest dirs (Re:CoM and Viewtiful
  Joe ~34,600 frames, FFX-2 ~24,000) set the pace of `make regress`.

Triage tools: the `--summary` hot-PC lines, save-state bisection
(`--save-state` / `--load-state`), and `tools/sweep/eedis.sh`, which
disassembles EE RAM from a state. `tools/bench/ledger.py` must run from
`/work` so that `roms/` resolves.

Speed work: `bench` (frames/s and 1%-low; `runs/m9rep.sh` takes the median
of 3 on the Windows exe, and the host's run-to-run spread is large, so A/B
two exes alternating) with `--phases` (where the emulation thread and the
GS threads spend their time), `--gs-stats` (why the GS front waits, why
prims are drawn serially, span-path use, and per-frame GS traffic),
`--jit-stats` (EE JIT helper calls and fallbacks, with the inline COP2
FMACs as `cop2_inline`; VU1 upper ops by kind - inline, inline cold path,
call - pairs run outside the JIT, VU1 code bytes per pair, and chained
block entries, which print `n/a` without it, #134), `--vu-sync-stats`
(slices, per-device ms a frame, DMA steps by outcome and stall retries), `--gs-stats` with `--gs gpu` (GPU
ms a frame by kind from timestamp queries, submits by cause, the tile
walk, cross reads; PS2EMU_VK_STATS=1 prints each kernel's driver
statistics, #119; Nsight Graphics' GPU Trace must be started from its GUI, #120), `--gs null` (the emulation thread alone: M12 S-waves
are timed this way, DECISIONS #111) and `--pc-sample F` (a PC profile:
addr2line on Linux; on Windows run it on two cores, mask 0x50, and map
it with `python tools/bench/pcsym.py <exe> F`, #128). Time A/Bs with
`tools/bench/ab_pinned.ps1 A B [-N 3]` (two exes alternating on God of
War II and KH2, pinned to one logical CPU; unpinned, Windows moves the
thread between CCDs and the spread is 21-30 fps, #116); `tools/bench/ab.sh`
is the unpinned original. Never pin a `--phases` run to one logical CPU:
the sampler thread then runs only while the emulation thread blocks, and
blocking waits are over-counted ~4x; give it two cores (affinity 0x50,
#122(a)). AMD uProf's `AMDuProfPcm -m pipeline_util -c core=4` gives a top-down split
for a bench pinned to CPU 4 (#116). Blocker B4 (DECISIONS #97, #115) records what has
been measured not to help (VU1 JIT waves W3/W4, DMA step size, a VU1
thread, DAZ, a VF register cache, PATH1 batching, the Vu field reorder
with a biased RBX). These diagnostics
cost time: time runs without them. The GS threads have no TSan preset;
configure clang with `-fsanitize=thread` into `build/tsan` by hand and run
`--test-case='GS thread*'`.

## CI

`.github/workflows/ci.yml` runs on GitHub-hosted Linux runners and is started by hand
(workflow_dispatch). It builds the `ps2emu-build` image and runs `make check` (configure, build,
the tests) through docker compose, as on a developer machine. The ROM-based gates (`make
regress`, `make ledger`, `make sweep`) need disc images and run locally.
