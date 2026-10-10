# Top-level loop. Outside the build container every target is forwarded to
# `docker compose run --rm build make <target>`; inside it we drive
# cmake/ninja/ctest/ps2emu directly. Works with GNU make and mingw32-make.
#
#   make check    build release + check presets, run unit tests under ASan/UBSan
#                 (check also builds the SDL window and runs gui_smoke, M11)
#   make build    release build only
#   make info     ps2emu info over roms/ -> runs/recon/, refresh roms/MANIFEST.md
#   make run ID=<serial> [FRAMES=1800] [RUNFLAGS=...]
#                 one COMPAT row's ROM with its tests/regress/<id>/input.txt, --jit
#                 --gs-threads 6 (RUNFLAGS=--plain for the interpreter) -> runs/run/<id>/
#   make run1     target #1 (Disgaea) for 600 frames, frames every 60 to runs/run1/frames
#   make run2     Fantavision (B1) for 600 frames, frames every 60 to runs/run2/frames
#   make regress  replay tests/regress/* (one process per game, in parallel) and diff frame hashes
#   make sweep    boot every ROM headless for 1800 frames -> runs/sweep/SUMMARY.md, COMPAT.md
#   make ledger   recompute the determinism ledger hashes (M7: must stay identical)
#   make quick    the per-commit gate (DECISIONS #111): check, then the ledger rows and
#                 regress games of at most QUICK_FRAMES frames under --jit; the full
#                 ledger and regress run at every stage close and before a tag
#   make bench    Disgaea 3D-scene / boot speed benchmark (M7)
#   make mips     rebuild tests/mips/bin/* in the ps2dev container
#   make image    (re)build the ps2emu-build docker image
#   make win      Windows ps2emu.exe (mingw-w64 + SDL3 window) in the `win`
#                 container -> runs/win/ (exe + SDL3.dll + libwinpthread-1.dll)
#   make gui      the Linux window (SDL3, static; `gui` preset) -> build/gui/ps2emu (M11)

.PHONY: all configure build check test info run run1 run2 regress sweep ledger bench mips image clean shell win gui quick ledger-quick regress-quick

ifeq ($(PS2EMU_IN_CONTAINER),)
# ---------------------------------------------------------------- host side
COMPOSE := docker compose
all build configure check test info run1 run2 regress sweep ledger bench clean gui quick ledger-quick regress-quick:
	$(COMPOSE) run --rm build make $@
run:
	$(COMPOSE) run --rm build make run ID="$(ID)" FRAMES="$(FRAMES)" RUNFLAGS="$(RUNFLAGS)"
mips:
	$(COMPOSE) run --rm ps2dev make -C tests/mips
image:
	$(COMPOSE) build build
shell:
	$(COMPOSE) run --rm build bash
win:
	$(COMPOSE) run --rm win make win
else
# ----------------------------------------------------------- container side
BUILD_DIR ?= build
REL := $(BUILD_DIR)/release
CHK := $(BUILD_DIR)/check
PS2EMU := $(REL)/ps2emu
TARGET1 := $(shell cat tests/regress/TARGET1 2>/dev/null)
TARGET2 := $(shell cat tests/regress/TARGET2 2>/dev/null)

all: build

configure: $(REL)/build.ninja $(CHK)/build.ninja
$(REL)/build.ninja: CMakeLists.txt CMakePresets.json
	cmake --preset release -B $(REL)
$(CHK)/build.ninja: CMakeLists.txt CMakePresets.json
	cmake --preset check -B $(CHK)

build: $(REL)/build.ninja
	ninja -C $(REL)

check: configure
	ninja -C $(CHK)
	ninja -C $(REL)
	mkdir -p runs
	ASAN_OPTIONS=detect_leaks=1 UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1 \
	  ctest --test-dir $(CHK) --output-on-failure -LE needs_hle 2>&1 | tee runs/check.log
	@grep -q "100% tests passed" runs/check.log

test: check

info: build
	mkdir -p runs/recon
	$(PS2EMU) info --rank --json runs/recon --manifest roms/MANIFEST.md $(wildcard roms/*.chd roms/*.iso)

# Phase 2: any COMPAT row by serial (tools/sweep/run_id.py).
FRAMES ?= 1800
run: build
	@test -n "$(ID)" || (echo "usage: make run ID=<serial> [FRAMES=N] [RUNFLAGS=...]" && exit 1)
	python3 tools/sweep/run_id.py --ps2emu $(PS2EMU) --id $(ID) --frames $(or $(FRAMES),1800) $(RUNFLAGS)

run1: build
	@test -n "$(TARGET1)" || (echo "tests/regress/TARGET1 is empty - run make info and rank first" && exit 1)
	mkdir -p runs/run1
	-$(PS2EMU) run "roms/$(TARGET1)" --frames 600 --summary runs/run1/latest.txt --dump-frames runs/run1/frames --dump-every 60; echo "ps2emu run exit code: $$?"
	@echo "--- runs/run1/latest.txt ---"
	@cat runs/run1/latest.txt

run2: build
	@test -n "$(TARGET2)" || (echo "tests/regress/TARGET2 is empty" && exit 1)
	mkdir -p runs/run2
	-$(PS2EMU) run "roms/$(TARGET2)" --frames 600 --summary runs/run2/latest.txt --dump-frames runs/run2/frames --dump-every 60; echo "ps2emu run exit code: $$?"
	@echo "--- runs/run2/latest.txt ---"
	@cat runs/run2/latest.txt

# One process per game, REGRESS_JOBS at a time, each capped by a timeout
# (tools/sweep/regress_par.py; logs in runs/regress/).
# REGRESS_EXTRA / LEDGER_EXTRA append flags to every game / row (M12 G4,
# e.g. REGRESS_EXTRA="--gs gpu --gs-verify").
REGRESS_JOBS ?= 8
REGRESS_TIMEOUT ?= 3600
REGRESS_EXTRA ?=
regress: build
	python3 tools/sweep/regress_par.py --ps2emu $(PS2EMU) --jobs $(REGRESS_JOBS) --timeout $(REGRESS_TIMEOUT) --extra="$(REGRESS_EXTRA)"

# M7: determinism ledger (tests/determinism/ledger.txt); M9: the speed bench
# (Disgaea 3D, God of War II, Kingdom Hearts II scenes; DECISIONS #84).
LEDGER_JOBS ?= 8
LEDGER_EXTRA ?=
ledger: build
	python3 tools/bench/ledger.py --ps2emu $(PS2EMU) --jobs $(LEDGER_JOBS) --extra="$(LEDGER_EXTRA)"

# M12 G0 (DECISIONS #111): the per-commit tier. The full ledger (plain
# interpreter) and regress stay the gate at each stage close and before a tag.
QUICK_FRAMES ?= 10000
ledger-quick: build
	python3 tools/bench/ledger.py --ps2emu $(PS2EMU) --jobs $(LEDGER_JOBS) --max-frames $(QUICK_FRAMES) --extra "--jit --gs-threads 2"
regress-quick: build
	python3 tools/sweep/regress_par.py --ps2emu $(PS2EMU) --jobs $(REGRESS_JOBS) --max-frames $(QUICK_FRAMES)
quick: check ledger-quick regress-quick
bench: build
	sh tools/bench/scenes.sh $(PS2EMU)

# M6: boot every ROM headless (tools/sweep/sweep.py); runs/sweep/SUMMARY.md.
SWEEP_FRAMES ?= 1800
SWEEP_JOBS ?= 4
sweep: build
	python3 tools/sweep/sweep.py --ps2emu $(PS2EMU) --roms roms --out runs/sweep --frames $(SWEEP_FRAMES) --jobs $(SWEEP_JOBS) --dump-every 300
	python3 tools/sweep/compat.py

# M11: the Linux SDL window (the check preset builds it too, for gui_smoke).
gui:
	cmake --preset gui -B $(BUILD_DIR)/gui
	ninja -C $(BUILD_DIR)/gui ps2emu

clean:
	rm -rf $(REL) $(CHK)

# Only in the `win` container (docker/win.Dockerfile): cross-build the SDL
# frontend and stage everything the exe needs to run on the host.
WIN := $(BUILD_DIR)/win
MINGW_SYSROOT := /usr/x86_64-w64-mingw32
win:
	cmake --preset win -B $(WIN)
	ninja -C $(WIN) ps2emu
	mkdir -p runs/win
	cp $(WIN)/ps2emu.exe /opt/sdl3/bin/SDL3.dll runs/win/
	rm -f runs/win/SDL2.dll
	cp "$$(x86_64-w64-mingw32-g++-posix -print-file-name=libwinpthread-1.dll)" runs/win/ 2>/dev/null || \
	  cp $(MINGW_SYSROOT)/lib/libwinpthread-1.dll runs/win/
	x86_64-w64-mingw32-objdump -p runs/win/ps2emu.exe | grep "DLL Name"
endif
