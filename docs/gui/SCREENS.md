# Screens

One section per mockup. For every value on screen: where it comes from, marked **exists** (code in
the repo today, named) or **new** (to be written). Mockup values marked *sample* are filler: never
hard-code them. Keys are the defaults; all are rebindable except Esc. Pad bindings follow the
console's North-American convention (✕ confirm, ○ back), which `pad_map.cpp` already uses.

Built in M11 (2026-10-01; DECISIONS #94, #95; code in `src/ui/screens/` and
`src/frontend/sdl/app.cpp`). The G0 questions below were settled: a dropped image plays where
it is, not copied; Guide or SELECT+START held 1 s opens Paused; one `<card>.bak` is kept before
every state load. Where the build differs from this page: paths are typed in Settings (SDL2 had no
folder dialog; SDL3's is not used yet) or dropped on the window; Check card is F5 and New card F9 on 05; Bench shows no hot
spots (`bench --pc-sample` does, on Linux); SELECT is Delete on a pad in the menus.

Flow: `ps2emu` (no arguments) → **01 Library** → play → Esc / Guide → **02 Paused** → **03 Save
states**, **04 Settings**, **05 Memory cards**; F10 in game → **D Bench**.

---

## 01 Library (`mockups/01-library.png`, Paper)

A shelf of disc-case spines (left) and the selected game's open case and details (right).

| On screen | Source |
|---|---|
| Games found | **new** scan of the games folder (default `roms/` beside the exe; Settings) for `.iso`, `.chd`, `.bin`+`.cue`. Opening a file: **exists** `disc::open_image`. Index cached (path, size, mtime → serial, title, media, size) in the cache folder; a changed size/mtime re-reads that file only. |
| Serial `SLUS-21005`, `NTSC-U` | **exists** `cli::boot_from_image` → `Boot::boot_id`, `Boot::vmode`. Region text from the serial prefix (SLUS/SCUS → NTSC-U, SLES/SCES → PAL, SLPS/SLPM/SCPS → NTSC-J): UI text only, never fed to the core (the no-per-game rule is about `src/` behaviour; still, keep this in the frontend). |
| Title | **new** a table generated at build time from `COMPAT.md` (serial → title), else the file stem with region tags moved out (`Disgaea - Hour of Darkness (USA).iso` → `Disgaea · Hour of Darkness`, NTSC-U). A user rename (stored in the index) wins over both. |
| `DVD · CHD · 2.9 GB` | media: **exists** in the recon code (`ReconReport::media`); format from the extension; size from the file. |
| Spine colour | **new** mean colour of the cover image, darkened per `tokens.json color.spineRule`; fallback palette by serial hash. |
| Cover image (disc label, cover) | **new** newest slot's full-frame PNG; else a capture taken the first time the game is quit after ≥ 1,800 frames (`Machine::last_frame()` → PNG in the cache folder); else a typographic cover (spine colour + title). Never downloaded, never box art. The capture is `cache/covers/<serial>.png` (the file stem when there is no serial); the Fruit Basket launcher v1.1.0+ reads it and the slot PNGs, so those names are fixed (DECISIONS #105, #106). The launcher fills `{code}` as `SLUS-20666` only when the serial is in the image's file name; otherwise only the stem cover matches. |
| Last state `Slot 3 · FR 027 400 · 12:43 · today 21:40` | **new** slot metadata (03). |
| Memory card `2 saves on card 1 · 1,184 KB` | **new** read the default cards' root directories (**exists** `mc::CardFs::list`), count entries whose name contains the serial (`BASLUS-21005…`); sum sizes. Mark the matching rule `TODO(verify)` and test it on the user's cards. |
| Tested `Reaches gameplay. Longer play not yet tested.` | **new** the same generated table, from COMPAT's *tier reached*: T0 "Does not reach its title screen yet." · T1 "Reaches the title screen." · T2 "Reaches gameplay. Longer play not yet tested." · T3 "Played for ten minutes, with a save and a load." · not listed: "Not tested yet." |

Keys: arrows choose (left/right along a row, up/down between rows) · Enter or ✕ Play · F7 resume
the newest slot · Tab Memory cards · F2 Settings · typing focuses Find (title or serial) · Esc
Quit. Dropping an image file on the window adds it (copy? link? ask in G0; default: play it without
copying).

Not mocked: **empty library** (no folder or no games): the shelf is an empty outline with "No games
in roms/" in Reading and a *Choose folder* primary button. **Unreadable image**: its spine is
plain paper with the file name and `CAN'T READ` in the band; Enter shows the `open_image` error.
**More than 30 games**: the shelf scrolls by row; Find filters it. **PAL disc**: playable as
today (the frontend already picks the region from VMODE); no special treatment.

---

## 02 Paused (`mockups/02-paused.png`, Night)

The last frame, dimmed, with three panels laid out in picture units (picture rect = 640×480 units;
rects in `tokens.json component.panel`).

| On screen | Source |
|---|---|
| Picture | **exists** `Machine::last_frame()`; **new** dimmed copy (×7/16), shape/size per Settings. |
| Head `FR 027 400 · 12:43 · 59.94 fps · 100 %` | **exists** `Machine::frames()`; play time = frames ÷ field rate (59.94 NTSC, 50 PAL); fps and % as the title bar computes them today (`play.cpp`). |
| Menu: Resume, Save state, Load state, Memory cards, Settings, Reset, Quit | Reset: **new** for the window; reuse the boot sequence (`boot_from_image` + `attach_disc` + `load_elf`, as `regress` does for its `reboot` frames). Confirm first. |
| Slot grid 0–9 with time | **new** slots (03). |
| Bar `Slot 3 · 12:43 · saved today 21:40 · ✕ Overwrite ○ Back` | slot metadata. |

While Paused the emulation does not run (`Machine::run` is not called), audio is paused and its
queue cleared, and `LiveInput` is not fed, so `--record-input` scripts stay valid. Opening:
Esc, or the controller's Guide button (`SDL_CONTROLLER_BUTTON_GUIDE`; confirm in G0: some pads lack
one; alternative: hold SELECT+START for one second). Keys: ✕/Enter select · ○/Esc back · L1/R1 or
←/→ change slot · START/Esc on the root menu resume · F10 Bench.

Not mocked: Load state picks a slot the same way, with *Load* in the bar and the card warning from
03. Quit asks "Quit Kingdom Hearts II? Unsaved progress since the last save is lost." with ✕ Quit
/ ○ Back. A game that stopped (`StopReason` other than BudgetFrames) opens Paused with the reason
in the bar (`Stopped: Fatal`) and only Load state / Reset / Quit enabled. Quit ends the game and
shows the Library; with `--exit-on-quit` it ends the process instead, exit code 0, or 3 after a
fatal stop (DECISIONS #102, for launchers driven by a controller).

---

## 03 Save states (`mockups/03-save-states.png`, Paper)

| On screen | Source |
|---|---|
| Slots 0–9 (M11 says slots 0–9) | **new** `<states dir>/<image stem>.s<N>.state`. The body is **exists** `Machine::save_state()` unchanged, so `ps2emu run --load-state` reads it. Sidecars: `.s<N>.png` (full last frame, **exists** `gs::encode_png`) and `.s<N>.toml` (frame, play time, saved-at, app version, `StateHeader::kFormatVersion`, inserted cards). |
| States dir | `<data dir>/states/`: the data dir is the exe's folder, or `--data DIR` (DECISIONS #101), which also holds `ps2emu.toml`, `cards/`, `cache/` and screenshots. `play <image> --slot N` loads slot N before the first frame; an empty or unloadable slot is one stderr line and a fresh boot. Without `--slot` nothing is loaded on start, which the launcher's Start fresh relies on (DECISIONS #106). |
| Legacy `<stem>.state` | copied (not moved) to slot 0 the first time, only if slot 0 is empty. |
| Thumbnails 152×114 / panel 63×47 units | **new** area-average of the PNG to 160×120, scaled. |
| Loupe | the full-size PNG. |
| `card 1 inside` | metadata; also readable from the state (**exists** MCRD v2 section when a card is present). |

**Loading a state rewrites the memory card files.** A state holds each inserted card's whole image,
and loading it writes that image back to the card file (`MemCard::serialize`, "keep the host file
identical"). Saves the game made after that state are gone. So *Load* confirms when the card file
is newer than the state: "Loading slot 3 also puts memory card 1 back as it was at 21:40. Game
saves made after that will be lost." ✕ Load / ○ Back. Proposal for G0: keep one backup copy
(`Memory card 1.ps2.bak`) before every load. Ask; do not decide alone.

Keys: ←/→ choose · F7/Enter Load · F5 Save over (or into an empty slot) · Del Delete (confirms) ·
Esc Back. Delete is red text, never a red button.

---

## 04 Settings (`mockups/04-settings.png`, Paper)

All values live in `ps2emu.toml` (M11 names it) in the data dir (the exe's folder, or `--data DIR`).
Every setting applies at once and is saved at once (atomic write: temp file + rename).

| Setting | Values (default first) | Wiring |
|---|---|---|
| Picture · Size | Fill the window · Whole multiples | **new** layout maths (pure functions, tested). |
| Picture · Shape | 4:3 · 16:9 · Stretch | **exists** `aspect_rect` (4:3 only) → generalise. 16:9 is for games with their own widescreen option. |
| Picture · Edges | Smooth · Sharp | today `SDL_HINT_RENDER_SCALE_QUALITY` = linear. |
| Picture · Window | Full screen off/on (Alt+Enter) | **new**. `--fullscreen` turns it on for one run without saving it; toggling it during that run is saved (DECISIONS #102). |
| Picture · Pacing | Wait for the display (vsync) off/on | Off = today's audio-clocked pacing. On must not change emulation, only when frames are shown. |
| Speed · Processor | Fast (recompiler) on/off | **exists** `MachineConfig::jit` and `vu_jit` (`--no-jit`, `--no-vu-jit`). Takes effect at the next boot or state load; say so. |
| Speed · Renderer | Automatic · Graphics card · Software | M12 G6 (DECISIONS #138): `MachineConfig::gs` (`[speed] renderer = "auto"\|"gpu"\|"software"`). Automatic draws on the graphics card when one is found that is a real GPU and draws on it (shaderInt64), else in software; Graphics card whenever a Vulkan device opens. No device: the game draws in software and a toast says so. A device lost mid-game (`GpuGs::lost()`, DECISIONS #146) ends the game back to the Library with a notice. The speed note names the card found. `play --gs gpu\|soft` overrides it for one run, never saved. Same note as Processor. |
| Speed · Drawing | auto (half the logical CPUs, at most 6) · 0–64 | **exists** `MachineConfig::gs_threads` (the software renderer's threads). Same note. |
| Sound · Volume | 0–100 %, default 100 (the mockup's 80 % is sample) | **new** gain on the s16 stereo samples after the WAV tee (a `--wav` capture stays unscaled), saturating. |
| Sound · Delay | 40 · **80** · 120 ms | **exists** `kAudioHighWaterMs` (100 today); M11's target is ≤ 80 ms. |
| Controller | the keyboard map | **exists** `pad_map.cpp` (hard-coded) → **new** data, rebindable; conflicts swap. SDL_GameControllerDB (M11) for pads. |
| Memory card 1 / 2 | file, Change | **new** defaults `Memory card 1.ps2`, `Memory card 2.ps2` in the cards folder, created formatted if missing (**exists** `cli::attach_card` does that). Both slots on one file are refused: at game start card 2 is left empty with a toast, and the Cards screen will not copy a save onto the same file (DECISIONS #142). |
| Games folder | `roms/` | Library scan root. |
| System program | text only | The core is BIOS-less; LLE BIOS is an M12 option. Do not offer a BIOS picker before then. |

The help sentence under *Speed* ("Games play exactly the same either way") is true because the
ledger proves interpreter, JIT, GS threads and the graphics card bit-identical. If that ever stops
being true the sentence goes.

Keys: ↑/↓ choose a row (red triangle marks it) · ←/→ change its value · Enter on the controller
starts a rebind (the keycap turns red; the sentence under the drawing explains) · F9 restore
defaults (confirms) · Esc Back.

---

## 05 Memory cards (`mockups/05-memory-cards.png`, Paper)

| On screen | Source |
|---|---|
| Cards 1 and 2, file names | Settings. |
| `7 saves · 5,312 KB free` | **exists** `mc::CardFs` (`list`, superblock); free = unallocated clusters × 1 KB (**new** count over the FAT). |
| Rows: title lines, folder, size, changed | **exists** `CardFs::list` (name, length, modified); titles **new**: parse each save's `icon.sys` (ps2sdk documents the layout; the title is Shift-JIS with a line-break offset; map full-width ASCII to ASCII, show the rest as-is). Sizes: sum of the folder's files. |
| Row colour chip | the game's spine colour if the folder matches a library serial, else line colour. |
| Check card | **exists** `ps2emu mc check` logic (ECC over programmed pages) → move to a function the UI calls. |
| New card | **exists** `mc::format_image()` → asks for a name. |
| Copy to card 2, Delete | **new** a writer for the card file system (allocate clusters, FAT, directory entries, ECC). Frontend-side, on a card image that is not inserted in a running Machine. Round-trip tests against `CardFs` and `mc check`. |

Rules: while a game is running, both inserted cards are **read-only** here (the head says "Game
running · cards are read-only"; Copy and Delete are disabled), because the running Machine owns
the image and writes it through. Opening 05 from the Library (no game) allows changes.

Keys: ↑/↓ choose a save · Tab other card · C Copy · Del Delete (confirms; names the save) · Esc
Back. *Sample*: every folder name, title, size and date in the mockup.

---

## D Bench (`mockups/D-bench.png`, Night, developer view)

Opened with F10 in game (F12 stays screenshot). The game keeps running.

| On screen | Source |
|---|---|
| Picture | the live frame, 512×384. |
| Frame time, last 96 frames | **new** frontend timing around `Machine::run` (emulation), the GS drain if exposed, and present + pacing. Host time is read only in the frontend (the core must not read the clock). |
| Emulation thread phases | **exists** `common/phase.h` (`g_current`, `kNames`), sampled on a thread exactly as `bench --phases` does. |
| GS front thread, GS workers | **exists** `phase::g_front`, `phase::g_worker`. |
| Hot spots | **exists** `pc_sample` (Linux only today; on Windows show "not available"). |
| Counters | **exists** `common/counters` (unimplemented, STUB, IMPORT-MISSING); JIT blocks per frame if the JIT exposes a counter (**new** if not). |
| State hash | **exists** `Machine::state_hash()`; only on request (H), it costs time. |
| Dump summary | **exists** the `--summary` writer, to a file beside the states. |

Space pause · N step one frame · H state hash · F12 screenshot · F10 close. *Sample*: every number
in the mockup. Sampling must be off unless Bench is open.

---

## In game (no mockup)

Night letterbox around the picture. The title bar keeps today's `ps2emu - <serial> - frame N - %`.
Toasts (state saved, screenshot written, controller connected) are one-line panels at the
bottom-left of the picture, picture units 24/436, Display 14 units, for 2 seconds; they never
cover more than 40 % of the picture width. F5/F7/F12 keep working in game.
