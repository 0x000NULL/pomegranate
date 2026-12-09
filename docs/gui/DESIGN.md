# GUI design language: paper, ink, one red

The reference renders are `mockups/*.png` (1280×800). Exact values are in `tokens.json`; this file
explains the rules behind them. When a mockup and this file disagree, this file wins. When either
disagrees with how the emulator actually behaves, the emulator wins: change the design, not the
behaviour, and record it (DECISIONS.md if it is a decision, the commit message otherwise).

This is the same system as the GBA emulator's GUI (same palettes, type and components), adapted
to a console whose picture is not pixel art and whose games come on discs and save to memory cards.

## The idea

The interface is the printed matter that came with a game in 2004: the case, the disc, the
manual, the memory card. It never competes with the game. **Colour belongs to the games.**

## Rules

1. **Chrome uses paper, ink and the spot red only.** All other colour comes from a game: its frames
   (state thumbnails, covers) and the spine colour taken from its picture.
2. **Red points.** It marks the section number in the header, the current selection and callout
   marks. It is never a background fill, never decoration, never used for a second thing on a
   screen where it already marks the selection. Destructive actions use red text, not red buttons.
3. **Every action shows its button.** A keycap for the keyboard, a pad button (✕ ○ □ △, L1, START…)
   for the controller: the foot of every screen shows whichever device was used last and switches
   when the other one is touched. Keys with no pad binding (F10 Bench, F12 screenshot) always show
   as keycaps. Icons never appear without a word or a button beside them.
4. **The picture keeps its shape.** 4:3 by default, 16:9 or Stretch by choice; letterboxed in
   Night, never cropped. *Smooth* (linear) by default; *Sharp* is nearest-neighbour, and *Whole
   multiples* sizes the picture to an integer multiple of the frame. PS2 frames come in several
   sizes (640×448, 512×448, field-doubled modes…); layouts never assume one.
5. **Around a running game the paper goes dark** (Night), so the picture is the brightest thing on
   screen. Menus away from a game use Paper.
6. **One resolution, sharp everywhere.** Everything is drawn at window resolution. Panels over a
   paused game are laid out in *picture units* (the picture rect is 640×480 units), so they keep
   their place and proportion at any window size, but their text and lines are rendered at the
   resulting pixel size, never upscaled.
7. **The emulator is never touched by the interface.** Overlays sit on a dimmed *copy* of the
   last frame; the core's `gs::Frame` is never modified; while a menu is open the emulation does
   not run. Nothing here may change a state hash, the ledger or a regress CRC.

## Palettes

| Palette | Used for | bg | bg2 | fg | fg2 | line | spot |
|---|---|---|---|---|---|---|---|
| Paper | Library, Save states, Settings, Memory cards | `#F4EFE3` | `#E7E0CF` | `#1A1A1A` | `#5A5448` | `#D6CDB9` | `#C8322A` |
| Night | Letterbox, Paused, Bench | `#141414` | `#1D1C1A` | `#EDE6D6` | `#9C958A` | `#2F2C27` | `#E5483C` |

Panel palette (over a paused game; the GBA package's pixel palette, here drawn sharp): cream
`#F0E8D8`, shade `#B8B0A0`, ink `#181818`, red `#D03828`, dim `#686058`, empty `#D8D0C0`.

Contrast: fg2 on bg is at least 4.5:1 in both Paper and Night; spot on bg is at least 4.5:1 and may
carry text. Never put fg2 on bg2 for body text. Spine text (`#F6F1E6`) on a spine colour is at
least 4.5:1 (the colour is darkened until it is).

## Type

| Role | Face | Use |
|---|---|---|
| Display | Archivo, condensed (wdth ≈ 66) Black, UPPERCASE, line height 0.9 | screen titles, game titles, slot names, spine titles, panel items |
| Interface | Archivo SemiBold/Bold 13–15 | buttons, options, list rows |
| Label | Archivo Bold 10.5, UPPERCASE, tracking 1.8, fg2 | field labels, section captions, header context |
| Reading | Source Serif 4, 13.5–15.5 | descriptions, help, notes: anything that reads as a sentence |
| Data | IBM Plex Mono 10.5–12.5 | serials, frame numbers, times, sizes, file names, keycaps, PCs |

All three faces are SIL Open Font License: ship the files with the app with their `OFL.txt`. If the
chosen GUI library cannot select a variable-font axis, use the static instances (`Archivo
ExtraCondensed Black` for Display). Pad glyphs (✕ ○ □ △) are drawn as strokes, not taken from a
font, so they look the same everywhere.

Numbers people compare (frames, times, sizes) are always mono. Group frame numbers in threes with a
space: `027 400`. Sizes in KB use a comma: `5,312 KB`.

## Frame of every screen

- **Head** (56 px, 40 px side margins, 1.5 px rule in fg underneath): section number in spot
  (Display 30), title (Display 22), optional context in Label style, flexible space, then
  right-aligned context (Data or Label). Section numbers: `01` Library, `02` Paused, `03` Save
  states, `04` Settings, `05` Memory cards, `D` Bench.
- **Foot** (44 px, 1 px rule in line above): buttons + verb for every action that works on this
  screen, left to right in order of importance; *Back*/*Quit* sits alone at the right.
- Body between them. Design size 1280×800; minimum 960×640; layouts are fluid in width, not
  scaled. Paused is the exception: its panels scale with the picture rect (rule 6).

## Components

- **Keycap**: 22 px high, min 22 wide, 1.5 px fg border with a 3 px bottom border, radius 3, Data
  11 px semibold. Hover/active: border and text in spot. A keycap is also a rebind target in
  Settings.
- **Pad button**: 22 px circle, 1.5 px fg border, the glyph stroked at 1.7 px in fg. Shoulder and
  START/SELECT: a 20 px pill with Data text. Never the console's coloured glyphs (rule 1).
- **Tick box**: 14 px square, 1.5 px fg border; checked = fg fill with a 2 px bg inset. Used for
  single and multiple choice alike (the printed-form look); a group sits in one row.
- **Buttons**: primary = fg fill, bg text, 44 px high, no radius, its key in Data at 65 % opacity
  (`Load F7`). Secondary = 1.5 px fg outline. Destructive = spot text, underlined, no box.
- **Spine** (Library): a DVD case seen from the side on a shelf, 30×276 px, 2 px black edges, a
  26 px black band at the top with the image format (`CHD`, `ISO`, `BIN`), the title running top
  to bottom in Display 12.5, the serial at the foot in Data 8. Spine colour per `tokens.json
  color.spineRule`. 15 per row on a 7 px ink plank. The selected spine lifts 14 px and a red
  triangle sits under the plank below it. Hover lifts 6 px in 120 ms.
- **Open case** (Library, selected game): a dark shell (`#19191B`, radius 10) holding the disc and
  the cover. The disc is a silver circle with the cover image as its label, a clear hub and the
  title in Display; the cover is 200×272 with a black band (serial · region), the image, and the
  title over the spine colour. These are generated from what the app has; they are not box art.
- **Film strip** (Save states): `#161616` strip, sprocket bands of 18 px top and bottom, five 4:3
  frames of 152×114 with a 12 px gap, edge print in Data 10.5 `#CFC6B4`:
  `▸ 3   FR 027 400   12:43`. Two strips (slots 0–4, 5–9), tilted −0.4° / +0.3°. Empty frames
  read `EMPTY`, and the first one also `F5 saves here`.
- **Grease-pencil ring**: a hand-drawn open ellipse (3.5 px, spot) around the selected frame
  (`drawings/pencil-ring.svg`). The only selection mark on that screen.
- **Loupe**: 250 px circle, 11 px dark ring, showing the selected slot's full-size frame centred on
  the pointer when it hovers a frame, else on the frame centre.
- **Memory card** (05): `drawings/memory-card.svg` with the slot number and `8 MB` drawn on its
  label; beside it the card name, file, a 6 px free-space bar (fg on line) and `7 saves · 5,312 KB
  free`.
- **Panel** (over a paused game): cream fill; 2 px ink, 3 px cream, 2 px shade border (the GBA
  pixel window at a larger scale). Menu items in Display 20 units on a 34.5-unit pitch; the cursor
  is a red triangle; the selected item's text is red. Slot thumbnails with a 1 px ink outline, a
  2.25-unit red outline when selected.
- **Dimming behind panels**: multiply R, G and B of a copy of the last frame by 7/16 (the GBA
  overlay's EVY 9, so both emulators dim alike).

## Copy

- Plain words a player would use: "Fast (recompiler)", not "EE JIT"; "System program", not "BIOS
  HLE"; "Drawing threads", not "GS raster workers". Bench is the exception: it uses the code's own
  names (`ee`, `gs_wait`, `serial_draw`) because it is for comparing with `bench --phases`.
- Sentence case for descriptions, UPPERCASE only where the style says so.
- Play times `m:ss` or `h:mm:ss`; dates `today 21:40`, `yesterday 21:40`, else `Sep 28 21:04`.
- No exclamation marks, no emoji. Never promise compatibility the COMPAT table does not show.

## Text that does not fit

- Spine title: one line at Display 12.5; if too long, 11.5; then ellipsis. Titles from the
  library table use ` · ` where the file name had ` - ` (`Disgaea · Hour of Darkness`).
- Cover title: up to 3 lines at Display 24, then 20, then ellipsis.
- Library title (under the case): one line at Display 38, then 32, then 28, then ellipsis.
- Memory card save titles: line 1 Display 17, line 2 Interface 12.5; each one line with ellipsis.
  Folder names: Data 11, ellipsis in the middle.
- Head context and file names: ellipsis in the middle, never wrap.
- Panels: one line per item; a slot's time never wraps (the thumbnail width is the limit).
