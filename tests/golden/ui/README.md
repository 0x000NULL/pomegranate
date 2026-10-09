# GUI screen goldens (M11)

`tests/unit/ui_test.cpp` ("ui screens: every sample screen matches its
golden") renders every screen in `src/ui/samples.cpp` with its sample models
at 1280x800 (and 960x640 for the fluid screens) and compares it with
`<screen>[_960].png` here: at most a thousandth of the pixels may differ by
more than 2 in any channel (edge rounding between compilers). On a mismatch
or a missing golden the render goes to `runs/golden/ui/<name>.png`.

A golden is committed only after the render has been compared with its
mockup in `docs/gui/mockups/` (`ps2emu ui-render <screen> --out F.png`;
`--crop X,Y,W,H --zoom K` for a close look at edges).

| golden | compared with | notes |
|---|---|---|
| system.png | 00-system.png | 2026-10-01: same layout, palettes, type roles and components; Archivo's static ExtraCondensed (width 62) is a touch narrower than the mockup's width 66 |
| library.png | 01-library.png | 2026-10-01: shelf (two rows of 15), open case with the disc and cover, details, buttons, foot; sample pictures are generated gradients, spine colours the fallback palette |
| library_960.png | 01-library.png | the minimum window: the case's contents shrink as one drawing, details still fit above the foot |
| library_pad.png | 01-library.png | Find "kingdom", pad device: the foot shows pad buttons and no key labels on the buttons |
| library_empty.png | (not mocked) | SCREENS.md "empty library": an outlined shelf, the folder named, where to point it |
| paused.png | 02-paused.png | 2026-10-01: dimmed frame, the three panels in picture units (tokens component.panel), Save mode on slot 3, the bar with Overwrite / Back |
| paused_960.png | 02-paused.png | the minimum window: the panels follow the smaller picture |
| paused_menu.png | 02-paused.png | menu mode, pad device |
| paused_quit.png | (not mocked) | SCREENS.md: Quit asks first, in a taller bar |
| paused_load.png | (not mocked) | SCREENS.md 03: loading a slot older than the inserted card asks first |
| paused_stopped.png | (not mocked) | SCREENS.md: a stopped game, only Load / Reset / Quit, the reason in the bar |
| states.png | 03-save-states.png | 2026-10-01: two tilted strips, grease-pencil ring, loupe at 1:1 picture units, details and actions |
| states_960.png | 03-save-states.png | the minimum window: strips and the details column shrink as drawings |
| states_delete.png | (not mocked) | Delete asks first (Del again or Enter), red text, no red button |
| settings.png | 04-settings.png | 2026-10-01: three groups with tick rows, the controller drawing with its keycaps at the drawing's own positions, file rows, foot; Shape row marked; M12 G6: the Renderer row under Processor and the card named in the speed note (the form's minimum body is 1200 x 650) |
| settings_960.png | 04-settings.png | the minimum window: the form shrinks as one drawing |
| settings_rebind.png | 04-settings.png | rebinding Circle: its keycap and the sentence in spot |
| settings_edit.png | (not mocked) | typing a games folder (no file dialog: SDL2 had none, SDL3's is not used yet), with a game running: the speed note says changes start with the next game; no graphics card found |
| cards.png | 05-memory-cards.png | 2026-10-01: both cards with free-space bars, the selected card's saves (chip, icon.sys title lines, folder, size, changed), Copy / Delete |
| cards_960.png | 05-memory-cards.png | the minimum window: the folder column drops out |
| cards_running.png | 05-memory-cards.png | a game running: read-only head, no Copy / Delete / New card, a Check result |
| cards_delete.png | (not mocked) | Delete names the save and asks first |
| bench.png | D-bench.png | 2026-10-01: picture hole (the window draws the live texture there), 96 frame-time bars with the 16.7 ms line, phases with bars, GS front and workers, hot spots, counters, state hash and summary buttons |
| bench_960.png | D-bench.png | the minimum window: the developer view shrinks as one drawing |
