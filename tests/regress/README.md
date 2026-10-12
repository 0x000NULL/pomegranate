# Regression replays

One directory per replay: `input.txt` (per-frame pad state) and `checkpoints.json` (frame -> CRC32 of the output image). `TARGET1` holds the file name of target #1 under `roms/`. The directory name is the game id, optionally with a suffix (`SLUS-20666-T3`); `tools/sweep/compat.py` reads the `"tier"` tags of every `<id>*` directory.

`checkpoints.json` keys (the full grammar is in `src/frontend/cli/cmd_regress.cpp`):

- `"image"`: the disc image under `roms/`. A missing image fails `regress`, as does a selection with no games (DECISIONS #142).
- `"mc1"` / `"mc2"` (optional): a memory card in slot 1 / 2, `"fresh"` (a formatted card) or an image path relative to the directory. The card lives in memory only; nothing is written back.
- `"reboot": [frame, ...]` (optional): at that vblank the console is power-cycled: a new machine boots the disc from SYSTEM.CNF with each slot's card as the old machine left it, and nothing else. Frame numbers stay global (the input script and checkpoints continue counting from the first boot). This is how a save made through a game's own menus is proven to load back, with no card image committed.
- `"checkpoints"`: `{ "frame": N, "crc": "8 hex digits" | "?", "tier": "T1"|"T2"|"T3" (optional), "note": "..." }`. `"?"` prints the actual CRC to record it. Only tag a tier after looking at the PNG. Notes must not contain double quotes.

Running: `make regress` replays every directory with `--jit --gs-threads 6` (PHASE2 §1; the ledger and a plain replay prove the CRCs match the interpreter). Useful options for one replay (`--only ID`): `--wav F` (the session's audio, across reboots), `--dump-frames DIR [--dump-every N]` (PNGs of every checkpoint frame, and every N-th frame), `--card-out F` (slot 1's final card, for `ps2emu mc ls|check`).

Writing or extending a script: append events only after the last checkpoint, so every existing CRC stays put. Iterate with `ps2emu run <image> --input F --mc1 card --jit --gs-threads 6 --frames N --save-state S --dump-frames D --dump-every 30`, then continue with `--load-state S` (a loaded state keeps the global frame index, so script frames stay absolute; copy the card file next to each state, because `--mc1` writes live). Look at the PNGs to choose each input. For the final CRCs put `"?"` in the new checkpoints, replay from boot with `regress --only ID --jit --gs-threads 6`, fill them in, and confirm with a plain replay. A dir whose existing checkpoints show a game's no-card prompt (Viewtiful Joe, the Ratchet games) stays without `"mc1"`, since adding a card changes those frames. A game that stops on an emulation bug keeps the checkpoints it earned untagged, and the stop goes into BLOCKERS B3 (DECISIONS #98).

`SLUS-20666` is the no-card anchor (T1). `SLUS-20666-T3` is Disgaea from a fresh card to T2 and T3 (about 36,000 frames of castle walking, NPC talk and two tutorial battles), a save through the triangle menu at frame ~39,100, a reboot at 48,800 and a load through Continue. It runs about 52,000 frames (roughly 25 minutes with `--jit --gs-threads 6`).
