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
