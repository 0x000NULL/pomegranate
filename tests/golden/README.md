# Golden images

Frames captured by the CRTC from our own GS test programs
(`tests/mips/ee/gs_*.c`, built by `make mips`). `tests/unit/gs_golden_test.cpp`
("EE elf: GS golden") runs every program listed in `ENABLED`, requires exit 0,
the exact `.expected` text and no unimplemented counter, and compares the
CRC-32 of the captured RGBA frame with `<stem>.crc`. On a mismatch it writes
`runs/golden/<stem>.png`.

These are regression locks, not hardware truth: no hardware captures exist.
Each PNG below was opened and checked against the program's own
description before its CRC was committed (M4, 2026-09-23). Pixel-level
rules are pinned separately by the rasterizer unit tests
(`tests/unit/gs_raster_test.cpp`, hand-computed values).

All frames are 256x224 (PSMCT32 at FBP 0, FBW 4, circuit 2, MAGH 9) except
where noted.

| stem | crc | what the PNG shows |
|---|---|---|
| ee_gs_clear | 9267bfdd | Dark-blue background; red, green, blue and white rectangles in the four quadrants separated by 16-pixel gaps; a yellow band at y 150..169 that stops at x 64 and x 191 (SCISSOR), covering the right of the blue and the left of the white rectangle; a 16x16 magenta square at (100,10) inside the red one (drawn at 1100,1010 with XYOFFSET 1000,1000). |
| ee_gs_tri | 5ef661e9 | Black background. Top left: a Gouraud triangle red (top-left corner), green (top-right), blue (bottom). Top right: a flat strip split along its diagonal, orange upper-left triangle, purple lower-right (each takes its last vertex's colour). Below it: a Gouraud fan with a white centre fading to red, green and blue. Bottom left: a white triangle outline (line strip) crossed by a red-to-blue Gouraud line. Bottom right: a 10x10 grid of points shading from blue-ish to cyan/magenta. |
| ee_gs_tex | 9492697a | Black background, seven textured squares (DECAL unless noted): the 8x8 CT32 texture magnified 8x (checker of dark/light blue over a red-right / green-down gradient); the same repeated 4x4 (UV 0..32, REPEAT); UV 0..16 with CLAMP - the texture at 4x in the top-left quarter and its last row/column stretched, the bottom-right filled with texel (7,7)'s yellowish colour; the STQ sprite identical to the first; the bilinear version, smooth with no hard texel edges; the 4x4 CT16 texture as 16 blue-to-lavender blocks; a MODULATE strip (vertex colour 128,64,255) where blue saturates and the checker nearly disappears. |
| ee_gs_clut | 96c00e44 | Black background. Left: the T8 texture through a 256-entry CSM1 CT32 palette at 8x - horizontal bands (16 indices per texture row) going from green at the top to magenta at the bottom, with a slight left-to-right change inside each band. Right: the T4 texture through a 16-entry CT16 palette at 8x - diagonal stripes of the 16 palette colours. |
| ee_gs_blend | 8b1868e6 | Four vertical bands black, red, green, white. Row y 16..60: 50% blue tint - navy, purple, teal, light blue. Row y 70..110: yellow x 0.25 added - olive, orange-red, yellow-green, white (clamped). Row y 120..150: alpha test GEQUAL 0x40 - the left half (alpha 0x20 magenta) is rejected so black/red show, the right half (alpha 0x60) is cyan. Row y 160..210: depth GEQUAL on PSMZ24 - red (z 1000) at x 16..120, green (z 500) only right of the red up to x 180, blue (z 2000) at x 100..140 on top of both. The FBMSK sprite (x 200..250) sits on the white band and is invisible (only G/A may change, and G is already 255); FBMSK is covered by the unit tests. |
| ee_gs_fmt | 014678ca | PSMCT16 frame buffer shown through the CRTC: grey (96,96,96) background; red (200,40,40), green (40,200,40) and blue (40,40,200) squares along the top - red and green drawn from a REGLIST packet; below, the local->local copy of (0,0)-(128,96) placed at (64,112): the red square and the left half of the green one reappear shifted by (+64,+112). |
