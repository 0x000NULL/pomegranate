# Golden images

Frames captured by the CRTC from our own GS test programs
(`tests/mips/ee/gs_*.c`, M5 `vu1_cube.c` / `vif_paths.c`, built by `make mips`). `tests/unit/gs_golden_test.cpp`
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
| ee_vu1_cube | 0f5b9b02 | (M5, all geometry from VU1 over PATH1.) Dark grey (48,48,56) background; a solid Gouraud cube, side 100, a little left of centre. The matrix puts corner (+x,-y,-z) nearest to the eye (W = z' + 300, z' = -0.574x + 0.346y + 0.742z), so that red corner (255,40,60) sits in the middle of the silhouette and the three faces around it are visible: -z (dark / red / yellow / green corners, the green corner at the top left of the silhouette), -y (dark / red / magenta / blue, the blue corner at the bottom) and +x (red / yellow / white / magenta, magenta at the right). Colours blend smoothly across each face; the hidden faces lose the Z test (PSMZ24, GEQUAL on Q * 2^30). The two batches (double-buffered with BASE/OFFSET, MSCAL then MSCNT) join without a seam. |
| ee_vif_paths | 6c5e53aa | (M5.) Black background with a one-pixel white rectangle just inside the edges (PATH3 line strip, drawn last). Top row: red (16,16)-(80,80) from VIF1 DIRECTHL, green (96,16)-(160,80) and yellow (176,16)-(240,80) from two back-to-back VU1 XGKICKs. Bottom row: the 64x64 texture uploaded over PATH3 while the VIF was busy, drawn 1:1 after FLUSHA - red rising left to right, green rising top to bottom, blue 128: violet-blue top left, pink top right, green-cyan bottom left, pale yellow (252,252,128) bottom right, fully uploaded; and a blue square (96,104)-(160,168) drawn over PATH2 while MSKPATH3 was set. |
| ee_ipu_idec | e7247dcf | (M6, the picture comes out of the IPU.) Dark (24,24,32) background; a 64x64 picture decoded by IDEC from an MPEG-2 intra stream (tools/ipu/mkstream.py) and uploaded through fromIPU DMA, shown at 1:1 (left) and 2x (right): red top-left, green top-right, blue bottom-left and yellow bottom-right quadrants, a white disc in the centre and a black diagonal bar from the disc to the bottom-right corner; clean edges, no block artefacts. |
