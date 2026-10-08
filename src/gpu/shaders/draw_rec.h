// One GPU draw's record (M12 G3): word offsets into the u32 record the
// draw kernel reads (gpu/shaders/draw.comp) and GpuGs writes
// (gs/gpu/gpu_gs.cpp). Plain #defines so GLSL and C++ include the same file.
// 64-bit values take two words, low first. Everything is the decoded
// detail::State of gs_raster_state.h and the prim's setup from
// gs_raster.cpp's Drawer, field for field.
#ifndef PS2EMU_DRAW_REC_H
#define PS2EMU_DRAW_REC_H

// GsMemory::Swz of the frame, the Z buffer and the texture (8 words each,
// gs_mem.glsl's Swz order).
#define DR_FSW 0
#define DR_ZSW 8
#define DR_TSW 16

// State, one word each.
#define DR_FBITS 24
#define DR_FBMSK 25
#define DR_ZVALID 26
#define DR_ZMSK 27
#define DR_ZMAX 28
#define DR_ZTE 29
#define DR_ZTST 30
#define DR_ATE 31
#define DR_ATST 32
#define DR_AREF 33
#define DR_AFAIL 34
#define DR_DATE 35
#define DR_DATM 36
#define DR_BLEND 37
#define DR_BA 38
#define DR_BB 39
#define DR_BC 40
#define DR_BD 41
#define DR_BFIX 42
#define DR_PABE 43
#define DR_COLCLAMP 44
#define DR_FBA 45
#define DR_DTHE 46
#define DR_DIMX 47  // 2 words
#define DR_SCANMSK 49
#define DR_FGE 50
#define DR_FOGR 51
#define DR_FOGG 52
#define DR_FOGB 53
#define DR_TME 54
#define DR_TKIND 55  // detail::TexKind
#define DR_BILINEAR 56
#define DR_TCC 57
#define DR_TFX 58
#define DR_TA0 59
#define DR_TA1 60
#define DR_AEM 61
#define DR_NEED_OLD 62
// Wrap u / v: andm, orm, lo, hi (each fits 32 bits signed).
#define DR_WU 63
#define DR_WV 67

// The prim: type (gs prim_type), the clipped box (inclusive), flat colour,
// Z and fog (the last vertex's).
#define DR_TYPE 71
#define DR_X0 72
#define DR_Y0 73
#define DR_X1 74
#define DR_Y1 75
#define DR_R 76
#define DR_G 77
#define DR_B 78
#define DR_A 79
#define DR_Z 80
#define DR_FOG 81

// SPRITE: u = u0 + trunc((x * 16 - ax) * du / den) with den > 0 (du already
// carries den's sign), v = v0 + trunc((y * 16 - ay) * dv / dy). 2 words each.
#define DR_SP_U0 82
#define DR_SP_AX 84
#define DR_SP_DU 86
#define DR_SP_DEN 88
#define DR_SP_V0 90
#define DR_SP_AY 92
#define DR_SP_DV 94
#define DR_SP_DY 96

// TRIANGLE (Drawer::triangle): vertices in 1/16 pixels after XYOFFSET
// (x then y, 3 words each), the orientation sign, |area| (2 words), the
// top-left biases; per vertex R, G, B, A, fog and Z (3 words each); the
// texture numerators S, T, Q (2 words per vertex: aligned S/T/Q with STQ,
// U/V << 4 without), STQ, and the u / v shifts (TW + 8, TH + 8).
#define DR_TR_X 98
#define DR_TR_Y 101
#define DR_TR_SIGN 104
#define DR_TR_AREA 105
#define DR_TR_BIAS 107
#define DR_TR_STQ 110
#define DR_TR_USH 111
#define DR_TR_VSH 112
#define DR_TR_IIP 113
#define DR_TR_R 114
#define DR_TR_G 117
#define DR_TR_B 120
#define DR_TR_A 123
#define DR_TR_F 126
#define DR_TR_Z 129
#define DR_TR_S 132
#define DR_TR_T 138
#define DR_TR_Q 144

// LINE (Drawer::line, Rasterizer::LineSetup): its own fields below, and
// the triangle's per-vertex arrays (vertices 0 and 1), DR_TR_STQ, _USH,
// _VSH and _IIP. POINT: the pixel in DR_X0 / DR_Y0, u / v in DR_SP_U0 /
// DR_SP_V0, colour, Z and fog in DR_R .. DR_FOG.
#define DR_LN_XMAJOR 150
#define DR_LN_MA 151
#define DR_LN_NA 153
#define DR_LN_DMAJ 155
#define DR_LN_DMIN 157
#define DR_LN_M0 159
#define DR_LN_STEP 161
#define DR_LN_COUNT 162
#define DR_LN_DEN 163
// 1: the prim samples pages it writes; its texels and their pages' classes
// come from the snapshot (binding 6) taken before its batch. 2 (a prim
// draw_wave.comp draws, #124): its texels are read live and the classes
// from the snapshot's class block, copied just before it, with the
// first-writer table below.
#define DR_SNAP 165
// With DR_SNAP, nonzero when every covered pixel writes: one plus the word
// in bins[] of a table by page of (class << 28 | k), the first pixel to
// write the page in the CPU's order (k = 1 + its index in the box, rows
// first; 0x0FFFFFFF: none). A read at order k sees that class once the
// writer came before it, the snapshot's before.
#define DR_SNAP_TAB 166
// 1: no page the prim may read has a layout class other than none or the
// texture's (GpuGs::classes_of), and no first-writer table: it notes no
// cross-format read, and the kernel skips the check.
#define DR_NOCROSS 167

// TexKind::Clut: texel index i reads entry cluts[DR_CLUT_AT + ((DR_CLUT_IDX
// + i) & DR_CLUT_MASK)] of the CLUT version GpuGs copied for the prim
// (binding 7, clut.comp's layout): CT16 entries at the version's word 0
// with mask 511, CT32 ones at word 512 with mask 255; DR_CLUT_IDX is
// CSA * 16 for T4*, else 0. DR_CLUT_C16: expand the entry with TEXA.
#define DR_CLUT_AT 168
#define DR_CLUT_IDX 169
#define DR_CLUT_MASK 170
#define DR_CLUT_C16 171
// M12 (#130): a wave group member's first order: its pixels' orders (the
// first-writer table's k) run on from the members before it.
#define DR_KBASE 172
#define DR_WORDS 173

// Kinds (detail::TexKind).
#define TK_NONE 0
#define TK_C32 1
#define TK_C24 2
#define TK_C16 3
#define TK_CLUT 4

// The stats block (binding 4): pixels and texels as 64-bit counters (two
// words each), cross-format reads (two words), the (from, to) pairs seen
// (two words, bit (was - 1) * 8 + (cls - 1)), and per pair the lowest page
// of a first occurrence (64 words, 0xFFFFFFFF none).
#define ST_PIXELS 0
#define ST_TEXELS 2
#define ST_CROSS 4
#define ST_SEEN 6
#define ST_PAGE 8
#define ST_WORDS 72

#endif
