// GS register state shared by the GS front end (gs.h), the rasterizer
// (gs_raster.h) and the CRTC (gs_crtc.h). Plain data: every general
// register is kept as its raw 64-bit value, indexed by its GS register
// address (ps2tek "GS Register List"; the ids live in ee_regs.h
// ee::gs::reg), and the bitfields are decoded with the constexpr helpers
// below. Keeping raw values makes save states and register readback exact
// and lets later milestones add fields without changing the layout.
//
// Units used everywhere in src/gs:
//   * "block pointer" (bp): GS local-memory address in 64-word (256-byte)
//     blocks, the unit of TBP0/CBP/SBP/DBP. FRAME.FBP and ZBUF.ZBP are in
//     2048-word (8 KB) pages: bp = FBP * 32.
//   * "buffer width" (bw): in 64-pixel units (TBW/FBW/SBW/DBW).
//   * XYZ/XYOFFSET coordinates: unsigned 12.4 fixed point (16 bits).
//   * UV: unsigned 10.4 fixed point (14 bits). S/T/Q: IEEE single bit
//     patterns (interpreted with ps2float rules, never host floats).
#pragma once
#include "common/types.h"

namespace ps2 {
class Stream;
}

namespace ps2::gs {

/// Pixel storage modes (ps2tek "GS Pixel Storage Modes").
namespace psm {
inline constexpr u32 CT32 = 0x00;
inline constexpr u32 CT24 = 0x01;
inline constexpr u32 CT16 = 0x02;
inline constexpr u32 CT16S = 0x0A;
inline constexpr u32 T8 = 0x13;
inline constexpr u32 T4 = 0x14;
inline constexpr u32 T8H = 0x1B;
inline constexpr u32 T4HL = 0x24;
inline constexpr u32 T4HH = 0x2C;
inline constexpr u32 Z32 = 0x30;
inline constexpr u32 Z24 = 0x31;
inline constexpr u32 Z16 = 0x32;
inline constexpr u32 Z16S = 0x3A;
/// True for the 13 formats above; anything else is a guest error (counted).
constexpr bool valid(u32 p) {
    return p == CT32 || p == CT24 || p == CT16 || p == CT16S || p == T8 || p == T4 || p == T8H || p == T4HL ||
           p == T4HH || p == Z32 || p == Z24 || p == Z16 || p == Z16S;
}
/// Bits per pixel as stored in a transfer stream (24 for CT24/Z24; 8 for
/// T8H; 4 for T4HL/T4HH).
constexpr unsigned bpp(u32 p) {
    switch (p) {
        case CT32: case Z32: return 32;
        case CT24: case Z24: return 24;
        case CT16: case CT16S: case Z16: case Z16S: return 16;
        case T8: case T8H: return 8;
        case T4: case T4HL: case T4HH: return 4;
        default: return 0;
    }
}
constexpr bool is_z(u32 p) { return (p & 0x30u) == 0x30u; }
}  // namespace psm

/// Primitive types (PRIM bits 2..0).
namespace prim_type {
inline constexpr u32 POINT = 0, LINE = 1, LINE_STRIP = 2, TRIANGLE = 3, TRIANGLE_STRIP = 4, TRIANGLE_FAN = 5,
                     SPRITE = 6, PROHIBITED = 7;
}

/// Bitfield decoders, one namespace per register. ps2tek layouts.
namespace f {
constexpr u32 bits(u64 v, unsigned lo, unsigned n) { return static_cast<u32>((v >> lo) & ((u64{1} << n) - 1)); }

// PRIM (and PRMODE for bits 3..10): 2..0 PRIM, 3 IIP (Gouraud), 4 TME
// (texture), 5 FGE (fog), 6 ABE (alpha blend), 7 AA1 (antialias), 8 FST
// (1 = UV, 0 = STQ), 9 CTXT (context 2), 10 FIX (fragment value control).
constexpr u32 prim_type(u64 v) { return bits(v, 0, 3); }
inline constexpr u32 IIP = 1u << 3, TME = 1u << 4, FGE = 1u << 5, ABE = 1u << 6, AA1 = 1u << 7, FST = 1u << 8,
                     CTXT = 1u << 9, FIX = 1u << 10;
// PRMODECONT: bit 0 AC (1 = attributes from PRIM, 0 = from PRMODE).
constexpr bool prmodecont_ac(u64 v) { return (v & 1u) != 0; }
// RGBAQ: 7..0 R, 15..8 G, 23..16 B, 31..24 A, 63..32 Q (float bits).
constexpr u32 rgbaq_q(u64 v) { return static_cast<u32>(v >> 32); }
// ST: 31..0 S, 63..32 T (float bits).
// UV: 13..0 U, 29..16 V (10.4 fixed).
constexpr u32 uv_u(u64 v) { return bits(v, 0, 14); }
constexpr u32 uv_v(u64 v) { return bits(v, 16, 14); }
// XYZF2/XYZF3: 15..0 X, 31..16 Y, 55..32 Z (24 bits), 63..56 F.
// XYZ2/XYZ3:   15..0 X, 31..16 Y, 63..32 Z.
constexpr u32 xyz_x(u64 v) { return bits(v, 0, 16); }
constexpr u32 xyz_y(u64 v) { return bits(v, 16, 16); }
// FOG: 63..56 F.
constexpr u32 fog_f(u64 v) { return bits(v, 56, 8); }
// TEX0: 13..0 TBP0, 19..14 TBW, 25..20 PSM, 29..26 TW (log2 width), 33..30
// TH (log2 height), 34 TCC (0 RGB, 1 RGBA), 36..35 TFX (0 MODULATE,
// 1 DECAL, 2 HIGHLIGHT, 3 HIGHLIGHT2), 50..37 CBP, 54..51 CPSM (0 CT32,
// 2 CT16, 0xA CT16S), 55 CSM (0 CSM1, 1 CSM2), 60..56 CSA, 63..61 CLD.
constexpr u32 tex0_tbp0(u64 v) { return bits(v, 0, 14); }
constexpr u32 tex0_tbw(u64 v) { return bits(v, 14, 6); }
constexpr u32 tex0_psm(u64 v) { return bits(v, 20, 6); }
constexpr u32 tex0_tw(u64 v) { return bits(v, 26, 4); }
constexpr u32 tex0_th(u64 v) { return bits(v, 30, 4); }
constexpr u32 tex0_tcc(u64 v) { return bits(v, 34, 1); }
constexpr u32 tex0_tfx(u64 v) { return bits(v, 35, 2); }
constexpr u32 tex0_cbp(u64 v) { return bits(v, 37, 14); }
constexpr u32 tex0_cpsm(u64 v) { return bits(v, 51, 4); }
constexpr u32 tex0_csm(u64 v) { return bits(v, 55, 1); }
constexpr u32 tex0_csa(u64 v) { return bits(v, 56, 5); }
constexpr u32 tex0_cld(u64 v) { return bits(v, 61, 3); }
// TEX2: the PSM (25..20) and CLUT fields (50..37 CBP .. 63..61 CLD) of TEX0.
// CLAMP: 1..0 WMS, 3..2 WMT (0 REPEAT, 1 CLAMP, 2 REGION_CLAMP,
// 3 REGION_REPEAT), 13..4 MINU, 23..14 MAXU, 33..24 MINV, 43..34 MAXV.
constexpr u32 clamp_wms(u64 v) { return bits(v, 0, 2); }
constexpr u32 clamp_wmt(u64 v) { return bits(v, 2, 2); }
constexpr u32 clamp_minu(u64 v) { return bits(v, 4, 10); }
constexpr u32 clamp_maxu(u64 v) { return bits(v, 14, 10); }
constexpr u32 clamp_minv(u64 v) { return bits(v, 24, 10); }
constexpr u32 clamp_maxv(u64 v) { return bits(v, 34, 10); }
// TEX1: 0 LCM, 4..2 MXL, 5 MMAG (0 nearest, 1 linear), 8..6 MMIN (0..5),
// 9 MTBA, 20..19 L, 43..32 K (signed 7.4).
constexpr u32 tex1_lcm(u64 v) { return bits(v, 0, 1); }
constexpr u32 tex1_mxl(u64 v) { return bits(v, 2, 3); }
constexpr u32 tex1_mmag(u64 v) { return bits(v, 5, 1); }
constexpr u32 tex1_mmin(u64 v) { return bits(v, 6, 3); }
// XYOFFSET: 15..0 OFX, 47..32 OFY (12.4).
constexpr u32 xyoffset_x(u64 v) { return bits(v, 0, 16); }
constexpr u32 xyoffset_y(u64 v) { return bits(v, 32, 16); }
// TEXCLUT: 5..0 CBW, 11..6 COU (x/16), 21..12 COV.
constexpr u32 texclut_cbw(u64 v) { return bits(v, 0, 6); }
constexpr u32 texclut_cou(u64 v) { return bits(v, 6, 6); }
constexpr u32 texclut_cov(u64 v) { return bits(v, 12, 10); }
// SCANMSK: 1..0 MSK (0 normal, 2 skip even lines, 3 skip odd lines).
// TEXA: 7..0 TA0, 15 AEM, 39..32 TA1.
constexpr u32 texa_ta0(u64 v) { return bits(v, 0, 8); }
constexpr u32 texa_aem(u64 v) { return bits(v, 15, 1); }
constexpr u32 texa_ta1(u64 v) { return bits(v, 32, 8); }
// FOGCOL: 7..0 FCR, 15..8 FCG, 23..16 FCB.
// SCISSOR: 10..0 SCAX0, 26..16 SCAX1, 42..32 SCAY0, 58..48 SCAY1
// (inclusive pixel bounds, window coordinates).
constexpr u32 scissor_x0(u64 v) { return bits(v, 0, 11); }
constexpr u32 scissor_x1(u64 v) { return bits(v, 16, 11); }
constexpr u32 scissor_y0(u64 v) { return bits(v, 32, 11); }
constexpr u32 scissor_y1(u64 v) { return bits(v, 48, 11); }
// ALPHA: 1..0 A, 3..2 B, 5..4 C, 7..6 D, 39..32 FIX.
//   A/B/D: 0 Cs, 1 Cd, 2 zero. C: 0 As, 1 Ad, 2 FIX.
//   result = ((A - B) * C >> 7) + D.
constexpr u32 alpha_a(u64 v) { return bits(v, 0, 2); }
constexpr u32 alpha_b(u64 v) { return bits(v, 2, 2); }
constexpr u32 alpha_c(u64 v) { return bits(v, 4, 2); }
constexpr u32 alpha_d(u64 v) { return bits(v, 6, 2); }
constexpr u32 alpha_fix(u64 v) { return bits(v, 32, 8); }
// DIMX: 4x4 signed 3-bit dither offsets; entry (row r, col c) at bits
// r*16 + c*4 (+2..0).
// DTHE bit 0, COLCLAMP bit 0 (1 = clamp, 0 = wrap mod 256), PABE bit 0,
// FBA bit 0.
// TEST: 0 ATE, 3..1 ATST (0 NEVER, 1 ALWAYS, 2 LESS, 3 LEQUAL, 4 EQUAL,
// 5 GEQUAL, 6 GREATER, 7 NOTEQUAL), 11..4 AREF, 13..12 AFAIL (0 KEEP,
// 1 FB_ONLY, 2 ZB_ONLY, 3 RGB_ONLY), 14 DATE, 15 DATM, 16 ZTE, 18..17 ZTST
// (0 NEVER, 1 ALWAYS, 2 GEQUAL, 3 GREATER).
constexpr u32 test_ate(u64 v) { return bits(v, 0, 1); }
constexpr u32 test_atst(u64 v) { return bits(v, 1, 3); }
constexpr u32 test_aref(u64 v) { return bits(v, 4, 8); }
constexpr u32 test_afail(u64 v) { return bits(v, 12, 2); }
constexpr u32 test_date(u64 v) { return bits(v, 14, 1); }
constexpr u32 test_datm(u64 v) { return bits(v, 15, 1); }
constexpr u32 test_zte(u64 v) { return bits(v, 16, 1); }
constexpr u32 test_ztst(u64 v) { return bits(v, 17, 2); }
// FRAME: 8..0 FBP (pages), 21..16 FBW, 29..24 PSM, 63..32 FBMSK (1 = keep).
constexpr u32 frame_fbp(u64 v) { return bits(v, 0, 9); }
constexpr u32 frame_fbw(u64 v) { return bits(v, 16, 6); }
constexpr u32 frame_psm(u64 v) { return bits(v, 24, 6); }
constexpr u32 frame_fbmsk(u64 v) { return static_cast<u32>(v >> 32); }
// ZBUF: 8..0 ZBP (pages), 27..24 PSM (low 4 bits of PSMZ*: psm = 0x30 |
// field), 32 ZMSK (1 = no Z write).
constexpr u32 zbuf_zbp(u64 v) { return bits(v, 0, 9); }
constexpr u32 zbuf_psm(u64 v) { return 0x30u | bits(v, 24, 4); }
constexpr u32 zbuf_zmsk(u64 v) { return bits(v, 32, 1); }
// BITBLTBUF: 13..0 SBP, 21..16 SBW, 29..24 SPSM, 45..32 DBP, 53..48 DBW,
// 61..56 DPSM.
constexpr u32 bitblt_sbp(u64 v) { return bits(v, 0, 14); }
constexpr u32 bitblt_sbw(u64 v) { return bits(v, 16, 6); }
constexpr u32 bitblt_spsm(u64 v) { return bits(v, 24, 6); }
constexpr u32 bitblt_dbp(u64 v) { return bits(v, 32, 14); }
constexpr u32 bitblt_dbw(u64 v) { return bits(v, 48, 6); }
constexpr u32 bitblt_dpsm(u64 v) { return bits(v, 56, 6); }
// TRXPOS: 10..0 SSAX, 26..16 SSAY, 42..32 DSAX, 58..48 DSAY, 60..59 DIR
// (local->local pixel order: 0 UL->LR, 1 LL->UR, 2 UR->LL, 3 LR->UL).
constexpr u32 trxpos_ssax(u64 v) { return bits(v, 0, 11); }
constexpr u32 trxpos_ssay(u64 v) { return bits(v, 16, 11); }
constexpr u32 trxpos_dsax(u64 v) { return bits(v, 32, 11); }
constexpr u32 trxpos_dsay(u64 v) { return bits(v, 48, 11); }
constexpr u32 trxpos_dir(u64 v) { return bits(v, 59, 2); }
// TRXREG: 11..0 RRW, 43..32 RRH.
constexpr u32 trxreg_rrw(u64 v) { return bits(v, 0, 12); }
constexpr u32 trxreg_rrh(u64 v) { return bits(v, 32, 12); }
// TRXDIR: 1..0 XDIR (0 host->local, 1 local->host, 2 local->local, 3 off).
// SIGNAL/LABEL: 31..0 ID, 63..32 IDMSK.
}  // namespace f

/// The GS general registers (addresses 0x00..0x63), raw.
struct GsRegs {
    static constexpr unsigned kCount = 0x64;
    u64 r[kCount]{};
    /// The internal Q written by a PACKED ST descriptor (ps2tek "GIF
    /// PACKED ST"); RGBAQ.Q otherwise. Float bits; reset to 1.0f (0x3F800000)
    /// at the start of every GIFtag.
    u32 q = 0x3F800000u;

    u64 get(u32 reg) const { return reg < kCount ? r[reg] : 0; }

    /// One drawing context's registers (ctx 0 = the _1 set, 1 = the _2 set).
    struct Ctx {
        u64 xyoffset, scissor, tex0, tex1, tex2, clamp, miptbp1, miptbp2, alpha, test, fba, frame, zbuf;
    };
    Ctx ctx(unsigned c) const;

    void serialize(Stream& s);  ///< "GSRG" v1
};

/// The privileged registers (ee_regs.h ee::gs, bit layouts there).
struct GsPriv {
    u64 pmode = 0, smode1 = 0, smode2 = 0, srfsh = 0, synch1 = 0, synch2 = 0, syncv = 0;
    u64 dispfb[2]{}, display[2]{};  ///< [0] = DISPFB1/DISPLAY1, [1] = circuit 2
    u64 extbuf = 0, extdata = 0, extwrite = 0, bgcolor = 0;
    u64 csr = 0;   ///< event bits + FIELD/NFIELD; REV/ID are ORed in on read
    u64 imr = 0;
    u64 busdir = 0, siglblid = 0;

    void serialize(Stream& s);  ///< "GSPR" v1
};

/// One vertex as latched by an XYZ* write (all values raw; see units above).
struct Vertex {
    u16 x = 0, y = 0;  ///< 12.4 window coordinates BEFORE XYOFFSET
    u32 z = 0;         ///< 32-bit (XYZ2/3) or 24-bit (XYZF2/3)
    u8 r = 0, g = 0, b = 0, a = 0;
    u32 q = 0x3F800000u;  ///< float bits
    u32 s = 0, t = 0;     ///< float bits
    u16 u = 0, v = 0;     ///< 10.4
    u8 fog = 0;
};

/// One primitive handed to the rasterizer. Strips and fans are already
/// split by the GS front end: `type` is POINT, LINE, TRIANGLE or SPRITE
/// (prim_type values), with 1/2/3/2 vertices in drawing-kick order.
struct Prim {
    u32 type = prim_type::POINT;
    u32 attr = 0;      ///< PRIM or PRMODE bits 3..10 in effect (f::IIP..f::FIX)
    unsigned nverts = 0;
    Vertex v[3];
    unsigned ctx() const { return (attr & f::CTXT) ? 1u : 0u; }
};

}  // namespace ps2::gs
