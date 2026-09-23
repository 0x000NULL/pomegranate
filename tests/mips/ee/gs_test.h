/* GS test-program helpers (M4). Freestanding: builds GIF packets in EE RAM,
 * sends them through DMAC channel 2 (PATH3), programs the PCRTC through the
 * privileged registers, and waits for a vblank so the emulator's CRTC
 * captures the frame (tests/unit/gs_golden_test.cpp compares its CRC).
 *
 * Register layouts are from ps2tek ("GS Registers", "GIF", "DMAC"); every
 * value below is packed by hand here, not with ps2sdk macros.
 *
 * Screen used by every program: 256x224, PSMCT32 frame at FBP 0 (FBW 4),
 * shown through read circuit 2 (PMODE 0x66, DISPLAY2 MAGH 9 -> 2560 VCK
 * wide, DH 223), non-interlaced NTSC FRAME mode. XYOFFSET 0, so primitive
 * coordinates are window coordinates (12.4 fixed point).
 */
#pragma once
#include "ps2test.h"

#define SCR_W 256
#define SCR_H 224
#define FB_BP 0u       /* frame buffer: pages 0..27 (256x224 CT32) */
#define ZB_PAGE 28u    /* Z buffer: pages 28..55 */
#define TEX_BP(page) ((page) * 32u)

/* --- privileged registers ------------------------------------------------ */
#define GS_PMODE ((volatile u64*)0x12000000)
#define GS_SMODE2 ((volatile u64*)0x12000020)
#define GS_DISPFB2 ((volatile u64*)0x12000090)
#define GS_DISPLAY2 ((volatile u64*)0x120000A0)
#define GS_BGCOLOR ((volatile u64*)0x120000E0)
#define GS_CSR ((volatile u64*)0x12001000)

/* --- DMAC channel 2 (GIF) / INTC ----------------------------------------- */
#define D2_CHCR ((volatile u32*)0x1000A000)
#define D2_MADR ((volatile u32*)0x1000A010)
#define D2_QWC ((volatile u32*)0x1000A020)
#define D2_TADR ((volatile u32*)0x1000A030)
#define D_CTRL ((volatile u32*)0x1000E000)
#define INTC_STAT ((volatile u32*)0x1000F000)

/* --- GS general register ids --------------------------------------------- */
enum {
    R_PRIM = 0x00, R_RGBAQ = 0x01, R_ST = 0x02, R_UV = 0x03, R_XYZF2 = 0x04, R_XYZ2 = 0x05,
    R_TEX0_1 = 0x06, R_CLAMP_1 = 0x08, R_XYZ3 = 0x0D, R_TEX1_1 = 0x14, R_XYOFFSET_1 = 0x18,
    R_PRMODECONT = 0x1A, R_TEXCLUT = 0x1C, R_TEXA = 0x3B, R_TEXFLUSH = 0x3F, R_SCISSOR_1 = 0x40,
    R_ALPHA_1 = 0x42, R_DTHE = 0x45, R_COLCLAMP = 0x46, R_TEST_1 = 0x47, R_PABE = 0x49, R_FBA_1 = 0x4A,
    R_FRAME_1 = 0x4C, R_ZBUF_1 = 0x4E, R_BITBLTBUF = 0x50, R_TRXPOS = 0x51, R_TRXREG = 0x52,
    R_TRXDIR = 0x53, R_FINISH = 0x61,
};

/* PRIM types and attribute bits. */
#define P_POINT 0
#define P_LINE 1
#define P_LINESTRIP 2
#define P_TRI 3
#define P_TRISTRIP 4
#define P_TRIFAN 5
#define P_SPRITE 6
#define P_IIP (1u << 3)
#define P_TME (1u << 4)
#define P_ABE (1u << 6)
#define P_FST (1u << 8)

/* Pixel storage modes. */
#define PSM_CT32 0x00
#define PSM_CT24 0x01
#define PSM_CT16 0x02
#define PSM_T8 0x13
#define PSM_T4 0x14
#define PSMZ_24 1 /* ZBUF.PSM field for PSMZ24 */

/* --- packet buffer ------------------------------------------------------- */
#define PKT_QW 4096
static u64 g_pkt[PKT_QW * 2] __attribute__((aligned(16)));
static u32 g_pkt_n; /* in 64-bit words */

static inline void pk_reset(void) { g_pkt_n = 0; }
static inline void pk_u64(u64 v) { g_pkt[g_pkt_n++] = v; }
static inline void pk_giftag(u32 nloop, int eop, int pre, u32 prim, u32 flg, u32 nreg, u64 regs) {
    pk_u64((u64)nloop | ((u64)(eop ? 1 : 0) << 15) | ((u64)(pre ? 1 : 0) << 46) | ((u64)prim << 47) |
           ((u64)flg << 58) | ((u64)(nreg & 15) << 60));
    pk_u64(regs);
}
/* One A+D quadword. */
static inline void pk_ad(u32 reg, u64 v) {
    pk_u64(v);
    pk_u64(reg);
}
static inline u32 pk_qwc(void) { return (g_pkt_n + 1) / 2; }

/* A PACKED A+D GIFtag (EOP) whose NLOOP is patched by pk_ad_end() to the
 * number of A+D quadwords written since pk_ad_begin(). */
static u32 g_tag_at;
static inline void pk_ad_begin(void) {
    g_tag_at = g_pkt_n;
    pk_giftag(0, 1, 0, 0, 0, 1, 0xE);
}
static inline void pk_ad_end(void) { g_pkt[g_tag_at] |= (u64)((g_pkt_n - g_tag_at - 2) / 2); }

/* Send g_pkt (normal mode, whole quadwords) and wait for the channel. */
static inline void gif_send(void) {
    if (g_pkt_n & 1) pk_u64(0);
    __asm__ volatile("sync" ::: "memory");
    *D2_MADR = (u32)g_pkt;
    *D2_QWC = pk_qwc();
    *D2_CHCR = 0x101; /* DIR from memory, normal, STR */
    while (*D2_CHCR & 0x100) {
    }
}

/* Chain mode: TADR -> tag list (the caller builds REF/CNT/END tags). */
static inline void gif_send_chain(const void* tags) {
    __asm__ volatile("sync" ::: "memory");
    *D2_QWC = 0;
    *D2_TADR = (u32)tags;
    *D2_CHCR = 0x105; /* DIR from memory, chain, STR */
    while (*D2_CHCR & 0x100) {
    }
}

/* --- register value packers ---------------------------------------------- */
static inline u64 rgbaq(u32 r, u32 g, u32 b, u32 a) {
    return (u64)(r & 255) | ((u64)(g & 255) << 8) | ((u64)(b & 255) << 16) | ((u64)(a & 255) << 24) |
           ((u64)0x3F800000u << 32);
}
static inline u64 xyz(u32 x, u32 y, u32 z) { return (u64)((x * 16) & 0xFFFF) | ((u64)((y * 16) & 0xFFFF) << 16) | ((u64)z << 32); }
static inline u64 uv(u32 u, u32 v) { return (u64)((u * 16) & 0x3FFF) | ((u64)((v * 16) & 0x3FFF) << 16); }
static inline u64 frame_reg(u32 fbp, u32 fbw, u32 psm, u32 fbmsk) {
    return (u64)fbp | ((u64)fbw << 16) | ((u64)psm << 24) | ((u64)fbmsk << 32);
}
static inline u64 zbuf_reg(u32 zbp, u32 psmz, int zmsk) { return (u64)zbp | ((u64)psmz << 24) | ((u64)(zmsk ? 1 : 0) << 32); }
static inline u64 scissor(u32 x0, u32 x1, u32 y0, u32 y1) {
    return (u64)x0 | ((u64)x1 << 16) | ((u64)y0 << 32) | ((u64)y1 << 48);
}
/* TEST: ATE/ATST/AREF/AFAIL, ZTE/ZTST. */
static inline u64 test_reg(int ate, u32 atst, u32 aref, u32 afail, int zte, u32 ztst) {
    return (u64)(ate ? 1 : 0) | ((u64)atst << 1) | ((u64)aref << 4) | ((u64)afail << 12) | ((u64)(zte ? 1 : 0) << 16) |
           ((u64)ztst << 17);
}
static inline u64 alpha_reg(u32 a, u32 b, u32 c, u32 d, u32 fix) {
    return (u64)a | ((u64)b << 2) | ((u64)c << 4) | ((u64)d << 6) | ((u64)fix << 32);
}
static inline u64 tex0_reg(u32 tbp, u32 tbw, u32 psm, u32 tw, u32 th, u32 tcc, u32 tfx, u32 cbp, u32 cpsm, u32 csm,
                           u32 csa, u32 cld) {
    return (u64)tbp | ((u64)tbw << 14) | ((u64)psm << 20) | ((u64)tw << 26) | ((u64)th << 30) | ((u64)tcc << 34) |
           ((u64)tfx << 35) | ((u64)cbp << 37) | ((u64)cpsm << 51) | ((u64)csm << 55) | ((u64)csa << 56) |
           ((u64)cld << 61);
}
static inline u64 clamp_reg(u32 wms, u32 wmt, u32 minu, u32 maxu, u32 minv, u32 maxv) {
    return (u64)wms | ((u64)wmt << 2) | ((u64)minu << 4) | ((u64)maxu << 14) | ((u64)minv << 24) | ((u64)maxv << 34);
}
static inline u64 bitbltbuf(u32 sbp, u32 sbw, u32 spsm, u32 dbp, u32 dbw, u32 dpsm) {
    return (u64)sbp | ((u64)sbw << 16) | ((u64)spsm << 24) | ((u64)dbp << 32) | ((u64)dbw << 48) | ((u64)dpsm << 56);
}
static inline u64 trxpos(u32 ssax, u32 ssay, u32 dsax, u32 dsay) {
    return (u64)ssax | ((u64)ssay << 16) | ((u64)dsax << 32) | ((u64)dsay << 48);
}
static inline u64 trxreg(u32 w, u32 h) { return (u64)w | ((u64)h << 32); }

/* --- scene setup ----------------------------------------------------------- */

/* PCRTC: circuit 2 shows a FBW-4 buffer of `psm` at FBP 0, 256x224. */
static inline void gs_display(u32 psm) {
    EE_SYSCALL3(NR_SetGsCrt, 0, 2, 1); /* non-interlaced, NTSC, FRAME */
    *GS_PMODE = 0x66;                  /* EN2, CRTMD 1, MMOD, AMOD */
    *GS_SMODE2 = 2;                    /* FFMD = FRAME */
    *GS_DISPFB2 = (u64)0 | ((u64)4 << 9) | ((u64)psm << 15);
    /* DX 636, DY 50, MAGH 9, MAGV 0, DW 2559, DH 223 */
    *GS_DISPLAY2 = (u64)636 | ((u64)50 << 12) | ((u64)9 << 23) | ((u64)2559 << 32) | ((u64)223 << 44);
    *GS_BGCOLOR = 0;
}

/* Context 1 defaults: frame/Z buffers, full scissor, no offset, Z always
 * passes (ZTE 1, ZTST ALWAYS), attributes from PRIM. */
static inline void pk_context(u32 frame_psm, int zwrite) {
    pk_ad(R_FRAME_1, frame_reg(0, 4, frame_psm, 0));
    pk_ad(R_ZBUF_1, zbuf_reg(ZB_PAGE, PSMZ_24, !zwrite));
    pk_ad(R_XYOFFSET_1, 0);
    pk_ad(R_SCISSOR_1, scissor(0, SCR_W - 1, 0, SCR_H - 1));
    pk_ad(R_TEST_1, test_reg(0, 1, 0, 0, 1, 1));
    pk_ad(R_PRMODECONT, 1);
    pk_ad(R_COLCLAMP, 1);
    pk_ad(R_DTHE, 0);
    pk_ad(R_PABE, 0);
    pk_ad(R_FBA_1, 0);
    pk_ad(R_ALPHA_1, 0);
}

/* A flat sprite with A+D writes (PRIM, RGBAQ, XYZ2 x2). */
static inline void pk_sprite(u32 x0, u32 y0, u32 x1, u32 y1, u32 z, u64 color) {
    pk_ad(R_PRIM, P_SPRITE);
    pk_ad(R_RGBAQ, color);
    pk_ad(R_XYZ2, xyz(x0, y0, z));
    pk_ad(R_XYZ2, xyz(x1, y1, z));
}

/* Host->local upload of `qwc` quadwords at `data` into (dbp, dbw, psm) at
 * (0, 0) with size w x h: A+D BITBLT registers, then an IMAGE tag. */
static inline void gs_upload(const void* data, u32 qwc, u32 dbp, u32 dbw, u32 psm, u32 dx, u32 dy, u32 w, u32 h) {
    pk_reset();
    pk_giftag(4, 0, 0, 0, 0, 1, 0xE);
    pk_ad(R_BITBLTBUF, bitbltbuf(0, 0, 0, dbp, dbw, psm));
    pk_ad(R_TRXPOS, trxpos(0, 0, dx, dy));
    pk_ad(R_TRXREG, trxreg(w, h));
    pk_ad(R_TRXDIR, 0);
    pk_giftag(qwc, 1, 0, 0, 2, 0, 0);
    const u64* d = (const u64*)data;
    for (u32 i = 0; i < qwc * 2; ++i) pk_u64(d[i]);
    gif_send();
}

/* Clears INTC_STAT.VBLANK_START, then waits until the next vblank start: the
 * emulator's CRTC captured the frame at that edge. */
static inline void wait_vblank(void) {
    *INTC_STAT = 4;
    while (!(*INTC_STAT & 4)) {
    }
}

/* Common ending: two vblanks (so a frame drawn just before the first edge is
 * certainly captured), print "<name>: done", exit 0. */
static inline int gs_finish(const char* name) {
    wait_vblank();
    wait_vblank();
    sio_puts(name);
    sio_puts(": done\n");
    return 0;
}
