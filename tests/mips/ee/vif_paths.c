/* vif_paths: GIF PATH1 / PATH2 / PATH3 arbitration (M5).
 *
 *   1. PATH3 (DMA ch2, waited): context, clear to black.
 *   2. PATH3 (DMA ch2, NOT waited): a 64x64 CT32 texture upload (BITBLT +
 *      IMAGE, ~1 K quadwords) that is still running while ...
 *   3. VIF1 (DMA ch1):
 *        MSKPATH3 0
 *        DIRECTHL  red sprite      (16,16)-(80,80)    [waits for the IMAGE]
 *        MPG       vif_paths.vsm
 *        UNPACK    two A+D sprite packets into VU1 memory 0 and 8
 *        MSCAL 0   VU1 XGKICKs both: green (96,16)-(160,80), then yellow
 *                  (176,16)-(240,80) (the second kick stalls the VU)
 *        FLUSHA    waits for VU1, PATH1, PATH2 and the PATH3 upload
 *        DIRECT    textured sprite (16,104)-(80,168), UV 0..64, DECAL
 *        MSKPATH3 1, DIRECT blue sprite (96,104)-(160,168), MSKPATH3 0
 *   4. PATH3 (waited): a white line-strip frame (4,4)-(251,219).
 *
 * Expected picture (256x224): black background, a thin white rectangle just
 * inside the edges; top row red, green, yellow squares; bottom row a 64x64
 * gradient square (red rising left->right, green rising top->bottom, blue
 * 128: dark blue-violet top-left, pink top-right, light green-cyan
 * bottom-left, pale yellow bottom-right) and a blue square. Nothing is
 * missing (every path got its turn) and the textured square is fully
 * uploaded (FLUSHA waited for PATH3).
 */
#include "vu_test.h"

extern u32 vif_paths_start[], vif_paths_end[];

#define TEX_PAGE 60u
#define TEX_QW (64 * 64 * 4 / 16)

static u64 g_tex_pkt[(6 + TEX_QW) * 2] __attribute__((aligned(16)));

static void kick_texture_upload(void) {
    u32 n = 0;
    u64* p = g_tex_pkt;
    /* A+D: BITBLTBUF, TRXPOS, TRXREG, TRXDIR */
    p[n++] = 4 | (1ull << 60);
    p[n++] = 0xE;
    p[n++] = bitbltbuf(0, 0, 0, TEX_BP(TEX_PAGE), 1, PSM_CT32);
    p[n++] = R_BITBLTBUF;
    p[n++] = trxpos(0, 0, 0, 0);
    p[n++] = R_TRXPOS;
    p[n++] = trxreg(64, 64);
    p[n++] = R_TRXREG;
    p[n++] = 0;
    p[n++] = R_TRXDIR;
    /* IMAGE, EOP */
    p[n++] = (u64)TEX_QW | (1ull << 15) | (2ull << 58);
    p[n++] = 0;
    u32* px = (u32*)&p[n];
    for (u32 y = 0; y < 64; ++y)
        for (u32 x = 0; x < 64; ++x) px[y * 64 + x] = (x * 4) | ((y * 4) << 8) | (128u << 16) | (0x80u << 24);
    n += TEX_QW * 2;
    __asm__ volatile("sync" ::: "memory");
    *D2_MADR = (u32)g_tex_pkt;
    *D2_QWC = n / 2;
    *D2_CHCR = 0x101;
}

static void sprite_pkt(u32 x0, u32 y0, u32 x1, u32 y1, u64 color) {
    pk_reset();
    pk_ad_begin();
    pk_sprite(x0, y0, x1, y1, 0, color);
    pk_ad_end();
}

/* A+D sprite packet as raw words for UNPACK V4-32 (5 quadwords). */
static void vb_sprite_qw(u32 x0, u32 y0, u32 x1, u32 y1, u64 color) {
    sprite_pkt(x0, y0, x1, y1, color);
    const u32* s = (const u32*)g_pkt;
    for (u32 i = 0; i < 20; ++i) vb_w(s[i]);
}

int main(void) {
    gs_display(PSM_CT32);

    /* 1 */
    pk_reset();
    pk_ad_begin();
    pk_context(PSM_CT32, 0);
    pk_sprite(0, 0, SCR_W, SCR_H, 0, rgbaq(0, 0, 0, 0x80));
    pk_ad_end();
    gif_send();

    /* 2 */
    kick_texture_upload();

    /* 3 */
    vb_reset();
    vb_w(VIF_MSKPATH3(0));
    sprite_pkt(16, 16, 80, 80, rgbaq(255, 0, 0, 0x80));
    vb_direct_pkt(1);
    vb_mpg(vif_paths_start, vif_paths_end, 0);
    vb_w(VIF_STCYCL(1, 1));
    vb_w(VIF_UNPACK(UNPACK_V4, UNPACK_32, 0, 13, 0));
    vb_sprite_qw(96, 16, 160, 80, rgbaq(0, 255, 0, 0x80));
    for (int i = 0; i < 12; ++i) vb_w(0);
    vb_sprite_qw(176, 16, 240, 80, rgbaq(255, 255, 0, 0x80));
    vb_w(VIF_MSCAL(0));
    vb_w(VIF_FLUSHA);
    pk_reset();
    pk_ad_begin();
    pk_ad(R_TEXFLUSH, 0);
    pk_ad(R_TEX0_1, tex0_reg(TEX_BP(TEX_PAGE), 1, PSM_CT32, 6, 6, 1, 1, 0, 0, 0, 0, 0));
    pk_ad(R_TEX1_1, 0);
    pk_ad(R_PRIM, P_SPRITE | P_TME | P_FST);
    pk_ad(R_UV, uv(0, 0));
    pk_ad(R_XYZ2, xyz(16, 104, 0));
    pk_ad(R_UV, uv(64, 64));
    pk_ad(R_XYZ2, xyz(80, 168, 0));
    pk_ad_end();
    vb_direct_pkt(0);
    vb_w(VIF_MSKPATH3(1));
    sprite_pkt(96, 104, 160, 168, rgbaq(0, 0, 255, 0x80));
    vb_direct_pkt(0);
    vb_w(VIF_MSKPATH3(0));
    vif_send(1);
    while (*D2_CHCR & 0x100) {
    }

    /* 4 */
    pk_reset();
    pk_ad_begin();
    pk_ad(R_PRIM, P_LINESTRIP);
    pk_ad(R_RGBAQ, rgbaq(255, 255, 255, 0x80));
    pk_ad(R_XYZ2, xyz(4, 4, 0));
    pk_ad(R_XYZ2, xyz(251, 4, 0));
    pk_ad(R_XYZ2, xyz(251, 219, 0));
    pk_ad(R_XYZ2, xyz(4, 219, 0));
    pk_ad(R_XYZ2, xyz(4, 4, 0));
    pk_ad_end();
    gif_send();

    return gs_finish("vif_paths");
}
