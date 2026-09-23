/* gs_tri: triangles, strips, fans, lines and points; PACKED RGBAQ/XYZ2
 * descriptors with PRE; three packets sent by one source-chain DMA (REF,
 * REF, REF + END).
 *
 * Expected picture (256x224, black background):
 *   Gouraud triangle (16,16) red, (120,16) green, (16,120) blue
 *   flat strip (136,16),(248,16),(136,60),(248,60): two triangles, each the
 *     colour of its last vertex (orange, then purple)
 *   Gouraud fan around (190,110) white with (150,76) red, (230,76) green,
 *     (230,144) blue
 *   white flat line strip (16,140)-(120,140)-(120,210)-(16,140)
 *   Gouraud line (24,204) red -> (112,150) blue
 *   10x10 grid of points at (140+8i, 156+6j), colour (25i, 25j, 200)
 */
#include "gs_test.h"

static u64 pkt_a[64] __attribute__((aligned(16)));
static u64 pkt_b[32] __attribute__((aligned(16)));
static u64 tags[8] __attribute__((aligned(16)));

static u64 ref_tag(const void* p, u32 qwc) { return (u64)qwc | ((u64)3 << 28) | ((u64)(u32)p << 32); }

int main(void) {
    gs_display(PSM_CT32);

    /* Packet A: context + black clear (A+D). */
    pk_reset();
    pk_ad_begin();
    pk_context(PSM_CT32, 0);
    pk_sprite(0, 0, SCR_W, SCR_H, 0, rgbaq(0, 0, 0, 0x80));
    pk_ad_end();
    u32 qa = pk_qwc();
    for (u32 i = 0; i < qa * 2; ++i) pkt_a[i] = g_pkt[i];

    /* Packet B: PACKED, PRE with PRIM = TRI | IIP, NREG 2 {RGBAQ, XYZ2}. */
    {
        u32 n = 0;
        pkt_b[n++] = 3u | ((u64)1 << 15) | ((u64)1 << 46) | ((u64)(P_TRI | P_IIP) << 47) | ((u64)2 << 60);
        pkt_b[n++] = 0x51; /* desc 0 = RGBAQ (1), desc 1 = XYZ2 (5) */
        static const u32 v[3][5] = {{16, 16, 255, 0, 0}, {120, 16, 0, 255, 0}, {16, 120, 0, 0, 255}};
        for (int i = 0; i < 3; ++i) {
            pkt_b[n++] = (u64)v[i][2] | ((u64)v[i][3] << 32); /* R, G */
            pkt_b[n++] = (u64)v[i][4] | ((u64)0x80 << 32);    /* B, A */
            pkt_b[n++] = (u64)(v[i][0] * 16) | ((u64)(v[i][1] * 16) << 32); /* X, Y */
            pkt_b[n++] = 0;                                   /* Z, ADC 0 */
        }
    }
    const u32 qb = 1 + 3 * 2;

    /* Packet C (g_pkt): strips, fan, lines, points (A+D). */
    pk_reset();
    pk_ad_begin();
    pk_ad(R_PRIM, P_TRISTRIP);
    pk_ad(R_RGBAQ, rgbaq(255, 255, 0, 0x80));
    pk_ad(R_XYZ2, xyz(136, 16, 0));
    pk_ad(R_RGBAQ, rgbaq(0, 255, 255, 0x80));
    pk_ad(R_XYZ2, xyz(248, 16, 0));
    pk_ad(R_RGBAQ, rgbaq(255, 128, 0, 0x80));
    pk_ad(R_XYZ2, xyz(136, 60, 0));
    pk_ad(R_RGBAQ, rgbaq(128, 0, 255, 0x80));
    pk_ad(R_XYZ2, xyz(248, 60, 0));

    pk_ad(R_PRIM, P_TRIFAN | P_IIP);
    pk_ad(R_RGBAQ, rgbaq(255, 255, 255, 0x80));
    pk_ad(R_XYZ2, xyz(190, 110, 0));
    pk_ad(R_RGBAQ, rgbaq(255, 0, 0, 0x80));
    pk_ad(R_XYZ2, xyz(150, 76, 0));
    pk_ad(R_RGBAQ, rgbaq(0, 255, 0, 0x80));
    pk_ad(R_XYZ2, xyz(230, 76, 0));
    pk_ad(R_RGBAQ, rgbaq(0, 0, 255, 0x80));
    pk_ad(R_XYZ2, xyz(230, 144, 0));

    pk_ad(R_PRIM, P_LINESTRIP);
    pk_ad(R_RGBAQ, rgbaq(255, 255, 255, 0x80));
    pk_ad(R_XYZ2, xyz(16, 140, 0));
    pk_ad(R_XYZ2, xyz(120, 140, 0));
    pk_ad(R_XYZ2, xyz(120, 210, 0));
    pk_ad(R_XYZ2, xyz(16, 140, 0));

    pk_ad(R_PRIM, P_LINE | P_IIP);
    pk_ad(R_RGBAQ, rgbaq(255, 0, 0, 0x80));
    pk_ad(R_XYZ2, xyz(24, 204, 0));
    pk_ad(R_RGBAQ, rgbaq(0, 0, 255, 0x80));
    pk_ad(R_XYZ2, xyz(112, 150, 0));

    pk_ad(R_PRIM, P_POINT);
    for (u32 j = 0; j < 10; ++j)
        for (u32 i = 0; i < 10; ++i) {
            pk_ad(R_RGBAQ, rgbaq(25 * i, 25 * j, 200, 0x80));
            pk_ad(R_XYZ2, xyz(140 + 8 * i, 156 + 6 * j, 0));
        }
    pk_ad_end();
    if (g_pkt_n & 1) pk_u64(0);
    const u32 qc = pk_qwc();

    tags[0] = ref_tag(pkt_a, qa);
    tags[1] = 0;
    tags[2] = ref_tag(pkt_b, qb);
    tags[3] = 0;
    tags[4] = ref_tag(g_pkt, qc);
    tags[5] = 0;
    tags[6] = (u64)7 << 28; /* END, QWC 0 */
    tags[7] = 0;
    gif_send_chain(tags);

    return gs_finish("gs_tri");
}
