/* gs_clut: indexed textures through the CLUT (CSM1, CLD 1).
 *
 * T8 texture (16x16, page 58, TBW 2): index(x,y) = 16y + x, CLUT PSMCT32
 * (256 entries uploaded as a 16x16 CT32 image at page 59 in the CSM1
 * layout, i.e. with index bits 3 and 4 swapped): entry i = (i, 255 - i,
 * 4i & 255).
 * T4 texture (8x8, page 60, TBW 2): index(x,y) = (x + y) & 15, CLUT PSMCT16
 * (16 entries as an 8x2 CT16 image at page 61): entry i = R 2i, G 31 - 2i,
 * B 31 for odd i else 0 (5-bit).
 *
 * Expected picture (black background, DECAL):
 *   (16,16)-(144,144)  T8 at 8x: a smooth ramp, red rising left->right and
 *                      down, green falling, blue banded (4i wraps at 64)
 *   (160,16)-(224,80)  T4 at 8x: diagonal stripes of the 16 CT16 colours
 */
#include "gs_test.h"

#define T8_BP TEX_BP(58)
#define C32_BP TEX_BP(59)
#define T4_BP TEX_BP(60)
#define C16_BP TEX_BP(61)

static u8 t8[256] __attribute__((aligned(16)));
static u32 clut32[256] __attribute__((aligned(16)));
static u8 t4[32] __attribute__((aligned(16)));
static u16 clut16[16] __attribute__((aligned(16)));

int main(void) {
    gs_display(PSM_CT32);

    for (u32 i = 0; i < 256; ++i) {
        t8[i] = (u8)i;
        const u32 pos = (i & ~0x18u) | ((i & 0x08u) << 1) | ((i & 0x10u) >> 1);
        clut32[pos] = i | ((255u - i) << 8) | (((4u * i) & 255u) << 16) | (0x80u << 24);
    }
    for (u32 y = 0; y < 8; ++y)
        for (u32 x = 0; x < 8; x += 2) {
            const u32 lo = (x + y) & 15, hi = (x + 1 + y) & 15;
            t4[(y * 8 + x) / 2] = (u8)(lo | (hi << 4));
        }
    for (u32 i = 0; i < 16; ++i)
        clut16[i] = (u16)((2 * i) | ((31 - 2 * i) << 5) | ((i & 1 ? 31u : 0u) << 10) | (1u << 15));

    gs_upload(t8, 16, T8_BP, 2, PSM_T8, 0, 0, 16, 16);
    gs_upload(clut32, 64, C32_BP, 1, PSM_CT32, 0, 0, 16, 16);
    gs_upload(t4, 2, T4_BP, 2, PSM_T4, 0, 0, 8, 8);
    gs_upload(clut16, 2, C16_BP, 1, PSM_CT16, 0, 0, 8, 2);

    const u64 white = rgbaq(128, 128, 128, 0x80);
    const u32 prim = P_SPRITE | P_TME | P_FST;

    pk_reset();
    pk_ad_begin();
    pk_context(PSM_CT32, 0);
    pk_sprite(0, 0, SCR_W, SCR_H, 0, rgbaq(0, 0, 0, 0x80));
    pk_ad(R_TEXFLUSH, 0);
    pk_ad(R_CLAMP_1, clamp_reg(0, 0, 0, 0, 0, 0));
    pk_ad(R_TEX1_1, 0);

    pk_ad(R_TEX0_1, tex0_reg(T8_BP, 2, PSM_T8, 4, 4, 1, 1, C32_BP, 0, 0, 0, 1));
    pk_ad(R_PRIM, prim);
    pk_ad(R_RGBAQ, white);
    pk_ad(R_UV, uv(0, 0));
    pk_ad(R_XYZ2, xyz(16, 16, 0));
    pk_ad(R_UV, uv(16, 16));
    pk_ad(R_XYZ2, xyz(144, 144, 0));

    pk_ad(R_TEX0_1, tex0_reg(T4_BP, 2, PSM_T4, 3, 3, 1, 1, C16_BP, PSM_CT16, 0, 0, 1));
    pk_ad(R_PRIM, prim);
    pk_ad(R_RGBAQ, white);
    pk_ad(R_UV, uv(0, 0));
    pk_ad(R_XYZ2, xyz(160, 16, 0));
    pk_ad(R_UV, uv(8, 8));
    pk_ad(R_XYZ2, xyz(224, 80, 0));
    pk_ad_end();
    gif_send();

    return gs_finish("gs_clut");
}
