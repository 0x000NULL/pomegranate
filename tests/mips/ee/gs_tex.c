/* gs_tex: IMAGE uploads (PSMCT32 8x8, PSMCT16 4x4) and textured sprites:
 * UV (FST) and STQ coordinates, REPEAT and CLAMP, nearest and bilinear,
 * DECAL and MODULATE.
 *
 * Texture A (8x8 CT32, page 56): texel (x,y) = (32x, 32y, 128 or 255 on a
 * 1-texel checker, alpha 0x80). Texture B (4x4 CT16, page 57): texel (x,y)
 * = R 8x, G 8y, B 31 (5-bit), A bit 1.
 *
 * Expected picture (black background), all DECAL unless noted:
 *   (16,16)-(80,80)    A at 8x, nearest
 *   (96,16)-(160,80)   A repeated 4x4 (UV 0..32), nearest
 *   (176,16)-(240,80)  UV 0..16 with CLAMP: A at 4x in the top-left
 *                      quadrant, its last column/row stretched elsewhere
 *   (16,96)-(80,160)   A through STQ (S,T 0..1, Q 1), nearest
 *   (96,96)-(160,160)  A at 8x, bilinear (MMAG/MMIN linear)
 *   (176,96)-(240,160) B at 16x, nearest
 *   (16,176)-(80,216)  A MODULATE with vertex colour (128,64,255)
 */
#include "gs_test.h"

static u32 tex_a[64] __attribute__((aligned(16)));
static u16 tex_b[16] __attribute__((aligned(16)));

#define TA_BP TEX_BP(56)
#define TB_BP TEX_BP(57)

static void tex_sprite(u64 tex0, u64 clamp, u64 tex1, u32 x0, u32 y0, u32 x1, u32 y1, u32 u1, u32 v1, u32 prim,
                       u64 color) {
    pk_ad(R_TEX0_1, tex0);
    pk_ad(R_CLAMP_1, clamp);
    pk_ad(R_TEX1_1, tex1);
    pk_ad(R_PRIM, prim);
    pk_ad(R_RGBAQ, color);
    pk_ad(R_UV, uv(0, 0));
    pk_ad(R_XYZ2, xyz(x0, y0, 0));
    pk_ad(R_UV, uv(u1, v1));
    pk_ad(R_XYZ2, xyz(x1, y1, 0));
}

int main(void) {
    gs_display(PSM_CT32);

    for (u32 y = 0; y < 8; ++y)
        for (u32 x = 0; x < 8; ++x)
            tex_a[y * 8 + x] = (32 * x) | ((32 * y) << 8) | ((((x ^ y) & 1) ? 255u : 128u) << 16) | (0x80u << 24);
    for (u32 y = 0; y < 4; ++y)
        for (u32 x = 0; x < 4; ++x) tex_b[y * 4 + x] = (u16)((8 * x) | ((8 * y) << 5) | (31 << 10) | (1 << 15));

    gs_upload(tex_a, 16, TA_BP, 1, PSM_CT32, 0, 0, 8, 8);
    gs_upload(tex_b, 2, TB_BP, 1, PSM_CT16, 0, 0, 4, 4);

    const u64 ta = tex0_reg(TA_BP, 1, PSM_CT32, 3, 3, 1, 1, 0, 0, 0, 0, 0);
    const u64 ta_mod = tex0_reg(TA_BP, 1, PSM_CT32, 3, 3, 1, 0, 0, 0, 0, 0, 0);
    const u64 tb = tex0_reg(TB_BP, 1, PSM_CT16, 2, 2, 1, 1, 0, 0, 0, 0, 0);
    const u64 repeat = clamp_reg(0, 0, 0, 0, 0, 0);
    const u64 clamp = clamp_reg(1, 1, 0, 0, 0, 0);
    const u64 white = rgbaq(128, 128, 128, 0x80);
    const u32 sprite_uv = P_SPRITE | P_TME | P_FST;

    pk_reset();
    pk_ad_begin();
    pk_context(PSM_CT32, 0);
    pk_sprite(0, 0, SCR_W, SCR_H, 0, rgbaq(0, 0, 0, 0x80));
    pk_ad(R_TEXFLUSH, 0);
    pk_ad(R_TEXA, (u64)0 | ((u64)0x80 << 32));
    tex_sprite(ta, repeat, 0, 16, 16, 80, 80, 8, 8, sprite_uv, white);
    tex_sprite(ta, repeat, 0, 96, 16, 160, 80, 32, 32, sprite_uv, white);
    tex_sprite(ta, clamp, 0, 176, 16, 240, 80, 16, 16, sprite_uv, white);
    /* STQ: S,T = 0 -> 1, Q = 1 (RGBAQ carries Q = 1.0f) */
    pk_ad(R_TEX0_1, ta);
    pk_ad(R_CLAMP_1, repeat);
    pk_ad(R_TEX1_1, 0);
    pk_ad(R_PRIM, P_SPRITE | P_TME);
    pk_ad(R_RGBAQ, white);
    pk_ad(R_ST, 0);
    pk_ad(R_XYZ2, xyz(16, 96, 0));
    pk_ad(R_ST, (u64)0x3F800000u | ((u64)0x3F800000u << 32));
    pk_ad(R_XYZ2, xyz(80, 160, 0));
    /* bilinear */
    tex_sprite(ta, clamp, (1u << 5) | (1u << 6), 96, 96, 160, 160, 8, 8, sprite_uv, white);
    /* CT16 */
    tex_sprite(tb, repeat, 0, 176, 96, 240, 160, 4, 4, sprite_uv, white);
    /* MODULATE */
    tex_sprite(ta_mod, repeat, 0, 16, 176, 80, 216, 8, 8, sprite_uv, rgbaq(128, 64, 255, 0x80));
    pk_ad_end();
    gif_send();

    return gs_finish("gs_tex");
}
