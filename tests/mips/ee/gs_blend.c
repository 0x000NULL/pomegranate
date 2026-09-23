/* gs_blend: alpha blending (Cs/Cd/As/FIX), alpha test, depth test on a
 * PSMZ24 buffer with GEQUAL (as Disgaea uses), FBMSK.
 *
 * Background: four 64-pixel vertical bands black, red, green, white
 * (z = 0 written).
 * Expected picture:
 *   y 16..60   blue (0,0,255) with As 0x40 over every band:
 *              ((Cs - Cd) * As >> 7) + Cd, i.e. a 50% blue tint
 *   y 70..110  yellow (255,255,0) * FIX 0x20 (25%) + Cd, clamped
 *   y 120..150 alpha test GEQUAL 0x40: a magenta sprite (A 0x20) at x 0..128
 *              fails (KEEP: bands unchanged), a cyan one (A 0x60) at
 *              x 128..256 passes
 *   y 160..210 depth: red z=1000 at x 16..120 (ALWAYS, writes Z), then
 *              GEQUAL: green z=500 at x 60..180 only outside the red, blue
 *              z=2000 at x 100..140 everywhere
 *   x 200..250, y 160..210: white with FBMSK 0x00FF00FF: only G (and A)
 *              change, R and B keep the band colour
 */
#include "gs_test.h"

int main(void) {
    gs_display(PSM_CT32);

    pk_reset();
    pk_ad_begin();
    pk_context(PSM_CT32, 1);
    pk_sprite(0, 0, 64, SCR_H, 0, rgbaq(0, 0, 0, 0x80));
    pk_sprite(64, 0, 128, SCR_H, 0, rgbaq(255, 0, 0, 0x80));
    pk_sprite(128, 0, 192, SCR_H, 0, rgbaq(0, 255, 0, 0x80));
    pk_sprite(192, 0, 256, SCR_H, 0, rgbaq(255, 255, 255, 0x80));

    /* blend: (Cs - Cd) * As + Cd */
    pk_ad(R_ALPHA_1, alpha_reg(0, 1, 0, 1, 0));
    pk_ad(R_PRIM, P_SPRITE | P_ABE);
    pk_ad(R_RGBAQ, rgbaq(0, 0, 255, 0x40));
    pk_ad(R_XYZ2, xyz(0, 16, 0));
    pk_ad(R_XYZ2, xyz(256, 60, 0));
    /* additive: Cs * FIX + Cd */
    pk_ad(R_ALPHA_1, alpha_reg(0, 2, 2, 1, 0x20));
    pk_ad(R_PRIM, P_SPRITE | P_ABE);
    pk_ad(R_RGBAQ, rgbaq(255, 255, 0, 0x80));
    pk_ad(R_XYZ2, xyz(0, 70, 0));
    pk_ad(R_XYZ2, xyz(256, 110, 0));

    /* alpha test GEQUAL 0x40, AFAIL KEEP */
    pk_ad(R_TEST_1, test_reg(1, 5, 0x40, 0, 1, 1));
    pk_sprite(0, 120, 128, 150, 0, rgbaq(255, 0, 255, 0x20));
    pk_sprite(128, 120, 256, 150, 0, rgbaq(0, 255, 255, 0x60));

    /* depth */
    pk_ad(R_TEST_1, test_reg(0, 1, 0, 0, 1, 1));
    pk_sprite(16, 160, 120, 210, 1000, rgbaq(255, 0, 0, 0x80));
    pk_ad(R_TEST_1, test_reg(0, 1, 0, 0, 1, 2));
    pk_sprite(60, 160, 180, 210, 500, rgbaq(0, 255, 0, 0x80));
    pk_sprite(100, 160, 140, 210, 2000, rgbaq(0, 0, 255, 0x80));

    /* FBMSK */
    pk_ad(R_TEST_1, test_reg(0, 1, 0, 0, 1, 1));
    pk_ad(R_FRAME_1, frame_reg(0, 4, PSM_CT32, 0x00FF00FFu));
    pk_sprite(200, 160, 250, 210, 0, rgbaq(255, 255, 255, 0x80));
    pk_ad(R_FRAME_1, frame_reg(0, 4, PSM_CT32, 0));
    pk_ad_end();
    gif_send();

    return gs_finish("gs_blend");
}
