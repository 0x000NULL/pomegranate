/* gs_fmt: a PSMCT16 frame buffer shown by the CRTC, REGLIST packets, and a
 * local->local BITBLT.
 *
 * Frame buffer: PSMCT16 at FBP 0, FBW 4 (256 wide), DISPFB2.PSM = CT16.
 * Colours are written as 8-bit and stored as 5-bit (low 3 bits dropped),
 * so the displayed values are multiples of 8.
 * Expected picture:
 *   background grey (96,96,96)
 *   red (200,40,40) square (16,16)-(80,80), drawn with a REGLIST packet
 *   green (40,200,40) square (96,16)-(160,80), REGLIST
 *   blue (40,40,200) square (176,16)-(240,80), A+D
 *   the rectangle (0,0)-(128,96) copied (TRXDIR 2, CT16 -> CT16) to (64,112):
 *   so grey, red and half of green reappear below, shifted by (+64,+112)
 */
#include "gs_test.h"

int main(void) {
    gs_display(PSM_CT16);

    pk_reset();
    pk_ad_begin();
    pk_context(PSM_CT16, 0);
    pk_sprite(0, 0, SCR_W, SCR_H, 0, rgbaq(96, 96, 96, 0x80));
    pk_ad(R_PRIM, P_SPRITE);
    pk_ad_end();
    /* REGLIST: NREG 3 {RGBAQ, XYZ2, XYZ2}, NLOOP 2 -> 6 doublewords. */
    pk_giftag(2, 0, 0, 0, 1, 3, 0x551);
    pk_u64(rgbaq(200, 40, 40, 0x80));
    pk_u64(xyz(16, 16, 0));
    pk_u64(xyz(80, 80, 0));
    pk_u64(rgbaq(40, 200, 40, 0x80));
    pk_u64(xyz(96, 16, 0));
    pk_u64(xyz(160, 80, 0));
    /* A+D again: blue, then the copy. */
    pk_ad_begin();
    pk_sprite(176, 16, 240, 80, 0, rgbaq(40, 40, 200, 0x80));
    pk_ad(R_BITBLTBUF, bitbltbuf(0, 4, PSM_CT16, 0, 4, PSM_CT16));
    pk_ad(R_TRXPOS, trxpos(0, 0, 64, 112));
    pk_ad(R_TRXREG, trxreg(128, 96));
    pk_ad(R_TRXDIR, 2);
    pk_ad_end();
    gif_send();

    return gs_finish("gs_fmt");
}
