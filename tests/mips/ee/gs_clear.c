/* gs_clear: untextured flat sprites, SCISSOR and XYOFFSET (PATH3, normal
 * mode DMA, PACKED A+D).
 *
 * Expected picture (256x224, CT32):
 *   background (0,0)-(256,224) dark blue (0,0,64)
 *   red   (8,8)-(120,104)      green (136,8)-(248,104)
 *   blue  (8,120)-(120,216)    white (136,120)-(248,216)
 *   a yellow band y 150..169 drawn over the full width but scissored to
 *     x 64..191 (so it covers the right part of blue and the left of white)
 *   a magenta 16x16 square at window (100,10): primitive (1100,1010) with
 *     XYOFFSET (1000,1000) - inside the red rectangle
 * Sprite right/bottom edges are exclusive.
 */
#include "gs_test.h"

int main(void) {
    gs_display(PSM_CT32);

    pk_reset();
    pk_ad_begin();
    pk_context(PSM_CT32, 0);
    pk_sprite(0, 0, SCR_W, SCR_H, 0, rgbaq(0, 0, 64, 0x80));
    pk_sprite(8, 8, 120, 104, 0, rgbaq(255, 0, 0, 0x80));
    pk_sprite(136, 8, 248, 104, 0, rgbaq(0, 255, 0, 0x80));
    pk_sprite(8, 120, 120, 216, 0, rgbaq(0, 0, 255, 0x80));
    pk_sprite(136, 120, 248, 216, 0, rgbaq(255, 255, 255, 0x80));
    /* scissored band */
    pk_ad(R_SCISSOR_1, scissor(64, 191, 0, SCR_H - 1));
    pk_sprite(0, 150, SCR_W, 170, 0, rgbaq(255, 255, 0, 0x80));
    /* offset square */
    pk_ad(R_SCISSOR_1, scissor(0, SCR_W - 1, 0, SCR_H - 1));
    pk_ad(R_XYOFFSET_1, (u64)(1000 * 16) | ((u64)(1000 * 16) << 32));
    pk_sprite(1100, 1010, 1116, 1026, 0, rgbaq(255, 0, 255, 0x80));
    pk_ad_end();
    gif_send();

    return gs_finish("gs_clear");
}
