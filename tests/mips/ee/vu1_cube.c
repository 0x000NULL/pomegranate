/* vu1_cube: a Gouraud-shaded cube transformed by VU1 and drawn over PATH1
 * (M5). Everything goes through one VIF1 DMA packet (channel 1, normal):
 *   DIRECT     GS context (CT32 frame, Z24, clear to dark grey with Z 0,
 *              then XYOFFSET (1920, 1936) and ZTST GEQUAL)
 *   MPG        vu1_cube.vsm to VU1 micro memory 0
 *   STCYCL 1,1 / BASE 0 / OFFSET 0x100 (double buffer) / STROW (0,0,0,1) /
 *   STMASK 0x40404040 (lane w of every row from ROW)
 *   batch A    UNPACK V4-32 (tag, matrix, params), S-32 (count), V3-16
 *              masked (positions), V4-8 USN (colours), all FLG; MSCAL 0
 *   batch B    the same unpacks into the other buffer; MSCNT (the program
 *              continues at TPC, which branches back to the start)
 *   FLUSH      waits for VU1 and PATH1
 *
 * Expected picture (256x224): dark grey background; a cube of side 100
 * centred on screen, rotated 35 degrees about Y and 25 about X (the viewer
 * looks slightly down onto it and at its left side), perspective with the
 * eye 300 units away. Three faces are visible: the top face (+y corners,
 * yellow/white/green tints), the front face (+z, blue-ish) and the left
 * face (-x, darker); every vertex colour is (x>0 ? 255 : 40, y>0 ? 255 : 40,
 * z>0 ? 255 : 60), Gouraud-interpolated, so each face shows a gradient
 * between its corners' colours. Z (1/W) hides the back faces. Batch A draws
 * the -z, +z and -x faces, batch B the +x, -y and +y faces.
 */
#include "vu_test.h"

extern u32 vu1_cube_start[], vu1_cube_end[];

#define N_BATCH 18
#define CUBE_S 50

/* Faces as quads of corner indices (bit 0 = +x, bit 1 = +y, bit 2 = +z). */
static const u8 kFaces[6][4] = {
    {0, 1, 3, 2}, {4, 5, 7, 6}, {0, 2, 6, 4}, {1, 3, 7, 5}, {0, 1, 5, 4}, {2, 3, 7, 6},
};

static short g_pos[36][3];
static u8 g_col[36][4];

static void build_cube(void) {
    unsigned n = 0;
    for (int f = 0; f < 6; ++f) {
        const u8 tri[6] = {kFaces[f][0], kFaces[f][1], kFaces[f][2], kFaces[f][0], kFaces[f][2], kFaces[f][3]};
        for (int k = 0; k < 6; ++k, ++n) {
            const u8 c = tri[k];
            g_pos[n][0] = (c & 1) ? CUBE_S : -CUBE_S;
            g_pos[n][1] = (c & 2) ? CUBE_S : -CUBE_S;
            g_pos[n][2] = (c & 4) ? CUBE_S : -CUBE_S;
            g_col[n][0] = (c & 1) ? 255 : 40;
            g_col[n][1] = (c & 2) ? 255 : 40;
            g_col[n][2] = (c & 4) ? 255 : 60;
            g_col[n][3] = 0x80;
        }
    }
}

/* Rotation R = Ry(35) * Rx(25); columns c0..c2 with w = R row 2 (W = z' +
 * 300), c3 = (0, 0, 0, 300). */
static const float kCols[4][4] = {
    {0.819152f, 0.000000f, -0.573576f, -0.573576f},
    {0.242404f, 0.906308f, 0.346189f, 0.346189f},
    {0.519837f, -0.422618f, 0.742404f, 0.742404f},
    {0.0f, 0.0f, 0.0f, 300.0f},
};

static void batch(unsigned first, int cnt) {
    /* header: tag, c0..c3, params */
    vb_w(VIF_UNPACK(UNPACK_V4, UNPACK_32, 0, 6, UNPACK_FLG | 0));
    const u64 tag = (u64)N_BATCH | (1ull << 15) | (1ull << 46) | ((u64)(P_TRI | P_IIP) << 47) | (2ull << 60);
    vb_w((u32)tag);
    vb_w((u32)(tag >> 32));
    vb_w(0x51);
    vb_w(0);
    for (int c = 0; c < 4; ++c)
        for (int k = 0; k < 4; ++k) vb_w(f2u(kCols[c][k]));
    vb_w(f2u(180.0f));
    vb_w(f2u(-180.0f));
    vb_w(f2u(1073741824.0f));
    vb_w(f2u(2048.0f));
    /* count */
    vb_w(VIF_UNPACK(UNPACK_S, UNPACK_32, 0, 1, UNPACK_FLG | 6));
    vb_w(N_BATCH);
    /* positions: V3-16 signed, w from ROW */
    vb_w(VIF_UNPACK(UNPACK_V3, UNPACK_16, 1, N_BATCH, UNPACK_FLG | 7));
    vb_bytes(g_pos[first], N_BATCH * 6);
    /* colours: V4-8 unsigned */
    vb_w(VIF_UNPACK(UNPACK_V4, UNPACK_8, 0, N_BATCH, UNPACK_FLG | UNPACK_USN | (7 + N_BATCH)));
    vb_bytes(g_col[first], N_BATCH * 4);
    vb_w(cnt ? VIF_MSCNT : VIF_MSCAL(0));
}

int main(void) {
    gs_display(PSM_CT32);
    build_cube();

    vb_reset();
    /* GS setup over PATH2 */
    pk_reset();
    pk_ad_begin();
    pk_context(PSM_CT32, 1);
    pk_sprite(0, 0, SCR_W, SCR_H, 0, rgbaq(48, 48, 56, 0x80));
    pk_ad(R_XYOFFSET_1, (u64)((2048 - 128) * 16) | ((u64)((2048 - 112) * 16) << 32));
    pk_ad(R_TEST_1, test_reg(0, 1, 0, 0, 1, 2));
    pk_ad_end();
    vb_direct_pkt(0);
    /* microcode and VIF state */
    vb_mpg(vu1_cube_start, vu1_cube_end, 0);
    vb_w(VIF_STCYCL(1, 1));
    vb_w(VIF_BASE(0));
    vb_w(VIF_OFFSET(0x100));
    vb_row(0, 0, 0, 1);
    vb_mask(0x40404040u);
    batch(0, 0);
    batch(N_BATCH, 1);
    vb_w(VIF_FLUSH);
    vif_send(1);

    return gs_finish("vu1_cube");
}
