/* vu0_micro: VU0 micro mode from the EE (M5). Prints results over SIO; the
 * expected text (bin/ee_vu0_micro.expected) is computed by hand below.
 *
 *  1. VIF0 MPG (DMA channel 0) uploads vu0_micro.vsm to VU0 micro memory 0.
 *  2. VCALLMS 0: a 4x4 matrix transform of 4 vertices (MULA/MADDA/MADD
 *     broadcasts, LQI/SQI, IBNE loop). VPU_STAT bit 0 is 1 right after the
 *     call (the program runs ~40 cycles) and 0 after waiting.
 *     c0 = (2,0,0,0) c1 = (0,3,0,0) c2 = (0,0,4,0) c3 = (10,20,30,1) so
 *     out = (2x+10, 3y+20, 4z+30, 1):
 *       (1,2,3)      -> (12, 26, 42, 1)   41400000 41d00000 42280000 3f800000
 *       (-1,0,5)     -> (8, 20, 50, 1)    41000000 41a00000 42480000 3f800000
 *       (.5,.25,-2)  -> (11, 20.75, 22, 1) 41300000 41a60000 41b00000 3f800000
 *       (100,-100,0) -> (210, -280, 30, 1) 43520000 c38c0000 41f00000 3f800000
 *  3. CTC2 CMSAR0 + VCALLMSR: DIV 9/4 = 2.25, SQRT 16 = 4, RSQRT 2/sqrt(16) =
 *     0.5 through Q with WAITQ; QMFC2.I of VF08 right after the call waits
 *     for the program (interlock) and reads (2.25, 4, 0.5, 0) =
 *     40100000 40800000 3f000000 00000000. CLIP of (3,-5,1) against |w| = 2
 *     sets +x (bit 0) and -y (bit 3): FCGET = 009.
 *  4. VU1 register window: a VU0 program writes 0x1234 to VU1 VI05 (ISW at
 *     0x425) and VU0 mem[16] to VU1 VF10 (SQ at 0x40A); CTC2 CMSAR1 = 0 runs
 *     a VU1 program (copied by the EE straight into VU1 micro memory) that
 *     writes VI05 and VF10 to VU1 data memory: 00001234, 11111111 22222222
 *     33333333 44444444.
 *  5. FBRST RS0 (CTC2 vi28 = 2) resets VU0: VI01 reads 1234 before and 0000
 *     after.
 */
#include "vu_test.h"

extern u32 vu0_code_start[], vu0_code_end[], vu0_fdiv_entry[], vu0_win_entry[];
extern u32 vu1_read_start[], vu1_read_end[];


static void put_vf(const volatile u32* p) {
    for (int i = 0; i < 4; ++i) {
        sio_putc(' ');
        sio_puthex(p[i], 8);
    }
    sio_putc('\n');
}

static void set_q(unsigned q, u32 x, u32 y, u32 z, u32 w) {
    VU0_DATA[q * 4 + 0] = x;
    VU0_DATA[q * 4 + 1] = y;
    VU0_DATA[q * 4 + 2] = z;
    VU0_DATA[q * 4 + 3] = w;
}

int main(void) {
    /* 1. upload through VIF0 */
    vb_reset();
    vb_mpg(vu0_code_start, vu0_code_end, 0);
    vif_send(0);

    /* 2. matrix */
    set_q(0, f2u(2.0f), 0, 0, 0);
    set_q(1, 0, f2u(3.0f), 0, 0);
    set_q(2, 0, 0, f2u(4.0f), 0);
    set_q(3, f2u(10.0f), f2u(20.0f), f2u(30.0f), f2u(1.0f));
    set_q(4, f2u(1.0f), f2u(2.0f), f2u(3.0f), f2u(1.0f));
    set_q(5, f2u(-1.0f), 0, f2u(5.0f), f2u(1.0f));
    set_q(6, f2u(0.5f), f2u(0.25f), f2u(-2.0f), f2u(1.0f));
    set_q(7, f2u(100.0f), f2u(-100.0f), 0, f2u(1.0f));
    __asm__ volatile("sync\n\tvcallms 0" ::: "memory");
    const u32 running = vpu_stat() & 1u;
    vu_wait(0);
    sio_puts("vcallms: running ");
    sio_puthex(running, 1);
    sio_puts(" after wait ");
    sio_puthex(vpu_stat() & 1u, 1);
    sio_putc('\n');
    for (int i = 0; i < 4; ++i) {
        sio_puts("out");
        sio_putc((char)('0' + i));
        put_vf(VU0_DATA + (8 + i) * 4);
    }

    /* 3. FDIV / interlock / CLIP */
    set_q(12, f2u(9.0f), f2u(4.0f), f2u(16.0f), f2u(2.0f));
    set_q(13, f2u(3.0f), f2u(-5.0f), f2u(1.0f), f2u(2.0f));
    set_q(14, 0, 0, 0, 0);
    const u32 fdiv_pc = (u32)(vu0_fdiv_entry - vu0_code_start) / 2;
    u32 q[4] __attribute__((aligned(16)));
    __asm__ volatile(
        "ctc2 %1, $vi27\n\t"
        "vcallmsr $vi27\n\t"
        "qmfc2.i $t0, $vf8\n\t"
        "sq $t0, 0(%0)\n\t" ::"r"(q),
        "r"(fdiv_pc)
        : "t0", "memory");
    sio_puts("qmfc2.i vf08");
    put_vf(q);
    vu_wait(0);
    sio_puts("mem14");
    put_vf(VU0_DATA + 14 * 4);
    sio_puts("fcget ");
    sio_puthex(VU0_DATA[15 * 4] & 0xFFFu, 3);
    sio_putc('\n');

    /* 4. VU1 register window */
    for (u32 i = 0; i < (u32)(vu1_read_end - vu1_read_start); ++i) VU1_MICRO[i] = vu1_read_start[i];
    set_q(16, 0x11111111u, 0x22222222u, 0x33333333u, 0x44444444u);
    const u32 win_pc = (u32)(vu0_win_entry - vu0_code_start) / 2;
    __asm__ volatile("ctc2 %0, $vi27\n\tvcallmsr $vi27" ::"r"(win_pc) : "memory");
    vu_wait(0);
    __asm__ volatile("ctc2 $zero, $vi31" ::: "memory");
    vu_wait(1);
    sio_puts("vu1 vi05 ");
    sio_puthex(VU1_DATA[0], 8);
    sio_puts("\nvu1 vf10");
    put_vf(VU1_DATA + 4);

    /* 5. FBRST reset of VU0 */
    u32 vi1_before, vi1_after;
    __asm__ volatile("cfc2 %0, $vi1" : "=r"(vi1_before));
    __asm__ volatile("ctc2 %0, $vi28" ::"r"(2u) : "memory");
    __asm__ volatile("cfc2 %0, $vi1" : "=r"(vi1_after));
    sio_puts("fbrst: vi01 ");
    sio_puthex(vi1_before, 4);
    sio_puts(" -> ");
    sio_puthex(vi1_after, 4);
    sio_puts("\nvu0_micro: done\n");
    return 0;
}
