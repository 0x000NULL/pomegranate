/* vu0_handshake: which COP2 instructions wait for a running VU0 micro
 * program (M8 lane L4). Prints results over SIO; the expected text
 * (bin/ee_vu0_handshake.expected) is derived by hand below.
 *
 * vu0_handshake.vsm spins after an M-bit pair until the EE clears VI01 - the
 * shape of Ratchet & Clank's VU0 streaming loop, which the EE feeds with
 * QMTC2/LQC2 and releases with a plain CTC2 while the program runs.
 *
 *  1. CFC2 (plain) right after VCALLMS does not wait: VI05 still 0000.
 *  2. QMTC2.I waits until VU0 executes the M-bit pair, not for the program
 *     end (which never comes without the EE): VI05 = 0055, VI07 = 0000 (the
 *     spin has not run yet), VPU_STAT bit 0 = 1.
 *  3. LQC2 does not wait: VI07 is still small (the program keeps spinning,
 *     it did not run to a cap) and VU0 is still running.
 *  4. A plain CTC2 VI01 = 0 releases the spin; VNOP (a macro operation)
 *     waits for the program to end: VPU_STAT bit 0 = 0.
 *  5. The program stored VF02 (from QMTC2.I) and VF03 (from LQC2) to VU0
 *     data quadwords 20 and 21.
 */
#include "vu_test.h"

extern u32 hs_code_start[], hs_code_end[];

static u32 q2[4] __attribute__((aligned(16))) = {0x11111111u, 0x22222222u, 0x33333333u, 0x44444444u};
static u32 q3[4] __attribute__((aligned(16))) = {0x55555555u, 0x66666666u, 0x77777777u, 0x88888888u};

static void put_q(const char* name, const volatile u32* p) {
    sio_puts(name);
    for (int i = 0; i < 4; ++i) {
        sio_putc(' ');
        sio_puthex(p[i], 8);
    }
    sio_putc('\n');
}

int main(void) {
    for (u32 i = 0; i < (u32)(hs_code_end - hs_code_start); ++i) VU0_MICRO[i] = hs_code_start[i];
    for (u32 i = 0; i < 8; ++i) VU0_DATA[20 * 4 + i] = 0;

    u32 vi5_plain, vi5_m, vi7_m, run_m, vi7_l, run_l, run_v;
    __asm__ volatile(
        "ctc2 $zero, $vi5\n\t"
        "lq $15, 0(%7)\n\t"      /* a numbered register: "$t0" is $12 to the assembler */
        "sync\n\t"
        "vcallms 0\n\t"
        "cfc2 %0, $vi5\n\t"      /* 1. plain: no wait */
        "qmtc2.i $15, $vf2\n\t"  /* 2. waits for the M bit */
        "cfc2 %1, $vi5\n\t"
        "cfc2 %2, $vi7\n\t"
        "cfc2 %3, $vi29\n\t"
        "lqc2 $vf3, 0(%8)\n\t"   /* 3. no wait */
        "cfc2 %4, $vi7\n\t"
        "cfc2 %5, $vi29\n\t"
        "ctc2 $zero, $vi1\n\t"   /* 4. release (plain) */
        "vnop\n\t"               /*    macro op: waits for the end */
        "cfc2 %6, $vi29\n\t"
        : "=&r"(vi5_plain), "=&r"(vi5_m), "=&r"(vi7_m), "=&r"(run_m), "=&r"(vi7_l), "=&r"(run_l), "=&r"(run_v)
        : "r"(q2), "r"(q3)
        : "$15", "memory");

    sio_puts("plain cfc2 after vcallms: vi05 ");
    sio_puthex(vi5_plain, 4);
    sio_puts("\nqmtc2.i: vi05 ");
    sio_puthex(vi5_m, 4);
    sio_puts(" vi07 ");
    sio_puthex(vi7_m, 4);
    sio_puts(" running ");
    sio_puthex(run_m & 1u, 1);
    sio_puts("\nlqc2: vi07 small ");
    sio_puthex(vi7_l < 0x40u ? 1u : 0u, 1);
    sio_puts(" running ");
    sio_puthex(run_l & 1u, 1);
    sio_puts("\nvnop: running ");
    sio_puthex(run_v & 1u, 1);
    sio_putc('\n');
    put_q("mem20", VU0_DATA + 20 * 4);
    put_q("mem21", VU0_DATA + 21 * 4);
    sio_puts("vu0_handshake: done\n");
    return 0;
}
