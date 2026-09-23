/* cop0: invariants of the COP0 state a program can observe without taking
 * an exception.
 *
 *   status     Status as handed over by the (HLE) kernel: cop0::STATUS_BOOT
 *              = 70010c01 (CU0-2, EIE, IM3|IM2, IE; EXL/ERL/BEV clear)
 *   prid       PRId = 00002e20 (implementation 0x2e, revision 0x20)
 *   count_inc  Count read twice with instructions in between increases -> 1
 *   status_ie  Status.IE at boot = 1
 *   di_eie     `di`/`ei` clear/set Status.EIE (bit 16), never IE (ps2tek):
 *              after `di` EIE = 0 while IE (di_ie) is still 1; ei_eie = 1
 *   ip7        Compare = Count + 300 with IM7 masked: Cause.IP7 (bit 15)
 *              becomes 1 when Count reaches Compare, no exception taken -> 1
 *   ip7_clr    writing Compare clears IP7 -> 0
 *   count_set  mtc0 Count = 0x1000; a read within 100 cycles -> 1
 *   config_k0  Config.K0 (bits 2..0) = 3 (kseg0 cached) from CONFIG_BOOT
 */
#include "ps2test.h"

static void p(const char* n, u32 v) {
    sio_puts(n);
    sio_putc('=');
    sio_puthex(v, 8);
    sio_putc('\n');
}

#define MFC0(reg)                                                   \
    ({                                                              \
        u32 v_;                                                     \
        __asm__ volatile("mfc0 %0, $" #reg : "=r"(v_));             \
        v_;                                                         \
    })
#define MTC0(reg, v) __asm__ volatile("mtc0 %0, $" #reg "\n\tsync.p" : : "r"(v))

int main(void) {
    u32 st = MFC0(12);
    p("status", st);
    p("prid", MFC0(15));
    u32 c1 = MFC0(9);
    sio_puts("");
    u32 c2 = MFC0(9);
    p("count_inc", c2 > c1);
    p("status_ie", st & 1);
    __asm__ volatile("di\n\tsync.p");
    p("di_eie", (MFC0(12) >> 16) & 1);
    p("di_ie", MFC0(12) & 1);
    __asm__ volatile("ei\n\tsync.p");
    p("ei_eie", (MFC0(12) >> 16) & 1);

    /* Compare -> Cause.IP7, with IM7 clear so nothing vectors. */
    MTC0(11, 0xFFFFFFFFu);
    u32 c = MFC0(9);
    MTC0(11, c + 300);
    u32 i;
    for (i = 0; i < 100000; ++i)
        if (MFC0(13) & (1u << 15)) break;
    p("ip7", i < 100000);
    MTC0(11, 0xFFFFFFFFu);
    p("ip7_clr", (MFC0(13) >> 15) & 1);

    MTC0(9, 0x1000);
    u32 r = MFC0(9);
    p("count_set", (r - 0x1000u) < 100u);
    p("config_k0", MFC0(16) & 7);
    test_exit(0);
    return 0;
}
