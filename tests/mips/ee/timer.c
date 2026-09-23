/* timer: EE timer 0 through its registers (T0_COUNT/MODE/COMP at
 * 0x10000000/10/20) and the INTC status bit it raises. No interrupt is ever
 * taken: I_MASK stays 0.
 *
 *   count_ok     MODE = CUE (bus clock): COUNT reaches 100 within the poll -> 1
 *   count_inc    a later read is larger -> 1
 *   equf         COMP = 50, MODE = CUE|ZRET: EQUF (bit 10) sets -> 1
 *   zret         after the match the counter restarted from 0: COUNT < 50 -> 1
 *   istat_t0_off CMPE clear, so I_STAT.TIMER0 (bit 9) stays 0 -> 0
 *   equf_kept    MODE = 0 (stop): flags are not W1C'd by a 0 -> 1
 *   equf_w1c     MODE = EQUF clears it -> 0
 *   ovff         COUNT = ff00, MODE = CUE: OVFF (bit 11) sets after the wrap -> 1
 *   wrap         COUNT restarted from 0 -> < ff00 -> 1
 *   ovff_w1c     -> 0
 *   istat_t0     EQUF cleared first (the INTC request is the 0->1 edge of
 *                EQUF, and the free-running step 3 crossed COMP = 50 again
 *                after its wrap), then COMP = 40, MODE = CUE|CMPE: I_STAT
 *                bit 9 sets -> 1
 *   istat_w1c    writing bit 9 to I_STAT clears it -> 0
 *   mode_rb      MODE = CUE|CLKS 2 reads back 82 (low 10 bits) -> 82
 */
#include "ps2test.h"

#define T0_COUNT ((volatile u32*)0x10000000)
#define T0_MODE ((volatile u32*)0x10000010)
#define T0_COMP ((volatile u32*)0x10000020)
#define I_STAT ((volatile u32*)0x1000F000)
#define I_MASK ((volatile u32*)0x1000F010)

enum { ZRET = 0x40, CUE = 0x80, CMPE = 0x100, OVFE = 0x200, EQUF = 0x400, OVFF = 0x800, TIMER0 = 1u << 9 };

static void p(const char* n, u32 v) {
    sio_puts(n);
    sio_putc('=');
    sio_puthex(v, 8);
    sio_putc('\n');
}

int main(void) {
    u32 i, v;

    /* 1. free-running bus clock */
    *T0_MODE = 0;
    *T0_COUNT = 0;
    *T0_MODE = CUE;
    for (i = 0; i < 100000; ++i)
        if (*T0_COUNT >= 100) break;
    p("count_ok", i < 100000);
    v = *T0_COUNT;
    p("count_inc", *T0_COUNT > v);

    /* 2. compare + ZRET + EQUF */
    *T0_MODE = 0;
    *T0_MODE = EQUF | OVFF;
    *T0_COMP = 50;
    *T0_COUNT = 0;
    *T0_MODE = CUE | ZRET;
    for (i = 0; i < 100000; ++i)
        if (*T0_MODE & EQUF) break;
    p("equf", i < 100000);
    v = *T0_COUNT;
    p("zret", v < 50);
    p("istat_t0_off", (*I_STAT & TIMER0) != 0);
    *T0_MODE = 0;
    p("equf_kept", (*T0_MODE & EQUF) != 0);
    *T0_MODE = EQUF;
    p("equf_w1c", (*T0_MODE & EQUF) != 0);

    /* 3. overflow */
    *T0_COUNT = 0xFF00;
    *T0_MODE = CUE;
    for (i = 0; i < 100000; ++i)
        if (*T0_MODE & OVFF) break;
    p("ovff", i < 100000);
    v = *T0_COUNT;
    p("wrap", v < 0xFF00);
    *T0_MODE = 0;
    *T0_MODE = OVFF;
    p("ovff_w1c", (*T0_MODE & OVFF) != 0);

    /* 4. CMPE raises INTC TIMER0 (mask off, so no interrupt) */
    *I_STAT = TIMER0;
    *T0_MODE = EQUF | OVFF;
    *T0_COMP = 40;
    *T0_COUNT = 0;
    *T0_MODE = CUE | CMPE;
    for (i = 0; i < 100000; ++i)
        if (*I_STAT & TIMER0) break;
    p("istat_t0", i < 100000);
    *T0_MODE = 0;
    *T0_MODE = EQUF;
    *I_STAT = TIMER0;
    p("istat_w1c", (*I_STAT & TIMER0) != 0);

    /* 5. mode readback */
    *T0_MODE = CUE | 2;
    p("mode_rb", *T0_MODE & 0x3FF);
    *T0_MODE = 0;
    test_exit(0);
    return 0;
}
