/* handlers: INTC handler chains on T0 (line 9) through the HLE kernel (M2).
 * The rounds mirror ps2autotests kernel/ee/interrupt/intc_order (hardware
 * rows: push back 1,2,3; push front 3,2,1; mixed 4,2,1,3; relative 1,4,2,3;
 * remove 1,3; a handler returning -1 cancels the rest of the chain), plus
 * Enable/DisableIntcHandler. One T0 compare interrupt per round; the whole
 * chain runs before main resumes, so the order is read after the first
 * handler has recorded itself.
 */
#include "ps2test.h"

#define T0_COUNT ((volatile u32*)0x10000000)
#define T0_MODE ((volatile u32*)0x10000010)
#define T0_COMP ((volatile u32*)0x10000020)
#define I_STAT ((volatile u32*)0x1000F000)

enum { CUE = 0x80, CMPE = 0x100, EQUF = 0x400, OVFF = 0x800, TIMER0 = 1u << 9, INTC_TIM0 = 9 };

PS2TEST_DEFINE_THREAD_ROOT(thread_root);

static volatile u32 seq_n;
static volatile u32 cause_seen;
static u32 seq[16];
static int ids[8];
static int nids;

#define HANDLER(n, rv)                       \
    static int h##n(int cause) {             \
        cause_seen = (u32)cause;             \
        if (seq_n < 16) seq[seq_n++] = n;    \
        ExitHandler();                       \
        return rv;                           \
    }

HANDLER(1, 0)
HANDLER(2, 0)
HANDLER(3, 0)
HANDLER(4, 0)

static int h2_cancel(int cause) {
    cause_seen = (u32)cause;
    if (seq_n < 16) seq[seq_n++] = 2;
    ExitHandler();
    return -1;
}

static void add(int (*fn)(int), int next) { ids[nids++] = EE_SYSCALL3(NR_AddIntcHandler, INTC_TIM0, fn, next); }

static void arm_t0(void) {
    *T0_MODE = 0;
    *T0_MODE = EQUF | OVFF;
    *I_STAT = TIMER0;
    *T0_COMP = 200;
    *T0_COUNT = 0;
    *T0_MODE = CUE | CMPE;
}

static void run_round(const char* name) {
    u32 spins = 0, i;
    sio_puts(name);
    sio_puts(": ");
    seq_n = 0;
    arm_t0();
    while (seq_n == 0 && spins < 1000000) ++spins;
    *T0_MODE = 0;
    *T0_MODE = EQUF | OVFF;
    if (seq_n == 0) sio_puts("timeout");
    for (i = 0; i < seq_n; ++i) {
        if (i) sio_puts(", ");
        sio_putdec((s32)seq[i]);
    }
    sio_putc('\n');
    for (i = 0; i < (u32)nids; ++i) EE_SYSCALL2(NR_RemoveIntcHandler, INTC_TIM0, ids[i]);
    nids = 0;
}

int main(void) {
    ps2test_setup_thread(thread_root);
    ps2test_kv("enable intc", EE_SYSCALL1(NR_EnableIntc, INTC_TIM0));
    {
        u32 st;
        __asm__ volatile("mfc0 %0, $12" : "=r"(st));
        st |= 0x10401u; /* EIE | IM2 | IE */
        __asm__ volatile("mtc0 %0, $12\n\tsync.p\n\tei" : : "r"(st));
    }

    add(h1, -1);
    add(h2, -1);
    add(h3, -1);
    run_round("push back");
    ps2test_kv("cause", (s32)cause_seen);

    add(h1, 0);
    add(h2, 0);
    add(h3, 0);
    run_round("push front");

    add(h1, -1);
    add(h2, 0);
    add(h3, -1);
    add(h4, 0);
    run_round("mixed front back");

    add(h1, -1);
    add(h2, -1);
    add(h3, -1);
    add(h4, ids[1]);
    run_round("relative");

    add(h1, -1);
    add(h2, -1);
    add(h3, -1);
    EE_SYSCALL2(NR_RemoveIntcHandler, INTC_TIM0, ids[1]);
    ids[1] = ids[2];
    nids = 2;
    run_round("remove");

    add(h1, -1);
    add(h2_cancel, -1);
    add(h3, -1);
    run_round("cancel");

    add(h1, -1);
    add(h2, -1);
    add(h3, -1);
    EE_SYSCALL1(NR_DisableIntcHandler, ids[1]);
    run_round("disable");

    add(h1, -1);
    add(h2, -1);
    add(h3, -1);
    EE_SYSCALL1(NR_DisableIntcHandler, ids[1]);
    EE_SYSCALL1(NR_EnableIntcHandler, ids[1]);
    run_round("enable");

    EE_SYSCALL1(NR_DisableIntc, INTC_TIM0);
    test_exit(0);
    return 0;
}
