/* vbon_poll: a vsync wait that polls I_STAT.VBON while interrupts are
 * enabled and a VBON handler chain is installed (M8 lane V).
 *
 * The loop is the one GTA III / Vice City / San Andreas and Bully run
 * (BLOCKERS B3; runs/laneV/evidence.md): W1C I_STAT.VBON, spin until
 * I_STAT.VBON reads 1, W1C it again. The newer form brackets both
 * acknowledges with DI/EI. Each program-visible rule:
 *
 *   plain poll        the poll sees VBON on 3 consecutive vblanks (exits
 *                     3/3) and the installed handler still runs once per
 *                     vblank (handler runs 3)
 *   di-bracketed poll the same, and the handler never runs between the DI
 *                     and the EI (in critical section 0)
 *   no handler        VBON enabled in I_MASK with no handler registered:
 *                     the poll still sees it (exits 3/3)
 *   masked            VBON disabled in I_MASK: the poll sees it
 *   handler, no poll  a handler-registered line is still acknowledged by
 *                     the kernel: when the handler has run, I_STAT.VBON
 *                     reads 0 (i_stat vbon 0)
 */
#include "ps2test.h"

#define I_STAT ((volatile u32*)0x1000F000)

enum { INTC_VBON = 2, VBON = 1u << INTC_VBON, EIE = 0x10000u, ROUNDS = 3 };
/* About five frames of polling (~6 instructions per iteration). */
#define POLL_LIMIT 4000000u

PS2TEST_DEFINE_THREAD_ROOT(thread_root);

static volatile u32 handler_runs;
static volatile u32 in_critical;
static volatile u32 ran_in_critical;

static int vbon_handler(int cause) {
    (void)cause;
    ++handler_runs;
    if (in_critical) ++ran_in_critical;
    ExitHandler();
    return 0;
}

/* libkernel DI(): retry until Status.EIE reads 0; 1 if it was set. */
static int di(void) {
    u32 st;
    __asm__ volatile("mfc0 %0, $12" : "=r"(st));
    if (!(st & EIE)) return 0;
    do {
        __asm__ volatile("di\n\tsync.p\n\tmfc0 %0, $12" : "=r"(st)::"memory");
    } while (st & EIE);
    return 1;
}

static void ei(void) { __asm__ volatile("ei" ::: "memory"); }

static void ack_vbon(int bracketed) {
    if (bracketed) {
        const int was = di();
        in_critical = 1;
        *I_STAT = VBON;
        __asm__ volatile("sync" ::: "memory");
        in_critical = 0;
        if (was) ei();
    } else {
        *I_STAT = VBON;
    }
}

/* One vsync wait; 1 when the poll saw VBON. */
static int sync_v(int bracketed) {
    u32 n = 0;
    ack_vbon(bracketed);
    while (!(*I_STAT & VBON))
        if (++n > POLL_LIMIT) return 0;
    ack_vbon(bracketed);
    return 1;
}

static void settle(void) {
    volatile u32 i;
    for (i = 0; i < 2000; ++i) {
    }
}

static void run_round(const char* name, int bracketed, int report_handler) {
    u32 exits = 0, i, runs0;
    settle();
    runs0 = handler_runs;
    ran_in_critical = 0;
    for (i = 0; i < ROUNDS; ++i) exits += (u32)sync_v(bracketed);
    settle();
    sio_puts(name);
    sio_puts(": exits ");
    sio_putdec((s32)exits);
    sio_puts("/3");
    if (report_handler) {
        sio_puts(", handler runs ");
        sio_putdec((s32)(handler_runs - runs0));
    }
    if (bracketed) {
        sio_puts(", in critical section ");
        sio_putdec((s32)ran_in_critical);
    }
    sio_putc('\n');
}

int main(void) {
    int id;
    ps2test_setup_thread(thread_root);
    id = EE_SYSCALL3(NR_AddIntcHandler, INTC_VBON, vbon_handler, 0);
    ps2test_kv("add handler", id >= 0);
    ps2test_kv("enable vbon", EE_SYSCALL1(NR_EnableIntc, INTC_VBON));
    {
        u32 st;
        __asm__ volatile("mfc0 %0, $12" : "=r"(st));
        st |= 0x10401u; /* EIE | IM2 | IE */
        __asm__ volatile("mtc0 %0, $12\n\tsync.p\n\tei" : : "r"(st));
    }

    run_round("plain poll", 0, 1);
    run_round("di-bracketed poll", 1, 1);

    EE_SYSCALL2(NR_RemoveIntcHandler, INTC_VBON, id);
    run_round("no handler", 0, 0);

    EE_SYSCALL1(NR_DisableIntc, INTC_VBON);
    run_round("masked", 0, 0);

    id = EE_SYSCALL3(NR_AddIntcHandler, INTC_VBON, vbon_handler, 0);
    EE_SYSCALL1(NR_EnableIntc, INTC_VBON);
    {
        const u32 runs0 = handler_runs;
        u32 n = 0;
        while (handler_runs == runs0 && n < POLL_LIMIT) ++n;
        sio_puts("handler, no poll: runs ");
        sio_putdec((s32)(handler_runs != runs0));
        sio_puts(", i_stat vbon ");
        sio_putdec((s32)((*I_STAT & VBON) != 0));
        sio_putc('\n');
    }
    EE_SYSCALL2(NR_RemoveIntcHandler, INTC_VBON, id);
    EE_SYSCALL1(NR_DisableIntc, INTC_VBON);
    test_exit(0);
    return 0;
}
