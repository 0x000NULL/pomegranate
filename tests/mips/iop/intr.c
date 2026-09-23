/* A timer interrupt on the HLE kernel: timrman allocates a 32-bit hardware
 * timer (T4: threadman owns T5), its compare interrupt fires every 1 ms
 * (36864 ticks of the 36.864 MHz clock) into a handler registered with
 * RegisterIntrHandler + EnableIntr; the handler counts to 5, wakes the main
 * thread with iSignalSema and returns 0 (the line stays masked). Also:
 * QueryIntrContext in and out of the handler, CpuSuspendIntr nesting. */
#include "irx_imports.h"

IRX_ID("iop_intr", 1, 1);

static int g_sema;
static int g_ticks;
static int g_in_intr = -1;

static int timer_handler(void *arg) {
    int *ticks = (int *)arg;
    g_in_intr = QueryIntrContext();
    (*ticks)++;
    if (*ticks == 5) {
        iSignalSema(g_sema);
        return 0;
    }
    return 1;
}

int _start(int argc, char *argv[]) {
    iop_sema_t s;
    int timid, irq, st, a, b, r1, r2;
    (void)argc;
    (void)argv;
    printf("-- TEST BEGIN\n");
    s.attr = 0;
    s.option = 0;
    s.initial = 0;
    s.max = 1;
    g_sema = CreateSema(&s);

    timid = AllocHardTimer(1, 32, 1);
    printf("alloc: %s\n", timid > 0 ? "ok" : "failed");
    irq = GetHardTimerIntrCode(timid);
    printf("timer irq: %d\n", irq);

    CpuSuspendIntr(&st);
    printf("register: %d\n", RegisterIntrHandler(irq, 1, timer_handler, &g_ticks));
    SetTimerCompare(timid, 36864);
    SetTimerMode(timid, 0x58); /* ZRET | compare interrupt | repeat */
    printf("enable: %d\n", EnableIntr(irq));
    CpuResumeIntr(st);

    WaitSema(g_sema);
    printf("ticks: %d, handler saw intr context %d, thread sees %d\n", g_ticks, g_in_intr, QueryIntrContext());
    SetTimerMode(timid, 0);
    printf("release: %d\n", ReleaseIntrHandler(irq));
    printf("release again: %d\n", ReleaseIntrHandler(irq));
    printf("free: %d\n", FreeHardTimer(timid));

    r1 = CpuSuspendIntr(&a);
    r2 = CpuSuspendIntr(&b);
    CpuResumeIntr(b);
    CpuResumeIntr(a);
    printf("suspend: %d state %d, again: %d state %d\n", r1, a, r2, b);

    DeleteSema(g_sema);
    printf("-- TEST END\n");
    return TEST_MODULE_NO_RESIDENT_END;
}
