/* sleep: SleepThread / WakeupThread / CancelWakeupThread counts, then the
 * idle EE woken by an interrupt handler (M2).
 *
 *   - WakeupThread(self) -> -1; CancelWakeupThread(self) -> 0 (old count)
 *   - WakeupThread of a READY thread -> its id, wakeupCount++ (hardware:
 *     wakeup.expected "wakeup after start: ... wakeup count: 1")
 *   - CancelWakeupThread -> the old count, zeroed
 *   - SleepThread with wakeupCount > 0 returns at once with the thread id
 *     (hardware: sleep.expected); with 0 it blocks (waitType 1)
 *   - WakeupThread of a sleeping higher-priority thread makes it run at
 *     once; the woken SleepThread returns the thread id
 *   - main sleeps with nothing runnable: the EE parks (idle) until a T0
 *     compare interrupt runs a handler registered with AddIntcHandler that
 *     does iWakeupThread(main) + ExitHandler(); COP0 Count shows the time
 *     the idle path skipped ("count jumped: yes" = delta >= the T0 period)
 */
#include "ps2test.h"

#define T0_COUNT ((volatile u32*)0x10000000)
#define T0_MODE ((volatile u32*)0x10000010)
#define T0_COMP ((volatile u32*)0x10000020)
#define I_STAT ((volatile u32*)0x1000F000)

enum { CUE = 0x80, CMPE = 0x100, EQUF = 0x400, OVFF = 0x800, TIMER0 = 1u << 9, INTC_TIM0 = 9 };

PS2TEST_DEFINE_THREAD_ROOT(thread_root);
PS2TEST_THREAD_STACK(stack_l, 4096);

static int id_l;
static volatile u32 irq_ran, irq_ret;

static int t0_handler(int cause) {
    (void)cause;
    *T0_MODE = *T0_MODE; /* W1C the set flags (write back what was read) */
    irq_ret = (u32)EE_SYSCALL1(NR_iWakeupThread, 1);
    irq_ran++;
    ExitHandler();
    return 0;
}

static void thread_l(void* arg) {
    int r;
    (void)arg;
    r = EE_SYSCALL0(NR_SleepThread);
    ps2test_kv("L: sleep returned ok", r == id_l);
    ps2test_print_thread("L", 0);
    r = EE_SYSCALL1(NR_WakeupThread, 1);
    ps2test_kv("L: wakeup main ok", r == 1);
}

static u32 read_count(void) {
    u32 c;
    __asm__ volatile("mfc0 %0, $9" : "=r"(c));
    return c;
}

int main(void) {
    int r, hid;
    u32 c0, c1;
    ps2test_setup_thread(thread_root);
    ps2test_kv("main: id", EE_SYSCALL0(NR_GetThreadId));
    ps2test_kv("wakeup self", EE_SYSCALL1(NR_WakeupThread, 1));
    ps2test_kv("cancel self", EE_SYSCALL1(NR_CancelWakeupThread, 1));

    id_l = ps2test_create_thread(thread_l, stack_l, sizeof stack_l, 60);
    EE_SYSCALL2(NR_StartThread, id_l, 0);
    ps2test_kv("wakeup L ok", EE_SYSCALL1(NR_WakeupThread, id_l) == id_l);
    ps2test_print_thread("L", id_l);
    ps2test_kv("wakeup L ok", EE_SYSCALL1(NR_WakeupThread, id_l) == id_l);
    ps2test_print_thread("L", id_l);
    ps2test_kv("cancel L", EE_SYSCALL1(NR_CancelWakeupThread, id_l));
    ps2test_print_thread("L", id_l);
    ps2test_kv("wakeup L ok", EE_SYSCALL1(NR_WakeupThread, id_l) == id_l);

    sio_puts("main: sleep\n");
    r = EE_SYSCALL0(NR_SleepThread);
    ps2test_kv("main: woke", r);
    ps2test_print_thread("L", id_l);

    /* idle + wake through a T0 compare interrupt */
    hid = EE_SYSCALL3(NR_AddIntcHandler, INTC_TIM0, t0_handler, -1);
    ps2test_kv("enable intc", EE_SYSCALL1(NR_EnableIntc, INTC_TIM0));
    {
        u32 st;
        __asm__ volatile("mfc0 %0, $12" : "=r"(st));
        st |= 0x10401u; /* EIE | IM2 | IE */
        __asm__ volatile("mtc0 %0, $12\n\tsync.p\n\tei" : : "r"(st));
    }
    *T0_MODE = 0;
    *T0_MODE = EQUF | OVFF;
    *I_STAT = TIMER0;
    *T0_COMP = 1000;
    *T0_COUNT = 0;
    *T0_MODE = CUE | CMPE;
    c0 = read_count();
    sio_puts("main: sleep for T0\n");
    r = EE_SYSCALL0(NR_SleepThread);
    c1 = read_count();
    ps2test_kv("main: woke", r);
    ps2test_kv("irq ran", (s32)irq_ran);
    ps2test_kv("irq wakeup ok", irq_ret == 1);
    sio_puts("count jumped: ");
    sio_puts((c1 - c0) >= 1000 ? "yes\n" : "no\n");

    *T0_MODE = 0;
    *T0_MODE = EQUF | OVFF;
    EE_SYSCALL2(NR_RemoveIntcHandler, INTC_TIM0, hid);
    EE_SYSCALL1(NR_DisableIntc, INTC_TIM0);
    ps2test_print_thread("L", id_l);
    test_exit(0);
    return 0;
}
