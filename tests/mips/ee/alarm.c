/* alarm: SetAlarm / ReleaseAlarm / iSetAlarm (M2).
 *
 *   - SetAlarm(hsync_ticks, cb, common) returns the alarm id (0, 1, ...);
 *     the callback gets (id, time, common) with time = (T3 ticks at
 *     SetAlarm + ticks) & 0xFFFF; the program starts within the first
 *     HBLANK line, so the kernel's tick count is 0 and time == 100
 *   - ReleaseAlarm(id) before it fires returns the id; again -> -1
 *   - the callback runs while main sleeps with nothing runnable (idle EE),
 *     with interrupts disabled: iSetAlarm(50) from inside it fires 50 ticks
 *     later (time 150) and iWakeupThread(main) takes effect after it returns
 *   - ReleaseAlarm of an alarm that already fired -> -1
 */
#include "ps2test.h"

PS2TEST_DEFINE_THREAD_ROOT(thread_root);

static void cb2(int id, u16 time, void* common) {
    (void)id;
    sio_puts("cb2: time=");
    sio_putdec(time);
    sio_puts(" common=");
    sio_puthex((u32)common, 4);
    sio_putc('\n');
    EE_SYSCALL1(NR_iWakeupThread, 1);
}

static void cb(int id, u16 time, void* common) {
    int r;
    sio_puts("cb: id=");
    sio_putdec(id);
    sio_puts(" time=");
    sio_putdec(time);
    sio_puts(" common=");
    sio_puthex((u32)common, 4);
    sio_putc('\n');
    r = EE_SYSCALL3(NR_iSetAlarm, 50, cb2, 0xABCD);
    ps2test_kv("cb: isetalarm ok", r >= 0);
    EE_SYSCALL1(NR_iWakeupThread, 1);
}

int main(void) {
    int a0, a1, r;
    ps2test_setup_thread(thread_root);
    a0 = EE_SYSCALL3(NR_SetAlarm, 100, cb, 0x1234);
    ps2test_kv("setalarm", a0);
    a1 = EE_SYSCALL3(NR_SetAlarm, 5000, cb, 0x5678);
    ps2test_kv("setalarm2", a1);
    ps2test_kv("release 1", EE_SYSCALL1(NR_ReleaseAlarm, a1));
    ps2test_kv("release 1 again", EE_SYSCALL1(NR_ReleaseAlarm, a1));
    sio_puts("main: sleep\n");
    r = EE_SYSCALL0(NR_SleepThread);
    ps2test_kv("main: woke", r);
    r = EE_SYSCALL0(NR_SleepThread);
    ps2test_kv("main: woke again", r);
    ps2test_kv("release fired", EE_SYSCALL1(NR_ReleaseAlarm, a0));
    test_exit(0);
    return 0;
}
