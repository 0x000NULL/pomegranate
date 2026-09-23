/* sema: semaphores with waiters (M2).
 *
 *   - PollSema on a zero count -> -1; WaitSema on a zero count blocks the
 *     caller (WAIT, waitType 2 = sema); ReferSemaStatus shows the waiters
 *   - SignalSema with waiters releases the FIFO head (TODO(verify) order,
 *     plan rule) with WaitSema's result = the sema id, and the released
 *     higher-priority thread preempts the signaller; without waiters the
 *     count grows (capped at max_count: two signals -> 2 = max)
 *   - PollSema / WaitSema consume the count; PollSema on 0 -> -1
 *   - DeleteSema with a waiter releases it with WaitSema's result -1
 *     (TODO(verify), plan rule) and returns the id; a deleted id -> -1
 * main runs at priority 100, the waiters at 30.
 */
#include "ps2test.h"

PS2TEST_DEFINE_THREAD_ROOT(thread_root);

PS2TEST_THREAD_STACK(stack_1, 4096);
PS2TEST_THREAD_STACK(stack_2, 4096);
PS2TEST_THREAD_STACK(stack_3, 4096);

static int s1, s2;

static int create_sema(int init, int max) {
    ee_sema_t s;
    s.status = 0;
    s.max_count = max;
    s.init_count = init;
    s.wait_threads = 0;
    s.attr = 0;
    s.option = 0;
    return EE_SYSCALL1(NR_CreateSema, &s);
}

static void print_sema(const char* name, int id) {
    ee_sema_t st;
    int r = EE_SYSCALL2(NR_ReferSemaStatus, id, &st);
    sio_puts(name);
    sio_puts(": ");
    if (r < 0) {
        sio_puts("-1\n");
        return;
    }
    sio_puts("count=");
    sio_putdec(st.status);
    sio_puts(" max=");
    sio_putdec(st.max_count);
    sio_puts(" waiters=");
    sio_putdec(st.wait_threads);
    sio_putc('\n');
}

static void waiter(const char* who, int sema) {
    int r;
    sio_puts(who);
    sio_puts(": wait\n");
    r = EE_SYSCALL1(NR_WaitSema, sema);
    sio_puts(who);
    sio_puts(": got ");
    sio_putdec(r);
    sio_putc('\n');
}

static void w1(void* arg) {
    (void)arg;
    waiter("W1", s1);
}
static void w2(void* arg) {
    (void)arg;
    waiter("W2", s1);
}
static void w3(void* arg) {
    (void)arg;
    waiter("W3", s2);
}

int main(void) {
    int t1, t2, t3, r;
    ps2test_setup_thread(thread_root);
    EE_SYSCALL2(NR_ChangeThreadPriority, 0, 100);

    s1 = create_sema(0, 2);
    ps2test_kv("create s1", s1);
    ps2test_kv("poll s1", EE_SYSCALL1(NR_PollSema, s1));

    t1 = ps2test_create_thread(w1, stack_1, sizeof stack_1, 30);
    t2 = ps2test_create_thread(w2, stack_2, sizeof stack_2, 30);
    EE_SYSCALL2(NR_StartThread, t1, 0);
    EE_SYSCALL2(NR_StartThread, t2, 0);
    print_sema("s1", s1);
    ps2test_print_thread("W1", t1);

    sio_puts("signal s1\n");
    r = EE_SYSCALL1(NR_SignalSema, s1);
    ps2test_kv("signal", r);
    print_sema("s1", s1);
    sio_puts("signal s1\n");
    r = EE_SYSCALL1(NR_SignalSema, s1);
    ps2test_kv("signal", r);
    print_sema("s1", s1);

    EE_SYSCALL1(NR_SignalSema, s1);
    EE_SYSCALL1(NR_SignalSema, s1);
    print_sema("s1", s1);
    ps2test_kv("poll s1", EE_SYSCALL1(NR_PollSema, s1));
    ps2test_kv("wait s1", EE_SYSCALL1(NR_WaitSema, s1));
    ps2test_kv("poll s1", EE_SYSCALL1(NR_PollSema, s1));

    s2 = create_sema(0, 1);
    ps2test_kv("create s2", s2);
    t3 = ps2test_create_thread(w3, stack_3, sizeof stack_3, 30);
    EE_SYSCALL2(NR_StartThread, t3, 0);
    ps2test_print_thread("W3", t3);
    sio_puts("delete s2\n");
    r = EE_SYSCALL1(NR_DeleteSema, s2);
    ps2test_kv("delete", r);
    ps2test_kv("wait s2", EE_SYSCALL1(NR_WaitSema, s2));
    ps2test_kv("delete s2 again", EE_SYSCALL1(NR_DeleteSema, s2));
    test_exit(0);
    return 0;
}
