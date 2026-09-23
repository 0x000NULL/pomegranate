/* threads: the HLE thread scheduler through ordinary syscalls (M2).
 *
 * main is thread 1 at priority 0 (ps2tek: ExecPS2 "creates a thread with
 * priority 0"); it lowers itself to 100 so every thread it starts preempts
 * it. Rules exercised (plan "Thread and semaphore syscalls" + the hardware
 * rows of the kernel/ee/thread .expected files):
 *   - ReferThreadStatus: tid 0 = self, NULL struct = status only,
 *     status RUN 01 / READY 02 / DORMANT 10, invalid tid -> -1
 *   - ChangeThreadPriority changes current_priority only
 *   - StartThread of a higher-priority thread preempts immediately; the
 *     preempted thread is READY; a lower-priority one is READY, no switch
 *   - a thread whose entry function returns lands on `root` (thread_root:
 *     ExitThread) and is DORMANT with its slot kept; it can be restarted
 *   - DeleteThread only on DORMANT; a deleted id fails Start/Delete/Refer
 *   - RotateThreadReadyQueue(p): the current thread goes to the tail of
 *     queue p (0 = its own priority) and the head runs
 *
 * Expected interleaving (A prio 30, B 20, C 40, D/E 100 = main's):
 *   StartThread(A) -> A runs; A: StartThread(B) -> B preempts A; B exits;
 *   A: StartThread(C) -> READY; A exits -> C runs -> exits -> main.
 *   D/E at main's priority: Rotate(100) -> D; D: Rotate(0) -> E; E exits
 *   -> main; Rotate(100) -> D resumes -> exits -> main.
 */
#include "ps2test.h"

PS2TEST_DEFINE_THREAD_ROOT(thread_root);

PS2TEST_THREAD_STACK(stack_a, 4096);
PS2TEST_THREAD_STACK(stack_b, 4096);
PS2TEST_THREAD_STACK(stack_c, 4096);
PS2TEST_THREAD_STACK(stack_d, 4096);
PS2TEST_THREAD_STACK(stack_e, 4096);

static int id_a, id_b, id_c, id_d, id_e;

static void banner(const char* who, void* arg) {
    sio_puts(who);
    sio_puts(": start arg=");
    sio_puthex((u32)arg, 4);
    sio_puts(" id=");
    sio_putdec(EE_SYSCALL0(NR_GetThreadId));
    sio_putc('\n');
}

static void thread_c(void* arg) { banner("C", arg); }

static void thread_b(void* arg) {
    banner("B", arg);
    ps2test_print_thread("B: A", id_a);
    ps2test_print_thread("B: main", 1);
}

static void thread_a(void* arg) {
    int r;
    banner("A", arg);
    ps2test_print_thread("A: main", 1);
    r = EE_SYSCALL2(NR_StartThread, id_b, 0xB);
    ps2test_kv("A: resume, start B", r);
    ps2test_print_thread("A: B", id_b);
    r = EE_SYSCALL2(NR_StartThread, id_c, 0xC);
    ps2test_kv("A: start C", r);
    ps2test_print_thread("A: C", id_c);
}

static void thread_d(void* arg) {
    (void)arg;
    sio_puts("D: run\n");
    EE_SYSCALL1(NR_RotateThreadReadyQueue, 0);
    sio_puts("D: resume\n");
}

static void thread_e(void* arg) {
    (void)arg;
    sio_puts("E: run\n");
}

int main(void) {
    int r;
    ps2test_setup_thread(thread_root);
    ps2test_kv("main: id", EE_SYSCALL0(NR_GetThreadId));
    ps2test_print_thread("main", 1);
    EE_SYSCALL2(NR_ChangeThreadPriority, 0, 100);
    ps2test_print_thread("main", 0);
    r = EE_SYSCALL2(NR_ReferThreadStatus, 0, 0);
    sio_puts("main: self status (null) -> ");
    sio_puthex((u32)r, 2);
    sio_putc('\n');

    id_a = ps2test_create_thread(thread_a, stack_a, sizeof stack_a, 30);
    ps2test_kv("create A", id_a);
    id_b = ps2test_create_thread(thread_b, stack_b, sizeof stack_b, 20);
    ps2test_kv("create B", id_b);
    id_c = ps2test_create_thread(thread_c, stack_c, sizeof stack_c, 40);
    ps2test_kv("create C", id_c);
    ps2test_print_thread("A", id_a);

    r = EE_SYSCALL2(NR_StartThread, id_a, 0xA);
    ps2test_kv("main: resume, start A", r);
    ps2test_print_thread("A", id_a);
    ps2test_print_thread("B", id_b);
    ps2test_print_thread("C", id_c);

    ps2test_kv("delete A", EE_SYSCALL1(NR_DeleteThread, id_a));
    ps2test_kv("delete A again", EE_SYSCALL1(NR_DeleteThread, id_a));
    ps2test_kv("start A after delete", EE_SYSCALL2(NR_StartThread, id_a, 0));
    r = EE_SYSCALL2(NR_StartThread, id_b, 0);
    ps2test_kv("main: restart B", r);

    id_d = ps2test_create_thread(thread_d, stack_d, sizeof stack_d, 100);
    id_e = ps2test_create_thread(thread_e, stack_e, sizeof stack_e, 100);
    EE_SYSCALL2(NR_StartThread, id_d, 0);
    EE_SYSCALL2(NR_StartThread, id_e, 0);
    ps2test_print_thread("D", id_d);
    EE_SYSCALL1(NR_RotateThreadReadyQueue, 100);
    sio_puts("main: after rotate\n");
    EE_SYSCALL1(NR_RotateThreadReadyQueue, 100);
    sio_puts("main: done\n");
    test_exit(0);
    return 0;
}
