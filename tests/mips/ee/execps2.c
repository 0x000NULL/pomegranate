/* execps2: _ExecPS2 starts a new program over the running one (DECISIONS #100).
 *
 *   - first run (argc 1): SetupThread, a semaphore, a started thread and a
 *     VBLANK_START handler, then ExecPS2(_start, gp, 2, {"second", "x"})
 *   - second run: the same program from _start (crt0 zeroes .bss again)
 *     sees argc 2 and the two strings, gets the first semaphore and thread
 *     ids again (the kernel forgot the old ones) and no handler of the
 *     first run fires across two vblanks
 *   - ExecPS2 never returns
 */
#include "ps2test.h"

#define NR_ExecPS2 0x07
#define INTC_VBLANK_START 2

PS2TEST_DEFINE_THREAD_ROOT(thread_root);
PS2TEST_THREAD_STACK(stack_1, 4096);

extern void _start(void);

static void worker(void* arg) {
    (void)arg;
    for (;;) EE_SYSCALL0(NR_SleepThread);
}

static int stale_handler(int cause) {
    (void)cause;
    sio_puts("stale handler\n");
    ExitHandler();
    return 0;
}

static int create_sema(void) {
    ee_sema_t s;
    s.status = 0;
    s.max_count = 1;
    s.init_count = 0;
    s.wait_threads = 0;
    s.attr = 0;
    s.option = 0;
    return EE_SYSCALL1(NR_CreateSema, &s);
}

static int streq(const char* a, const char* b) {
    while (*a && *a == *b) ++a, ++b;
    return *a == *b;
}

static void ids(const char* who) {
    int sema = create_sema();
    int thread = ps2test_create_thread(worker, stack_1, sizeof stack_1, 10);
    EE_SYSCALL2(NR_StartThread, thread, 0);
    sio_puts(who);
    sio_puts(": sema=");
    sio_putdec(sema);
    sio_puts(" thread=");
    sio_putdec(thread);
    sio_putc('\n');
}

static char* exec_args[2] = {"second", "x"};

int main(int argc, char** argv) {
    u32 gp;
    __asm__ volatile("move %0, $gp" : "=r"(gp));
    ps2test_setup_thread(thread_root);
    if (argc == 2 && streq(argv[0], "second")) {
        volatile u32 spin;
        sio_puts("second: argc=");
        sio_putdec(argc);
        sio_puts(" argv=");
        sio_puts(argv[0]);
        sio_putc(',');
        sio_puts(argv[1]);
        sio_putc('\n');
        ids("second");
        for (spin = 0; spin < 4000000; ++spin) {
        }
        sio_puts("done\n");
        return 0;
    }
    sio_puts("first: argc=");
    sio_putdec(argc);
    sio_putc('\n');
    ids("first");
    EE_SYSCALL3(NR_AddIntcHandler, INTC_VBLANK_START, stale_handler, 0);
    EE_SYSCALL1(NR_EnableIntc, INTC_VBLANK_START);
    EE_SYSCALL4(NR_ExecPS2, _start, gp, 2, exec_args);
    sio_puts("exec returned\n");
    return 1;
}
