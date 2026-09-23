/* IOP thread scheduling on the HLE kernel: priorities (a more urgent thread
 * preempts at StartThread / SignalSema / WakeupThread / ChangeThreadPriority,
 * a less urgent one waits until the caller blocks), semaphores (wait, signal,
 * overflow), SleepThread/WakeupThread counts, and DelayThread wake order.
 * The module entry runs at priority 8. */
#include "irx_imports.h"

IRX_ID("iop_threads", 1, 1);

static int g_sema;

static void worker(void *arg) {
    int id = (int)arg;
    printf("worker %d start\n", id);
    WaitSema(g_sema);
    printf("worker %d got sema\n", id);
}

static void sleeper(void *arg) {
    printf("sleeper %d sleeping\n", (int)arg);
    SleepThread();
    printf("sleeper %d woken\n", (int)arg);
}

static void delayer(void *arg) {
    DelayThread((int)arg);
    printf("delayer %d done\n", (int)arg);
}

static int make_thread(void (*fn)(void *), int prio) {
    iop_thread_t t;
    t.attr = TH_C;
    t.option = 0;
    t.thread = fn;
    t.stacksize = 0x800;
    t.priority = prio;
    return CreateThread(&t);
}

static int prio_of(int tid) {
    iop_thread_info_t info;
    if (ReferThreadStatus(tid, &info) < 0) return -1;
    return info.currentPriority;
}

int _start(int argc, char *argv[]) {
    iop_sema_t s;
    int hi, lo, s1, s2, s3, d1, d2, d3;
    (void)argc;
    (void)argv;
    printf("-- TEST BEGIN\n");
    printf("main prio %d\n", prio_of(TH_SELF));

    /* priorities + semaphores */
    s.attr = 0;
    s.option = 0;
    s.initial = 0;
    s.max = 2;
    g_sema = CreateSema(&s);
    hi = make_thread(worker, 7);
    lo = make_thread(worker, 9);
    StartThread(lo, (void *)2);
    printf("started lo\n");
    StartThread(hi, (void *)1);
    printf("started hi\n");
    SignalSema(g_sema);
    printf("signalled once\n");
    DelayThread(1000);
    printf("after delay\n");
    SignalSema(g_sema);
    printf("signalled twice\n");
    DelayThread(1000);
    SignalSema(g_sema);
    SignalSema(g_sema);
    printf("sema overflow: %d\n", SignalSema(g_sema));
    DeleteSema(g_sema);

    /* sleep / wakeup */
    s1 = make_thread(sleeper, 7);
    StartThread(s1, (void *)1);
    printf("wakeup: %d\n", WakeupThread(s1));
    s2 = make_thread(sleeper, 9);
    printf("wakeup dormant: %d\n", WakeupThread(s2));
    StartThread(s2, (void *)2);
    WakeupThread(s2);
    WakeupThread(s2);
    printf("cancel wakeup: %d\n", CancelWakeupThread(s2));
    WakeupThread(s2);
    DelayThread(1000);
    printf("wakeup self: %d\n", WakeupThread(GetThreadId()));

    /* a priority change that makes a ready thread more urgent preempts */
    s3 = make_thread(sleeper, 20);
    StartThread(s3, (void *)3);
    ChangeThreadPriority(s3, 6);
    printf("s3 prio %d\n", prio_of(s3));
    TerminateThread(s3);
    DeleteThread(s3);

    /* DelayThread: wake order follows the deadlines, not the start order */
    d1 = make_thread(delayer, 10);
    d2 = make_thread(delayer, 10);
    d3 = make_thread(delayer, 10);
    StartThread(d1, (void *)3000);
    StartThread(d2, (void *)1000);
    StartThread(d3, (void *)2000);
    DelayThread(10000);

    printf("-- TEST END\n");
    return TEST_MODULE_NO_RESIDENT_END;
}
