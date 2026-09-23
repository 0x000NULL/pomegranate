/* Tiny freestanding runtime for EE test programs.
 *
 * Output: EE SIO transmit register 0x1000F180 (byte writes), tapped by the
 * emulator onto the `ee.stdout` log channel and by `ps2emu elf --expect`.
 * Exit:   32-bit write to the emulator-only debug port 0x1000FFF0.
 */
#pragma once

typedef unsigned char u8;
typedef unsigned short u16;
typedef unsigned int u32;
typedef unsigned long long u64;
typedef int s32;
typedef long long s64;

#define SIO_TXFIFO ((volatile u8*)0x1000F180)
#define DEBUG_EXIT ((volatile u32*)0x1000FFF0)

static inline void sio_putc(char c) { *SIO_TXFIFO = (u8)c; }

static inline void sio_puts(const char* s) {
    while (*s) sio_putc(*s++);
}

static inline void sio_puthex(u32 v, int digits) {
    static const char hex[] = "0123456789abcdef";
    for (int i = digits - 1; i >= 0; --i) sio_putc(hex[(v >> (i * 4)) & 0xF]);
}

static inline void sio_puthex64(u64 v) {
    sio_puthex((u32)(v >> 32), 8);
    sio_puthex((u32)v, 8);
}

static inline void sio_putdec(s32 v) {
    char buf[12];
    int n = 0;
    u32 u = v < 0 ? (u32)(-(s64)v) : (u32)v;
    if (v < 0) sio_putc('-');
    do {
        buf[n++] = (char)('0' + u % 10);
        u /= 10;
    } while (u);
    while (n) sio_putc(buf[--n]);
}

static inline void test_exit(int code) {
    *DEBUG_EXIT = (u32)code;
    for (;;) {
    }
}

/* Direct EE syscall (ps2sdk convention: number in $v1, args in $a0.., result in $v0). */
#define EE_SYSCALL0(num)                                                          \
    ({                                                                             \
        register int v0_ __asm__("v0");                                             \
        __asm__ volatile("addiu $v1, $zero, %1\n\tsyscall" : "=r"(v0_) : "i"(num) : "v1", "memory"); \
        v0_;                                                                        \
    })
#define EE_SYSCALL1(num, a)                                                       \
    ({                                                                             \
        register int v0_ __asm__("v0");                                             \
        register long a0_ __asm__("a0") = (long)(a);                                \
        __asm__ volatile("addiu $v1, $zero, %1\n\tsyscall" : "=r"(v0_) : "i"(num), "r"(a0_) : "v1", "memory"); \
        v0_;                                                                        \
    })
#define EE_SYSCALL2(num, a, b)                                                    \
    ({                                                                             \
        register int v0_ __asm__("v0");                                             \
        register long a0_ __asm__("a0") = (long)(a);                                \
        register long a1_ __asm__("a1") = (long)(b);                                \
        __asm__ volatile("addiu $v1, $zero, %1\n\tsyscall" : "=r"(v0_) : "i"(num), "r"(a0_), "r"(a1_) : "v1", "memory"); \
        v0_;                                                                        \
    })
#define EE_SYSCALL3(num, a, b, c)                                                 \
    ({                                                                             \
        register int v0_ __asm__("v0");                                             \
        register long a0_ __asm__("a0") = (long)(a);                                \
        register long a1_ __asm__("a1") = (long)(b);                                \
        register long a2_ __asm__("a2") = (long)(c);                                \
        __asm__ volatile("addiu $v1, $zero, %1\n\tsyscall" : "=r"(v0_) : "i"(num), "r"(a0_), "r"(a1_), "r"(a2_) : "v1", "memory"); \
        v0_;                                                                        \
    })
#define EE_SYSCALL4(num, a, b, c, d)                                              \
    ({                                                                             \
        register int v0_ __asm__("v0");                                             \
        register long a0_ __asm__("a0") = (long)(a);                                \
        register long a1_ __asm__("a1") = (long)(b);                                \
        register long a2_ __asm__("a2") = (long)(c);                                \
        register long a3_ __asm__("a3") = (long)(d);                                \
        __asm__ volatile("addiu $v1, $zero, %1\n\tsyscall" : "=r"(v0_) : "i"(num), "r"(a0_), "r"(a1_), "r"(a2_), "r"(a3_) : "v1", "memory"); \
        v0_;                                                                        \
    })
/* Five arguments: the fifth goes in $t0 (SetupThread's root_func, ps2sdk crt0). */
#define EE_SYSCALL5(num, a, b, c, d, e)                                           \
    ({                                                                             \
        register int v0_ __asm__("v0");                                             \
        register long a0_ __asm__("a0") = (long)(a);                                \
        register long a1_ __asm__("a1") = (long)(b);                                \
        register long a2_ __asm__("a2") = (long)(c);                                \
        register long a3_ __asm__("a3") = (long)(d);                                \
        register long t0_ __asm__("t0") = (long)(e);                                \
        __asm__ volatile("addiu $v1, $zero, %1\n\tsyscall" : "=r"(v0_) : "i"(num), "r"(a0_), "r"(a1_), "r"(a2_), "r"(a3_), "r"(t0_) : "v1", "memory"); \
        v0_;                                                                        \
    })

/* Kernel structs (ps2sdk ee/kernel/include/kernel.h; field order is the ABI). */
typedef struct {
    int status;            /* 0x00 */
    void* func;            /* 0x04 */
    void* stack;           /* 0x08 */
    int stack_size;        /* 0x0C */
    void* gp_reg;          /* 0x10 */
    int initial_priority;  /* 0x14 */
    int current_priority;  /* 0x18 */
    u32 attr;              /* 0x1C */
    u32 option;            /* 0x20 */
} ee_thread_t;

typedef struct {
    int status, max_count, init_count, wait_threads;
    u32 attr, option;
} ee_sema_t;

typedef struct {
    ee_thread_t t;   /* 0x00..0x23 */
    u32 waitType;    /* 0x24 */
    u32 waitId;      /* 0x28 */
    u32 wakeupCount; /* 0x2C */
} ee_thread_status_t;

/* Syscall numbers used by the M2 guest programs (ps2sdk syscallnr.h). */
#define NR_SetGsCrt 0x02
#define NR_Exit 0x04
#define NR_AddIntcHandler 0x10
#define NR_RemoveIntcHandler 0x11
#define NR_EnableIntc 0x14
#define NR_DisableIntc 0x15
#define NR_CreateThread 0x20
#define NR_DeleteThread 0x21
#define NR_StartThread 0x22
#define NR_ExitThread 0x23
#define NR_ExitDeleteThread 0x24
#define NR_TerminateThread 0x25
#define NR_ChangeThreadPriority 0x29
#define NR_RotateThreadReadyQueue 0x2B
#define NR_ReleaseWaitThread 0x2D
#define NR_GetThreadId 0x2F
#define NR_ReferThreadStatus 0x30
#define NR_SleepThread 0x32
#define NR_WakeupThread 0x33
#define NR_iWakeupThread (-0x34)
#define NR_CancelWakeupThread 0x35
#define NR_SuspendThread 0x37
#define NR_ResumeThread 0x39
#define NR_SetupThread 0x3C
#define NR_SetupHeap 0x3D
#define NR_CreateSema 0x40
#define NR_DeleteSema 0x41
#define NR_SignalSema 0x42
#define NR_iSignalSema (-0x43)
#define NR_WaitSema 0x44
#define NR_PollSema 0x45
#define NR_ReferSemaStatus 0x47
#define NR_GetEntryAddress 0x5B
#define NR_EnableIntcHandler 0x5C
#define NR_DisableIntcHandler 0x5D
#define NR_FlushCache 0x64
#define NR_SetSyscall 0x74
#define NR_MachineType 0x7E
#define NR_GetMemorySize 0x7F
#define NR_SetAlarm 0xFC
#define NR_iSetAlarm (-0xFD)
#define NR_ReleaseAlarm 0xFE

/* ps2sdk kernel.h: interrupt handlers re-enable interrupts themselves. */
#define ExitHandler() __asm__ volatile("sync\n\tei" ::: "memory")

/* --- M2 kernel-program helpers (lane P; additive) ------------------------- */

/* The `root` a thread lands on when its entry function returns (the kernel
 * TCB field inherited from the creator): ExitThread (0x23). Define one per
 * program and hand it to SetupThread as the fifth argument. */
#define PS2TEST_DEFINE_THREAD_ROOT(name)                                                       \
    extern void name(void);                                                                   \
    __asm__(".set push\n.set noreorder\n.text\n.align 2\n.globl " #name "\n.ent " #name "\n" \
            #name ":\n"                                                                       \
            "    addiu $v1, $zero, 0x23\n"                                                    \
            "    syscall\n"                                                                   \
            "    nop\n"                                                                       \
            "1:  b 1b\n"                                                                      \
            "    nop\n"                                                                       \
            ".end " #name "\n.set pop\n")

/* SetupThread(gp, stack = -1, 32 KB, args = 0, root): makes the HLE kernel
 * own interrupt delivery and gives thread 1 its root. Returns the sp the
 * kernel would hand crt0 (unused: these programs stay on crt0's stack). */
static inline u32 ps2test_setup_thread(void (*root)(void)) {
    u32 gp;
    __asm__ volatile("move %0, $gp" : "=r"(gp));
    return (u32)EE_SYSCALL5(NR_SetupThread, gp, -1, 0x8000, 0, root);
}

/* Thread stacks must be 16-byte aligned (SQ/LQ in the prologue). */
#define PS2TEST_THREAD_STACK(name, bytes) static u8 name[bytes] __attribute__((aligned(16)))

static inline int ps2test_create_thread(void (*func)(void*), void* stack, int stack_size, int priority) {
    ee_thread_t t;
    u32 gp;
    __asm__ volatile("move %0, $gp" : "=r"(gp));
    t.status = 0;
    t.func = (void*)func;
    t.stack = stack;
    t.stack_size = stack_size;
    t.gp_reg = (void*)gp;
    t.initial_priority = priority;
    t.current_priority = priority;
    t.attr = 0;
    t.option = 0;
    return EE_SYSCALL1(NR_CreateThread, &t);
}

/* "name: status=XX init=I cur=C wait=W wakeups=N" (or "name: status=-1"). */
static inline void ps2test_print_thread(const char* name, int id) {
    ee_thread_status_t st;
    int r = EE_SYSCALL2(NR_ReferThreadStatus, id, &st);
    sio_puts(name);
    sio_puts(": status=");
    if (r < 0) {
        sio_puts("-1\n");
        return;
    }
    sio_puthex((u32)r, 2);
    sio_puts(" init=");
    sio_putdec(st.t.initial_priority);
    sio_puts(" cur=");
    sio_putdec(st.t.current_priority);
    sio_puts(" wait=");
    sio_putdec((s32)st.waitType);
    sio_puts(" wakeups=");
    sio_putdec((s32)st.wakeupCount);
    sio_putc('\n');
}

static inline void ps2test_kv(const char* key, s32 v) {
    sio_puts(key);
    sio_puts(" -> ");
    sio_putdec(v);
    sio_putc('\n');
}
