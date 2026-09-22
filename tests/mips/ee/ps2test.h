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
