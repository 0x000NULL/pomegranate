/* Shared helpers for the M6 lane P programs (ee_pad_read, ee_mc_nocard),
 * linked with ps2sdk's EE crt0/libkernel like ee_sif_rpc: SIO TX output,
 * the emulator debug exit port, a crt0 entry stub and a VBLANK_START
 * counter. */
#ifndef PAD_SIO_H
#define PAD_SIO_H

#include <kernel.h>

/* ps2sdk's crt0 (__start) takes a non-zero $a0 as a loader argument block;
 * `ps2emu elf` passes argc = 1 there, so enter through a stub that clears
 * $a0/$a1 first (linked with -e pad_test_entry). */
__asm__(
    ".set push\n"
    ".set noreorder\n"
    ".globl pad_test_entry\n"
    "pad_test_entry:\n"
    "    move $a0, $zero\n"
    "    j __start\n"
    "    move $a1, $zero\n"
    ".set pop\n");

#define SIO_TXFIFO ((volatile unsigned char *)0x1000F180)
#define DEBUG_EXIT ((volatile unsigned int *)0x1000FFF0)

static void puts_sio(const char *s) {
    while (*s) *SIO_TXFIFO = (unsigned char)*s++;
}

static void putdec(int v) {
    char b[12];
    int n = 0;
    unsigned int u = v < 0 ? (unsigned int)(-(long long)v) : (unsigned int)v;
    if (v < 0) *SIO_TXFIFO = '-';
    do {
        b[n++] = (char)('0' + u % 10);
        u /= 10;
    } while (u);
    while (n) *SIO_TXFIFO = (unsigned char)b[--n];
}

/* `digits` lower-case hex digits. */
static void puthex(unsigned int v, int digits) {
    static const char hex[] = "0123456789abcdef";
    while (digits--) *SIO_TXFIFO = (unsigned char)hex[(v >> (4 * digits)) & 0xF];
}

static void finish(int code) {
    puts_sio("-- TEST END\n");
    *DEBUG_EXIT = (unsigned int)code;
    for (;;) {
    }
}

static volatile int vblank_count;

static s32 vblank_handler(s32 cause) {
    (void)cause;
    vblank_count++;
    ExitHandler();
    return 0;
}

static void vblank_install(void) {
    AddIntcHandler(INTC_VBLANK_S, vblank_handler, 0);
    EnableIntc(INTC_VBLANK_S);
}

/* Waits for the next VBLANK_START. */
static void wait_vblank(void) {
    int v = vblank_count;
    while (vblank_count == v) {
    }
}

#endif
