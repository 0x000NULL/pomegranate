/* intc: a real INTC interrupt taken through the exception vector, with a
 * handler the program installs itself (no HLE kernel involvement: the HLE
 * kernel declines interrupts on lines it has no handler for, so the
 * hardware vector 0x80000200 is used).
 *
 * The vector page (0x80000000, kseg0 alias of RAM) is written at runtime:
 *   0x80000180: j unexpected_vec; nop   (common vector: prints "unexpected",
 *                                        exits with code 2 - never expected)
 *   0x80000200: j vec_handler; nop      (interrupt vector)
 * The `j` targets resolve inside the 0x8xxxxxxx segment, i.e. the kseg0
 * alias of the ELF's .text, which is the same RAM.
 *
 * vec_handler (asm, uses only $k0/$k1): W1C T0_MODE flags (write back what
 * was read), W1C I_STAT.TIMER0, irq_count++, irq_epc = EPC, eret.
 *
 *   mask         I_MASK.TIMER0 after toggling it on (write 1 toggles) -> 1
 *   irq          T0 COMP = 1000, MODE = CUE|CMPE, Status IE|IM2|EIE: the spin
 *                loop sees irq_count != 0 -> 1
 *   count        exactly one interrupt -> 1
 *   epc_in_loop  EPC saved by the handler lies inside the spin loop -> 1
 *   istat_after  I_STAT.TIMER0 acknowledged -> 0
 *   cause_ip2    Cause.IP2 (bit 10) low again -> 0
 *   spins_ok     the loop did not hit its iteration limit -> 1
 */
#include "ps2test.h"

#define T0_COUNT ((volatile u32*)0x10000000)
#define T0_MODE ((volatile u32*)0x10000010)
#define T0_COMP ((volatile u32*)0x10000020)
#define I_STAT ((volatile u32*)0x1000F000)
#define I_MASK ((volatile u32*)0x1000F010)
#define VEC_COMMON ((volatile u32*)0x80000180)
#define VEC_INTERRUPT ((volatile u32*)0x80000200)

enum { CUE = 0x80, CMPE = 0x100, EQUF = 0x400, OVFF = 0x800, TIMER0 = 1u << 9 };

volatile u32 irq_count;
volatile u32 irq_epc;

static void p(const char* n, u32 v) {
    sio_puts(n);
    sio_putc('=');
    sio_puthex(v, 8);
    sio_putc('\n');
}

void unexpected_vec(void) __attribute__((noreturn));
void unexpected_vec(void) {
    sio_puts("unexpected\n");
    test_exit(2);
    for (;;) {
    }
}

extern void vec_handler(void);
__asm__(
    ".set push\n"
    ".set noreorder\n"
    ".text\n"
    ".align 2\n"
    ".globl vec_handler\n"
    ".ent vec_handler\n"
    "vec_handler:\n"
    "    lui   $k0, 0x1000\n"
    "    lw    $k1, 0x0010($k0)\n"       /* T0_MODE */
    "    sw    $k1, 0x0010($k0)\n"       /* write back: W1C the set flags */
    "    lui   $k0, 0x1001\n"
    "    ori   $k1, $zero, 0x0200\n"
    "    sw    $k1, -0x1000($k0)\n"      /* I_STAT = TIMER0 (W1C) */
    "    lui   $k0, %hi(irq_count)\n"
    "    lw    $k1, %lo(irq_count)($k0)\n"
    "    addiu $k1, $k1, 1\n"
    "    sw    $k1, %lo(irq_count)($k0)\n"
    "    mfc0  $k1, $14\n"
    "    lui   $k0, %hi(irq_epc)\n"
    "    sw    $k1, %lo(irq_epc)($k0)\n"
    "    sync.p\n"
    "    eret\n"
    "    nop\n"
    ".end vec_handler\n"
    ".set pop\n");

static u32 jump_to(u32 target) { return 0x08000000u | ((target >> 2) & 0x03FFFFFFu); }

int main(void) {
    irq_count = 0;
    irq_epc = 0;
    VEC_COMMON[0] = jump_to((u32)unexpected_vec);
    VEC_COMMON[1] = 0;
    VEC_INTERRUPT[0] = jump_to((u32)vec_handler);
    VEC_INTERRUPT[1] = 0;

    *T0_MODE = 0;
    *T0_MODE = EQUF | OVFF;
    *I_STAT = TIMER0;
    if (!(*I_MASK & TIMER0)) *I_MASK = TIMER0;
    p("mask", (*I_MASK & TIMER0) != 0);

    *T0_COMP = 1000;
    *T0_COUNT = 0;
    *T0_MODE = CUE | CMPE;
    {
        u32 st;
        __asm__ volatile("mfc0 %0, $12" : "=r"(st));
        st |= 0x10401u; /* EIE | IM2 | IE */
        __asm__ volatile("mtc0 %0, $12\n\tsync.p\n\tei" : : "r"(st));
    }

    u32 spins, seen, lo, hi;
    __asm__ volatile(
        ".set push\n\t"
        ".set noreorder\n\t"
        "move %0, $zero\n"
        "1:\n\t"
        "lw %1, 0(%4)\n\t"
        "addiu %0, %0, 1\n\t"
        "bne %1, $zero, 2f\n\t"
        "nop\n\t"
        "bne %0, %5, 1b\n\t"
        "nop\n"
        "2:\n\t"
        ".set macro\n\t"
        "la %2, 1b\n\t"
        "la %3, 2b\n\t"
        ".set pop"
        : "=&r"(spins), "=&r"(seen), "=&r"(lo), "=&r"(hi)
        : "r"(&irq_count), "r"(1000000)
        : "memory");

    *T0_MODE = 0;
    p("irq", seen != 0);
    p("count", irq_count);
    p("epc_in_loop", irq_epc >= lo && irq_epc < hi);
    p("istat_after", (*I_STAT & TIMER0) != 0);
    {
        u32 cause;
        __asm__ volatile("mfc0 %0, $13" : "=r"(cause));
        p("cause_ip2", (cause >> 10) & 1);
    }
    p("spins_ok", spins < 1000000);
    if (*I_MASK & TIMER0) *I_MASK = TIMER0;
    test_exit(0);
    return 0;
}
