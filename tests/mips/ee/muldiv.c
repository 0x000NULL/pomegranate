/* muldiv: MULT/MULTU/DIV/DIVU/MADD/MADDU on both pipelines, through inline
 * asm so the divide-by-zero rows do not get GCC's `teq` zero check and so
 * HI/LO are read back exactly (mfhi/mflo/mfhi1/mflo1 give the 64-bit,
 * sign-extended register). Values printed as 64-bit hex.
 *
 * Derivations (hi/lo are the sign-extended 32-bit halves of the product):
 *   mult 12345678 * -2:  product = -0x2468acf0 = ffffffff_db975310
 *     mult_hi = ffffffffffffffff  mult_lo = ffffffffdb975310  mult3 (rd) = lo
 *   multu ffffffff * ffffffff = fffffffe_00000001:
 *     multu_hi = fffffffffffffffe  multu_lo = 0000000000000001
 *   mult 7fffffff * 7fffffff = 3fffffff_00000001: hi 3fffffff, lo 1
 *   div 7 / -2: q = -3 (fffffffffffffffd), r = 1
 *   div -7 / 2: q = -3, r = -1 (ffffffffffffffff)
 *   divu ffffffff / 16: q = 0fffffff, r = f
 *   div by zero and INT_MIN/-1 rows are copied from the hardware-recorded
 *   ps2autotests cpu/ee/muldiv.expected (same constants):
 *     div 53, 0:            H 35        L ffffffffffffffff
 *     div -53, 0:           H ffffffcb  L 0000000000000001
 *     div -2147483648, -1:  H 0         L ffffffff80000000
 *     divu 53, 0:           H 35        L ffffffffffffffff
 *   madd: mult 3,4 (lo 12); madd 5,6 -> 42 = 2a, hi 0; madd3 rd = 2a
 *   maddu: multu ffffffff,2 = 1_fffffffe; maddu 1,2 -> 2_00000000: hi 2, lo 0
 *   pipe 1: mult 3,4 then mult1 12345678,-2: mfhi1/mflo1 as mult above,
 *           mflo (pipe 0) still c
 *   div1 7 / -2: q fffffffffffffffd r 1;  divu1 ffffffff/16: q 0fffffff
 *   madd1: mult1 3,4; madd1 5,6 -> 2a
 *   mtlo 0x1234 -> mflo 0000000000001234; mthi ffffffff12345678 -> mfhi same
 */
#include "ps2test.h"

volatile s32 v_a = 0x12345678;
volatile s32 v_m2 = -2;
volatile u32 v_ff = 0xFFFFFFFFu;
volatile s32 v_max = 0x7FFFFFFF;
volatile s32 v_7 = 7;
volatile s32 v_2 = 2;
volatile s32 v_n7 = -7;
volatile u32 v_16 = 16;
volatile s32 v_53 = 53;
volatile s32 v_n53 = -53;
volatile s32 v_min = (s32)0x80000000;
volatile s32 v_m1 = -1;
volatile s32 v_0 = 0;
volatile s32 v_3 = 3, v_4 = 4, v_5 = 5, v_6 = 6, v_1 = 1;
volatile u64 v_hi = 0xFFFFFFFF12345678ull;
volatile u64 v_lo = 0x1234;

static void p(const char* n, u64 v) {
    sio_puts(n);
    sio_putc('=');
    sio_puthex64(v);
    sio_putc('\n');
}

#define ASM_BEGIN ".set push\n\t.set noreorder\n\t"
#define ASM_END "\n\t.set pop"

static void mult_hl(s32 a, s32 b, u64* hi, u64* lo) {
    u64 h, l;
    __asm__ volatile(ASM_BEGIN "mult %2, %3\n\tmflo %0\n\tmfhi %1" ASM_END : "=&r"(l), "=&r"(h) : "r"(a), "r"(b));
    *hi = h;
    *lo = l;
}
static void multu_hl(u32 a, u32 b, u64* hi, u64* lo) {
    u64 h, l;
    __asm__ volatile(ASM_BEGIN "multu %2, %3\n\tmflo %0\n\tmfhi %1" ASM_END : "=&r"(l), "=&r"(h) : "r"(a), "r"(b));
    *hi = h;
    *lo = l;
}
static u64 mult3(s32 a, s32 b) {
    u64 r;
    __asm__ volatile(ASM_BEGIN "mult %0, %1, %2" ASM_END : "=r"(r) : "r"(a), "r"(b));
    return r;
}
static void div_hl(s32 a, s32 b, u64* hi, u64* lo) {
    u64 h, l;
    __asm__ volatile(ASM_BEGIN "div $zero, %2, %3\n\tmflo %0\n\tmfhi %1" ASM_END : "=&r"(l), "=&r"(h) : "r"(a), "r"(b));
    *hi = h;
    *lo = l;
}
static void divu_hl(u32 a, u32 b, u64* hi, u64* lo) {
    u64 h, l;
    __asm__ volatile(ASM_BEGIN "divu $zero, %2, %3\n\tmflo %0\n\tmfhi %1" ASM_END : "=&r"(l), "=&r"(h) : "r"(a), "r"(b));
    *hi = h;
    *lo = l;
}

int main(void) {
    u64 hi, lo;

    mult_hl(v_a, v_m2, &hi, &lo);
    p("mult_hi", hi);
    p("mult_lo", lo);
    p("mult3", mult3(v_a, v_m2));
    multu_hl(v_ff, v_ff, &hi, &lo);
    p("multu_hi", hi);
    p("multu_lo", lo);
    mult_hl(v_max, v_max, &hi, &lo);
    p("mult_pos_hi", hi);
    p("mult_pos_lo", lo);

    div_hl(v_7, v_m2, &hi, &lo);
    p("div_q", lo);
    p("div_r", hi);
    div_hl(v_n7, v_2, &hi, &lo);
    p("div2_q", lo);
    p("div2_r", hi);
    divu_hl(v_ff, v_16, &hi, &lo);
    p("divu_q", lo);
    p("divu_r", hi);
    div_hl(v_53, v_0, &hi, &lo);
    p("divz_q", lo);
    p("divz_r", hi);
    div_hl(v_n53, v_0, &hi, &lo);
    p("divzn_q", lo);
    p("divzn_r", hi);
    div_hl(v_min, v_m1, &hi, &lo);
    p("divmin_q", lo);
    p("divmin_r", hi);
    divu_hl((u32)v_53, (u32)v_0, &hi, &lo);
    p("divuz_q", lo);
    p("divuz_r", hi);

    /* madd / maddu */
    {
        u64 h, l, r;
        __asm__ volatile(ASM_BEGIN "mult %2, %3\n\tmadd %4, %5\n\tmflo %0\n\tmfhi %1" ASM_END
                         : "=&r"(l), "=&r"(h)
                         : "r"(v_3), "r"(v_4), "r"(v_5), "r"(v_6));
        p("madd_lo", l);
        p("madd_hi", h);
        __asm__ volatile(ASM_BEGIN "mult %1, %2\n\tmadd %0, %3, %4" ASM_END
                         : "=&r"(r)
                         : "r"(v_3), "r"(v_4), "r"(v_5), "r"(v_6));
        p("madd3", r);
        __asm__ volatile(ASM_BEGIN "multu %2, %3\n\tmaddu %4, %5\n\tmflo %0\n\tmfhi %1" ASM_END
                         : "=&r"(l), "=&r"(h)
                         : "r"(v_ff), "r"(v_2), "r"(v_1), "r"(v_2));
        p("maddu_hi", h);
        p("maddu_lo", l);
    }

    /* pipeline 1 */
    {
        u64 h1, l1, l0;
        __asm__ volatile(ASM_BEGIN "mult %3, %4\n\tmult1 %5, %6\n\tmfhi1 %0\n\tmflo1 %1\n\tmflo %2" ASM_END
                         : "=&r"(h1), "=&r"(l1), "=&r"(l0)
                         : "r"(v_3), "r"(v_4), "r"(v_a), "r"(v_m2));
        p("mult1_hi", h1);
        p("mult1_lo", l1);
        p("mflo_keep", l0);
        __asm__ volatile(ASM_BEGIN "div1 $zero, %2, %3\n\tmflo1 %0\n\tmfhi1 %1" ASM_END
                         : "=&r"(l1), "=&r"(h1)
                         : "r"(v_7), "r"(v_m2));
        p("div1_q", l1);
        p("div1_r", h1);
        __asm__ volatile(ASM_BEGIN "divu1 $zero, %1, %2\n\tmflo1 %0" ASM_END : "=&r"(l1) : "r"(v_ff), "r"(v_16));
        p("divu1_q", l1);
        __asm__ volatile(ASM_BEGIN "mult1 %1, %2\n\tmadd1 %3, %4\n\tmflo1 %0" ASM_END
                         : "=&r"(l1)
                         : "r"(v_3), "r"(v_4), "r"(v_5), "r"(v_6));
        p("madd1_lo", l1);
    }

    /* mthi / mtlo round trips */
    {
        u64 r;
        __asm__ volatile(ASM_BEGIN "mtlo %1\n\tmflo %0" ASM_END : "=&r"(r) : "r"(v_lo));
        p("mtlo", r);
        __asm__ volatile(ASM_BEGIN "mthi %1\n\tmfhi %0" ASM_END : "=&r"(r) : "r"(v_hi));
        p("mthi", r);
    }
    test_exit(0);
    return 0;
}
