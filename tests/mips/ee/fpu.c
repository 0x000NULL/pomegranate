/* fpu: COP1 arithmetic, conversions, compares and the accumulator forms.
 * Inputs are volatile floats so every operation runs on the FPU; results
 * are printed as raw IEEE bit patterns. Only exactly-representable results
 * are used for div/sqrt/rsqrt so the rounding mode does not matter.
 *
 *   add    1.5 + 2.25 = 3.75           -> 40700000
 *   sub    1.5 - 2.25 = -0.75          -> bf400000
 *   mul    3.0 * 0.5 = 1.5             -> 3fc00000
 *   div    1.0 / 4.0 = 0.25            -> 3e800000
 *   div2   3.0 / 1.5 = 2.0             -> 40000000
 *   sqrt   sqrt(4.0) = 2.0             -> 40000000
 *   sqrt2  sqrt(6.25) = 2.5            -> 40200000
 *   rsqrt  1.0 / sqrt(4.0) = 0.5       -> 3f000000
 *   neg    -(1.5) = bfc00000   abs |-2.25| = 40100000
 *   cvtw   cvt.w.s 2.75 = 2, -2.75 = -2 (fffffffe)
 *   cvtw_sat  3e9 saturates to 7fffffff; -3e9 to 80000000 (hardware-recorded
 *             ps2autotests convert: cvt.w.s 4f000000 -> 7fffffff)
 *   cvts   cvt.s.w 7 = 40e00000, -1 = bf800000
 *   cvts_max cvt.s.w 7fffffff = 4effffff (truncated; hardware row in
 *             ps2autotests convert.expected)
 *   lt     1.5 < 2.25 = 1;  lt2 2.25 < 1.5 = 0;  eq 1.5 == 1.5 = 1;
 *   le     1.5 <= 1.5 = 1  (FCR31 bit 23 read with cfc1)
 *   bc1    C-level `if (a < b)` = 1
 *   madd   adda 1.5+2.25 = 3.75; madd.s 2.0*0.5 -> 4.75 = 40980000
 *   msub   adda 3.75; msub.s 1.0*0.5 -> 3.25 = 40500000
 *   max    max(1.5, -2.25) = 3fc00000   min = c0100000
 *   ovf    3e38 * 10 overflows -> clamped to the EE's +MAX 7fffffff (exponent
 *          ff, full mantissa: hardware row `mul CF_MAX, CF_MAX: 7fffffff` in
 *          ps2autotests ee_fpu/muldiv.expected)
 *   novf   -3e38 * 10 -> ffffffff
 *   unf    1e-30 * 1e-30 underflows -> 00000000
 *   mtc1   mtc1/mfc1 round trip of deadbeef
 */
#include "ps2test.h"

typedef union {
    float f;
    u32 u;
} fb;

volatile float f_15 = 1.5f, f_225 = 2.25f, f_3 = 3.0f, f_05 = 0.5f, f_1 = 1.0f, f_4 = 4.0f, f_625 = 6.25f;
volatile float f_2 = 2.0f, f_275 = 2.75f, f_n275 = -2.75f, f_3e9 = 3.0e9f, f_n3e9 = -3.0e9f;
volatile float f_n225 = -2.25f, f_big = 3.0e38f, f_nbig = -3.0e38f, f_10 = 10.0f, f_tiny = 1.0e-30f;
volatile s32 i_7 = 7, i_n1 = -1, i_max = 0x7FFFFFFF;
volatile u32 u_pat = 0xDEADBEEFu;

static void p(const char* n, u32 v) {
    sio_puts(n);
    sio_putc('=');
    sio_puthex(v, 8);
    sio_putc('\n');
}
static u32 bits(float f) {
    fb x;
    x.f = f;
    return x.u;
}

#define ASM_BEGIN ".set push\n\t.set noreorder\n\t"
#define ASM_END "\n\t.set pop"

static u32 cvt_w(float f) {
    u32 r;
    __asm__ volatile(ASM_BEGIN "cvt.w.s $f0, %1\n\tmfc1 %0, $f0" ASM_END : "=r"(r) : "f"(f) : "$f0");
    return r;
}
static u32 cvt_s(s32 i) {
    u32 r;
    __asm__ volatile(ASM_BEGIN "mtc1 %1, $f0\n\tcvt.s.w $f0, $f0\n\tmfc1 %0, $f0" ASM_END : "=r"(r) : "r"(i) : "$f0");
    return r;
}
static u32 cond_bit(u32 fcr) { return (fcr >> 23) & 1u; }
#define CMP(insn, a, b)                                                                              \
    ({                                                                                               \
        u32 fcr_;                                                                                    \
        __asm__ volatile(ASM_BEGIN insn " %1, %2\n\tnop\n\tcfc1 %0, $31" ASM_END : "=r"(fcr_) : "f"(a), "f"(b)); \
        cond_bit(fcr_);                                                                              \
    })

int main(void) {
    float a = f_15, b = f_225;
    p("add", bits(a + b));
    p("sub", bits(a - b));
    p("mul", bits(f_3 * f_05));
    p("div", bits(f_1 / f_4));
    p("div2", bits(f_3 / f_15));
    {
        float r;
        __asm__ volatile("sqrt.s %0, %1" : "=f"(r) : "f"(f_4));
        p("sqrt", bits(r));
        __asm__ volatile("sqrt.s %0, %1" : "=f"(r) : "f"(f_625));
        p("sqrt2", bits(r));
        __asm__ volatile("rsqrt.s %0, %1, %2" : "=f"(r) : "f"(f_1), "f"(f_4));
        p("rsqrt", bits(r));
    }
    p("neg", bits(-a));
    p("abs", bits(__builtin_fabsf(f_n225)));
    p("cvtw", cvt_w(f_275));
    p("cvtw_neg", cvt_w(f_n275));
    p("cvtw_sat", cvt_w(f_3e9));
    p("cvtw_nsat", cvt_w(f_n3e9));
    p("cvts", cvt_s(i_7));
    p("cvts_neg", cvt_s(i_n1));
    p("cvts_max", cvt_s(i_max));
    p("lt", CMP("c.lt.s", a, b));
    p("lt2", CMP("c.lt.s", b, a));
    p("eq", CMP("c.eq.s", a, a));
    p("le", CMP("c.le.s", a, a));
    p("bc1", (a < b) ? 1u : 0u);
    {
        float r;
        __asm__ volatile(ASM_BEGIN "adda.s %1, %2\n\tmadd.s %0, %3, %4" ASM_END
                         : "=f"(r)
                         : "f"(a), "f"(b), "f"(f_2), "f"(f_05));
        p("madd", bits(r));
        __asm__ volatile(ASM_BEGIN "adda.s %1, %2\n\tmsub.s %0, %3, %4" ASM_END
                         : "=f"(r)
                         : "f"(a), "f"(b), "f"(f_1), "f"(f_05));
        p("msub", bits(r));
        __asm__ volatile("max.s %0, %1, %2" : "=f"(r) : "f"(a), "f"(f_n225));
        p("max", bits(r));
        __asm__ volatile("min.s %0, %1, %2" : "=f"(r) : "f"(a), "f"(f_n225));
        p("min", bits(r));
    }
    p("ovf", bits(f_big * f_10));
    p("novf", bits(f_nbig * f_10));
    p("unf", bits(f_tiny * f_tiny));
    {
        u32 r;
        __asm__ volatile(ASM_BEGIN "mtc1 %1, $f0\n\tmfc1 %0, $f0" ASM_END : "=r"(r) : "r"(u_pat) : "$f0");
        p("mtc1", r);
    }
    test_exit(0);
    return 0;
}
