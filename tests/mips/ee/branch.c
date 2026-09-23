/* branch: conditional branches, likely branches, jumps, links.
 *
 *   sum      0..99 summed in a loop = 4950 = 0x1356
 *   cls_m5   classification bits of -5: bit0 v<0, bit1 v<=0, bit2 v>0,
 *            bit3 v>=0, bit4 v==0, bit5 v!=0 -> bits 0,1,5 = 0x23
 *   cls_0    bits 1,3,4 = 0x1a       cls_7  bits 2,3,5 = 0x2c
 *   beql_eq  beql taken: delay slot (r += 1) executes, the +16 is jumped
 *            over -> 1
 *   beql_ne  beql not taken: the slot is skipped, +16 executes -> 0x10
 *   bnel_ne  bnel taken (a != b) -> 1      bnel_eq not taken -> 0x10
 *   bgezl_0  bgezl on 0 taken -> 1         bltzl_0 not taken -> 0x10
 *   blezl_m5 taken -> 1                    bgtzl_m5 not taken -> 0x10
 *   link_ok  jal's $ra == the address after the delay slot -> 1
 *   bal_ok   bgezal $zero links likewise -> 1
 *   jr_tab   switch on a volatile 2 (jump table / compare chain) -> 0x22
 *   fp_call  call through a volatile function pointer table: f1(3) = 3*3+1
 *            = 10 -> 0xa
 *   jr_ret   plain function return -> 0x5
 */
#include "ps2test.h"

volatile s32 v_m5 = -5, v_0 = 0, v_7 = 7, v_100 = 100, v_2 = 2, v_3 = 3;

static void p(const char* n, u32 v) {
    sio_puts(n);
    sio_putc('=');
    sio_puthex(v, 8);
    sio_putc('\n');
}

static u32 classify(s32 v) {
    u32 r = 0;
    if (v < 0) r |= 1;
    if (v <= 0) r |= 2;
    if (v > 0) r |= 4;
    if (v >= 0) r |= 8;
    if (v == 0) r |= 16;
    if (v != 0) r |= 32;
    return r;
}

static u32 f1(u32 x) { return x * x + 1; }
static u32 f2(u32 x) { return x + 100; }
static u32 (*volatile fn_tab[2])(u32) = {f2, f1};

static __attribute__((noinline)) u32 five(void) { return 5; }

#define ASM_BEGIN ".set push\n\t.set noreorder\n\t"
#define ASM_END "\n\t.set pop"

/* r = 0; <likely branch> 1f with slot r += 1; r += 16; 1: */
#define LIKELY2(insn, a, b)                                                                          \
    ({                                                                                               \
        u32 r_ = 0;                                                                                  \
        __asm__ volatile(ASM_BEGIN insn " %1, %2, 1f\n\taddiu %0, %0, 1\n\taddiu %0, %0, 16\n1:" ASM_END \
                         : "+r"(r_)                                                                  \
                         : "r"(a), "r"(b));                                                          \
        r_;                                                                                          \
    })
#define LIKELY1(insn, a)                                                                             \
    ({                                                                                               \
        u32 r_ = 0;                                                                                  \
        __asm__ volatile(ASM_BEGIN insn " %1, 1f\n\taddiu %0, %0, 1\n\taddiu %0, %0, 16\n1:" ASM_END \
                         : "+r"(r_)                                                                  \
                         : "r"(a));                                                                  \
        r_;                                                                                          \
    })

int main(void) {
    u32 sum = 0;
    for (s32 i = 0; i < v_100; ++i) sum += (u32)i;
    p("sum", sum);
    p("cls_m5", classify(v_m5));
    p("cls_0", classify(v_0));
    p("cls_7", classify(v_7));

    p("beql_eq", LIKELY2("beql", v_7, v_7));
    p("beql_ne", LIKELY2("beql", v_7, v_m5));
    p("bnel_ne", LIKELY2("bnel", v_7, v_m5));
    p("bnel_eq", LIKELY2("bnel", v_7, v_7));
    p("bgezl_0", LIKELY1("bgezl", v_0));
    p("bltzl_0", LIKELY1("bltzl", v_0));
    p("blezl_m5", LIKELY1("blezl", v_m5));
    p("bgtzl_m5", LIKELY1("bgtzl", v_m5));

    {
        u32 ra, after;
        __asm__ volatile(ASM_BEGIN
                         "jal 1f\n\t"
                         "nop\n"
                         "2:\n\t"
                         "nop\n"
                         "1:\n\t"
                         "move %0, $ra\n\t"
                         ".set macro\n\t"
                         "la %1, 2b" ASM_END
                         : "=&r"(ra), "=&r"(after)
                         :
                         : "$31");
        p("link_ok", ra == after);
        __asm__ volatile(ASM_BEGIN
                         "bgezal $zero, 1f\n\t"
                         "nop\n"
                         "2:\n\t"
                         "nop\n"
                         "1:\n\t"
                         "move %0, $ra\n\t"
                         ".set macro\n\t"
                         "la %1, 2b" ASM_END
                         : "=&r"(ra), "=&r"(after)
                         :
                         : "$31");
        p("bal_ok", ra == after);
    }

    {
        u32 r;
        switch (v_2) {
            case 0: r = 0x10; break;
            case 1: r = 0x11; break;
            case 2: r = 0x22; break;
            case 3: r = 0x33; break;
            case 4: r = 0x44; break;
            case 5: r = 0x55; break;
            default: r = 0xFF; break;
        }
        p("jr_tab", r);
    }
    p("fp_call", fn_tab[1](v_3));
    p("jr_ret", five());
    test_exit(0);
    return 0;
}
