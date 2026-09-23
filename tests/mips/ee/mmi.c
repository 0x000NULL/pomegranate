/* mmi: the 128-bit multimedia instructions through inline asm. Operands are
 * loaded with LQ from aligned u32[4] blocks, results stored with SQ and
 * printed as 32 hex digits, most significant word (w3) first.
 *
 *   A = {w0 7fffffff, w1 ffffffff, w2 00000001, w3 80000000}
 *   B = {w0 00000001, w1 00000001, w2 00000001, w3 ffffffff}
 *   C = {w0 00000001, w1 80000000, w2 0, w3 0}
 *
 *   paddw   A+B wrap       {80000000, 00000000, 2, 7fffffff}
 *   psubw   A-B wrap       {7ffffffe, fffffffe, 0, 80000001}
 *   paddsw  signed sat     {7fffffff, 0, 2, 80000000}
 *   padduw  unsigned sat   {80000000, ffffffff, 2, ffffffff}
 *   psubuw  unsigned sat   {7ffffffe, fffffffe, 0, 0}
 *   paddh   16-bit lanes   A.h = [ffff,7fff, ffff,ffff, 0001,0000, 0000,8000]
 *                          B.h = [0001,0000, 0001,0000, 0001,0000, ffff,ffff]
 *                          -> [0000,7fff, 0000,ffff, 0002,0000, ffff,7fff]
 *                          = {7fff0000, ffff0000, 2, 7fffffff}
 *   paddub  8-bit unsigned sat: w0 ff+01 sat ff.. -> {7fffffff, ffffffff, 2, ffffffff}
 *   pand {1,1,1,80000000}  por {7fffffff,ffffffff,1,ffffffff}
 *   pxor {7ffffffe,fffffffe,0,7fffffff}  pnor {80000000,0,fffffffe,0}
 *   pcpyld A,B  {B.w0,B.w1,A.w0,A.w1} = {1,1,7fffffff,ffffffff}
 *   pcpyud A,B  {A.w2,A.w3,B.w2,B.w3} = {1,80000000,1,ffffffff}
 *   pextlw A,B  {B.w0,A.w0,B.w1,A.w1} = {1,7fffffff,1,ffffffff}
 *   pextuw A,B  {B.w2,A.w2,B.w3,A.w3} = {1,1,ffffffff,80000000}
 *   ppacw A,B   {B.w0,B.w2,A.w0,A.w2} = {1,1,7fffffff,1}
 *   plzcw A     w0: 7fffffff has 1 leading zero -> 0; w1: ffffffff 32 leading
 *               ones -> 31 (1f); only w1:w0 printed
 *   plzcw C     w0: 1 -> 30 (1e); w1: 80000000 -> 0
 *   psllh A,4   [fff0,fff0, fff0,fff0, 0010,0000, 0000,0000] = {fff0fff0,fff0fff0,10,0}
 *   psrlh A,4   [0fff,07ff, 0fff,0fff, 0,0, 0,0800] = {07ff0fff,0fff0fff,0,08000000}
 *   psrah A,4   [ffff,07ff, ffff,ffff, 0,0, 0,f800] = {07ffffff,ffffffff,0,f8000000}
 *   psllw A,4   {fffffff0,fffffff0,10,0}   psrlw A,4 {07ffffff,0fffffff,0,08000000}
 *   psraw A,4   {07ffffff,ffffffff,0,f8000000}
 *   qfsrv A,B   SA = 4 bytes (mtsab $zero,4): {A:B} >> 32 bits, low 128
 *               = {B.w1,B.w2,B.w3,A.w0} = {1,1,ffffffff,7fffffff}
 *   pmfhl.lw    after mult 3,4 (lo c) and mult1 5,6 (lo1 1e):
 *               {lo.w0, hi.w0, lo1.w0, hi1.w0} = {c,0,1e,0}
 *   pceqw A,B   {0,0,ffffffff,0}   pcgtw A,B {ffffffff,0,0,0}
 *   pmaxw A,B   {7fffffff,1,1,ffffffff}  pminw {1,ffffffff,1,80000000}
 *   pabsw A     {7fffffff,1,1,7fffffff} (80000000 saturates)
 *   pexew A     {A.w2,A.w1,A.w0,A.w3} = {1,ffffffff,7fffffff,80000000}
 *   prot3w A    {A.w1,A.w2,A.w0,A.w3} = {ffffffff,1,7fffffff,80000000}
 *   pextlb A,B  bytes [B.b0,A.b0,B.b1,A.b1,...] over the low 8 bytes:
 *               [01,ff,00,ff, 00,ff,00,7f, 01,ff,00,ff, 00,ff,00,ff]
 *               = {ff00ff01, 7f00ff00, ff00ff01, ff00ff00}
 *   pextlh A,B  [B.h0,A.h0,B.h1,A.h1,B.h2,A.h2,B.h3,A.h3]
 *               = [0001,ffff, 0000,7fff, 0001,ffff, 0000,ffff]
 *               = {ffff0001, 7fff0000, ffff0001, ffff0000}
 *   ppach A,B   h[0..3] = B.h[0,2,4,6] = [0001,0001,0001,ffff],
 *               h[4..7] = A.h[0,2,4,6] = [ffff,ffff,0001,0000]
 *               = {00010001, ffff0001, ffffffff, 00000001}
 *   pcpyh A     h[0..3] = A.h0 = ffff, h[4..7] = A.h4 = 0001
 *               = {ffffffff, ffffffff, 00010001, 00010001}
 *   pmtlo A / pmflo -> A; mflo afterwards = A.d0 = ffffffff7fffffff
 *   pmthi B / pmfhi -> B
 */
#include "ps2test.h"

static u32 A[4] __attribute__((aligned(16))) = {0x7FFFFFFFu, 0xFFFFFFFFu, 0x00000001u, 0x80000000u};
static u32 B[4] __attribute__((aligned(16))) = {0x00000001u, 0x00000001u, 0x00000001u, 0xFFFFFFFFu};
static u32 C[4] __attribute__((aligned(16))) = {0x00000001u, 0x80000000u, 0, 0};
static u32 R[4] __attribute__((aligned(16)));
volatile s32 v_3 = 3, v_4 = 4, v_5 = 5, v_6 = 6;

static void pq(const char* n) {
    sio_puts(n);
    sio_putc('=');
    sio_puthex(R[3], 8);
    sio_puthex(R[2], 8);
    sio_puthex(R[1], 8);
    sio_puthex(R[0], 8);
    sio_putc('\n');
}
static void pd(const char* n) {
    sio_puts(n);
    sio_putc('=');
    sio_puthex(R[1], 8);
    sio_puthex(R[0], 8);
    sio_putc('\n');
}

#define ASM_BEGIN ".set push\n\t.set noreorder\n\t"
#define ASM_END "\n\t.set pop"

/* R = op(a, b) */
#define RRR(op, a, b)                                                                                    \
    __asm__ volatile(ASM_BEGIN "lq $8, 0(%1)\n\tlq $9, 0(%2)\n\t" op " $10, $8, $9\n\tsq $10, 0(%0)" ASM_END \
                     :                                                                                   \
                     : "r"(R), "r"(a), "r"(b)                                                            \
                     : "$8", "$9", "$10", "memory")
/* R = op(a) (rd, rt form) */
#define RR(op, a)                                                                              \
    __asm__ volatile(ASM_BEGIN "lq $8, 0(%1)\n\t" op " $10, $8\n\tsq $10, 0(%0)" ASM_END      \
                     :                                                                         \
                     : "r"(R), "r"(a)                                                          \
                     : "$8", "$10", "memory")
/* R = op(a, imm) shift */
#define RRI(op, a, imm)                                                                        \
    __asm__ volatile(ASM_BEGIN "lq $8, 0(%1)\n\t" op " $10, $8, " #imm "\n\tsq $10, 0(%0)" ASM_END \
                     :                                                                         \
                     : "r"(R), "r"(a)                                                          \
                     : "$8", "$10", "memory")

int main(void) {
    RRR("paddw", A, B);   pq("paddw");
    RRR("psubw", A, B);   pq("psubw");
    RRR("paddsw", A, B);  pq("paddsw");
    RRR("padduw", A, B);  pq("padduw");
    RRR("psubuw", A, B);  pq("psubuw");
    RRR("paddh", A, B);   pq("paddh");
    RRR("paddub", A, B);  pq("paddub");
    RRR("pand", A, B);    pq("pand");
    RRR("por", A, B);     pq("por");
    RRR("pxor", A, B);    pq("pxor");
    RRR("pnor", A, B);    pq("pnor");
    RRR("pcpyld", A, B);  pq("pcpyld");
    RRR("pcpyud", A, B);  pq("pcpyud");
    RRR("pextlw", A, B);  pq("pextlw");
    RRR("pextuw", A, B);  pq("pextuw");
    RRR("ppacw", A, B);   pq("ppacw");
    RR("plzcw", A);       pd("plzcw_a");
    RR("plzcw", C);       pd("plzcw_c");
    RRI("psllh", A, 4);   pq("psllh");
    RRI("psrlh", A, 4);   pq("psrlh");
    RRI("psrah", A, 4);   pq("psrah");
    RRI("psllw", A, 4);   pq("psllw");
    RRI("psrlw", A, 4);   pq("psrlw");
    RRI("psraw", A, 4);   pq("psraw");
    __asm__ volatile(ASM_BEGIN "lq $8, 0(%1)\n\tlq $9, 0(%2)\n\tmtsab $zero, 4\n\tqfsrv $10, $8, $9\n\tsq $10, 0(%0)" ASM_END
                     :
                     : "r"(R), "r"(A), "r"(B)
                     : "$8", "$9", "$10", "memory");
    pq("qfsrv");
    __asm__ volatile(ASM_BEGIN "mult %1, %2\n\tmult1 %3, %4\n\tpmfhl.lw $10\n\tsq $10, 0(%0)" ASM_END
                     :
                     : "r"(R), "r"(v_3), "r"(v_4), "r"(v_5), "r"(v_6)
                     : "$10", "memory");
    pq("pmfhl_lw");
    RRR("pceqw", A, B);   pq("pceqw");
    RRR("pcgtw", A, B);   pq("pcgtw");
    RRR("pmaxw", A, B);   pq("pmaxw");
    RRR("pminw", A, B);   pq("pminw");
    RR("pabsw", A);       pq("pabsw");
    RR("pexew", A);       pq("pexew");
    RR("prot3w", A);      pq("prot3w");
    RRR("pextlb", A, B);  pq("pextlb");
    RRR("pextlh", A, B);  pq("pextlh");
    RRR("ppach", A, B);   pq("ppach");
    RR("pcpyh", A);       pq("pcpyh");
    {
        u64 lo;
        __asm__ volatile(ASM_BEGIN "lq $8, 0(%2)\n\tpmtlo $8\n\tpmflo $10\n\tsq $10, 0(%1)\n\tmflo %0" ASM_END
                         : "=&r"(lo)
                         : "r"(R), "r"(A)
                         : "$8", "$10", "memory");
        pq("pmflo");
        sio_puts("mflo_after_pmtlo=");
        sio_puthex64(lo);
        sio_putc('\n');
        __asm__ volatile(ASM_BEGIN "lq $8, 0(%1)\n\tpmthi $8\n\tpmfhi $10\n\tsq $10, 0(%0)" ASM_END
                         :
                         : "r"(R), "r"(B)
                         : "$8", "$10", "memory");
        pq("pmfhi");
    }
    test_exit(0);
    return 0;
}
