/* loadstore: every load/store width, sign/zero extension, the unaligned
 * LWL/LWR/LDL/LDR/SWL/SWR/SDL/SDR halves (little-endian semantics) and
 * LQ/SQ's ignored low address bits.
 *
 * buf[i] = 0x80 | i for i in 0..63 (bytes 80 81 82 ... bf).
 *   lb   buf[3]        = 83 -> sign-extended ffffff83     lbu -> 00000083
 *   lh   buf[4..5]     = 85 84 (LE) = 8584 -> ffff8584     lhu -> 00008584
 *   lw   buf[8..11]    = 8b8a8988 -> as u64 ffffffff8b8a8988; lwu 000000008b8a8988
 *   ld   buf[16..23]   = 9796959493929190
 *   lq   buf[32..47]   = w0 a3a2a1a0 w1 a7a6a5a4 w2 abaaa9a8 w3 afaeadac
 *   lq_lo buf+35       = same quadword (low 4 address bits ignored)
 * LWL/LWR with rt preset to 11111111, base = buf+8 (bytes 88 89 8a 8b 8c):
 *   lwl 1(base): address 9, k = 1: bytes [8],[9] into the top: 89 88 11 11 -> 89881111
 *   lwr 1(base): bytes [9],[10],[11] into the bottom: 11 8b 8a 89 -> 118b8a89
 *   lwl 4(base) + lwr 1(base) (unaligned word at 9) -> 8c8b8a89
 * LDL/LDR with rt preset to 1111111111111111, base = buf+16 (90..97):
 *   ldl 3(base): k = 3: bytes [16..19] into the top: 93 92 91 90 11 11 11 11
 *                -> 9392919011111111
 *   ldr 3(base): bytes [19..23] into the bottom: 11 11 11 97 96 95 94 93
 *                -> 1111119796959493
 * SWL/SWR of aabbccdd into zeroed words:
 *   swl 1(out): k = 1: top 2 bytes: mem[1] = aa, mem[0] = bb -> word 0000aabb
 *   swr 1(out): bottom 3 bytes: mem[1] = dd, mem[2] = cc, mem[3] = bb -> bbccdd00
 * SDL/SDR of 1122334455667788 into zeroed doublewords:
 *   sdl 3(out): top 4 bytes: mem[3] = 11, [2] = 22, [1] = 33, [0] = 44 -> 0000000011223344
 *   sdr 3(out): bottom 5 bytes: mem[3] = 88 [4] = 77 [5] = 66 [6] = 55 [7] = 44
 *               -> 4455667788000000
 *   sb/sh/sw/sd round trips: sb 5a at [1] -> word 00005a00 (rest zero);
 *   sh 1234 at [2] -> 12340000; sw deadbeef; sd 0123456789abcdef
 *   sq to out+5 lands at out+0: word0 = 00000001 (value {1,2,3,4} -> w3 = 4)
 */
#include "ps2test.h"

typedef signed char s8;
typedef short s16;

static u8 buf[64] __attribute__((aligned(16)));
static u32 out[8] __attribute__((aligned(16)));
static u64 out64[2] __attribute__((aligned(16)));
static u32 qin[4] __attribute__((aligned(16))) = {1, 2, 3, 4};
static u32 qout[4] __attribute__((aligned(16)));
volatile u32 v_pat = 0x11111111u;
volatile u64 v_pat64 = 0x1111111111111111ull;
volatile u32 v_word = 0xAABBCCDDu;
volatile u64 v_dword = 0x1122334455667788ull;
volatile u32 v_five = 5;

static void p32(const char* n, u32 v) {
    sio_puts(n);
    sio_putc('=');
    sio_puthex(v, 8);
    sio_putc('\n');
}
static void p64(const char* n, u64 v) {
    sio_puts(n);
    sio_putc('=');
    sio_puthex64(v);
    sio_putc('\n');
}

#define ASM_BEGIN ".set push\n\t.set noreorder\n\t"
#define ASM_END "\n\t.set pop"

int main(void) {
    for (u32 i = 0; i < 64; ++i) ((volatile u8*)buf)[i] = (u8)(0x80 | i);
    volatile u8* vb = buf;

    p32("lb", (u32)(s32)*(volatile s8*)(vb + 3));
    p32("lbu", (u32)*(volatile u8*)(vb + 3));
    p32("lh", (u32)(s32)*(volatile s16*)(vb + 4));
    p32("lhu", (u32)*(volatile u16*)(vb + 4));
    p64("lw", (u64)(s64)*(volatile s32*)(vb + 8));
    p64("lwu", (u64)*(volatile u32*)(vb + 8));
    p64("ld", *(volatile u64*)(vb + 16));

    __asm__ volatile(ASM_BEGIN "lq $8, 0(%1)\n\tsq $8, 0(%0)" ASM_END : : "r"(qout), "r"(buf + 32) : "$8", "memory");
    p32("lq_w0", qout[0]);
    p32("lq_w1", qout[1]);
    p32("lq_w2", qout[2]);
    p32("lq_w3", qout[3]);
    __asm__ volatile(ASM_BEGIN "lq $8, 0(%1)\n\tsq $8, 0(%0)" ASM_END : : "r"(qout), "r"(buf + 35) : "$8", "memory");
    p32("lq_lo_w0", qout[0]);
    p32("lq_lo_w3", qout[3]);

    {
        u32 r;
        r = v_pat;
        __asm__ volatile(ASM_BEGIN "lwl %0, 1(%1)" ASM_END : "+r"(r) : "r"(buf + 8) : "memory");
        p32("lwl", r);
        r = v_pat;
        __asm__ volatile(ASM_BEGIN "lwr %0, 1(%1)" ASM_END : "+r"(r) : "r"(buf + 8) : "memory");
        p32("lwr", r);
        r = v_pat;
        __asm__ volatile(ASM_BEGIN "lwl %0, 4(%1)\n\tlwr %0, 1(%1)" ASM_END : "+r"(r) : "r"(buf + 8) : "memory");
        p32("lwlr", r);
    }
    {
        u64 r;
        r = v_pat64;
        __asm__ volatile(ASM_BEGIN "ldl %0, 3(%1)" ASM_END : "+r"(r) : "r"(buf + 16) : "memory");
        p64("ldl", r);
        r = v_pat64;
        __asm__ volatile(ASM_BEGIN "ldr %0, 3(%1)" ASM_END : "+r"(r) : "r"(buf + 16) : "memory");
        p64("ldr", r);
    }
    {
        u32 w = v_word;
        out[0] = out[1] = 0;
        __asm__ volatile(ASM_BEGIN "swl %0, 1(%1)" ASM_END : : "r"(w), "r"(out) : "memory");
        p32("swl", ((volatile u32*)out)[0]);
        __asm__ volatile(ASM_BEGIN "swr %0, 5(%1)" ASM_END : : "r"(w), "r"(out) : "memory");
        p32("swr", ((volatile u32*)out)[1]);
        u64 d = v_dword;
        out64[0] = out64[1] = 0;
        __asm__ volatile(ASM_BEGIN "sdl %0, 3(%1)" ASM_END : : "r"(d), "r"(out64) : "memory");
        p64("sdl", ((volatile u64*)out64)[0]);
        __asm__ volatile(ASM_BEGIN "sdr %0, 11(%1)" ASM_END : : "r"(d), "r"(out64) : "memory");
        p64("sdr", ((volatile u64*)out64)[1]);
    }
    {
        volatile u32* vo = out;
        vo[0] = 0;
        ((volatile u8*)vo)[1] = 0x5A;
        p32("sb", vo[0]);
        vo[1] = 0;
        ((volatile u16*)vo)[3] = 0x1234;
        p32("sh", vo[1]);
        vo[2] = 0xDEADBEEFu;
        p32("sw", vo[2]);
        volatile u64* vd = out64;
        vd[0] = 0x0123456789ABCDEFull;
        p64("sd", vd[0]);
    }
    {
        qout[0] = qout[1] = qout[2] = qout[3] = 0;
        __asm__ volatile(ASM_BEGIN "lq $8, 0(%1)\n\tsq $8, 0(%0)" ASM_END
                         :
                         : "r"((u8*)qout + v_five), "r"(qin)
                         : "$8", "memory");
        p32("sq_lo_w0", ((volatile u32*)qout)[0]);
        p32("sq_lo_w3", ((volatile u32*)qout)[3]);
    }
    test_exit(0);
    return 0;
}
