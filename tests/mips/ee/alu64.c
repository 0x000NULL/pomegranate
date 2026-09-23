/* alu64: 64-bit and 32-bit integer ALU through ordinary GCC codegen on
 * volatile inputs (so nothing is constant-folded). Every line is
 * `name=hex`; the expected values below are derived by hand.
 *
 *   a = 123456789abcdef0  b = 0fedcba987654321  n = f123456789abcdef (s64)
 *   x = 80000001          y = 7fffffff          sh = 4, sh2 = 36
 *
 *   add64  a+b: def0+4321=1_2211 c1; 9abc+8765+1=1_2222 c1; 5678+cba9+1=1_2222 c1;
 *               1234+0fed+1=2222              -> 2222222222222211
 *   sub64  a-b: def0-4321=9bcf; 9abc-8765=1357; 5678-cba9=-7531 -> 8acf borrow;
 *               1234-0fed-1=0246             -> 02468acf13579bcf
 *   and64  nibble-wise 1&0 2&f 3&e 4&d ...     -> 0224422882244220
 *   or64                                       -> 1ffddff99ffddff1
 *   xor64                                      -> 1dd99dd11dd99dd1
 *   nor64  ~(a|b)                              -> e00220066002200e
 *   dsll4  a<<4 = 23456789abcdef00  dsll36 a<<36 = (a<<32)<<4 = abcdef0000000000
 *   dsrl4  a>>4 = 0123456789abcdef  dsrl36 a>>36 = 0000000001234567
 *   dsra4  n>>4 = ff123456789abcde  dsra36 n>>36 = ffffffffff123456
 *   dsllv/dsrlv36/dsrav: same values through the variable-shift forms
 *   daddiu a-1 = 123456789abcdeef
 *   sltu64 a<b = 0   slt64 n<0 = 1
 *   add32  x+y = 1_00000000 -> 00000000   sub32 x-y = 00000002
 *   slt32  (s32)x<(s32)y = 1   sltu32 x<y = 0
 *   sll32  x<<4 = 00000010  srl32 x>>4 = 08000000  sra32 (s32)x>>4 = f8000000
 *   sext   (u64)(s64)(s32)x = ffffffff80000001   zext (u64)x = 0000000080000001
 *   slti   (s32)x < -1 = 1   sltiu x < 0xffffffff = 1
 *   andi   x&0xffff = 00000001  ori x|0xffff = 8000ffff  xori x^0xffff = 8000fffe
 *   hi16   x & 0xffff0000 = 80000000   sel (sh!=0 ? x : y) = 80000001
 */
#include "ps2test.h"

volatile u64 va = 0x123456789ABCDEF0ull;
volatile u64 vb = 0x0FEDCBA987654321ull;
volatile s64 vn = (s64)0xF123456789ABCDEFull;
volatile u32 vx = 0x80000001u;
volatile u32 vy = 0x7FFFFFFFu;
volatile int vsh = 4;
volatile int vsh2 = 36;

static void p64(const char* n, u64 v) {
    sio_puts(n);
    sio_putc('=');
    sio_puthex64(v);
    sio_putc('\n');
}
static void p32(const char* n, u32 v) {
    sio_puts(n);
    sio_putc('=');
    sio_puthex(v, 8);
    sio_putc('\n');
}

int main(void) {
    u64 a = va, b = vb;
    s64 n = vn;
    u32 x = vx, y = vy;
    int sh = vsh, sh2 = vsh2;

    p64("add64", a + b);
    p64("sub64", a - b);
    p64("and64", a & b);
    p64("or64", a | b);
    p64("xor64", a ^ b);
    p64("nor64", ~(a | b));
    p64("dsll4", a << 4);
    p64("dsll36", a << 36);
    p64("dsrl4", a >> 4);
    p64("dsrl36", a >> 36);
    p64("dsra4", (u64)(n >> 4));
    p64("dsra36", (u64)(n >> 36));
    p64("dsllv", a << sh);
    p64("dsrlv36", a >> sh2);
    p64("dsrav", (u64)(n >> sh));
    p64("daddiu", a - 1);
    p32("sltu64", a < b);
    p32("slt64", n < 0);
    p32("add32", x + y);
    p32("sub32", x - y);
    p32("slt32", (s32)x < (s32)y);
    p32("sltu32", x < y);
    p32("sll32", x << 4);
    p32("srl32", x >> 4);
    p32("sra32", (u32)((s32)x >> 4));
    p32("sllv", x << sh);
    p32("srlv", x >> sh);
    p32("srav", (u32)((s32)x >> sh));
    p64("sext", (u64)(s64)(s32)x);
    p64("zext", (u64)x);
    p32("slti", (s32)x < -1);
    p32("sltiu", x < 0xFFFFFFFFu);
    p32("andi", x & 0xFFFF);
    p32("ori", x | 0xFFFF);
    p32("xori", x ^ 0xFFFF);
    p32("hi16", x & 0xFFFF0000u);
    p32("sel", sh != 0 ? x : y);
    test_exit(0);
    return 0;
}
