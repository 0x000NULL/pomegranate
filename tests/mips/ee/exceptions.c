/* exceptions: level 1 exception delivery through the kernel's exception
 * table (M10). One handler is installed with SetVCommonHandler (ExcCode 4,
 * 5, 9) and SetVTLBRefillHandler (1, 2, 3), the table ps2sdk's
 * GetExceptionHandler reads (ee/kernel/src/getkernel.c). It records Cause,
 * EPC, BadVAddr and Status, sets EPC to the resume address the test left
 * in rec[5] and ERETs. Each line prints:
 *
 *   code  Cause.ExcCode (ps2tek "EE COP0 Registers": 1 TLB Modified, 2/3
 *         TLB Refill/Invalid load/store, 4/5 Address Error load/store,
 *         9 Breakpoint)
 *   bd    Cause.BD: 1 when the faulting instruction sat in a delay slot
 *   epc   1 if EPC is the faulting instruction (the branch when bd = 1)
 *   badv  1 if BadVAddr is the faulting address (Address Error and TLB
 *         codes only, ps2tek: "BadVAddr is written to when a TLB Refill,
 *         TLB Modified, TLB Invalid, or Address Error exception occurs";
 *         for break, 1 = still the previous test's value)
 *   exl   Status.EXL inside the handler
 *   dst   the load's destination after the exception: untouched (deadbeef)
 *
 * Address errors: lw at base+1, sw at base+2, a fetch from a pc with
 * pc & 3 = 2, and a misaligned lw in a taken branch's delay slot.
 * TLB: a load and a store at 0x0A000000, which no kernel TLB entry maps
 * (refill); entry 40 written with an invalid even page (load -> code 2)
 * and a valid odd page onto RAM 0x01801000; then a valid, clean (D = 0)
 * even page onto RAM 0x01800000, where a load works and a store raises
 * TLB Modified and leaves memory alone, and with D = 1 the store lands.
 */
#include "ps2test.h"

#define NR_SetVTLBRefillHandler 0x0D
#define NR_SetVCommonHandler 0x0E

/* rec: 0 cause, 1 epc, 2 badvaddr, 3 status, 4 count, 5 resume, 6 dst */
volatile u32 rec[8] __attribute__((used, aligned(16)));

extern void exc_handler(void);
extern u32 t_adel(u32 base);
extern u32 t_ades(u32 base);
extern u32 t_fetch(void);
extern u32 t_bd(u32 base);
extern u32 t_break(void);
extern u32 t_lw(u32 addr);
extern u32 t_sw(u32 addr, u32 v);

__asm__(
    ".text\n"
    ".set push\n"
    ".set noreorder\n"
    ".set noat\n"
    ".globl exc_handler\n"
    "exc_handler:\n"
    "  la    $k0, rec\n"
    "  mfc0  $k1, $13\n"
    "  sw    $k1, 0($k0)\n"
    "  mfc0  $k1, $14\n"
    "  sw    $k1, 4($k0)\n"
    "  mfc0  $k1, $8\n"
    "  sw    $k1, 8($k0)\n"
    "  mfc0  $k1, $12\n"
    "  sw    $k1, 12($k0)\n"
    "  lw    $k1, 16($k0)\n"
    "  addiu $k1, $k1, 1\n"
    "  sw    $k1, 16($k0)\n"
    "  lw    $k1, 20($k0)\n"
    "  mtc0  $k1, $14\n"
    "  sync.p\n"
    "  eret\n"
    "  nop\n"
    /* Each test returns the address of the instruction expected in EPC. */
    ".globl t_adel\n"
    "t_adel:\n"
    "  la    $t0, 1f\n"
    "  la    $t2, rec\n"
    "  sw    $t0, 20($t2)\n"
    "  lui   $t1, 0xdead\n"
    "  ori   $t1, $t1, 0xbeef\n"
    "0: lw   $t1, 1($a0)\n"
    "1: sw   $t1, 24($t2)\n"
    "  la    $v0, 0b\n"
    "  jr    $ra\n"
    "  nop\n"
    ".globl t_ades\n"
    "t_ades:\n"
    "  la    $t0, 1f\n"
    "  la    $t2, rec\n"
    "  sw    $t0, 20($t2)\n"
    "0: sw   $zero, 2($a0)\n"
    "1: la   $v0, 0b\n"
    "  jr    $ra\n"
    "  nop\n"
    ".globl t_fetch\n"
    "t_fetch:\n"
    "  la    $t0, 2f\n"
    "  la    $t2, rec\n"
    "  sw    $t0, 20($t2)\n"
    "  la    $t0, 1f\n"
    "  addiu $t0, $t0, 2\n"
    "  jr    $t0\n"
    "  nop\n"
    "1: nop\n"
    "  nop\n"
    "2: la   $v0, 1b\n"
    "  jr    $ra\n"
    "  addiu $v0, $v0, 2\n"
    ".globl t_bd\n"
    "t_bd:\n"
    "  la    $t0, 1f\n"
    "  la    $t2, rec\n"
    "  sw    $t0, 20($t2)\n"
    "0: beq  $zero, $zero, 1f\n"
    "  lw    $t1, 1($a0)\n"
    "  nop\n"
    "1: la   $v0, 0b\n"
    "  jr    $ra\n"
    "  nop\n"
    ".globl t_break\n"
    "t_break:\n"
    "  la    $t0, 1f\n"
    "  la    $t2, rec\n"
    "  sw    $t0, 20($t2)\n"
    "0: break 0x123\n"
    "1: la   $v0, 0b\n"
    "  jr    $ra\n"
    "  nop\n"
    ".globl t_lw\n"
    "t_lw:\n"
    "  la    $t0, 1f\n"
    "  la    $t2, rec\n"
    "  sw    $t0, 20($t2)\n"
    "  lui   $t1, 0xdead\n"
    "  ori   $t1, $t1, 0xbeef\n"
    "0: lw   $t1, 0($a0)\n"
    "1: sw   $t1, 24($t2)\n"
    "  la    $v0, 0b\n"
    "  jr    $ra\n"
    "  nop\n"
    ".globl t_sw\n"
    "t_sw:\n"
    "  la    $t0, 1f\n"
    "  la    $t2, rec\n"
    "  sw    $t0, 20($t2)\n"
    "0: sw   $a1, 0($a0)\n"
    "1: la   $v0, 0b\n"
    "  jr    $ra\n"
    "  nop\n"
    ".set pop\n");

static void report(const char* name, u32 site, u32 badv, u32 count0, int show_dst) {
    sio_puts(name);
    if (rec[4] == count0) {
        sio_puts(": no exception\n");
        return;
    }
    sio_puts(": code=");
    sio_putdec((s32)((rec[0] >> 2) & 31u));
    sio_puts(" bd=");
    sio_putdec((s32)(rec[0] >> 31));
    sio_puts(" epc=");
    sio_putdec(rec[1] == site);
    sio_puts(" badv=");
    sio_putdec(rec[2] == badv);
    sio_puts(" exl=");
    sio_putdec((s32)((rec[3] >> 1) & 1u));
    if (show_dst) {
        sio_puts(" dst=");
        sio_puthex(rec[6], 8);
    }
    sio_putc('\n');
}

static void tlb_write(u32 index, u32 hi, u32 lo0, u32 lo1) {
    __asm__ volatile(
        "mtc0 $zero, $5\n\t"
        "mtc0 %0, $10\n\t"
        "mtc0 %1, $2\n\t"
        "mtc0 %2, $3\n\t"
        "mtc0 %3, $0\n\t"
        "sync.p\n\t"
        "tlbwi\n\t"
        "sync.p"
        :
        : "r"(hi), "r"(lo0), "r"(lo1), "r"(index));
}

/* EntryLo for physical page `pa`: PFN | C = 3 (cached) | D | V | G. */
#define LO(pa, d) ((((pa) >> 12) << 6) | (3u << 3) | ((d) ? 4u : 0u) | 2u | 1u)

static u32 data[4] __attribute__((aligned(16)));

int main(void) {
    u32 code;
    for (code = 1; code <= 3; ++code) EE_SYSCALL2(NR_SetVTLBRefillHandler, code, exc_handler);
    EE_SYSCALL2(NR_SetVCommonHandler, 4, exc_handler);
    EE_SYSCALL2(NR_SetVCommonHandler, 5, exc_handler);
    EE_SYSCALL2(NR_SetVCommonHandler, 9, exc_handler);

    const u32 base = (u32)data;
    u32 n, site;

    n = rec[4];
    site = t_adel(base);
    report("adel", site, base + 1, n, 1);
    n = rec[4];
    site = t_ades(base);
    report("ades", site, base + 2, n, 0);
    n = rec[4];
    site = t_fetch();
    report("fetch", site, site, n, 0);
    n = rec[4];
    site = t_bd(base);
    report("bd", site, base + 1, n, 0);
    n = rec[4];
    site = t_break();
    report("break", site, base + 1, n, 0); /* BadVAddr not written: still bd's */

    n = rec[4];
    site = t_lw(0x0A000000u);
    report("refill_l", site, 0x0A000000u, n, 1);
    n = rec[4];
    site = t_sw(0x0A000010u, 1);
    report("refill_s", site, 0x0A000010u, n, 0);

    /* RAM 0x01800000 / 0x01801000 through kseg0. */
    volatile u32* even = (volatile u32*)0x81800000u;
    volatile u32* odd = (volatile u32*)0x81801000u;
    *even = 0x11111111u;
    *odd = 0x22222222u;
    even[2] = 0x55555555u;

    tlb_write(40, 0x0C000000u, 0, LO(0x01801000u, 1));
    n = rec[4];
    site = t_lw(0x0C000000u);
    report("invalid_l", site, 0x0C000000u, n, 1);
    n = rec[4];
    site = t_sw(0x0C000004u, 3);
    report("invalid_s", site, 0x0C000004u, n, 0);
    n = rec[4];
    t_lw(0x0C001000u);
    sio_puts("odd page: ");
    sio_puthex(rec[4] == n ? rec[6] : 0u, 8);
    sio_putc('\n');

    tlb_write(40, 0x0C000000u, LO(0x01800000u, 0), LO(0x01801000u, 1));
    n = rec[4];
    t_lw(0x0C000000u);
    sio_puts("clean load: ");
    sio_puthex(rec[4] == n ? rec[6] : 0u, 8);
    sio_putc('\n');
    n = rec[4];
    site = t_sw(0x0C000008u, 0x33333333u);
    report("modified", site, 0x0C000008u, n, 0);
    sio_puts("after modified: ");
    sio_puthex(even[2], 8);
    sio_putc('\n');

    tlb_write(40, 0x0C000000u, LO(0x01800000u, 1), LO(0x01801000u, 1));
    n = rec[4];
    t_sw(0x0C000008u, 0x44444444u);
    sio_puts("dirty store: ");
    sio_puthex(rec[4] == n ? even[2] : 0u, 8);
    sio_putc('\n');

    /* Back to the kernel's spare entry (invalid, kseg3 VPN). */
    tlb_write(40, 0xE0000000u + (40u << 13), 0, 0);
    ps2test_kv("exceptions", (s32)rec[4]);
    return 0;
}
