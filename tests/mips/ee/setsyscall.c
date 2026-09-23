/* setsyscall: SetSyscall overrides and GetEntryAddress (M2).
 *
 *   - MachineType (0x7E) is 0 on a retail console
 *   - SetSyscall(0x7E, fn): `syscall` with $v1 = 0x7E now runs the guest
 *     function in the caller's context; its return value is the syscall's
 *     result and the caller's $s0 and $ra come back intact
 *   - an override receives the syscall's arguments (Deci2Call -> a + b)
 *   - GetEntryAddress(n) for n <= 0xEF returns the kernel's trampoline
 *     slot 0x9FC10000 + n * 16 (DECISIONS.md #35); calling it as a
 *     function executes syscall n and returns to $ra (0x7F GetMemorySize
 *     -> 0x02000000); n > 0xEF -> 0
 */
#include "ps2test.h"

PS2TEST_DEFINE_THREAD_ROOT(thread_root);

static int my_machine_type(void) { return 0x1234; }

static int my_deci2(int a, int b) { return a + b; }

/* $s0 = 0x5A5A; $t9 = $ra; syscall 0x7E; report v0, s0 and (t9 ^ ra). */
static u32 call_override(u32* s0_after, u32* ra_diff) {
    u32 r, s0v, rad;
    __asm__ volatile(
        ".set push\n\t"
        ".set noreorder\n\t"
        "addiu $16, $zero, 0x5A5A\n\t"
        "move  $25, $31\n\t"
        "addiu $3, $zero, 0x7E\n\t"
        "syscall\n\t"
        "move  %0, $2\n\t"
        "move  %1, $16\n\t"
        "xor   %2, $25, $31\n\t"
        ".set pop"
        : "=&r"(r), "=&r"(s0v), "=&r"(rad)
        :
        : "$2", "$3", "$16", "$25", "$31", "memory");
    *s0_after = s0v;
    *ra_diff = rad;
    return r;
}

int main(void) {
    u32 r, s0v, rad, addr;
    u32 (*fn)(void);
    ps2test_setup_thread(thread_root);
    ps2test_kv("machine type", EE_SYSCALL0(NR_MachineType));

    EE_SYSCALL2(NR_SetSyscall, NR_MachineType, my_machine_type);
    r = call_override(&s0v, &rad);
    sio_puts("override -> ");
    sio_puthex(r, 4);
    sio_putc('\n');
    ps2test_kv("s0 ok", s0v == 0x5A5A);
    ps2test_kv("ra ok", rad == 0);

    EE_SYSCALL2(NR_SetSyscall, 0x7C, my_deci2);
    ps2test_kv("override with args", EE_SYSCALL2(0x7C, 40, 2));

    addr = (u32)EE_SYSCALL1(NR_GetEntryAddress, NR_GetMemorySize);
    sio_puts("entry(0x7F) addr -> ");
    sio_puthex(addr, 8);
    sio_putc('\n');
    fn = (u32(*)(void))addr;
    sio_puts("entry(0x7F) called -> ");
    sio_puthex(fn(), 8);
    sio_putc('\n');
    ps2test_kv("entry(0xF5)", EE_SYSCALL1(NR_GetEntryAddress, 0xF5));
    test_exit(0);
    return 0;
}
