/* Static-scanner probe: this program is NEVER meant to be run to completion
 * (it calls kernel syscalls that need the M2 HLE kernel). Its purpose is to
 * give `ps2emu info`'s syscall histogram real ps2dev codegen to chew on:
 * every EE_SYSCALL below must be found with the right number.
 *
 * Expected histogram (see tests/unit/mips_bin_test.cpp):
 *   0x3C SetupThread x1, 0x3D SetupHeap x1, 0x64 FlushCache x2,
 *   0x34 iWakeupThread (i-variant, encoded as -0x34) x1, 0x20 CreateThread x1
 */
#include "ps2test.h"

volatile int sink;

int main(void) {
    sink = EE_SYSCALL1(0x3C, 0);   /* SetupThread */
    sink = EE_SYSCALL1(0x3D, 0);   /* SetupHeap */
    sink = EE_SYSCALL1(0x64, 0);   /* FlushCache */
    sink = EE_SYSCALL1(0x64, 2);   /* FlushCache again */
    sink = EE_SYSCALL1(-0x34, 1);  /* iWakeupThread: interrupt-context variant */
    sink = EE_SYSCALL1(0x20, 0);   /* CreateThread */
    sio_puts("probe done\n");
    test_exit(sink);
    return 0;
}
