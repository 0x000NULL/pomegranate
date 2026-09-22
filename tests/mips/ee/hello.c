/* M1 exit test: the CPU core, bss zeroing, SIO tap and debug exit port. */
#include "ps2test.h"

static u32 bss_word[4];
static const char* const msg = "hello from EE\n";

int main(void) {
    sio_puts(msg);
    sio_puts("bss=");
    sio_puthex(bss_word[0] | bss_word[1] | bss_word[2] | bss_word[3], 8);
    sio_putc('\n');
    u64 wide = 0x123456789ABCDEF0ull;
    sio_puts("dsll=");
    sio_puthex64(wide << 4);
    sio_putc('\n');
    sio_puts("dec=");
    sio_putdec(-1234567);
    sio_putc('\n');
    test_exit(0);
    return 0;
}
