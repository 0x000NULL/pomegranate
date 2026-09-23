/* EE half of the SIF RPC end-to-end test (lane R, M3), linked with ps2sdk's
 * EE crt0/libkernel (sifcmd, sifrpc, loadfile, iopheap): an independent
 * implementation of the SIF command and RPC wire format drives the HLE IOP.
 *
 *   SifInitRpc                 INIT_CMD opt 0 / SET_SREG / INIT_CMD opt 1
 *   SifExecModuleBuffer        iopheap alloc, SIF1 DMA, loadfile MOD_BUF_LOAD
 *                              of the embedded rpc_server.irx, iopheap free
 *   SifBindRpc(0x1234)         bind an LLE server (retried until registered)
 *   SifCallRpc fno 1 / fno 2   rmode 1 (END + reply data)
 *   SifCallRpc NOWAIT, no end  rmode 0 (raw reply DMA + freed packet; polled
 *                              with SifCheckStatRpc)
 *   SifBindRpc(0x4321)         an unknown sid answers sd = NULL
 *
 * Output goes to the EE SIO TX register (like the freestanding tests); the
 * exit code to the emulator's debug exit port. */
#include <kernel.h>
#include <iopheap.h>
#include <loadfile.h>
#include <sifrpc.h>
#include <string.h>

/* Entry: ps2sdk's crt0 (__start) takes a non-zero $a0 as a loader argument
 * block; `ps2emu elf` passes argc = 1 there, so enter through a stub that
 * clears $a0/$a1 first (linked with -e sif_rpc_entry). */
__asm__(
    ".set push\n"
    ".set noreorder\n"
    ".globl sif_rpc_entry\n"
    "sif_rpc_entry:\n"
    "    move $a0, $zero\n"
    "    j __start\n"
    "    move $a1, $zero\n"
    ".set pop\n");

extern unsigned char rpc_server_irx[];
extern unsigned int size_rpc_server_irx;

#define SIO_TXFIFO ((volatile unsigned char *)0x1000F180)
#define DEBUG_EXIT ((volatile unsigned int *)0x1000FFF0)

static void puts_sio(const char *s) {
    while (*s) *SIO_TXFIFO = (unsigned char)*s++;
}

static void putdec(int v) {
    char b[12];
    int n = 0;
    unsigned int u = v < 0 ? (unsigned int)(-(long long)v) : (unsigned int)v;
    if (v < 0) *SIO_TXFIFO = '-';
    do {
        b[n++] = (char)('0' + u % 10);
        u /= 10;
    } while (u);
    while (n) *SIO_TXFIFO = (unsigned char)b[--n];
}

static void finish(int code) {
    puts_sio("-- TEST END\n");
    *DEBUG_EXIT = (unsigned int)code;
    for (;;) {
    }
}

static int sbuf[16] __attribute__((aligned(64)));
static int rbuf[16] __attribute__((aligned(64)));

int main(int argc, char *argv[]) {
    static SifRpcClientData_t cd __attribute__((aligned(64)));
    static SifRpcClientData_t cd2 __attribute__((aligned(64)));
    int id, mod_res = -1, i, tries;
    (void)argc;
    (void)argv;

    puts_sio("-- TEST BEGIN\n");
    SifInitRpc(0);
    puts_sio("rpc init ok\n");

    id = SifExecModuleBuffer(rpc_server_irx, size_rpc_server_irx, 0, NULL, &mod_res);
    puts_sio("load: ");
    puts_sio(id > 0 ? "ok" : "failed");
    puts_sio(", result ");
    putdec(mod_res);
    puts_sio("\n");
    if (id <= 0) finish(1);

    memset(&cd, 0, sizeof cd);
    for (tries = 0; tries < 1000; ++tries) {
        if (SifBindRpc(&cd, 0x1234, 0) < 0) {
            puts_sio("bind error\n");
            finish(2);
        }
        if (cd.server) break;
    }
    puts_sio(cd.server ? "bind ok\n" : "bind timed out\n");
    if (!cd.server) finish(3);

    for (i = 0; i < 4; ++i) sbuf[i] = i + 1;
    memset(rbuf, 0, sizeof rbuf);
    SifCallRpc(&cd, 1, 0, sbuf, 16, rbuf, 16, NULL, NULL);
    puts_sio("call 1:");
    for (i = 0; i < 4; ++i) {
        puts_sio(" ");
        putdec(rbuf[i]);
    }
    puts_sio("\n");

    memset(rbuf, 0, sizeof rbuf);
    SifCallRpc(&cd, 2, 0, sbuf, 48, rbuf, 4, NULL, NULL);
    puts_sio("call 2: size ");
    putdec(rbuf[0]);
    puts_sio("\n");

    /* rmode 0: no END command; the IOP DMAs the reply and frees the packet. */
    for (i = 0; i < 4; ++i) sbuf[i] = 10 * (i + 1);
    memset(rbuf, 0, sizeof rbuf);
    SifCallRpc(&cd, 1, SIF_RPC_M_NOWAIT, sbuf, 16, rbuf, 16, NULL, NULL);
    for (tries = 0; tries < 100000 && SifCheckStatRpc(&cd); ++tries)
        ;
    puts_sio("nowait call:");
    for (i = 0; i < 4; ++i) {
        puts_sio(" ");
        putdec(((volatile int *)rbuf)[i]);
    }
    puts_sio("\n");

    memset(&cd2, 0, sizeof cd2);
    SifBindRpc(&cd2, 0x4321, 0);
    puts_sio(cd2.server ? "unknown sid: bound?\n" : "unknown sid: not bound\n");

    finish(0);
    return 0;
}
