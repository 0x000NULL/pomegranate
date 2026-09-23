/* M6 lane P: a DualShock 2 read through the real driver stack. ps2sdk's
 * sio2man.irx and padman.irx (embedded, loaded with SifExecModuleBuffer) run
 * LLE on the IOP and drive the emulated SIO2 register by register; libpad on
 * the EE talks to padman over SIF RPC and reads the pad area it DMAs back.
 *
 *   open ports 0 and 1, wait until both pads are stable
 *   report the mode id and mode table (digital 4 / analog 7)
 *   padSetMainMode(port 0, DUALSHOCK, LOCK), wait until done, id is 7
 *   wait for SELECT on port 0 (the script's sync marker), then print the
 *   port 0 buttons + sticks and the port 1 buttons for 8 consecutive frames
 *
 * The expected output (bin/ee_pad_read.expected) is derived from the pad
 * script bin/ee_pad_read.input by hand. The marker cancels the constant
 * latency between the script frame and the EE's view of it. */
#include <kernel.h>
#include <libpad.h>
#include <loadfile.h>
#include <sifrpc.h>

#include "pad_sio.h"

extern unsigned char sio2man_irx[];
extern unsigned int size_sio2man_irx;
extern unsigned char padman_irx[];
extern unsigned int size_padman_irx;

static char pad_area[2][256] __attribute__((aligned(64)));

static int load(const char *name, unsigned char *irx, unsigned int size) {
    int res = -1;
    int id = SifExecModuleBuffer(irx, size, 0, NULL, &res);
    puts_sio(name);
    puts_sio(id > 0 ? ": loaded, result " : ": load failed, result ");
    putdec(res);
    puts_sio("\n");
    return id > 0;
}

/* Waits (bounded) until the pad is stable. */
static int wait_stable(int port) {
    int f, st;
    for (f = 0; f < 600; ++f) {
        st = padGetState(port, 0);
        if (st == PAD_STATE_STABLE || st == PAD_STATE_FINDCTP1) return 1;
        wait_vblank();
    }
    puts_sio("pad ");
    putdec(port);
    puts_sio(" not ready, state ");
    putdec(padGetState(port, 0));
    puts_sio("\n");
    return 0;
}

static void report_mode(int port) {
    int n, i;
    puts_sio("port ");
    putdec(port);
    puts_sio(": id ");
    putdec(padInfoMode(port, 0, PAD_MODECURID, 0));
    n = padInfoMode(port, 0, PAD_MODETABLE, -1);
    puts_sio(", modes ");
    putdec(n);
    puts_sio(":");
    for (i = 0; i < n; ++i) {
        puts_sio(" ");
        putdec(padInfoMode(port, 0, PAD_MODETABLE, i));
    }
    puts_sio("\n");
}

int main(int argc, char *argv[]) {
    struct padButtonStatus b0, b1;
    int f, i;
    (void)argc;
    (void)argv;

    puts_sio("-- TEST BEGIN\n");
    vblank_install();
    SifInitRpc(0);
    if (!load("sio2man", sio2man_irx, size_sio2man_irx)) finish(1);
    if (!load("padman", padman_irx, size_padman_irx)) finish(1);

    puts_sio(padInit(0) >= 0 ? "padInit ok\n" : "padInit failed\n");
    for (i = 0; i < 2; ++i) {
        if (padPortOpen(i, 0, pad_area[i]) == 0) {
            puts_sio("padPortOpen failed\n");
            finish(2);
        }
    }
    if (!wait_stable(0) || !wait_stable(1)) finish(3);
    report_mode(0);
    report_mode(1);

    if (padSetMainMode(0, 0, PAD_MMODE_DUALSHOCK, PAD_MMODE_LOCK) != 1) {
        puts_sio("padSetMainMode failed\n");
        finish(4);
    }
    for (f = 0; f < 600 && padGetReqState(0, 0) == PAD_RSTAT_BUSY; ++f) wait_vblank();
    puts_sio("set main mode: req state ");
    putdec(padGetReqState(0, 0));
    puts_sio("\n");
    if (!wait_stable(0)) finish(5);
    report_mode(0);

    /* Sync marker: SELECT on port 0. */
    for (f = 0; f < 2000; ++f) {
        wait_vblank();
        if (padRead(0, 0, &b0) != 0 && (b0.btns & PAD_SELECT) == 0) break;
    }
    if (f == 2000) {
        puts_sio("no sync marker\n");
        finish(6);
    }
    for (i = 0; i < 8; ++i) {
        if (i) wait_vblank();
        padRead(0, 0, &b0);
        padRead(1, 0, &b1);
        puts_sio("f");
        putdec(i);
        puts_sio(" p0 mode ");
        puthex(b0.mode, 2);
        puts_sio(" btns ");
        puthex(b0.btns, 4);
        puts_sio(" rx ");
        puthex(b0.rjoy_h, 2);
        puts_sio(" ry ");
        puthex(b0.rjoy_v, 2);
        puts_sio(" lx ");
        puthex(b0.ljoy_h, 2);
        puts_sio(" ly ");
        puthex(b0.ljoy_v, 2);
        puts_sio(" p1 mode ");
        puthex(b1.mode, 2);
        puts_sio(" btns ");
        puthex(b1.btns, 4);
        puts_sio("\n");
    }
    finish(0);
    return 0;
}
