/* M6 lane P: memory card slots with no card, through the real driver stack.
 * ps2sdk's sio2man.irx, mcman.irx and mcserv.irx (embedded, loaded with
 * SifExecModuleBuffer) run LLE on the IOP; libmc on the EE asks mcserv for
 * mcGetInfo on both slots.
 *
 * Expected (derived from ps2sdk sources, bin/ee_mc_nocard.expected): mcman
 * is the XMCMAN build and libmc picks the XMCSERV RPC, so mcGetInfo is
 * command 0x01 -> _McGetInfo2 -> McDetectCard2. On an empty slot every probe
 * transfer fails ((RECV1 & 0xF000) != 0x1000): mcman_probePS2Card's card-
 * changed check and auth reset both give up after 5 tries (-11,
 * sceMcResFailResetAuth), mcman_probePS1Card too (-11), so the result is -11
 * with type sceMcTypeNoCard (0), free 0, formatted 0. */
#include <kernel.h>
#include <libmc.h>
#include <loadfile.h>
#include <sifrpc.h>

#include "pad_sio.h"

extern unsigned char sio2man_irx[];
extern unsigned int size_sio2man_irx;
extern unsigned char mcman_irx[];
extern unsigned int size_mcman_irx;
extern unsigned char mcserv_irx[];
extern unsigned int size_mcserv_irx;

static int load(const char *name, unsigned char *irx, unsigned int size) {
    int res = -1;
    int id = SifExecModuleBuffer(irx, size, 0, NULL, &res);
    puts_sio(name);
    puts_sio(id > 0 ? ": loaded, result " : ": load failed, result ");
    putdec(res);
    puts_sio("\n");
    return id > 0;
}

int main(int argc, char *argv[]) {
    int port, ret, cmd, result;
    (void)argc;
    (void)argv;

    puts_sio("-- TEST BEGIN\n");
    SifInitRpc(0);
    if (!load("sio2man", sio2man_irx, size_sio2man_irx)) finish(1);
    if (!load("mcman", mcman_irx, size_mcman_irx)) finish(1);
    if (!load("mcserv", mcserv_irx, size_mcserv_irx)) finish(1);

    ret = mcInit(MC_TYPE_MC);
    puts_sio(ret > -100 ? "mcInit ok\n" : "mcInit failed\n");
    if (ret <= -100) finish(2);

    for (port = 0; port < 2; ++port) {
        int type = -1, free = -1, format = -1;
        ret = mcGetInfo(port, 0, &type, &free, &format);
        cmd = -1;
        result = 0;
        mcSync(0, &cmd, &result);
        puts_sio("slot ");
        putdec(port);
        puts_sio(": call ");
        putdec(ret);
        puts_sio(", result ");
        putdec(result);
        puts_sio(", type ");
        putdec(type);
        puts_sio(", free ");
        putdec(free);
        puts_sio(", formatted ");
        putdec(format);
        puts_sio(result < -2 ? " (no card)\n" : "\n");
    }
    finish(0);
    return 0;
}
