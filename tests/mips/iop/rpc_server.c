/* IOP half of the SIF RPC end-to-end test (lane R, M3): an LLE RPC server
 * registered through the HLE sifcmd exports and served by sceSifRpcLoop.
 *
 *   sid 0x1234, fno 1: every word w of the call's payload becomes 2*w + 1 and
 *                      the payload buffer is the reply
 *   sid 0x1234, fno 2: the reply's first word is the payload size
 *   sid 0x1234, fno 3: the handler blocks (DelayThread) before replying
 *                      0x3333 - the call must resume, not restart the loop
 *   sid 0x1234, fno 4: the handler starts a higher-priority thread that
 *                      sleeps, then replies 0x4444 (preemption mid-call, as
 *                      Disgaea's padman does)
 *   other fno:         no reply data (NULL)
 *
 * Its EE partner is tests/mips/ee/sif_rpc.c (ps2sdk's EE libkernel: a second,
 * independent implementation of the SIF command/RPC wire format). Run alone
 * in the IOP harness it prints its banner and the server thread parks in
 * sceSifInitRpc (no EE ever initializes RPC), which ends the harness run. */
#include "rpc_server_imports.h"

IRX_ID("rpc_server", 1, 1);

#define RPC_SID 0x1234

static SifRpcDataQueue_t qd;
static SifRpcServerData_t sd;
static int buf[64] __attribute__((aligned(16)));

static int helper_id;

static void helper_thread(void *arg) {
    (void)arg;
    SleepThread();
}

static void *handler(int fno, void *data, int size) {
    int *p = (int *)data;
    int i;
    if (fno == 1) {
        for (i = 0; i < size / 4; ++i) p[i] = p[i] * 2 + 1;
        return data;
    }
    if (fno == 2) {
        p[0] = size;
        return data;
    }
    if (fno == 3) {
        DelayThread(2000);
        p[0] = 0x3333;
        return data;
    }
    if (fno == 4) {
        if (helper_id <= 0) {
            iop_thread_t t;
            t.attr = TH_C;
            t.thread = helper_thread;
            t.priority = 20;
            t.stacksize = 0x400;
            t.option = 0;
            helper_id = CreateThread(&t);
        }
        StartThread(helper_id, NULL);
        p[0] = 0x4444;
        return data;
    }
    return NULL;
}

static void server_thread(void *arg) {
    (void)arg;
    sceSifInitRpc(0);
    sceSifSetRpcQueue(&qd, GetThreadId());
    sceSifRegisterRpc(&sd, RPC_SID, handler, buf, NULL, NULL, &qd);
    sceSifRpcLoop(&qd);
}

int _start(int argc, char *argv[]) {
    iop_thread_t t;
    int id;
    (void)argc;
    (void)argv;
    printf("-- TEST BEGIN\n");
    printf("rpc_server: start\n");
    t.attr = TH_C;
    t.thread = server_thread;
    t.priority = 40;
    t.stacksize = 0x800;
    t.option = 0;
    id = CreateThread(&t);
    if (id <= 0) {
        printf("rpc_server: CreateThread failed %d\n", id);
        printf("-- TEST END\n");
        return MODULE_NO_RESIDENT_END;
    }
    StartThread(id, NULL);
    printf("-- TEST END\n");
    return MODULE_RESIDENT_END;
}
