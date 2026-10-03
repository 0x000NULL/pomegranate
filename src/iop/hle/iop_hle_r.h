// Lane R's state for the IOP HLE kernel (iop_hle.h): the SIF command layer
// (EE buffer address, sregs, queued SIF1 packets), the RPC tables, the HLE
// server state (loadfile, iopheap, fileio descriptors, cdvdfsv reads) and the
// pending reboot. Everything is POD with fixed capacities and no pointers so
// RState serializes as one validated blob (IopHle::serialize_r); every index
// is validated on load (rstate_valid() in iop_sif.cpp).
//
// Guest-visible RPC structures (SifRpcServerData_t / SifRpcDataQueue_t, the
// ps2sdk sifrpc-common.h layouts) live in IOP RAM exactly as the real sifcmd
// keeps them: LLE modules own theirs, the HLE servers' live in the HLE area
// [IopHle::kHleBufBase, IopHle::kHeapBase) (layout: namespace rlay). RState
// only holds the list head and the bookkeeping the HLE needs on top.
#pragma once
#include <type_traits>

#include "common/types.h"
#include "iop/hle/iop_hle_exports.h"

namespace ps2::iop::hle {

/// Lane R's schedule_timed kinds (>= 0x100, routed to r_timed()).
namespace rkind {
inline constexpr u32 Reboot = 0x100;    ///< the delayed IOP reboot after a SIF RESET
inline constexpr u32 Job = 0x101;       ///< an HLE server job step (index = job slot)
inline constexpr u32 SendRetry = 0x102; ///< retry the SIF0 backlog
inline constexpr u32 Callback = 0x103;  ///< M6: poll / deliver the queued library callbacks (RCallback)
}  // namespace rkind

/// IOP RAM layout of lane R's HLE area (between kHleBufBase and kHeapBase;
/// M6 also uses the free span between the SIF receive buffer and it).
namespace rlay {
inline constexpr u32 kCbPkt = 0x00010400u;       ///< M6: SIF command copies for guest handlers, kCbPktSlots x 0x80
inline constexpr u32 kCbPktSlots = 8;
inline constexpr u32 kClientPkt = 0x00010800u;   ///< M6: the IOP RPC client's packet table, kClientPkts x 64
inline constexpr u32 kClientPkts = 32;
inline constexpr u32 kSdBase = 0x00011000u;      ///< HLE SifRpcServerData_t, kSdStride apart
inline constexpr u32 kSdStride = 0x80u;
inline constexpr u32 kHleQueue = 0x00011600u;    ///< the HLE SifRpcDataQueue_t (thread_id -1)
inline constexpr u32 kSendRing = 0x00011800u;    ///< IOP->EE command packets, kSendSlots x 0x80
inline constexpr u32 kSendSlots = 32;
inline constexpr u32 kRecvLoadfile = 0x00012800u;  ///< 0x448 (loadfile's in_buf)
inline constexpr u32 kRecvFileio = 0x00012C80u;    ///< 0x900 (Sony FILEIO: up to 2060-byte calls)
inline constexpr u32 kRecvIopheap = 0x00013580u;   ///< 0x100
inline constexpr u32 kRecvIopinfo = 0x00013680u;   ///< 0x40
inline constexpr u32 kRecvCd592 = 0x000136C0u;     ///< 0x10
inline constexpr u32 kRecvCd59A = 0x000136D0u;     ///< 0x10
inline constexpr u32 kRecvCd593 = 0x00013700u;     ///< 0x420 (g_rpc_buffer3)
inline constexpr u32 kRecvCd597 = 0x00013B20u;     ///< 0x140 (g_rpc_buffer4)
inline constexpr u32 kRecvCd595 = 0x00013C60u;     ///< 0x400 (g_rpc_buffer5)
inline constexpr u32 kRecvCd59C = 0x00014060u;     ///< 0x10
inline constexpr u32 kReplyRing = 0x00014100u;     ///< HLE RPC reply payloads, kReplySlots x kReplyCap
inline constexpr u32 kReplySlots = 12;
inline constexpr u32 kReplyCap = 0x440u;
inline constexpr u32 kFioBlock = 0x00017400u;      ///< FILEIO result blocks (2 x 0x440)
inline constexpr u32 kCdReadX = 0x00017C80u;       ///< cdvdfsv eereadx (0x90) + readpos (0x10)
inline constexpr u32 kFioHead = 0x00017D40u;       ///< FILEIO read: the unaligned head, parked (0x40)
inline constexpr u32 kFioStage = 0x00018000u;      ///< FILEIO read staging, kStageSize
inline constexpr u32 kCdStage = 0x0001C000u;       ///< cdvdfsv read staging, kStageSize
inline constexpr u32 kStageSize = 0x4000u;
}  // namespace rlay

namespace rcfg {
inline constexpr unsigned kInQueue = 16;      ///< SIF1 packets waiting for the interrupt
inline constexpr unsigned kBacklog = 32;      ///< SIF0 sends waiting for queue room
inline constexpr unsigned kServers = 10;      ///< HLE servers (rint::kServerTable)
inline constexpr unsigned kPending = 4;       ///< calls queued per busy HLE server
inline constexpr unsigned kJobs = 8;
inline constexpr unsigned kExec = 32;         ///< LLE threads inside sceSifRpcLoop/ExecRequest (Gran Turismo 4 runs 17; DECISIONS #100)
inline constexpr unsigned kWaiters = 16;
inline constexpr unsigned kFds = 32;
inline constexpr unsigned kDrivers = 16;
inline constexpr unsigned kSidLog = 32;
inline constexpr unsigned kCallbacks = 16;    ///< M6: queued interrupt-context library callbacks
}  // namespace rcfg

/// One SIF1 command packet captured at arrival (sif1_arrived).
struct RInPkt {
    u8 bytes[128];
    u32 size;
};

/// A SIF0 send that did not fit in the Sif queue yet (up to 2 transfers).
struct RSend {
    u32 src[2], dest[2], size[2], attr[2];
    u32 n;
    u32 job;  ///< job slot + 1 whose dma_id this batch sets (0 = none)
};

/// An RPC CALL as it arrived (the ps2sdk SifRpcCallPkt_t fields).
struct RCall {
    u32 sd, pkt_addr, rpc_id, rec_id, cd, fno, send_size, recvbuf, recv_size, rmode;
};

/// Job kinds (RJob::kind).
namespace jkind {
inline constexpr u8 None = 0;
inline constexpr u8 ModLoad = 1;  ///< loadfile: waiting for rpc_module_done
inline constexpr u8 FioRead = 2;  ///< FILEIO read: paced, chunked through kFioStage
inline constexpr u8 CdRead = 3;   ///< cdvdfsv N-command read: paced, chunked through kCdStage
inline constexpr u8 CdStRead = 4; ///< M6: cdvdstm stream read (N-command 9, StRead): same data path, reply = sectors
}  // namespace jkind

struct RJob {
    u8 used, kind, server, phase;
    u32 token;      ///< ModLoad: rpc_module_done token
    RCall call;
    // read state (FioRead / CdRead)
    u32 fd;         ///< FioRead: fd slot
    u32 lsn;        ///< CdRead: first sector
    u32 ee_ptr, total, head, mid, tail, done;
    u32 dma_id;     ///< last staged SIF0 batch (0 = none / still in the backlog)
    u32 sema, res_dest, res_size;  ///< FILEIO result header
    s32 result;
};

/// An LLE thread inside sceSifRpcLoop / sceSifExecRequest.
struct RExec {
    u8 used, loop, running, pad;
    u32 thread;   ///< thread handle
    u32 qd;       ///< RpcLoop queue
    u32 sd;       ///< request being executed
    u32 ra;       ///< the RpcLoop / ExecRequest caller's $ra
    u32 stub_pc;  ///< RpcLoop: the import stub (re-executed after a park)
    u8 parked, pad1[3];
};

/// Waiter kinds (RWaiter::kind).
namespace wkind {
inline constexpr u8 None = 0, InitCmd = 1, InitRpc = 2, OtherData = 3;
inline constexpr u8 Client = 4;  ///< M6: sceSifBindRpc / sceSifCallRpc (key = the SifRpcClientData_t)
}
struct RWaiter {
    u8 kind, pad[3];
    u32 thread;
    u32 key;  ///< OtherData: the SifRpcReceiveData_t address
};

/// fileio / ioman descriptors (HLE devices only).
namespace fdev {
inline constexpr u8 None = 0, Cdrom = 1, Rom = 2;
}
struct RFd {
    u8 dev, is_dir, pad[2];
    u32 lsn, size, pos;
};

/// M6: interrupt-context library callbacks (RCallback::kind). Each runs as
/// fn(a0, a1) in an fkind::Callback frame, in queue (seq) order, once it is
/// ready: at once for CdUser / RpcEnd / SifCmd / Sif1, when SIF0 batch
/// dma_id has completed for DmaIntr.
namespace cbkind {
inline constexpr u8 None = 0;
inline constexpr u8 CdUser = 1;   ///< sceCdCallback's function, a0 = the finished command's SCECdFunc*
inline constexpr u8 DmaIntr = 2;  ///< sceSifSetDmaIntr / sceSifSendCmdIntr completion, a0 = userdata
inline constexpr u8 RpcEnd = 3;   ///< IOP RPC client end function, a0 = end_param
inline constexpr u8 SifCmd = 4;   ///< guest SIF command handler, a0 = packet copy (kCbPkt), a1 = harg
inline constexpr u8 Sif1 = 5;     ///< sceSifSetSif1CB callback, a0 = userdata
}  // namespace cbkind
struct RCallback {
    u8 kind, pad[3];
    u32 seq;  ///< queue order (RState::cb_seq)
    u32 fn, a0, a1;
    s32 dma_id;
};

struct RDriver {
    u8 used, pad[3];
    char name[16];
    u32 dev;  ///< guest iop_device_t address
};

struct RServer {
    u8 busy, npending, pad[2];
    RCall pending[rcfg::kPending];
};

struct RState {
    // --- SIF command layer ------------------------------------------------------
    u32 ee_cmd_buf;          ///< the EE's SIF command receive buffer (INIT_CMD opt 0 / CHANGE_SADDR)
    u8 cmd_init, rpc_init, sreg_sent, booted;
    u32 sregs[32];
    RInPkt in[rcfg::kInQueue];
    u32 in_head, in_count;
    u32 send_next;           ///< next kSendRing slot
    u32 reply_next;          ///< next kReplyRing slot
    RSend backlog[rcfg::kBacklog];
    u32 bl_head, bl_count;
    u8 retry_armed, reboot_pending, pad0[2];
    char reboot_arg[84];
    // --- RPC --------------------------------------------------------------------
    u32 active_queue;        ///< head of the SifRpcDataQueue_t list (IOP address)
    u32 rdata_rpc_id;        ///< IOP-side client packet ids (sceSifGetOtherData)
    RServer servers[rcfg::kServers];
    RJob jobs[rcfg::kJobs];
    u32 job_seq;
    RExec exec[rcfg::kExec];
    RWaiter waiters[rcfg::kWaiters];
    u32 sid_logged[rcfg::kSidLog];  ///< unknown sids already reported
    u32 nsid_logged;
    // --- disc services ---------------------------------------------------------
    RFd fds[rcfg::kFds];
    RDriver drivers[rcfg::kDrivers];
    u32 fio_slot[2];         ///< the EE's FILEIO result buffers (fno 0xFF)
    u32 fio_next;            ///< alternates between the two
    u8 fio_init, pad1[3];
    // --- counters for the run summary (also serialized) --------------------------
    u32 cd_sectors;
    u32 fio_opens;
    u32 binds;
    // --- M6: version strings the loadfile / FILEIO 0xFF calls answer ----------
    /// Four ASCII digits as a little-endian word ("2500" = 0x30303532), read
    /// from the rebooted IOPRP image's own LOADFILE / FILEIO module; 0 = none
    /// (then the M3 default "2700" answers). Survive reboots like the counters.
    u32 lf_version;
    u32 fio_version;
    /// cdvdman's interrupt / S-command event flags handed out by sceCdSC
    /// (0xFFFFFFF5 / 0xFFFFFFE7), created on first request with ps2sdk
    /// cdvdman's idle bits (0x29 / 1); 0 = not created yet.
    u32 cd_intr_evf;
    u32 cd_scmd_evf;
    /// M6: the EE CD stream (cdvdstm via cdvdfsv N-command 9): next sector,
    /// ring size in sectors (StInit), started flag.
    u32 stm_lsn;
    u32 stm_bufsec;
    u32 stm_on;
    /// M6: iopmod versions (0xMMmm) of the rebooted IOPRP image's CDVDFSV /
    /// CDVDMAN, answered by cdvdfsv's init call and sceCdSC(0xFFFFFFF7);
    /// 0 = none (the M3 default 1.01 answers). Survive reboots.
    u32 cdvdfsv_ver;
    u32 cdvdman_ver;
    // --- M6 (lane H): library callbacks, guest command handlers, RPC client -------
    RCallback cbs[rcfg::kCallbacks];
    u32 cb_seq;
    u32 cb_armed;           ///< an rkind::Callback event is scheduled
    u32 cb_pkt_next;        ///< next kCbPkt slot
    u32 cd_user_cb;         ///< sceCdCallback
    u32 usr_cmd_buf;        ///< sceSifSetCmdBuffer: SifCmdHandlerData_t[usr_cmd_n] (guest)
    u32 usr_cmd_n;
    u32 sys_cmd_buf;        ///< sceSifSetSysCmdBuffer (recorded; system commands stay HLE)
    u32 sys_cmd_n;
    u32 sif1_cb, sif1_cb_arg;  ///< sceSifSetSif1CB
    u32 client_pid;         ///< the IOP RPC client's last packet id
};

static_assert(std::is_trivially_copyable_v<RState>);
// No padding anywhere: the blob serializes byte for byte (reset_r memsets it).
static_assert(std::has_unique_object_representations_v<RState>);

class IopHle;
enum class Site : u8;

/// Lane R's internal helpers shared by iop_sif.cpp, iop_rpc.cpp and
/// iop_services.cpp (free functions, so the frozen IopHle needs no members).
namespace rint {

// --- SIF command layer (iop_sif.cpp) ------------------------------------------------------
/// Current time in EE cycles (the IOP core may run ahead of the scheduler).
u64 now(const IopHle& h);
/// Next IOP->EE packet slot in the HLE send ring.
u32 ring_slot(IopHle& h);
/// sceSifSendCmd: write the header into the packet at `pkt` (IOP RAM) and
/// queue [payload src->dest (size)] + header -> the EE command buffer (INT_O).
/// Returns the SIF0 batch id; when the queue is full, an HLE send
/// (`may_backlog`) waits in the backlog (returns 1), a guest send returns 0.
s32 send_cmd(IopHle& h, u32 cid, u32 pkt, u32 psize, u32 src, u32 dest, u32 size, bool may_backlog);
/// Plain SIF0 DMA IOP RAM -> EE RAM (attr 0); backlogged when the queue is
/// full. Job `job` (slot + 1) gets its dma_id set once the batch has a Sif id.
s32 dma_to_ee(IopHle& h, u32 src, u32 dest, u32 size, u32 job = 0);
/// Two plain transfers as one batch (rmode 0 replies).
s32 dma_to_ee2(IopHle& h, u32 src0, u32 dest0, u32 size0, u32 src1, u32 dest1, u32 size1);
/// Release every thread waiting with `kind` (and `key` when kind uses one).
void release_waiters(IopHle& h, u8 kind, u32 key, s32 result);
/// Park the current thread as a waiter (the caller already did ret()).
bool add_waiter(IopHle& h, u8 kind, u32 key, Site site);
/// M6: queue a library callback fn(a0, a1) (cbkind::*; dma_id for DmaIntr)
/// and arm its delivery. False when the table is full (counted STUB).
bool cb_queue(IopHle& h, u8 kind, u32 fn, u32 a0, u32 a1, s32 dma_id = 0);
/// Run the oldest ready callback in an fkind::Callback frame when the IOP
/// takes interrupts now (no frame open, IEc, I_CTRL); true if one started.
bool cb_deliver(IopHle& h, Site site);
/// slot::kIopCallback: the callback of the top frame returned.
bool cb_returned(IopHle& h, Site site);

// --- RPC (iop_rpc.cpp) --------------------------------------------------------------------
/// Register the HLE servers (guest-visible sd/qd structures) - sif_boot.
void rpc_boot(IopHle& h);
/// An RPC system command from the EE (0x80000008/9/A/C).
void rpc_packet(IopHle& h, u32 cid, const u8* pkt, u32 size, Site site);
/// sifcmd RPC exports (sceSifInitRpc, sceSifRegisterRpc, ...).
bool call_sifrpc(IopHle& h, u16 ord, Site site);
/// Reply to an RPC call per its rmode with `size` bytes of IOP RAM at `data`.
void rpc_reply(IopHle& h, const RCall& c, u32 data, u32 size);
/// M6: the IOP-side RPC client exports (sceSifBindRpc, sceSifCallRpc,
/// sceSifCheckStatRpc); false = not one of them.
bool call_rpc_client(IopHle& h, u16 ord, Site site);
/// Server table index of an HLE sd address, or -1.
int hle_server_of(u32 sd);

// --- HLE servers (iop_services.cpp) ----------------------------------------------------------
struct HleServer {
    u32 sid;
    const char* name;
    u32 buf;       ///< receive buffer (IOP RAM)
    u32 buf_size;
};
extern const HleServer kServerTable[rcfg::kServers];
/// Run (or queue, while the server is busy) an HLE call; interrupt context.
void hle_call(IopHle& h, unsigned server, const RCall& c, Site site);
/// Timed step of job `idx` (rkind::Job).
void job_step(IopHle& h, u32 idx);
/// ioman / cdvdman / cdvdfsv exports for LLE modules.
bool call_io_impl(IopHle& h, Lib lib, u16 ord, Site site);
/// Next reply payload slot (kReplyCap bytes, zeroed).
u32 reply_slot(IopHle& h);

}  // namespace rint

}  // namespace ps2::iop::hle
