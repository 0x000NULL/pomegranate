// IOP HLE, lane R: SIF RPC (ps2sdk iop/system/sifcmd/src/sifrpc.c; packet and
// structure layouts common/include/sifrpc-common.h).
//
// Server bookkeeping lives in IOP RAM with the ps2sdk layouts, like the real
// sifcmd keeps it: SifRpcDataQueue_t {thread_id, active, link, start, end,
// next} chained from RState::active_queue, SifRpcServerData_t {sid, func, buf,
// size, cfunc, cbuf, size2, client, pkt_addr, rpc_number, recvbuf, rsize,
// rmode, rid, link, next, base} chained per queue. The HLE servers
// (iop_services.cpp) are ordinary entries of one HLE queue (thread_id -1) in
// the HLE area, so bind lookup is one walk for both kinds.
//
//   BIND  -> END {pkt_addr, cd, cid BIND, sd, sd->buf, sd->cbuf}; an unknown
//            sid answers sd = 0 (clients re-bind until it exists).
//   CALL  -> the payload already landed in sd->buf. HLE sd: the C++ handler
//            (hle_call). LLE sd: queued on sd->base like sif_cmd_handler_call,
//            and the server thread parked in sceSifRpcLoop is released.
//   RDATA -> END {cid RDATA, cd = recvbuf} with payload src (IOP) -> dest (EE).
//   END   -> (replies to the IOP's own sceSifGetOtherData) wakes the waiter;
//            M6: for the IOP's own client (below) BIND stores cd->server/buf,
//            CALL queues cd->end_function(end_param) as an interrupt-context
//            callback, then the waiting thread is woken and the packet freed.
//
// M6 IOP-side client (sceSifBindRpc / sceSifCallRpc / sceSifCheckStatRpc,
// ps2sdk sifrpc.c): IOP modules calling EE-side servers. Packets come from a
// 32-slot table in the HLE area (rlay::kClientPkt, the real sifrpc's
// pkt_table): rec_id = (slot << 16) | 6 while in use (bit 1 = allocated,
// bit 2 = "reply into this slot"), rpc_id a running packet id (never 0). The
// EE's sifrpc answers with END (or, rmode 0, by DMAing a freed packet over
// ours: rpc_id 0), which is what sceSifCheckStatRpc watches. Blocking calls
// park the thread as an RWaiter (wkind::Client, key = cd) instead of the
// real event-flag bit; hdr.sema_id holds the waiter slot.
//
// LLE server threads: sceSifRpcLoop / sceSifExecRequest run the server
// function in the calling thread as a kernel guest call (lane K's
// thread_guest_call: cont::RpcLoop / cont::RpcExec, ret slot kRpcFunction,
// $a0..$a2 = fno, buf, size). When it returns (rpc_function_returned, $v0 =
// the reply buffer) the reply goes out per rmode (END + data to recvbuf, or
// rmode 0: raw DMA of the data and a freed packet to pkt_addr); ExecRequest
// then returns to its caller, the loop takes the next request or parks the
// thread with thread_block(wait::Rpc, qd). A CALL for the queue releases it;
// when it is switched in (rpc_loop_resume) it re-executes its sceSifRpcLoop
// import stub with $a0 = qd, which picks the request up.
#include <cstring>
#include <string>

#include "common/counters.h"
#include "common/log.h"
#include "common/triage.h"
#include "iop/hle/iop_hle.h"
#include "iop/hle/iop_hle_kpriv.h"

namespace ps2::iop::hle {

namespace psif = ::ps2::sif;

namespace {

constexpr u32 kCidRpcEnd = 0x80000008u;
constexpr u32 kCidRpcBind = 0x80000009u;
constexpr u32 kCidRpcCall = 0x8000000Au;
constexpr u32 kCidRpcRdata = 0x8000000Cu;
constexpr u32 kRpcPacket = 64;

// SifRpcServerData_t
constexpr u32 SD_SID = 0x00, SD_FUNC = 0x04, SD_BUF = 0x08, SD_SIZE = 0x0C, SD_CFUNC = 0x10, SD_CBUF = 0x14,
              SD_CLIENT = 0x1C, SD_PKT = 0x20, SD_FNO = 0x24, SD_RECVBUF = 0x28, SD_RSIZE = 0x2C, SD_RMODE = 0x30,
              SD_RID = 0x34, SD_LINK = 0x38, SD_NEXT = 0x3C, SD_BASE = 0x40, SD_BYTES = 0x44;
// SifRpcDataQueue_t
constexpr u32 QD_THREAD = 0x00, QD_ACTIVE = 0x04, QD_LINK = 0x08, QD_START = 0x0C, QD_END = 0x10, QD_NEXT = 0x14;

/// Bounds for list walks over guest memory (a corrupt list must not hang).
constexpr unsigned kMaxQueues = 64;
constexpr unsigned kMaxLinks = 256;

u32 w(const u8* p, unsigned word) {
    p += word * 4u;
    return static_cast<u32>(p[0]) | (static_cast<u32>(p[1]) << 8) | (static_cast<u32>(p[2]) << 16) |
           (static_cast<u32>(p[3]) << 24);
}

bool guest_ptr_ok(u32 a, u32 bytes) {
    const u32 m = a & 0x1FFFFFFFu;
    return a != 0 && m < IopMemory::kRamSize && bytes <= IopMemory::kRamSize - m && (a & 3u) == 0;
}

/// Walk every registered server: f(qd, sd) returns true to stop.
template <class F>
bool walk_servers(IopHle& h, F f) {
    u32 q = h.r.active_queue;
    for (unsigned nq = 0; q && nq < kMaxQueues; ++nq) {
        if (!guest_ptr_ok(q, 0x18)) return false;
        u32 sd = h.rd32(q + QD_LINK);
        for (unsigned ns = 0; sd && ns < kMaxLinks; ++ns) {
            if (!guest_ptr_ok(sd, SD_BYTES)) break;
            if (f(q, sd)) return true;
            sd = h.rd32(sd + SD_LINK);
        }
        q = h.rd32(q + QD_NEXT);
    }
    return false;
}

u32 find_sid(IopHle& h, u32 sid) {
    u32 found = 0;
    walk_servers(h, [&](u32, u32 sd) {
        if (h.rd32(sd + SD_SID) == sid) {
            found = sd;
            return true;
        }
        return false;
    });
    return found;
}

bool sd_registered(IopHle& h, u32 sd) {
    return walk_servers(h, [&](u32, u32 s) { return s == sd; });
}

bool queue_registered(IopHle& h, u32 qd) {
    u32 q = h.r.active_queue;
    for (unsigned nq = 0; q && nq < kMaxQueues; ++nq) {
        if (q == qd) return true;
        if (!guest_ptr_ok(q, 0x18)) return false;
        q = h.rd32(q + QD_NEXT);
    }
    return false;
}

/// "fileio (HLE)" / the LLE module containing `sd`.
std::string server_name(IopHle& h, u32 sd) {
    const int idx = rint::hle_server_of(sd);
    if (idx >= 0) return std::string(rint::kServerTable[idx].name) + " (HLE)";
    for (const Module& m : h.k.modules) {
        if (!m.used || !m.lle) continue;
        if (sd >= m.base && sd - m.base < m.mem_size) {
            char nm[sizeof m.name + 1];
            std::memcpy(nm, m.name, sizeof m.name);
            nm[sizeof m.name] = 0;
            return std::string(nm) + " (LLE)";
        }
    }
    char buf[32];
    std::snprintf(buf, sizeof buf, "LLE sd %08x", sd);
    return buf;
}

void zero_packet(IopHle& h, u32 pkt) {
    for (u32 i = 0; i < kRpcPacket; i += 4) h.wr32(pkt + i, 0);
}

/// M8 hang triage: append to an RPC history ring (common/triage.h;
/// diagnostic only, never read back by emulation).
triage::RpcRecord& diag_push(IopHle& h, triage::RpcRing& ring, u8 kind) {
    return ring.push(kind, static_cast<Cycles>(rint::now(h)));
}

void diag_done(IopHle& h, triage::RpcRing& ring, u32 pkt, u32 cd) {
    if (triage::RpcRecord* r = ring.find_pending(pkt, cd)) {
        r->state = triage::rpc_state::Done;
        r->t_done = static_cast<Cycles>(rint::now(h));
    }
}

// --- system commands from the EE ---------------------------------------------------------

void on_bind(IopHle& h, const u8* p) {
    const u32 pkt_addr = w(p, 5), cd = w(p, 7), sid = w(p, 8);
    const u32 sd = find_sid(h, sid);
    triage::RpcRecord& d = diag_push(h, triage::g_rpc.ee_to_iop, triage::rpc_kind::Bind);
    d.sid = sid;
    d.sd = sd;
    d.pkt = pkt_addr;
    d.cd = cd;
    d.state = sd ? triage::rpc_state::Done : triage::rpc_state::Unbound;
    d.t_done = d.t_call;
    const u32 rend = rint::ring_slot(h);
    zero_packet(h, rend);
    h.wr32(rend + 20, pkt_addr);
    h.wr32(rend + 28, cd);
    h.wr32(rend + 32, kCidRpcBind);
    h.wr32(rend + 36, sd);
    h.wr32(rend + 40, sd ? h.rd32(sd + SD_BUF) : 0);
    h.wr32(rend + 44, sd ? h.rd32(sd + SD_CBUF) : 0);
    rint::send_cmd(h, kCidRpcEnd, rend, kRpcPacket, 0, 0, 0, true);
    if (sd) {
        ++h.r.binds;
        h.note_event("rpc bind 0x%08x -> %s", sid, server_name(h, sd).c_str());
        return;
    }
    for (u32 i = 0; i < h.r.nsid_logged; ++i)
        if (h.r.sid_logged[i] == sid) return;
    if (h.r.nsid_logged < rcfg::kSidLog) h.r.sid_logged[h.r.nsid_logged++] = sid;
    h.note_event("rpc bind sid 0x%08x: not registered (sd 0, client retries)", sid);
}

void wake_server(IopHle& h, u32 thread) {
    for (RExec& e : h.r.exec) {
        if (e.used && e.thread == thread && e.parked) {
            e.parked = 0;
            h.thread_release(thread, 0, true);
            return;
        }
    }
    // Not parked in sceSifRpcLoop. ps2sdk iop/system/sifcmd sifrpc.c
    // (sif_cmd_handler_call) wakes the queue's thread with iWakeupThread, so
    // a server that runs its own sceSifGetNextRequest / SleepThread loop
    // (FFX's IopSound) is released from its sleep, and any other live thread
    // gets a wakeup counted for its next SleepThread. A thread that already
    // runs our sceSifRpcLoop never calls SleepThread (the loop parks in
    // RExec instead), so it is left alone: it will find the request.
    LOG(sif, "RPC call for server thread %08x that is not parked in sceSifRpcLoop", thread);
    for (const RExec& e : h.r.exec)
        if (e.used && e.thread == thread && e.loop) return;
    const s32 slot = kint::thread_slot(h, thread);
    if (slot <= 0) return;
    Tcb& t = h.k.threads[slot];
    if (!t.used || t.status == ths::DORMANT) return;
    if ((t.status & ths::WAIT) && t.wait_type == wait::Sleep)
        h.thread_release(thread, 0, true);
    else
        ++t.wakeup_count;
}

void on_call(IopHle& h, const u8* p, Site site) {
    RCall c{};
    c.rec_id = w(p, 4);
    c.pkt_addr = w(p, 5);
    c.rpc_id = w(p, 6);
    c.cd = w(p, 7);
    c.fno = w(p, 8);
    c.send_size = w(p, 9);
    c.recvbuf = w(p, 10);
    c.recv_size = w(p, 11);
    c.rmode = w(p, 12);
    c.sd = w(p, 13);
    triage::RpcRecord& d = diag_push(h, triage::g_rpc.ee_to_iop, triage::rpc_kind::Call);
    d.sd = c.sd;
    d.fno = c.fno;
    d.send_size = c.send_size;
    d.recv_size = c.recv_size;
    d.pkt = c.pkt_addr;
    d.cd = c.cd;
    if (!sd_registered(h, c.sd)) {
        d.state = triage::rpc_state::Dropped;
        LOG(sif, "RPC call for unregistered sd %08x (fno %u): dropped", c.sd, c.fno);
        STUB("iop.rpc", "call for an unregistered server (dropped)");
        return;
    }
    d.sid = h.rd32(c.sd + SD_SID);
    const int idx = rint::hle_server_of(c.sd);
    if (idx >= 0) {
        rint::hle_call(h, static_cast<unsigned>(idx), c, site);
        return;
    }
    const u32 sd = c.sd;
    const u32 base = h.rd32(sd + SD_BASE);
    if (!queue_registered(h, base)) {
        d.state = triage::rpc_state::Dropped;
        LOG(sif, "RPC call: sd %08x has no registered queue (%08x): dropped", sd, base);
        STUB("iop.rpc", "call for a server without a queue (dropped)");
        return;
    }
    // sif_cmd_handler_call. Deviation: sd->next is cleared here (ps2sdk
    // leaves a stale link from an earlier queueing of the same sd).
    h.wr32(sd + SD_NEXT, 0);
    if (h.rd32(base + QD_START))
        h.wr32(h.rd32(base + QD_END) + SD_NEXT, sd);
    else
        h.wr32(base + QD_START, sd);
    h.wr32(base + QD_END, sd);
    h.wr32(sd + SD_PKT, c.pkt_addr);
    h.wr32(sd + SD_CLIENT, c.cd);
    h.wr32(sd + SD_FNO, c.fno);
    h.wr32(sd + SD_SIZE, c.send_size);
    h.wr32(sd + SD_RECVBUF, c.recvbuf);
    h.wr32(sd + SD_RSIZE, c.recv_size);
    h.wr32(sd + SD_RMODE, c.rmode);
    h.wr32(sd + SD_RID, c.rec_id);
    const s32 tid = static_cast<s32>(h.rd32(base + QD_THREAD));
    if (tid >= 0 && h.rd32(base + QD_ACTIVE) == 0) wake_server(h, static_cast<u32>(tid));
}

void on_rdata(IopHle& h, const u8* p) {
    const u32 pkt_addr = w(p, 5), recvbuf = w(p, 7), src = w(p, 8), dest = w(p, 9), size = w(p, 10);
    const u32 rend = rint::ring_slot(h);
    zero_packet(h, rend);
    h.wr32(rend + 20, pkt_addr);
    h.wr32(rend + 28, recvbuf);
    h.wr32(rend + 32, kCidRpcRdata);
    h.wr32(rend + 36, src);
    h.wr32(rend + 40, dest);
    h.wr32(rend + 44, size);
    rint::send_cmd(h, kCidRpcEnd, rend, kRpcPacket, src, dest, size, true);
}

/// sif_rpc_packet_free: rpc_id 0, rec_id bit 1 (allocated) cleared.
void client_packet_free(IopHle& h, u32 pkt) {
    if (!guest_ptr_ok(pkt, kRpcPacket)) return;
    h.wr32(pkt + 24, 0);
    h.wr32(pkt + 16, h.rd32(pkt + 16) & ~2u);
}

/// Client END: an answer to the IOP's own sceSifBindRpc / sceSifCallRpc
/// (sif_cmd_handler_end). False if `cd` is not waiting on one of our packets.
bool client_end(IopHle& h, u32 cd, u32 cid, const u8* p) {
    if (!guest_ptr_ok(cd, 0x28)) return false;
    const u32 pkt = h.rd32(cd + 0);
    if (pkt < rlay::kClientPkt || pkt >= rlay::kClientPkt + rlay::kClientPkts * kRpcPacket) return false;
    diag_done(h, triage::g_rpc.iop_to_ee, pkt, cd);
    if (cid == kCidRpcCall) {
        const u32 fn = h.rd32(cd + 0x1C);
        if (fn) rint::cb_queue(h, cbkind::RpcEnd, fn, h.rd32(cd + 0x20), 0);
    } else if (cid == kCidRpcBind) {
        h.wr32(cd + 0x24, w(p, 9));   // server
        h.wr32(cd + 0x14, w(p, 10));  // buf
        LOG(sif, "IOP client bind: cd %08x -> sd %08x buf %08x", cd, w(p, 9), w(p, 10));
    }
    if (static_cast<s32>(h.rd32(cd + 8)) >= 0) rint::release_waiters(h, wkind::Client, cd, 0);
    client_packet_free(h, pkt);
    h.wr32(cd + 0, 0);
    return true;
}

void on_end(IopHle& h, const u8* p) {
    const u32 cd = w(p, 7), cid = w(p, 8);
    if ((cid == kCidRpcBind || cid == kCidRpcCall) && client_end(h, cd, cid, p)) return;
    if (cid == kCidRpcRdata) {
        // sif_cmd_handler_end: free the client's packet, wake the waiter.
        if (guest_ptr_ok(cd, 16)) h.wr32(cd, 0);
        rint::release_waiters(h, wkind::OtherData, cd, 0);
        return;
    }
    LOG(sif, "RPC END (cid %08x, cd %08x) for no IOP client packet: ignored", cid, cd);
    STUB("iop.rpc", "END for an unknown IOP-side client");
}

// --- LLE server threads -------------------------------------------------------------------

RExec* exec_of(IopHle& h, u32 thread) {
    for (RExec& e : h.r.exec)
        if (e.used && e.thread == thread) return &e;
    return nullptr;
}

RExec* exec_new(IopHle& h, u32 thread) {
    if (RExec* e = exec_of(h, thread)) return e;
    for (RExec& e : h.r.exec) {
        if (e.used) continue;
        std::memset(&e, 0, sizeof e);
        e.used = 1;
        e.thread = thread;
        return &e;
    }
    return nullptr;
}

/// sceSifGetNextRequest on guest memory.
u32 next_request(IopHle& h, u32 qd) {
    const u32 sd = h.rd32(qd + QD_START);
    if (sd) {
        h.wr32(qd + QD_ACTIVE, 1);
        h.wr32(qd + QD_START, h.rd32(sd + SD_NEXT));
    } else {
        h.wr32(qd + QD_ACTIVE, 0);
    }
    return sd;
}

/// Enter sd->func(rpc_number, buf, size) in the current thread (a kernel
/// guest call; the caller's context resumes when the chain ends).
void start_exec(IopHle& h, RExec& e, u32 sd, Site site) {
    const u32 func = h.rd32(sd + SD_FUNC);
    e.sd = sd;
    e.running = 1;
    const u32 a[4] = {h.rd32(sd + SD_FNO), h.rd32(sd + SD_BUF), h.rd32(sd + SD_SIZE), 0};
    h.thread_guest_call(h.current_thread(), func, a, e.loop ? cont::RpcLoop : cont::RpcExec, e.loop ? e.qd : sd,
                        slot::kRpcFunction, site);
}

/// sceSifRpcLoop body: run the next request or park.
void loop_step(IopHle& h, RExec& e, Site site) {
    const u32 sd = next_request(h, e.qd);
    if (sd) {
        start_exec(h, e, sd, site);
        return;
    }
    e.parked = 1;
    h.thread_block(wait::Rpc, e.qd, site);
}

}  // namespace

// --- M6: the IOP-side RPC client ------------------------------------------------------------------

namespace {

/// sif_rpc_packet_get: a free slot of the client packet table, or 0.
u32 client_packet_get(IopHle& h) {
    for (u32 i = 0; i < rlay::kClientPkts; ++i) {
        const u32 pkt = rlay::kClientPkt + i * kRpcPacket;
        if (h.rd32(pkt + 16) & 2u) continue;
        zero_packet(h, pkt);
        h.wr32(pkt + 16, (i << 16) | 6u);
        u32 id = ++h.r.client_pid;
        if (id == 0) id = h.r.client_pid = 1;
        h.wr32(pkt + 24, id);
        h.wr32(pkt + 20, pkt);
        return pkt;
    }
    return 0;
}

/// Send a client packet; mode bit 0 (SIF_RPC_M_NOWAIT) returns at once,
/// otherwise the thread waits for the END. Returns through ret().
void client_send(IopHle& h, u32 cd, u32 cid, u32 pkt, u32 mode, u32 src, u32 dest, u32 size, Site site) {
    if (mode & 1u) {
        h.wr32(cd + 8, 0xFFFFFFFFu);  // sema_id -1
        if (rint::send_cmd(h, cid, pkt, kRpcPacket, src, dest, size, false) == 0) {
            client_packet_free(h, pkt);
            h.ret(-2);
            return;
        }
        h.ret(0);
        return;
    }
    int slot = -1;
    for (unsigned i = 0; i < rcfg::kWaiters && slot < 0; ++i)
        if (h.r.waiters[i].kind == wkind::None) slot = static_cast<int>(i);  // the one add_waiter takes
    if (slot < 0 || h.k.current == 0 || kint::in_intr(h)) {
        client_packet_free(h, pkt);
        h.ret(-4);  // ps2sdk: no semaphore bit free
        return;
    }
    h.wr32(cd + 8, static_cast<u32>(slot));
    if (rint::send_cmd(h, cid, pkt, kRpcPacket, src, dest, size, false) == 0) {
        client_packet_free(h, pkt);
        h.ret(-2);
        return;
    }
    h.ret(0);
    rint::add_waiter(h, wkind::Client, cd, site);
}

}  // namespace

bool rint::call_rpc_client(IopHle& h, u16 ord, Site site) {
    switch (ord) {
        case ord::sifcmd::sceSifBindRpc: {
            // (SifRpcClientData_t *cd, int sid, int mode)
            const u32 cd = h.arg(0), sid = h.arg(1), mode = h.arg(2);
            if (!guest_ptr_ok(cd, 0x28)) {
                h.ret(-1);
                return true;
            }
            h.wr32(cd + 0x10, 0);  // command
            h.wr32(cd + 0x24, 0);  // server
            const u32 pkt = client_packet_get(h);
            if (!pkt) {
                h.ret(-1);
                return true;
            }
            h.wr32(cd + 0, pkt);
            h.wr32(cd + 4, h.rd32(pkt + 24));
            h.wr32(pkt + 28, cd);
            h.wr32(pkt + 32, sid);
            LOG(sif, "IOP sceSifBindRpc(cd %08x, sid %08x, mode %u)", cd, sid, mode);
            triage::RpcRecord& d = diag_push(h, triage::g_rpc.iop_to_ee, triage::rpc_kind::Bind);
            d.sid = sid;
            d.pkt = pkt;
            d.cd = cd;
            client_send(h, cd, kCidRpcBind, pkt, mode, 0, 0, 0, site);
            if (!(h.rd32(pkt + 16) & 2u)) d.state = triage::rpc_state::Dropped;  // freed: never sent
            return true;
        }
        case ord::sifcmd::sceSifCallRpc: {
            // (cd, rpc_number, mode, sendbuf, ssize, recvbuf, rsize, end_function, end_param)
            const u32 cd = h.arg(0), fno = h.arg(1), mode = h.arg(2), sendbuf = h.arg(3);
            const s32 ssize = static_cast<s32>(h.arg(4));
            const u32 recvbuf = h.arg(5), rsize = h.arg(6), end_fn = h.arg(7), end_param = h.arg(8);
            if (!guest_ptr_ok(cd, 0x28)) {
                h.ret(-1);
                return true;
            }
            const u32 pkt = client_packet_get(h);
            if (!pkt) {
                h.ret(-1);
                return true;
            }
            h.wr32(cd + 0, pkt);
            h.wr32(cd + 0x1C, end_fn);
            h.wr32(cd + 0x20, end_param);
            h.wr32(cd + 4, h.rd32(pkt + 24));
            h.wr32(pkt + 28, cd);
            h.wr32(pkt + 32, fno);
            h.wr32(pkt + 36, static_cast<u32>(ssize));
            h.wr32(pkt + 40, recvbuf);
            h.wr32(pkt + 44, rsize);
            h.wr32(pkt + 52, h.rd32(cd + 0x24));
            // rmode: a waiting call always wants the END; NOWAIT only when
            // there is an end function to run.
            h.wr32(pkt + 48, (mode & 1u) ? (end_fn ? 1u : 0u) : 1u);
            LOG(sif, "IOP sceSifCallRpc(cd %08x, fno %u, mode %u, send %d, recv %08x/%u)", cd, fno, mode, ssize,
                recvbuf, rsize);
            triage::RpcRecord& d = diag_push(h, triage::g_rpc.iop_to_ee, triage::rpc_kind::Call);
            d.sd = h.rd32(cd + 0x24);  // the EE server (its sid is resolved from EE RAM when printed)
            d.fno = fno;
            d.send_size = static_cast<u32>(ssize);
            d.recv_size = rsize;
            d.pkt = pkt;
            d.cd = cd;
            if (h.rd32(pkt + 48) == 0) d.state = triage::rpc_state::NoWait;
            client_send(h, cd, kCidRpcCall, pkt, mode, sendbuf, h.rd32(cd + 0x14), ssize > 0 ? static_cast<u32>(ssize) : 0,
                        site);
            if (!(h.rd32(pkt + 16) & 2u)) d.state = triage::rpc_state::Dropped;  // freed: never sent
            return true;
        }
        case ord::sifcmd::sceSifCheckStatRpc: {
            // pkt && hdr.rpc_id == pkt->rpc_id && (pkt->rec_id & 2)
            const u32 cd = h.arg(0);
            const u32 pkt = guest_ptr_ok(cd, 0x28) ? h.rd32(cd) : 0;
            const bool busy = pkt && guest_ptr_ok(pkt, kRpcPacket) && h.rd32(cd + 4) == h.rd32(pkt + 24) &&
                              (h.rd32(pkt + 16) & 2u) != 0;
            h.ret(busy ? 1 : 0);
            return true;
        }
        default: return false;
    }
}

// --- rint entry points --------------------------------------------------------------------------

int rint::hle_server_of(u32 sd) {
    if (sd < rlay::kSdBase) return -1;
    const u32 off = sd - rlay::kSdBase;
    if (off % rlay::kSdStride) return -1;
    const u32 idx = off / rlay::kSdStride;
    return idx < rcfg::kServers ? static_cast<int>(idx) : -1;
}

void rint::rpc_boot(IopHle& h) {
    const u32 q = rlay::kHleQueue;
    for (u32 i = 0; i < 0x18; i += 4) h.wr32(q + i, 0);
    h.wr32(q + QD_THREAD, 0xFFFFFFFFu);
    for (unsigned i = 0; i < rcfg::kServers; ++i) {
        const u32 sd = rlay::kSdBase + i * rlay::kSdStride;
        for (u32 o = 0; o < rlay::kSdStride; o += 4) h.wr32(sd + o, 0);
        h.wr32(sd + SD_SID, kServerTable[i].sid);
        h.wr32(sd + SD_BUF, kServerTable[i].buf);
        h.wr32(sd + SD_BASE, q);
        h.wr32(sd + SD_LINK, i + 1 < rcfg::kServers ? sd + rlay::kSdStride : 0);
    }
    h.wr32(q + QD_LINK, rlay::kSdBase);
    h.r.active_queue = q;
}

void rint::rpc_packet(IopHle& h, u32 cid, const u8* pkt, u32 size, Site site) {
    if (size < kRpcPacket) {
        LOG_ONCE(sif, "RPC packet %08x shorter than 64 bytes (%u)", cid, size);
        STUB("iop.rpc", "short RPC packet");
        return;
    }
    switch (cid) {
        case kCidRpcBind: on_bind(h, pkt); return;
        case kCidRpcCall: on_call(h, pkt, site); return;
        case kCidRpcRdata: on_rdata(h, pkt); return;
        case kCidRpcEnd: on_end(h, pkt); return;
        default: return;
    }
}

void rint::rpc_reply(IopHle& h, const RCall& c, u32 data, u32 size) {
    if (c.recvbuf == 0 || data == 0) size = 0;
    diag_done(h, triage::g_rpc.ee_to_iop, c.pkt_addr, c.cd);
    const u32 rend = rint::ring_slot(h);
    zero_packet(h, rend);
    h.wr32(rend + 20, c.pkt_addr);
    h.wr32(rend + 28, c.cd);
    h.wr32(rend + 32, kCidRpcCall);
    if (c.rmode) {
        h.wr32(rend + 16, c.rec_id);
        h.wr32(rend + 24, c.rpc_id);
        rint::send_cmd(h, kCidRpcEnd, rend, kRpcPacket, data, c.recvbuf, size, true);
        return;
    }
    // rmode 0 (SIF_RPC_M_NOWAIT without an end function): the data, then the
    // packet with rpc_id = rec_id = 0 over the client's own packet (frees it).
    rint::dma_to_ee2(h, data, c.recvbuf, size, rend, c.pkt_addr, kRpcPacket);
}

bool rint::call_sifrpc(IopHle& h, u16 ord, Site site) {
    IopState& s = h.core_->s;
    switch (ord) {
        case ord::sifcmd::sceSifInitRpc:
            h.ret(0);
            if (!h.r.rpc_init) rint::add_waiter(h, wkind::InitRpc, 0, site);
            return true;
        case ord::sifcmd::sceSifRegisterRpc: {
            // (sd, sid, func, buf, cfunc, cbuf, qd)
            const u32 sd = h.arg(0), sid = h.arg(1), func = h.arg(2), buf = h.arg(3);
            const u32 cfunc = h.arg(4), cbuf = h.arg(5), qd = h.arg(6);
            if (!guest_ptr_ok(sd, SD_BYTES) || !guest_ptr_ok(qd, 0x18)) {
                LOG(sif, "sceSifRegisterRpc(%08x, sid %08x, qd %08x): bad pointer", sd, sid, qd);
                h.ret(0);
                return true;
            }
            h.wr32(sd + SD_SID, sid);
            h.wr32(sd + SD_FUNC, func);
            h.wr32(sd + SD_BUF, buf);
            h.wr32(sd + SD_NEXT, 0);
            h.wr32(sd + SD_LINK, 0);
            h.wr32(sd + SD_CFUNC, cfunc);
            h.wr32(sd + SD_CBUF, cbuf);
            h.wr32(sd + SD_BASE, qd);
            u32 server = h.rd32(qd + QD_LINK);
            if (!server) {
                h.wr32(qd + QD_LINK, sd);
            } else {
                for (unsigned n = 0; n < kMaxLinks && guest_ptr_ok(server, SD_BYTES) && h.rd32(server + SD_LINK); ++n)
                    server = h.rd32(server + SD_LINK);
                h.wr32(server + SD_LINK, sd);
            }
            LOG(sif, "sceSifRegisterRpc: sid %08x sd %08x func %08x buf %08x qd %08x", sid, sd, func, buf, qd);
            h.ret(0);
            return true;
        }
        case ord::sifcmd::sceSifSetRpcQueue: {
            const u32 qd = h.arg(0), tid = h.arg(1);
            if (!guest_ptr_ok(qd, 0x18)) {
                h.ret(0);
                return true;
            }
            h.wr32(qd + QD_THREAD, tid);
            h.wr32(qd + QD_ACTIVE, 0);
            h.wr32(qd + QD_LINK, 0);
            h.wr32(qd + QD_START, 0);
            h.wr32(qd + QD_END, 0);
            h.wr32(qd + QD_NEXT, 0);
            if (!h.r.active_queue) {
                h.r.active_queue = qd;
            } else {
                u32 q = h.r.active_queue;
                for (unsigned n = 0; n < kMaxQueues && guest_ptr_ok(q, 0x18) && h.rd32(q + QD_NEXT); ++n)
                    q = h.rd32(q + QD_NEXT);
                h.wr32(q + QD_NEXT, qd);
            }
            h.ret(0);
            return true;
        }
        case ord::sifcmd::sceSifGetNextRequest: {
            const u32 qd = h.arg(0);
            h.ret(static_cast<s32>(guest_ptr_ok(qd, 0x18) ? next_request(h, qd) : 0));
            return true;
        }
        case ord::sifcmd::sceSifExecRequest: {
            const u32 sd = h.arg(0);
            RExec* e = exec_new(h, h.current_thread());
            if (!e || !guest_ptr_ok(sd, SD_BYTES)) {
                LOG(sif, "sceSifExecRequest(%08x): no exec slot / bad sd", sd);
                STUB("iop.rpc", "sceSifExecRequest without an exec slot");
                h.ret(0);
                return true;
            }
            e->loop = 0;
            e->ra = s.gpr[31];
            h.ret(0);  // the guest call's outer context resumes at $ra
            start_exec(h, *e, sd, site);
            return true;
        }
        case ord::sifcmd::sceSifRpcLoop: {
            const u32 qd = h.arg(0);
            RExec* e = exec_new(h, h.current_thread());
            if (!e || !guest_ptr_ok(qd, 0x18)) {
                LOG(sif, "sceSifRpcLoop(%08x): no exec slot / bad queue", qd);
                STUB("iop.rpc", "sceSifRpcLoop without an exec slot");
                h.ret(0);
                return true;
            }
            e->loop = 1;
            e->qd = qd;
            e->ra = s.gpr[31];
            e->stub_pc = s.pc;
            e->parked = 0;
            h.ret(0);
            loop_step(h, *e, site);
            return true;
        }
        case ord::sifcmd::sceSifGetOtherData: {
            // (SifRpcReceiveData_t *rd, void *src (EE), void *dest (IOP), int size, int mode)
            const u32 rd = h.arg(0), src = h.arg(1), dest = h.arg(2), size = h.arg(3), mode = h.arg(4);
            if (!guest_ptr_ok(rd, 0x18)) {
                h.ret(-1);
                return true;
            }
            const u32 pkt = rint::ring_slot(h);
            zero_packet(h, pkt);
            const u32 id = ++h.r.rdata_rpc_id;
            h.wr32(pkt + 20, pkt);
            h.wr32(pkt + 24, id);
            h.wr32(pkt + 28, rd);
            h.wr32(pkt + 32, src);
            h.wr32(pkt + 36, dest);
            h.wr32(pkt + 40, size);
            h.wr32(rd + 0, pkt);
            h.wr32(rd + 4, id);
            h.wr32(rd + 8, (mode & 1u) ? 0xFFFFFFFFu : 0);
            if (rint::send_cmd(h, kCidRpcRdata, pkt, kRpcPacket, 0, 0, 0, false) == 0) {
                h.ret(-2);
                return true;
            }
            h.ret(0);
            if (!(mode & 1u)) rint::add_waiter(h, wkind::OtherData, rd, site);
            return true;
        }
        case ord::sifcmd::sceSifRemoveRpc: {
            const u32 sd = h.arg(0), qd = h.arg(1);
            u32 server1 = guest_ptr_ok(qd, 0x18) ? h.rd32(qd + QD_LINK) : 0;
            if (server1 == sd && server1) {
                h.wr32(qd + QD_LINK, h.rd32(server1 + SD_LINK));
            } else {
                for (unsigned n = 0; n < kMaxLinks && server1 && guest_ptr_ok(server1, SD_BYTES); ++n) {
                    const u32 server2 = h.rd32(server1 + SD_LINK);
                    if (server2 == sd) {
                        h.wr32(server1 + SD_LINK, h.rd32(server2 + SD_LINK));
                        break;
                    }
                    if (!server2) break;
                    server1 = server2;
                }
            }
            h.ret(static_cast<s32>(server1));
            return true;
        }
        case ord::sifcmd::sceSifRemoveRpcQueue: {
            const u32 qd = h.arg(0);
            u32 queue1 = h.r.active_queue;
            if (queue1 == qd && queue1) {
                h.r.active_queue = h.rd32(queue1 + QD_NEXT);
            } else {
                for (unsigned n = 0; n < kMaxQueues && queue1 && guest_ptr_ok(queue1, 0x18); ++n) {
                    const u32 queue2 = h.rd32(queue1 + QD_NEXT);
                    if (queue2 == qd) {
                        h.wr32(queue1 + QD_NEXT, h.rd32(queue2 + QD_NEXT));
                        break;
                    }
                    if (!queue2) break;
                    queue1 = queue2;
                }
            }
            h.ret(static_cast<s32>(queue1));
            return true;
        }
        default:
            // sceSifExitCmd: not implemented -> IMPORT-UNIMPL.
            return false;
    }
}

// --- seams ---------------------------------------------------------------------------------------

void IopHle::rpc_function_returned(u32 thread, Site site) {
    if (core_) core_->commit_load();
    RExec* e = exec_of(*this, thread);
    if (!e || !e->running) {
        LOG(sif, "rpc_function_returned: thread %08x has no running RPC function", thread);
        if (core_) core_->fatal("IOP RPC function returned with no request in flight");
        return;
    }
    const u32 rec = core_->s.gpr[2];
    const u32 sd = e->sd;
    RCall c{};
    c.sd = sd;
    c.pkt_addr = rd32(sd + SD_PKT);
    c.rec_id = rd32(sd + SD_RID);
    c.cd = rd32(sd + SD_CLIENT);
    c.fno = rd32(sd + SD_FNO);
    c.recvbuf = rd32(sd + SD_RECVBUF);
    c.recv_size = rd32(sd + SD_RSIZE);
    c.rmode = rd32(sd + SD_RMODE);
    rint::rpc_reply(*this, c, rec, rec ? c.recv_size : 0);
    e->running = 0;
    e->sd = 0;
    if (e->loop) {
        loop_step(*this, *e, site);
        return;
    }
    // sceSifExecRequest: the chain ends, the caller's context resumes.
    std::memset(e, 0, sizeof *e);
}

void IopHle::rpc_loop_resume(u32 thread, Site site) {
    RExec* e = exec_of(*this, thread);
    if (!e || !e->loop) {
        LOG(sif, "rpc_loop_resume(%08x): no sceSifRpcLoop record", thread);
        return;
    }
    // Re-enter sceSifRpcLoop(qd) through its import stub.
    IopState& s = core_->s;
    e->parked = 0;
    s.gpr[4] = e->qd;
    s.gpr[31] = e->ra;
    redirect(s, e->stub_pc, site);
}

}  // namespace ps2::iop::hle
