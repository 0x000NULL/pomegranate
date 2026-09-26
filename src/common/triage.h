// Hang-triage recorders (M8, PS2EMU_PROMPT_PHASE2.md §1 "Hang triage is
// mechanical"): per-line interrupt statistics and the SIF RPC call history
// that `--summary` prints at a stop (machine/triage.h formats them).
//
// Everything here is DIAGNOSTIC ONLY: never serialized, never part of
// Machine::state_hash(), never read by emulation. Recording is a counter
// bump or a ring write, so the JIT / GS-thread paths are not perturbed and
// the determinism ledger stays bit-identical. Timestamps are EE cycles read
// through a clock pointer the Machine wires (the recording CPU's own clock;
// the IOP core may run ahead of the scheduler, like the log's).
//
// This layer knows nothing of the EE or IOP: devices own an IrqLineStats,
// the IOP HLE's RPC code writes g_rpc (a process global like g_counters,
// cleared by Machine::reset).
#pragma once
#include "common/types.h"

namespace ps2::triage {

/// Raise / acknowledge history of one interrupt controller's lines.
struct IrqLineStats {
    static constexpr unsigned kLines = 32;
    u64 raises[kLines]{};
    u64 acks[kLines]{};
    Cycles last_raise[kLines]{};  ///< -1 = never
    Cycles last_ack[kLines]{};    ///< -1 = never
    const Cycles* clock = nullptr;

    IrqLineStats() { clear(); }
    /// Forget the history (keeps the clock).
    void clear();
    Cycles now() const { return clock ? *clock : -1; }
    void on_raise(unsigned line) {
        if (line >= kLines) return;
        ++raises[line];
        last_raise[line] = now();
    }
    /// Every set bit of `bits` was pending and is now acknowledged.
    void on_ack(u32 bits) {
        for (unsigned l = 0; bits && l < kLines; ++l, bits >>= 1)
            if (bits & 1u) {
                ++acks[l];
                last_ack[l] = now();
            }
    }
};

/// RpcRecord::kind.
namespace rpc_kind {
inline constexpr u8 Call = 1;
inline constexpr u8 Bind = 2;
}  // namespace rpc_kind

/// RpcRecord::state.
namespace rpc_state {
inline constexpr u8 Pending = 1;  ///< sent / queued, no reply seen yet
inline constexpr u8 Done = 2;     ///< the reply (END / rmode-0 data) went out or came back
inline constexpr u8 Dropped = 3;  ///< never reached a server (unregistered sd, queue full)
inline constexpr u8 Unbound = 4;  ///< BIND for a sid nobody registered (sd 0)
inline constexpr u8 NoWait = 5;   ///< IOP client rmode-0 call: completion is not observable
}  // namespace rpc_state

const char* rpc_state_name(u8 state);

struct RpcRecord {
    u8 kind = 0, state = 0;
    u32 sid = 0;        ///< 0 = unknown (an IOP client call names the EE sd; the printer resolves it)
    u32 sd = 0;         ///< server data address (IOP for EE->IOP, EE for IOP->EE)
    u32 fno = 0;
    u32 send_size = 0, recv_size = 0;
    u32 pkt = 0, cd = 0;  ///< the client's packet and SifRpcClientData_t (the reply key)
    u64 seq = 0;          ///< 1-based call number in this direction
    Cycles t_call = 0, t_done = -1;
};

/// The newest kSize records of one direction. A pending call stays
/// findable (and printable) until kSize newer ones have overwritten it.
struct RpcRing {
    static constexpr unsigned kSize = 64;
    RpcRecord rec[kSize]{};
    u64 total = 0;

    void clear();
    RpcRecord& push(u8 kind, Cycles t);
    /// The newest Pending record whose (pkt, cd) match, or null.
    RpcRecord* find_pending(u32 pkt, u32 cd);
    /// Records held (<= kSize); at(0) is the oldest.
    unsigned size() const { return total < kSize ? static_cast<unsigned>(total) : kSize; }
    const RpcRecord& at(unsigned i) const {
        const u64 first = total - size();
        return rec[(first + i) % kSize];
    }
};

struct RpcHistory {
    RpcRing ee_to_iop;  ///< EE clients -> IOP servers (arrive as SIF CALL/BIND)
    RpcRing iop_to_ee;  ///< IOP clients (sceSifCallRpc on the IOP) -> EE servers
    void clear() {
        ee_to_iop.clear();
        iop_to_ee.clear();
    }
};

extern RpcHistory g_rpc;

}  // namespace ps2::triage
