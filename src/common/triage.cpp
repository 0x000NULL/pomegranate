#include "common/triage.h"

namespace ps2::triage {

RpcHistory g_rpc;

void IrqLineStats::clear() {
    for (unsigned l = 0; l < kLines; ++l) {
        raises[l] = 0;
        acks[l] = 0;
        last_raise[l] = -1;
        last_ack[l] = -1;
    }
}

const char* rpc_state_name(u8 state) {
    switch (state) {
        case rpc_state::Pending: return "pending";
        case rpc_state::Done: return "done";
        case rpc_state::Dropped: return "dropped";
        case rpc_state::Unbound: return "unbound";
        case rpc_state::NoWait: return "nowait";
        default: return "?";
    }
}

void RpcRing::clear() {
    for (RpcRecord& r : rec) r = RpcRecord{};
    total = 0;
}

RpcRecord& RpcRing::push(u8 kind, Cycles t) {
    RpcRecord& r = rec[total % kSize];
    r = RpcRecord{};
    r.kind = kind;
    r.state = rpc_state::Pending;
    r.seq = ++total;
    r.t_call = t;
    return r;
}

RpcRecord* RpcRing::find_pending(u32 pkt, u32 cd) {
    for (unsigned i = size(); i-- > 0;) {
        RpcRecord& r = rec[(total - size() + i) % kSize];
        if (r.state == rpc_state::Pending && r.pkt == pkt && r.cd == cd) return &r;
    }
    return nullptr;
}

}  // namespace ps2::triage
