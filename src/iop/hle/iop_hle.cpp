// STEP 0b skeleton (M3): the Machine-facing surface compiles and parks the
// IOP idle; lane K replaces this file (registry, trap dispatch, trampolines,
// harness stop, boot/reset, serialize_k).
#include "iop/hle/iop_hle.h"

#include "common/log.h"
#include "common/savestate.h"

namespace ps2::iop::hle {

void IopHle::attach(IopCore& core, IopBus& bus, IopMemory& mem, IopIntc& intc, IopDmac& dmac, sif::Sif& sif) {
    core_ = &core;
    bus_ = &bus;
    mem_ = &mem;
    intc_ = &intc;
    dmac_ = &dmac;
    sif_ = &sif;
}

void IopHle::bind(Scheduler& sched) { sched_ = &sched; }

void IopHle::reset() {
    stdout_.clear();
    event_log_.clear();
    k = KState{};
    r = RState{};
    if (core_) core_->s.idle = true;
}

void IopHle::boot() {
    if (core_) core_->s.idle = true;
}

bool IopHle::load_irx(std::span<const u8>, const std::string&, std::string* err) {
    if (err) *err = "the IOP HLE kernel does not load modules yet (M3 wave 2)";
    return false;
}

bool IopHle::on_syscall(IopCore&) { return false; }
bool IopHle::on_break(IopCore&, u32) { return false; }
bool IopHle::on_trampoline(IopCore&, u32) { return false; }
bool IopHle::on_interrupt(IopCore&) { return false; }

void IopHle::serialize(Stream& st) {
    if (st.section_begin("IOPK", 2)) {
        u32 n = static_cast<u32>(stdout_.size());
        st.value(n);
        if (st.loading()) stdout_.assign(n, '\0');
        if (n) st.bytes(stdout_.data(), n);
        u32 e = static_cast<u32>(event_log_.size());
        st.value(e);
        if (st.loading()) event_log_.assign(e, '\0');
        if (e) st.bytes(event_log_.data(), e);
        st.value(k.current);
        st.value(r.ee_cmd_buf);
        st.section_end();
    }
}

}  // namespace ps2::iop::hle
