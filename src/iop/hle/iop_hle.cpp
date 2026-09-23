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
    if (core_) core_->s.idle = true;
}

void IopHle::boot() {
    // Step 0: nothing runs on the IOP yet (wave 2 fills this in).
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
    if (st.section_begin("IOPK", 1)) {
        u32 n = static_cast<u32>(stdout_.size());
        st.value(n);
        if (st.loading()) stdout_.assign(n, '\0');
        if (n) st.bytes(stdout_.data(), n);
        st.section_end();
    }
}

}  // namespace ps2::iop::hle
