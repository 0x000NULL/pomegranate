// Vu core - STEP 0 STUB (lane V replaces the bodies; see vu.h for the
// contract). A started program ends at once (counted STUB), so VPU_STAT never
// shows a running unit and nothing executes.
#include "vu/vu.h"

#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_intc.h"

namespace ps2::vu {

Vu::Vu(unsigned n, VuRegs& regs, u8* micro, u8* data, ee::Intc& intc, gs::Gif* gif)
    : n_(n), r_(regs), micro_(micro), data_(data), intc_(intc), gif_(gif) {}

void Vu::reset() {
    const Cycles keep = clock_;
    running_ = false;
    pc_ = next_pc_ = 0;
    branch_pending_ = end_pending_ = false;
    branch_target_ = end_bits_ = 0;
    std::memset(vf_ready_, 0, sizeof vf_ready_);
    q_ = p_ = Pending{};
    for (auto& f : flags_) f = FlagEntry{};
    flag_head_ = 0;
    vpu_stat_ = 0;
    kick_ = Kick{};
    kick_stall_ = false;
    kick_stall_qaddr_ = 0;
    vif_top_ = vif_itop_ = 0;
    r_.reset();
    clock_ = keep;
}

void Vu::start(u32 pc_dwords) {
    STUB("vu", "micro program execution (M5)");
    r_.tpc = pc_dwords & ((micro_size() / 8u) - 1u);
    end_program(0);
}

void Vu::force_break() {
    if (running_) end_program(0);
}

void Vu::run_to(Cycles t) {
    if (clock_ < t) clock_ = t;
}

bool Vu::run_to_idle(u64) { return !running_; }

void Vu::write_fbrst(u32 bits) {
    fbrst_enables_ = bits & (fbrst::DE | fbrst::TE);
    if (bits & fbrst::FB) force_break();
    if (bits & fbrst::RS) reset();
}

void Vu::gif_path_free() {}

u128 Vu::load_q(u32 qaddr) const {
    u128 v{};
    const u32 off = (qaddr * 16u) & (data_size() - 1u);
    std::memcpy(&v, data_ + off, 16);
    return v;
}

void Vu::store_q(u32 qaddr, const u128& v, unsigned dest) {
    const u32 off = (qaddr * 16u) & (data_size() - 1u);
    for (unsigned c = 0; c < 4; ++c)
        if (dest & (8u >> c)) std::memcpy(data_ + off + 4 * c, &v.w[c], 4);
}

FlagSnapshot Vu::flags_visible() const { return FlagSnapshot{r_.mac, r_.status, r_.clip}; }
u32 Vu::q_visible() const { return r_.q; }
u32 Vu::p_visible() const { return r_.p; }

void Vu::step() {
    (void)intc_;
    (void)gif_;
    (void)peer_;
}

void Vu::end_program(u32 stop_bits) {
    running_ = false;
    vpu_stat_ = (vpu_stat_ & ~vpu::RUNNING) | stop_bits;
    if (end_fn_) end_fn_(end_self_, n_);
}

void Vu::drain_pipeline() {}
void Vu::xgkick_start(u32) {}
void Vu::xgkick_continue() {}

void Vu::serialize(Stream& s) {
    if (!s.section_begin(n_ ? "VU1S" : "VU0S", 1)) return;
    s.value(running_);
    s.value(pc_);
    s.value(next_pc_);
    s.value(branch_pending_);
    s.value(branch_target_);
    s.value(end_pending_);
    s.value(end_bits_);
    s.value(clock_);
    s.array(vf_ready_);
    for (Pending* p : {&q_, &p_}) {
        s.value(p->active);
        s.value(p->ready);
        s.value(p->value);
        s.value(p->status_bits);
    }
    for (FlagEntry& f : flags_) {
        s.value(f.ready);
        s.value(f.f.mac);
        s.value(f.f.status);
        s.value(f.f.clip);
    }
    s.value(flag_head_);
    s.value(vpu_stat_);
    s.value(fbrst_enables_);
    s.value(kick_.active);
    s.value(kick_.qaddr);
    s.value(kick_.qw_left);
    s.value(kick_.eop);
    s.value(kick_.walked);
    s.value(kick_stall_);
    s.value(kick_stall_qaddr_);
    s.value(vif_top_);
    s.value(vif_itop_);
    s.value(pairs_);
    s.value(xgkicks_);
    s.section_end();
}

}  // namespace ps2::vu
