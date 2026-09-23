// STEP 0 STUB (M3): nothing routes here yet (the hub still sends the DMAC
// blocks to unimpl); lane S implements the register file, D_STAT/INT1 and
// the ch5 SIF0 engine, and routes the blocks.
#include "ee/ee_dmac.h"

#include "common/memory.h"
#include "common/savestate.h"
#include "sif/sif.h"

namespace ps2::ee {

EeDmac::EeDmac(Scheduler& sched, IrqLine int1, EeMemory& ee, IopMemory& iop, ::ps2::sif::Sif& sif)
    : sched_(&sched), int1_(int1), ee_(ee), iop_(iop), sif_(sif) {}

void EeDmac::bind(Scheduler& sched) {
    sched_ = &sched;
    sched.bind(EventKind::DmaStep, this, &EeDmac::on_step);
}

void EeDmac::reset() {
    (void)ee_;
    (void)iop_;
    (void)sif_;
    for (auto& c : ch_) c = Channel{};
    ctrl_ = stat_ = pcr_ = sqwc_ = rbsr_ = rbor_ = stadr_ = 0;
    enable_ = 0x1201u;
    level_ = false;
    step_pending_ = false;
    step_ev_ = EventId{};
    int1_.set(false);
}

u32 EeDmac::chcr(unsigned ch) const { return ch < kChannels ? ch_[ch].chcr : 0; }
void EeDmac::set_irq_enabled(unsigned ch, bool on) {
    if (ch >= kChannels) return;
    const u32 bit = 1u << (16 + ch);
    stat_ = on ? (stat_ | bit) : (stat_ & ~bit);
    recompute();
}
void EeDmac::ack(unsigned ch) {
    if (ch >= kChannels) return;
    stat_ &= ~(1u << ch);
    recompute();
}
void EeDmac::sif0_set_dchain() {}
void EeDmac::sif0_stop() {}
void EeDmac::sif0_kick() {}
bool EeDmac::int1_level() const { return ((stat_ & 0x3FFu) & ((stat_ >> 16) & 0x3FFu)) != 0; }
void EeDmac::sync() {
    level_ = int1_level();
    int1_.set(level_);
}
void EeDmac::recompute() {
    const bool l = int1_level();
    if (l == level_) return;
    level_ = l;
    int1_.set(l);
}

u32 EeDmac::read32(u32 addr) { return IoDevice::unimpl_read(addr); }
void EeDmac::write32(u32 addr, u32 value) { IoDevice::unimpl_write(addr, value); }
void EeDmac::on_step(void*, u64, Cycles) {}

void EeDmac::serialize(Stream& s) {
    if (s.section_begin("DMAC", 1)) {
        for (auto& c : ch_) {
            s.value(c.chcr);
            s.value(c.madr);
            s.value(c.qwc);
            s.value(c.tadr);
            s.value(c.asr0);
            s.value(c.asr1);
            s.value(c.sadr);
        }
        s.value(ctrl_);
        s.value(stat_);
        s.value(pcr_);
        s.value(sqwc_);
        s.value(rbsr_);
        s.value(rbor_);
        s.value(stadr_);
        s.value(enable_);
        s.section_end();
    }
}

}  // namespace ps2::ee
