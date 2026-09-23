// STEP 0 STUB (M3): registers with the per-side set/clear rules; lane S adds
// the SIF0/SIF1 queues, pacing and notifications.
#include "sif/sif.h"

#include "common/memory.h"
#include "common/savestate.h"
#include "ee/ee_dmac.h"

namespace ps2::sif {

u32 SifEeView::read32(u32 addr) { return s_.ee_read_reg(0x100u | (addr & 0xFFu)); }
void SifEeView::write32(u32 addr, u32 v) { s_.ee_write_reg(0x100u | (addr & 0xFFu), v); }
u32 SifIopView::read(u32 addr, unsigned) { return s_.iop_read_reg(0x100u | (addr & 0xFFu)); }
void SifIopView::write(u32 addr, unsigned, u32 v) { s_.iop_write_reg(0x100u | (addr & 0xFFu), v); }

Sif::Sif(Scheduler& sched, EeMemory& ee, IopMemory& iop) : sched_(&sched), ee_(ee), iop_(iop) {}

void Sif::bind(Scheduler& sched) {
    sched_ = &sched;
    sched.bind(EventKind::SifPoll, this, &Sif::on_sif1);
}

void Sif::reset() {
    (void)ee_;
    (void)iop_;
    (void)dmac_;
    (void)iop_sink_;
    (void)sif1_;
    (void)sif0_;
    mscom_ = smcom_ = msflg_ = smflg_ = ctrl_ = bd6_ = 0;
    sif1_head_ = sif1_count_ = sif0_head_ = sif0_count_ = 0;
    sif1_next_id_ = sif0_next_id_ = 1;
    sif1_done_id_ = sif0_done_id_ = 0;
    sif1_ev_ = EventId{};
}

namespace {
/// reg: 1..4 = Reg, or 0x100 | byte offset from a register view.
u32 offset_of(u32 reg) {
    if (reg & 0x100u) return reg & 0xF0u;
    switch (reg) {
        case MAINADDR: return 0x00;
        case SUBADDR: return 0x10;
        case MSFLAG: return 0x20;
        case SMFLAG: return 0x30;
        default: return 0xFFu;
    }
}
}  // namespace

u32 Sif::ee_read_reg(u32 reg) const { return iop_read_reg(reg); }

u32 Sif::iop_read_reg(u32 reg) const {
    switch (offset_of(reg)) {
        case 0x00: return mscom_;
        case 0x10: return smcom_;
        case 0x20: return msflg_;
        case 0x30: return smflg_;
        case 0x40: return ctrl_;
        case 0x60: return bd6_;
        default: return 0;
    }
}

void Sif::ee_write_reg(u32 reg, u32 v) {
    switch (offset_of(reg)) {
        case 0x00: mscom_ = v; break;
        case 0x20: msflg_ |= v; break;
        case 0x30: smflg_ &= ~v; break;
        case 0x40: ctrl_ = v; break;
        case 0x60: bd6_ = v; break;
        default: break;
    }
}

void Sif::iop_write_reg(u32 reg, u32 v) {
    switch (offset_of(reg)) {
        case 0x10: smcom_ = v; break;
        case 0x20: msflg_ &= ~v; break;
        case 0x30: smflg_ |= v; break;
        case 0x40: ctrl_ = v; break;
        case 0x60: bd6_ = v; break;
        default: break;
    }
}

s32 Sif::ee_set_dma(const Transfer*, unsigned) { return 0; }
s32 Sif::ee_dma_stat(s32) const { return -1; }
s32 Sif::iop_set_dma(const Transfer*, unsigned) { return 0; }
s32 Sif::iop_dma_stat(s32) const { return -1; }
bool Sif::sif0_front(Transfer&) const { return false; }
void Sif::sif0_pop() {}
void Sif::on_sif1(void*, u64, Cycles) {}

void Sif::serialize(Stream& s) {
    if (s.section_begin("SIF ", 1)) {
        s.value(mscom_);
        s.value(smcom_);
        s.value(msflg_);
        s.value(smflg_);
        s.value(ctrl_);
        s.value(bd6_);
        s.section_end();
    }
}

}  // namespace ps2::sif
