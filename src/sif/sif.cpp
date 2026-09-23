// SIF: registers with the per-side set/clear rules (step 0), plus the
// SIF1 (EE -> IOP) and SIF0 (IOP -> EE) transfer queues (lane S).
//
// SIF1: `ee_set_dma` queues a batch of `n` transfers under one id (ps2sdk's
// sceSifSetDma submits a list as one logical DMA request; SifDmaStat polls
// the whole batch). Transfers move one at a time, in queue order: the head
// transfer's EE RAM -> IOP RAM copy happens synchronously the moment it
// starts moving (i.e. the moment it reaches the head with nothing else in
// flight), and a bytes * kEeCyclesPerByte delay (EventKind::SifPoll) models
// the time before it is reported done and the next one starts. This
// decouples "when the bytes moved" from "when the guest is told" -
// TODO(verify): hardware almost certainly pipelines differently, but no
// oracle pins the exact timing at M3.
//
// SIF0 queues are consumed by the EE DMAC's ch5 engine (ee_dmac.cpp), which
// owns that side's pacing; Sif here only holds the FIFO and the per-batch id
// bookkeeping (sif0_front/sif0_pop), mirroring SIF1's "every id <= done is
// done" rule.
#include "sif/sif.h"

#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "common/memory.h"
#include "common/savestate.h"
#include "ee/ee_dmac.h"

namespace ps2::sif {

namespace {

/// EE physical/kseg-folded RAM offset for a `bytes`-byte access at `addr`,
/// or false if out of range. Mirrors bus.cpp's install_fixed_map: RAM is
/// mapped at 0x00000000, 0x20000000, 0x80000000 and 0xA0000000 (all of
/// which fold to the same value under the `& 0x1FFFFFFF` physical mask) and
/// separately at 0x30000000 (which does not fold under that mask, so it is
/// checked directly). TODO(verify): SIF DMA against any other region (SPR,
/// the I/O window, VU memories) is not something a real SifSetDma call ever
/// does; here it is simply out of range.
bool ee_ram_offset(u32 addr, u32 bytes, u32& off) {
    const u32 masked = addr & 0x1FFFFFFFu;
    if (masked < EeMemory::kRamSize && bytes <= EeMemory::kRamSize - masked) {
        off = masked;
        return true;
    }
    constexpr u32 kAltMirror = 0x30000000u;
    if (addr >= kAltMirror) {
        const u32 rel = addr - kAltMirror;
        if (rel < EeMemory::kRamSize && bytes <= EeMemory::kRamSize - rel) {
            off = rel;
            return true;
        }
    }
    return false;
}

/// IOP RAM offset: a plain `& 0x1FFFFF` mask (IopMemory::kRamSize - 1), per
/// the wire facts (no mirrors to consider on the IOP side for SIF).
bool iop_ram_offset(u32 addr, u32 bytes, u32& off) {
    constexpr u32 kMask = IopMemory::kRamSize - 1u;
    const u32 masked = addr & kMask;
    if (bytes > IopMemory::kRamSize - masked) return false;
    off = masked;
    return true;
}

}  // namespace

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
    (void)dmac_;
    (void)iop_sink_;
    if (sched_) sched_->cancel(sif1_ev_);
    mscom_ = smcom_ = msflg_ = smflg_ = ctrl_ = bd6_ = 0;
    for (auto& t : sif1_) t = Transfer{};
    for (auto& t : sif0_) t = Transfer{};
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

// --- SIF1: EE -> IOP --------------------------------------------------------

s32 Sif::ee_set_dma(const Transfer* list, unsigned n) {
    if (n == 0 || n > kQueueDepth || sif1_count_ + n > kQueueDepth) return 0;
    const s32 id = sif1_next_id_++;
    for (unsigned i = 0; i < n; ++i) {
        Transfer t = list[i];
        t.bytes = (t.bytes + 15u) & ~15u;
        t.id = id;
        sif1_[(sif1_head_ + sif1_count_) % kQueueDepth] = t;
        ++sif1_count_;
    }
    LOG(sif, "SIF1 queued %u transfer(s) as batch %d (%u/%u slots used)", n, id, sif1_count_, kQueueDepth);
    kick_sif1();
    return id;
}

s32 Sif::ee_dma_stat(s32 id) const { return id <= sif1_done_id_ ? -1 : id; }

void Sif::kick_sif1() {
    if (sif1_ev_.slot != EventId{}.slot) return;  // something is already moving
    if (sif1_count_ == 0) return;
    const Transfer& t = sif1_[sif1_head_];
    u32 src_off = 0, dst_off = 0;
    if (ee_ram_offset(t.src, t.bytes, src_off) && iop_ram_offset(t.dest, t.bytes, dst_off)) {
        std::memcpy(iop_.ram + dst_off, ee_.ram + src_off, t.bytes);
    } else {
        LOG_ONCE(sif, "SIF1 transfer out of range (src %08x dest %08x bytes %u): dropped", t.src, t.dest, t.bytes);
        g_counters.bump(Cat::unmapped, t.src, "sif1 dma src out of range");
    }
    sif1_ev_ = sched_->schedule_in(EventKind::SifPoll, static_cast<Cycles>(t.bytes) * kEeCyclesPerByte, 0);
}

void Sif::on_sif1(void* self, u64, Cycles) { static_cast<Sif*>(self)->finish_sif1(); }

void Sif::finish_sif1() {
    sif1_ev_ = EventId{};
    if (sif1_count_ == 0) return;  // defensive: nothing to finish
    const Transfer t = sif1_[sif1_head_];
    sif1_head_ = (sif1_head_ + 1) % kQueueDepth;
    --sif1_count_;
    const bool batch_continues = sif1_count_ != 0 && sif1_[sif1_head_].id == t.id;
    if (!batch_continues) sif1_done_id_ = t.id;
    if ((t.attr & kAttrIntO) && iop_sink_.fn) iop_sink_.fn(iop_sink_.self, t);
    kick_sif1();  // keep draining the queue
}

// --- SIF0: IOP -> EE ----------------------------------------------------------

s32 Sif::iop_set_dma(const Transfer* list, unsigned n) {
    if (n == 0 || n > kQueueDepth || sif0_count_ + n > kQueueDepth) return 0;
    const s32 id = sif0_next_id_++;
    for (unsigned i = 0; i < n; ++i) {
        Transfer t = list[i];
        t.bytes = (t.bytes + 15u) & ~15u;
        t.id = id;
        sif0_[(sif0_head_ + sif0_count_) % kQueueDepth] = t;
        ++sif0_count_;
    }
    LOG(sif, "SIF0 queued %u transfer(s) as batch %d (%u/%u slots used)", n, id, sif0_count_, kQueueDepth);
    if (dmac_) dmac_->sif0_kick();
    return id;
}

s32 Sif::iop_dma_stat(s32 id) const {
    // -1 done, 0 moving (at the head - EeDmac's ch5 consumes the head),
    // 1 queued (ps2sdk sifman sceSifDmaStat). TODO(verify): ps2sdk's exact
    // tri-state boundary for a multi-transfer batch is not pinned by any
    // oracle available here; "at the head" is treated as "moving" whether or
    // not ch5 happens to be running right now (a stopped ch5 is a transient
    // state a real handler clears quickly by re-arming SifSetDChain).
    if (id <= sif0_done_id_) return -1;
    if (sif0_count_ != 0 && sif0_[sif0_head_].id == id) return 0;
    return 1;
}

bool Sif::sif0_front(Transfer& out) const {
    if (sif0_count_ == 0) return false;
    out = sif0_[sif0_head_];
    return true;
}

void Sif::sif0_pop() {
    if (sif0_count_ == 0) return;
    const s32 id = sif0_[sif0_head_].id;
    sif0_head_ = (sif0_head_ + 1) % kQueueDepth;
    --sif0_count_;
    const bool batch_continues = sif0_count_ != 0 && sif0_[sif0_head_].id == id;
    if (!batch_continues) sif0_done_id_ = id;
}

// --- save state ----------------------------------------------------------------

void Sif::serialize(Stream& s) {
    if (!s.section_begin("SIF ", 2)) return;
    s.value(mscom_);
    s.value(smcom_);
    s.value(msflg_);
    s.value(smflg_);
    s.value(ctrl_);
    s.value(bd6_);
    auto xfer = [&](Transfer& t) {
        s.value(t.src);
        s.value(t.dest);
        s.value(t.bytes);
        s.value(t.attr);
        s.value(t.id);
    };
    for (auto& t : sif1_) xfer(t);
    s.value(sif1_head_);
    s.value(sif1_count_);
    s.value(sif1_next_id_);
    s.value(sif1_done_id_);
    for (auto& t : sif0_) xfer(t);
    s.value(sif0_head_);
    s.value(sif0_count_);
    s.value(sif0_next_id_);
    s.value(sif0_done_id_);
    s.value(sif1_ev_.slot);
    s.value(sif1_ev_.gen);
    if (s.loading() && (sif1_head_ >= kQueueDepth || sif1_count_ > kQueueDepth || sif0_head_ >= kQueueDepth ||
                        sif0_count_ > kQueueDepth))
        s.fail("SIF: queue index out of range");
    s.section_end();
}

}  // namespace ps2::sif
