// EE DMAC (lane S): the register file for all 10 channels + control regs +
// D_ENABLER/W (M3 scope: every register stores and reads back), D_STAT
// CIS/CIM semantics and the INT1 level, and the ch5 (SIF0, IOP -> EE)
// dest-chain engine fed by sif::Sif. M4 (lane D): the source engine
// (normal + source chain) for channels with an attached DmaSink (VIF0,
// VIF1, GIF); every other channel's STR write still completes at once.
// M5 (lane D): kick() for stalled channels; the scratchpad channels 8/9
// (normal, chain - destination chain on ch8 -, interleave with D_SQWC).
// M8 (lane T): MFIFO (fromSPR ring + VIF1/GIF drain, MEIS) and paced
// no-device channels (ee_dmac.h "M8 ... transfer-progress model").
#include "ee/ee_dmac.h"

#include <algorithm>
#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "common/sync_probe.h"
#include "common/memory.h"
#include "common/savestate.h"
#include "ee/ee_regs.h"
#include "sif/sif.h"

namespace ps2::ee {

namespace {

constexpr u32 kCtrlBlockBase = dmac::D_CTRL & ~0xFFu;      // 0x1000E000
constexpr u32 kEnableBlockBase = dmac::D_ENABLER & ~0xFFu; // 0x1000F500 (also covers D_ENABLEW)

/// EE physical/kseg-folded RAM offset, mirroring sif.cpp's helper of the
/// same name (ch5 is the other half of the same EE <-> IOP RAM copy).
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

bool iop_ram_offset(u32 addr, u32 bytes, u32& off) {
    constexpr u32 kMask = IopMemory::kRamSize - 1u;
    const u32 masked = addr & kMask;
    if (bytes > IopMemory::kRamSize - masked) return false;
    off = masked;
    return true;
}

}  // namespace

EeDmac::EeDmac(Scheduler& sched, IrqLine int1, EeMemory& ee, IopMemory& iop, ::ps2::sif::Sif& sif)
    : sched_(&sched), int1_(int1), ee_(ee), iop_(iop), sif_(sif) {}

void EeDmac::bind(Scheduler& sched) {
    sched_ = &sched;
    sched.bind(EventKind::DmaStep, this, &EeDmac::on_step);
}

void EeDmac::reset() {
    if (sched_) sched_->cancel(step_ev_);
    for (auto& c : ch_) c = Channel{};
    for (Engine& e : eng_) {
        if (sched_ && e.pending) sched_->cancel(e.ev);
        e = Engine{};
    }
    ctrl_ = stat_ = pcr_ = sqwc_ = rbsr_ = rbor_ = stadr_ = 0;
    enable_ = 0x1201u;
    level_ = false;
    step_pending_ = false;
    step_ev_ = EventId{};
    int1_.set(false);
    cpcond_level_ = cpcond0();
    cpcond_.set(cpcond_level_);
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

void EeDmac::set_cis(unsigned ch) {
    if (ch >= kChannels) return;
    stat_ |= (1u << ch);
    recompute();
}

void EeDmac::sif0_set_dchain() {
    Channel& c = ch_[kChSif0];
    c.chcr = dmac::chcr::STR | dmac::chcr::TIE | dmac::chcr::MOD_CHAIN;
    LOG(dma, "SifSetDChain: ch5 CHCR = %08x", c.chcr);
    sif0_kick();
}

void EeDmac::sif0_stop() {
    ch_[kChSif0].chcr &= ~dmac::chcr::STR;
    if (sched_) sched_->cancel(step_ev_);
    step_ev_ = EventId{};
    step_pending_ = false;
    LOG(dma, "SifStopDma: ch5 STR cleared");
}

void EeDmac::sif0_kick() {
    if (step_pending_) return;  // already consuming one
    const Channel& c = ch_[kChSif0];
    if (!dmac::chcr_str(c.chcr) || (c.chcr & dmac::chcr::MOD_MASK) != dmac::chcr::MOD_CHAIN) return;
    ::ps2::sif::Transfer t;
    if (!sif_.sif0_front(t)) return;  // nothing queued yet: wait for the next kick
    step_pending_ = true;
    step_ev_ =
        sched_->schedule_in(EventKind::DmaStep, static_cast<Cycles>(t.bytes) * ::ps2::sif::kEeCyclesPerByte, kChSif0);
}

bool EeDmac::int1_level() const { return ((stat_ & 0x3FFu) & ((stat_ >> 16) & 0x3FFu)) != 0; }

void EeDmac::sync() {
    level_ = int1_level();
    int1_.set(level_);
    cpcond_level_ = cpcond0();
    cpcond_.set(cpcond_level_);
}

void EeDmac::recompute() {
    push_cpcond();
    const bool l = int1_level();
    if (l == level_) return;
    level_ = l;
    int1_.set(l);
}

// M5: a sink that can take data again retries a stalled channel at once
// (now + 1) instead of after the kDmaStallPoll fallback. A channel that did
// not stall (running at bus pace, or idle) is left alone.
void EeDmac::kick(unsigned ch) {
    if (ch >= kChannels || ch == kChSif0 || !sched_) return;
    Engine& e = eng_[ch];
    if (!e.pending) {
        // Running with no step scheduled = inside this channel's own step
        // (its sink's push triggered the kick): a stall it ends with retries
        // at now + 1 as well.
        if (dmac::chcr_str(ch_[ch].chcr)) e.kick_seen = true;
        return;
    }
    if (!e.stalled) return;
    sched_->cancel(e.ev);
    e.stalled = false;
    e.ev = sched_->schedule(EventKind::DmaStep, sched_->now() + 1, ch);
    if (ch < probe::g_sync.dma_poll_armed.size()) probe::g_sync.dma_poll_armed[ch] = false;
}

bool EeDmac::cpcond0() const {
    return ((~pcr_ | stat_) & dmac::pcr::CPC_MASK) == dmac::pcr::CPC_MASK;
}

void EeDmac::push_cpcond() {
    const bool c = cpcond0();
    if (c == cpcond_level_) return;
    cpcond_level_ = c;
    cpcond_.set(c);
}

void EeDmac::attach_sink(unsigned ch, DmaSink* sink) {
    if (ch < kChannels && ch != kChSif0 && ch != kChSif1) sink_[ch] = sink;
}

void EeDmac::attach_source(unsigned ch, DmaSource* src) {
    if (ch < kChannels && ch != kChSif0 && ch != kChSif1) source_[ch] = src;
}

// --- M4/M5: source engine (channels with an attached DmaSink, plus SPR) ------
//
// ps2tek "EE DMAC" (normal / source chain / destination chain / interleave
// mode, "Source Chain Tag ID", "Dest Chain Tag ID", D_SQWC).
// Timing (the M8 model and its sources: ee_dmac.h; the rate is ps2tek's one
// quadword per bus cycle, the step and poll sizes are model choices):
//   * STR 0->1 runs the first step at the MMIO write itself (M8 lane X;
//     ee_dmac.h "Start"). A CHCR write to a channel whose transfer has
//     moved all its data completes that transfer first (M8 lane X2,
//     ee_dmac.h "CHCR write after the data").
//   * A step moves up to kDmaChunkQw quadwords (a TTE tag quadword counts as
//     one) and reads up to kDmaChunkQw tags; the next step is due
//     (quadwords pushed + tags read) * kEeCyclesPerQw later, or
//     kDmaStallPoll later if the sink accepted fewer than offered (the rest
//     is retried from the unchanged MADR/QWC). kick(ch) (M5) pulls a stalled
//     channel's retry forward to now + 1; a kick arriving during the
//     channel's own step (the sink's push released a path, e.g. the GIF's
//     deferred notification) makes that step's stall retry at now + 1.
//   * The step after the last data finishes the transfer (STR clears, CIS
//     sets), so a normal transfer of N quadwords started at t completes at
//     t + N * kEeCyclesPerQw (N <= kDmaChunkQw; the data moves at t, M8
//     lane X), or earlier at a CHCR write (M8 lane X2).
//   * A normal/interleave-mode start with QWC = 0 completes at once
//     (TODO(verify): ps2autotests dma/spr/normal leaves its QWC-0 case out
//     because hardware sometimes moves one quadword).
//   * Chain mode started with QWC > 0 first sends QWC quadwords from MADR,
//     treating CHCR bits 31..16 as the last tag read (ps2tek): its ID
//     (REFE/END for a source chain, END for ch8's destination chain) or
//     IRQ+TIE decides whether the transfer ends after it.
//   * D_CTRL.DMAE is not gated on (no code path sets it yet; TODO(verify)).
//   * Guest addresses: MADR/TADR/tag ADDR bit 31 selects the 16 KB
//     scratchpad (offset = bits 13..4, TODO(verify) wrap), as does a
//     0x70000000-0x70003FFF address; otherwise EE RAM (kseg/0x3.. mirrors
//     via ee_ram_offset). Anything else is counted (Cat::unmapped) and ends
//     the transfer (STR clears, CIS sets so the guest does not hang).
// M5, scratchpad channels (ps2autotests dma/spr/{normal,chain,interleave},
// dma/dmac/{cpcond,tagintr} are the oracles):
//   * ch8 fromSPR moves SPR[SADR] -> RAM[MADR], ch9 toSPR RAM[MADR] ->
//     SPR[SADR]; CHCR.DIR is ignored. SADR is stored & 0x3FF0 (0x14 reads
//     0x10, 0x81234028 reads 0x20) and wraps at 16 KB (0x3FF0 + 1 qw = 0).
//     MADR bit 31 is not stored on these channels (the "did not accept
//     MADR: 80000000" WARNING lines), and their memory side is RAM only: a
//     tag ADDR's SPR bit is ignored (TODO(verify): the tests say SPR-bit
//     chains "seem to cause crashes"), anything outside RAM is counted and
//     ends the transfer.
//   * ch9 chain = the source-chain walker (tags from TADR in RAM); with TTE
//     the whole tag quadword is written to the SPR like data (M8 lane X2,
//     GTA III; TODO(verify)). ch8 chain = destination chain: each tag is the next
//     quadword of the SPR stream at SADR (SADR += 16), MADR = ADDR, QWC =
//     tag QWC; CNT/CNTS continue, END ends after the data, IRQ + TIE too;
//     an undefined ID acts as CNT (counted STUB, TODO(verify)). ps2tek has
//     CNT 0 / CNTS 1 while ps2autotests' dmatags.h has CNTS 0 / CNT 1: both
//     only set MADR here, so the difference is invisible.
//   * Interleave (MOD 2, ch8/ch9 only): D_SQWC TQWC (bits 23..16) and SQWC
//     (bits 7..0) are 8-bit (257 acts as 1, 256 as 0 - interleave.expected);
//     after every TQWC quadwords MADR skips SQWC quadwords, including after
//     the last block (MADR advances QWC*16 + blocks*SQWC*16); SADR never
//     skips. TQWC 0 = 256 (TODO(verify): with SQWC 0 a 1024-qw TQWC-0
//     transfer completes on hardware; "transfer 0" with a skip hangs there).
//     A QWC that is not a multiple of TQWC hangs hardware; here the
//     transfer completes when QWC reaches 0 (counted STUB, TODO(verify)).
//   * D_CTRL.STS = fromSPR: D_STADR = ch8's MADR after every write
//     (TODO(verify) whether only CNTS tags update it).

namespace {

constexpr u32 kSprDmaBase = 0x70000000u;

/// Resolves the quadword at a DMAC address (MADR/TADR/tag ADDR semantics).
u8* dma_qw_ptr(EeMemory& m, u32 addr) {
    if (addr & dmac::ADDR_SPR) return m.spr + (addr & (EeMemory::kSprSize - 16u));
    if ((addr & ~(EeMemory::kSprSize - 1u)) == kSprDmaBase) return m.spr + (addr & (EeMemory::kSprSize - 16u));
    u32 off = 0;
    if (!ee_ram_offset(addr & ~0xFu, 16, off)) return nullptr;
    return m.ram + off;
}

/// The MFIFO drain channel selected by D_CTRL.MFD (ps2tek: 2 VIF1, 3 GIF;
/// 0 none, 1 reserved), or kNoDrain.
constexpr unsigned kNoDrain = 0xFFu;
unsigned mfifo_drain_ch(u32 ctrl) {
    const u32 mfd = (ctrl & dmac::ctrl::MFD_MASK) >> dmac::ctrl::MFD_SHIFT;
    if (mfd == dmac::ctrl::MFD_VIF1) return dmac::CH_VIF1;
    if (mfd == dmac::ctrl::MFD_GIF) return dmac::CH_GIF;
    return kNoDrain;
}

/// Source-chain tag ids whose data is not in the ring (ps2tek "DMAC MFIFO").
constexpr bool ref_tag(u32 id) { return id == dmatag::id::REFE || id == dmatag::id::REF || id == dmatag::id::REFS; }

bool stall_drain(u32 ctrl, unsigned ch) {
    const u32 std_ = (ctrl & dmac::ctrl::STD_MASK) >> dmac::ctrl::STD_SHIFT;
    return (std_ == dmac::ctrl::STD_VIF1 && ch == dmac::CH_VIF1) || (std_ == dmac::ctrl::STD_GIF && ch == dmac::CH_GIF);
}

constexpr bool spr_channel(unsigned ch) { return ch == dmac::CH_FROM_SPR || ch == dmac::CH_TO_SPR; }

/// D_SQWC fields: 8 bits each; TQWC 0 = 256 (TODO(verify)).
constexpr u32 sqwc_skip(u32 v) { return v & 0xFFu; }
constexpr u32 sqwc_tqwc(u32 v) { return ((v >> 16) & 0xFFu) == 0 ? 256u : ((v >> 16) & 0xFFu); }
/// D_SQWC stores only its two fields (TODO(verify) readback of the rest).
constexpr u32 kSqwcMask = 0x00FF00FFu;

u8* spr_qw(EeMemory& m, u32 sadr) { return m.spr + (sadr & dmac::SADR_MASK); }

}  // namespace

u8* EeDmac::mem_qw(unsigned ch, u32 addr) {
    if (!spr_channel(ch)) return dma_qw_ptr(ee_, addr);
    u32 off = 0;
    if (!ee_ram_offset(addr & dmac::ADDR_MASK, 16, off)) return nullptr;
    return ee_.ram + off;
}

void EeDmac::src_fail(unsigned ch, u32 addr, const char* what) {
    LOG_ONCE(dma, "ch%u: %s address %08x out of range: transfer ended", ch, what, addr);
    g_counters.bump(Cat::unmapped, addr, "ee dmac source address out of range");
    src_finish(ch);
}

bool EeDmac::mfifo_drain(unsigned ch) const {
    return mfifo_drain_ch(ctrl_) == ch && (ch_[ch].chcr & dmac::chcr::MOD_MASK) == dmac::chcr::MOD_CHAIN;
}

bool EeDmac::mfifo_fill(unsigned ch) const { return ch == dmac::CH_FROM_SPR && mfifo_drain_ch(ctrl_) != kNoDrain; }

void EeDmac::src_start(unsigned ch) {
    Channel& c = ch_[ch];
    Engine& e = eng_[ch];
    if (sched_ && e.pending) sched_->cancel(e.ev);
    e = Engine{};
    const u32 mod = c.chcr & dmac::chcr::MOD_MASK;
    if (!sink_[ch] && !source_[ch] && !spr_channel(ch)) {
        // M8: no device (SIF1 written by the guest, SIF2): the transfer runs
        // at bus pace (STR stays set, MADR/QWC/TADR advance) and its data
        // goes nowhere. Counted.
        STUB("ee.dmac", "channel transfer with no device attached: paced, data discarded");
        e.discard = true;
    }
    if (source_[ch] && !sink_[ch] && mod != dmac::chcr::MOD_NORMAL) {
        STUB("ee.dmac", "device-to-memory channel (fromIPU) in chain/interleave mode: completed");
        src_finish(ch);
        return;
    }
    const bool ilv = mod == dmac::chcr::MOD_INTERLEAVE && spr_channel(ch);
    if (mod != dmac::chcr::MOD_NORMAL && mod != dmac::chcr::MOD_CHAIN && !ilv) {
        STUB("ee.dmac", "interleave-mode transfer");
        src_finish(ch);
        return;
    }
    if (ch == dmac::CH_VIF1 && (c.chcr & dmac::chcr::DIR) == 0) {
        // VIF1 -> memory: a GS local->host download through the VIF1 FIFO.
        // M8 (lane X): normal mode pulls from VIF1 (Vif::pull, the GS data
        // through the GIF) into MADR and waits while it yields nothing;
        // chain mode still completes at once. Without VIF1 attached as the
        // source (unit fixtures) it runs at bus pace with RAM untouched.
        if (mod != dmac::chcr::MOD_NORMAL) {
            STUB("ee.dmac", "VIF1 to-memory transfer (CHCR.DIR = 0) in chain mode: completed");
            src_finish(ch);
            return;
        }
        if (!source_[ch]) {
            STUB("ee.dmac", "VIF1 to-memory transfer (CHCR.DIR = 0) with no source: paced, RAM untouched");
            e.discard = true;
        }
    }
    if (stall_drain(ctrl_, ch)) STUB("ee.dmac", "stall control (D_CTRL.STD) ignored: drain never waits");
    const u32 qwc = c.qwc & dmac::QWC_MASK;
    if (mod != dmac::chcr::MOD_CHAIN) {
        if (qwc == 0) {  // TODO(verify): hardware behaviour of a QWC=0 normal transfer
            src_finish(ch);
            return;
        }
        e.in_tag = true;
        e.end_after = true;
    } else if (qwc > 0) {
        // ps2tek: CHCR.TAG is taken as the last DMAtag read; its data is
        // MADR/QWC and the chain continues from TADR (ch8: the SPR stream)
        // afterwards.
        const u32 id = (c.chcr >> 28) & 7u;
        const bool irq = (c.chcr & 0x80000000u) != 0;
        const bool end_id = ch == dmac::CH_FROM_SPR ? id == dmatag::dest_id::END
                                                    : (id == dmatag::id::REFE || id == dmatag::id::END);
        e.in_tag = true;
        e.end_after = end_id || (irq && (c.chcr & dmac::chcr::TIE));
        e.in_ring = mfifo_drain(ch) && !ref_tag(id);
    }
    LOG(dma, "ch%u start: CHCR %08x MADR %08x QWC %04x TADR %08x SADR %04x", ch, c.chcr, c.madr, qwc, c.tadr,
        c.sadr);
    // M8 (lane X): the first step runs at the STR write itself (ee_dmac.h
    // "Start"), not at the end of the EE's scheduler slice.
    if (ch == dmac::CH_VIF1 || ch == dmac::CH_GIF) probe::touch(probe::Touch::DmaStart);
    src_step(ch, sched_->now());
}

bool EeDmac::move_data(unsigned ch, size_t budget, size_t& moved, bool& stalled) {
    Channel& c = ch_[ch];
    Engine& e = eng_[ch];
    const bool ilv = (c.chcr & dmac::chcr::MOD_MASK) == dmac::chcr::MOD_INTERLEAVE;
    const u32 tq = sqwc_tqwc(sqwc_), sq = sqwc_skip(sqwc_);
    const u32 sts = (ctrl_ & dmac::ctrl::STS_MASK) >> dmac::ctrl::STS_SHIFT;
    const bool stadr_follow = (ch == dmac::CH_FROM_SPR && sts == dmac::ctrl::STS_FROM_SPR) ||
                              (ch == dmac::CH_FROM_IPU && sts == dmac::ctrl::STS_FROM_IPU);
    // M8: VIF1 with CHCR.DIR = 0 reads from its source although it has a sink.
    const bool to_mem = ch == dmac::CH_VIF1 && (c.chcr & dmac::chcr::DIR) == 0;
    DmaSource* const src = (sink_[ch] && !to_mem) ? nullptr : source_[ch];
    // M8 MFIFO: the drain channel reads a tag's in-ring data only up to
    // fromSPR's MADR (what has been written so far); fromSPR writes wrap
    // inside the ring. Both walk contiguous runs up to the ring's end.
    const bool drain_ring = e.in_ring;
    const bool fill_ring = mfifo_fill(ch);
    const u32 rmask = rbsr_mask();
    u32 qwc = c.qwc & dmac::QWC_MASK;
    u128 buf[kDmaChunkQw];
    while (qwc > 0 && moved < budget) {
        size_t want = std::min<size_t>(qwc, budget - moved);
        if (ilv) want = std::min<size_t>(want, tq - e.ilv_pos);
        if (drain_ring || fill_ring) {
            c.madr = ring(c.madr);
            const u32 pos = c.madr & rmask;
            want = std::min<size_t>(want, ((rmask - pos) >> 4) + 1u);
            if (drain_ring) {
                const u32 avail = ((ch_[dmac::CH_FROM_SPR].madr - pos) & rmask) >> 4;
                if (avail == 0) {  // the data has not been written into the ring yet
                    stalled = true;
                    return true;
                }
                want = std::min<size_t>(want, avail);
            }
        }
        size_t n = 0;  // quadwords at MADR that are mapped
        // M9: one host run when the first and last quadword map want - 1
        // quadwords apart (RAM and scratchpad map linearly; a mirror or
        // scratchpad wrap, or an unmapped gap, breaks the distance).
        const u8* run = nullptr;
        if (e.discard) {
            n = want;  // M8: nothing is read or written
        } else {
            const u8* p0 = mem_qw(ch, c.madr);
            if (p0 && mem_qw(ch, c.madr + static_cast<u32>(want - 1u) * 16u) == p0 + (want - 1u) * 16u) {
                run = p0;
                n = want;
            } else {
                while (n < want && mem_qw(ch, c.madr + static_cast<u32>(n) * 16u)) ++n;
            }
        }
        if (n == 0) {
            src_fail(ch, c.madr, "MADR");
            return false;
        }
        size_t acc = n;
        if (e.discard) {
        } else if (ch == dmac::CH_FROM_SPR) {
            for (size_t i = 0; i < n; ++i)
                std::memcpy(mem_qw(ch, c.madr + static_cast<u32>(i) * 16u),
                            spr_qw(ee_, c.sadr + static_cast<u32>(i) * 16u), 16);
        } else if (src) {
            // M5 (lane I): device -> memory (fromIPU).
            acc = std::min(src->pull(std::span<u128>(buf, n)), n);
            for (size_t i = 0; i < acc; ++i)
                std::memcpy(mem_qw(ch, c.madr + static_cast<u32>(i) * 16u), &buf[i], 16);
        } else {
            if (run)
                std::memcpy(buf, run, n * 16u);
            else
                for (size_t i = 0; i < n; ++i)
                    std::memcpy(&buf[i], mem_qw(ch, c.madr + static_cast<u32>(i) * 16u), 16);
            if (ch == dmac::CH_TO_SPR) {
                for (size_t i = 0; i < n; ++i) std::memcpy(spr_qw(ee_, c.sadr + static_cast<u32>(i) * 16u), &buf[i], 16);
            } else {
                acc = std::min(sink_[ch]->push(std::span<const u128>(buf, n)), n);
            }
        }
        c.madr += static_cast<u32>(acc) * 16u;
        if (spr_channel(ch)) c.sadr = (c.sadr + static_cast<u32>(acc) * 16u) & dmac::SADR_MASK;
        qwc -= static_cast<u32>(acc);
        c.qwc = qwc;
        moved += acc;
        if (ilv) {
            e.ilv_pos += static_cast<u32>(acc);
            if (e.ilv_pos >= tq) {
                e.ilv_pos = 0;
                c.madr += sq * 16u;
            }
        }
        if (stadr_follow) stadr_ = c.madr;
        if (acc < n) {
            stalled = true;
            return true;
        }
        if (n < want) {
            src_fail(ch, c.madr, "MADR");
            return false;
        }
    }
    if (drain_ring || fill_ring) c.madr = ring(c.madr);
    if (fill_ring && moved != 0) {
        // New ring data: a drain channel stalled on the empty ring retries.
        const unsigned d = mfifo_drain_ch(ctrl_);
        if (d != kNoDrain) kick(d);
    }
    if (ilv && qwc == 0 && e.ilv_pos != 0) {
        // Hardware hangs or misbehaves (interleave.cpp's "transfer more than
        // qwc" case is commented out); complete deterministically instead.
        STUB("ee.dmac", "interleave QWC not a multiple of D_SQWC.TQWC: completed at QWC 0");
        e.ilv_pos = 0;
    }
    return true;
}

void EeDmac::src_step(unsigned ch, Cycles now) {
    Channel& c = ch_[ch];
    Engine& e = eng_[ch];
    const bool retry = e.stalled;  // a stall retry (a kick clears stalled first)
    e.pending = false;
    e.ev = EventId{};
    e.stalled = false;
    e.kick_seen = false;
    DmaSink* sink = sink_[ch];
    if (!dmac::chcr_str(c.chcr) || (!sink && !source_[ch] && !spr_channel(ch) && !e.discard)) return;
    if (enable_ & dmac::D_ENABLE_CPND) {
        // M8 (lane X2): D_ENABLER.CPND = DMAC disabled (ee_dmac.h "Hold"):
        // nothing moves and nothing completes; the channel waits as a
        // stalled one does, and clearing CPND kicks it.
        e.pending = true;
        e.stalled = true;
        e.ev = sched_->schedule(EventKind::DmaStep, now + kDmaStallPoll, ch);
        return;
    }
    if (!e.in_tag && e.end_after) {
        src_finish(ch);
        return;
    }
    const bool chain = (c.chcr & dmac::chcr::MOD_MASK) == dmac::chcr::MOD_CHAIN;
    size_t moved = 0, tags = 0;
    bool stalled = false;

    while (true) {
        if (e.in_tag) {
            if (!move_data(ch, kDmaChunkQw, moved, stalled)) return;
            if (stalled || (c.qwc & dmac::QWC_MASK) > 0) break;  // stalled, or this step's chunk is used up
            e.in_tag = false;
            if (e.end_after || !chain) {
                e.end_after = true;
                break;  // the next step finishes the transfer
            }
            continue;
        }
        if (!chain) {  // cannot happen (normal mode always has in_tag/end_after); be safe
            e.end_after = true;
            break;
        }
        if (tags >= kDmaChunkQw || moved >= kDmaChunkQw) break;
        if (ch == dmac::CH_FROM_SPR) {
            // Destination chain: the tag is the next quadword from the SPR.
            u128 tag;
            std::memcpy(&tag, spr_qw(ee_, c.sadr), 16);
            c.sadr = (c.sadr + 16u) & dmac::SADR_MASK;
            ++tags;
            const u64 lo = tag.d[0];
            const u32 id = dmatag::tag_id(lo);
            if (id != dmatag::dest_id::CNT && id != dmatag::dest_id::CNTS && id != dmatag::dest_id::END)
                STUB("ee.dmac", "fromSPR destination-chain tag with an undefined ID: taken as CNT");
            c.madr = dmatag::addr(lo);
            c.qwc = dmatag::qwc(lo);
            c.chcr = (c.chcr & 0x0000FFFFu) | (static_cast<u32>(lo) & dmac::chcr::TAG_MASK);
            e.in_tag = true;
            e.end_after = id == dmatag::dest_id::END || (dmatag::irq(lo) && (c.chcr & dmac::chcr::TIE));
            continue;
        }
        // Source chain: read the tag at TADR.
        const bool drain = mfifo_drain(ch);
        if (drain) {
            // M8 MFIFO (ps2tek "DMAC MFIFO"): the tag is read from the ring;
            // when TADR has caught up with fromSPR's MADR the ring is empty:
            // MFIFO empty interrupt status (D_STAT.MEIS), channel stalled.
            c.tadr = ring(c.tadr);
            if (((c.tadr ^ ch_[dmac::CH_FROM_SPR].madr) & rbsr_mask()) == 0) {
                if (!e.mfifo_empty) {
                    e.mfifo_empty = true;
                    stat_ |= dmac::stat::MEIS;
                    recompute();
                    LOG(dma, "ch%u MFIFO empty at TADR %08x", ch, c.tadr);
                }
                stalled = true;
                break;
            }
            e.mfifo_empty = false;
        }
        const u8* tp = mem_qw(ch, c.tadr);
        if (!tp) {
            src_fail(ch, c.tadr, "TADR");
            return;
        }
        u128 tag;
        std::memcpy(&tag, tp, 16);
        if ((c.chcr & dmac::chcr::TTE) && !e.tte_sent) {
            u128 t{};
            t.d[1] = tag.d[1];  // {0, tag bits 127..64} (DECISIONS #46)
            if (ch == dmac::CH_TO_SPR) {
                // M8 (lane X2, lane R's evidence): toSPR stores the whole tag
                // quadword. GTA III (0x17b250/0x17b300) patches byte 3 of the
                // copied tag in the SPR to CNT and walks it as a fromSPR
                // destination-chain tag, which needs its low 64 bits there.
                // TODO(verify) on hardware.
                std::memcpy(spr_qw(ee_, c.sadr), &tag, 16);
                c.sadr = (c.sadr + 16u) & dmac::SADR_MASK;
            } else if (e.discard) {
            } else if (sink->push(std::span<const u128>(&t, 1)) == 0) {
                stalled = true;
                break;
            }
            e.tte_sent = true;
            ++moved;
        }
        ++tags;
        e.tte_sent = false;
        const u64 lo = tag.d[0];
        const u32 id = dmatag::tag_id(lo);
        const u32 qwc = dmatag::qwc(lo);
        const u32 addr = dmatag::addr(lo) | (dmatag::spr(lo) && !spr_channel(ch) ? dmac::ADDR_SPR : 0u);
        u32 asp = dmac::chcr_asp(c.chcr);
        bool end = false;
        switch (id) {
            case dmatag::id::REFE:
                c.madr = addr;
                c.tadr += 16u;
                end = true;
                break;
            case dmatag::id::CNT:
                c.madr = c.tadr + 16u;
                c.tadr = c.madr + qwc * 16u;
                break;
            case dmatag::id::NEXT:
                c.madr = c.tadr + 16u;
                c.tadr = addr;
                break;
            case dmatag::id::REF:
            case dmatag::id::REFS:  // stall control not modelled: same as REF
                c.madr = addr;
                c.tadr += 16u;
                break;
            case dmatag::id::CALL:
                c.madr = c.tadr + 16u;
                if (asp == 0)
                    c.asr0 = c.madr + qwc * 16u;
                else if (asp == 1)
                    c.asr1 = c.madr + qwc * 16u;
                else {
                    // ASP already 2: a third nested CALL. TODO(verify) hardware.
                    src_fail(ch, c.tadr, "CALL with ASP=2 at TADR");
                    return;
                }
                ++asp;
                c.tadr = addr;
                break;
            case dmatag::id::RET:
                c.madr = c.tadr + 16u;
                if (asp == 2) {
                    c.tadr = c.asr1;
                    asp = 1;
                } else if (asp == 1) {
                    c.tadr = c.asr0;
                    asp = 0;
                } else {
                    end = true;
                }
                break;
            default:  // END
                c.madr = c.tadr + 16u;
                end = true;
                break;
        }
        c.chcr = (c.chcr & 0x0000FFFFu & ~dmac::chcr::ASP_MASK) | (static_cast<u32>(lo) & dmac::chcr::TAG_MASK) |
                 (asp << dmac::chcr::ASP_SHIFT);
        c.qwc = qwc;
        if (dmatag::irq(lo) && (c.chcr & dmac::chcr::TIE)) end = true;
        e.in_tag = true;
        e.end_after = end;
        if (drain) {
            // ps2tek: TADR = RBOR | (TADR & RBSR), and MADR the same when
            // QWC != 0 and the data follows the tag in the ring (not
            // REF/REFE/REFS). A REF-type tag that leaves the ring empty still
            // raises MEIS but its data (outside the ring) goes on.
            c.tadr = ring(c.tadr);
            e.in_ring = !ref_tag(id);
            if (e.in_ring && qwc != 0) c.madr = ring(c.madr);
            if (!e.in_ring && qwc != 0 && ((c.tadr ^ ch_[dmac::CH_FROM_SPR].madr) & rbsr_mask()) == 0) {
                stat_ |= dmac::stat::MEIS;
                recompute();
            }
        }
    }

    // M12 S4: a stall some device will kick waits for the kick (the backstop
    // only catches a lost one); others poll every kDmaStallPoll.
    const bool to_mem = ch == dmac::CH_VIF1 && (c.chcr & dmac::chcr::DIR) == 0;
    const bool woken = ch == dmac::CH_VIF0 || (ch == dmac::CH_VIF1 && !to_mem) || ch == dmac::CH_GIF || mfifo_drain(ch);
    if (retry && woken && moved + tags != 0) {
        STUB("ee.dmac", "lost wake: a stalled channel's backstop retry took data");
        ++probe::g_sync.dma_lost_wake;
    }
    const Cycles delay = stalled ? (e.kick_seen ? Cycles{1} : woken ? kDmaStallBackstop : kDmaStallPoll)
                                 : static_cast<Cycles>(std::max<size_t>(moved + tags, 1)) * kEeCyclesPerQw;
    if (probe::g_sync.on && ch < probe::g_sync.dma_poll_armed.size()) {  // M12 S3 diagnostics
        probe::SyncProbe& p = probe::g_sync;
        ++p.dma_steps;
        if (stalled) {
            ++p.dma_stalled;
            if (moved + tags == 0) ++p.dma_stalled_zero;
        }
        if (p.dma_poll_armed[ch]) {
            ++p.dma_polls;
            if (moved + tags != 0) ++p.dma_polls_accepted[ch];
        }
        p.dma_poll_armed[ch] = stalled && !e.kick_seen;  // a stall retry (a 64-quadword step is also 128 cycles)
    }
    e.pending = true;
    e.stalled = stalled && !e.kick_seen;
    e.kick_seen = false;
    e.ev = sched_->schedule(EventKind::DmaStep, now + delay, ch);
}

void EeDmac::src_finish(unsigned ch) {
    Engine& e = eng_[ch];
    if (sched_ && e.pending) sched_->cancel(e.ev);
    e = Engine{};
    ch_[ch].chcr &= ~dmac::chcr::STR;
    if (ch < probe::g_sync.dma_poll_armed.size()) probe::g_sync.dma_poll_armed[ch] = false;
    LOG(dma, "ch%u done: MADR %08x TADR %08x", ch, ch_[ch].madr, ch_[ch].tadr);
    set_cis(ch);
}

// --- MMIO ------------------------------------------------------------------------

u32 EeDmac::read_channel(unsigned ch, u32 off) const {
    if (off & 0xCu) return 0;  // padding within a 32-bit register's 16-byte slot
    const Channel& c = ch_[ch];
    switch (off & ~0xFu) {
        case dmac::CHCR: return c.chcr;
        case dmac::MADR: return c.madr;
        case dmac::QWC: return c.qwc;
        case dmac::TADR: return c.tadr;
        case dmac::ASR0: return c.asr0;
        case dmac::ASR1: return c.asr1;
        case dmac::SADR: return c.sadr;
        default: return IoDevice::unimpl_read(dmac::channel_base(ch) + off);
    }
}

void EeDmac::write_channel(unsigned ch, u32 off, u32 v) {
    if (off & 0xCu) return;  // padding: ignored, not counted
    Channel& c = ch_[ch];
    switch (off & ~0xFu) {
        case dmac::CHCR: {
            // M8 (lane X2): a transfer whose data has all moved and whose
            // completion step alone is pending is over by the time the EE
            // writes CHCR again (ee_dmac.h "CHCR write after the data"):
            // complete it first, then take the write as for an idle channel.
            if (ch != kChSif0 && dmac::chcr_str(c.chcr) && eng_[ch].pending && !eng_[ch].in_tag &&
                eng_[ch].end_after)
                src_finish(ch);
            const bool was_str = dmac::chcr_str(c.chcr);
            // M8 (lane I): a CHCR write to a running channel while the DMAC
            // is suspended (D_ENABLER.CPND) changes STR only; MOD, ASP, TTE,
            // TIE, DIR and TAG keep the channel's live state. Sony's IPU
            // library stops toIPU by suspending the DMAC and writing CHCR =
            // 1, then reads CHCR back, saves it and later restarts with
            // saved | STR; with the whole word replaced, its chain
            // (a REF + NEXT ring over the bitstream buffer) came back in
            // normal mode, ran out at the buffer's end and We Love Katamari's
            // intro movie starved. TODO(verify): whether the write is masked
            // the same way when the DMAC is not suspended.
            if (was_str && (enable_ & dmac::D_ENABLE_CPND)) v = (c.chcr & ~dmac::chcr::STR) | (v & dmac::chcr::STR);
            c.chcr = v;
            const bool str = dmac::chcr_str(v);
            if (ch == kChSif0) {
                if (str)
                    sif0_kick();
                else if (was_str)
                    sif0_stop();  // guest cleared STR directly: equivalent to SifStopDma
            } else if (str && !was_str) {
                src_start(ch);
            } else if (!str && was_str) {
                // Guest stopped a running channel: cancel the pending step,
                // keep MADR/QWC/TADR (a later STR=1 resumes from them).
                Engine& e = eng_[ch];
                if (sched_ && e.pending) sched_->cancel(e.ev);
                e = Engine{};
            }
            return;
        }
        // M5: D8/D9 do not store the SPR bit (ps2autotests dma/spr/normal).
        case dmac::MADR: c.madr = spr_channel(ch) ? (v & ~dmac::ADDR_SPR) : v; return;
        case dmac::QWC: c.qwc = v; return;
        case dmac::TADR: c.tadr = v; return;
        case dmac::ASR0: c.asr0 = v; return;
        case dmac::ASR1: c.asr1 = v; return;
        case dmac::SADR: c.sadr = spr_channel(ch) ? (v & dmac::SADR_MASK) : v; return;
        default: IoDevice::unimpl_write(dmac::channel_base(ch) + off, v); return;
    }
}

u32 EeDmac::read_ctrl(u32 off) const {
    if (off & 0xCu) return 0;
    switch (off & ~0xFu) {
        case dmac::D_CTRL & 0xFFu: return ctrl_;
        case dmac::D_STAT & 0xFFu: return stat_;
        case dmac::D_PCR & 0xFFu: return pcr_;
        case dmac::D_SQWC & 0xFFu: return sqwc_;
        case dmac::D_RBSR & 0xFFu: return rbsr_;
        case dmac::D_RBOR & 0xFFu: return rbor_;
        case dmac::D_STADR & 0xFFu: return stadr_;
        default: return IoDevice::unimpl_read(kCtrlBlockBase + off);
    }
}

void EeDmac::write_ctrl(u32 off, u32 v) {
    if (off & 0xCu) return;
    switch (off & ~0xFu) {
        case dmac::D_CTRL & 0xFFu: ctrl_ = v; return;
        case dmac::D_STAT & 0xFFu: {
            using namespace dmac::stat;
            const u32 clear = v & W1C_MASK;      // CIS + SIS/MEIS/BEIS: write 1 clears
            const u32 toggle = v & TOGGLE_MASK;  // CIM + SIM/MEIM: write 1 toggles
            stat_ = (stat_ & ~clear) ^ toggle;
            recompute();
            return;
        }
        case dmac::D_PCR & 0xFFu:
            pcr_ = v;
            push_cpcond();
            return;
        case dmac::D_SQWC & 0xFFu: sqwc_ = v & kSqwcMask; return;
        case dmac::D_RBSR & 0xFFu: rbsr_ = v; return;
        case dmac::D_RBOR & 0xFFu: rbor_ = v; return;
        case dmac::D_STADR & 0xFFu: stadr_ = v; return;
        default: IoDevice::unimpl_write(kCtrlBlockBase + off, v); return;
    }
}

u32 EeDmac::read32(u32 addr) {
    for (unsigned ch = 0; ch < kChannels; ++ch)
        if ((addr & ~0xFFu) == dmac::channel_base(ch)) return read_channel(ch, addr & 0xFFu);
    if ((addr & ~0xFFu) == kCtrlBlockBase) return read_ctrl(addr & 0xFFu);
    if ((addr & ~0xFFu) == kEnableBlockBase) {
        // D_ENABLER (read) and D_ENABLEW (write) share one stored value at
        // M3 scope ("every register stores and reads back"); TODO(verify)
        // whether D_ENABLEW should read back at all on real hardware.
        if ((addr & ~0xFu) == dmac::D_ENABLER || (addr & ~0xFu) == dmac::D_ENABLEW) return enable_;
        return IoDevice::unimpl_read(addr);
    }
    return IoDevice::unimpl_read(addr);
}

void EeDmac::write32(u32 addr, u32 value) {
    for (unsigned ch = 0; ch < kChannels; ++ch)
        if ((addr & ~0xFFu) == dmac::channel_base(ch)) {
            write_channel(ch, addr & 0xFFu, value);
            return;
        }
    if ((addr & ~0xFFu) == kCtrlBlockBase) {
        write_ctrl(addr & 0xFFu, value);
        return;
    }
    if ((addr & ~0xFFu) == kEnableBlockBase) {
        if ((addr & ~0xFu) == dmac::D_ENABLER || (addr & ~0xFu) == dmac::D_ENABLEW) {
            const bool was_held = (enable_ & dmac::D_ENABLE_CPND) != 0;
            enable_ = value;
            // M8 (lane X2): the DMAC is enabled again: held channels go on
            // at once (ee_dmac.h "Hold").
            if (was_held && !(value & dmac::D_ENABLE_CPND))
                for (unsigned ch = 0; ch < kChannels; ++ch) kick(ch);
            return;
        }
        IoDevice::unimpl_write(addr, value);
        return;
    }
    IoDevice::unimpl_write(addr, value);
}

// --- ch5: SIF0 dest-chain engine ---------------------------------------------

void EeDmac::on_step(void* self, u64 param, Cycles now) {
    EeDmac* d = static_cast<EeDmac*>(self);
    if (param == kChSif0)
        d->step_sif0(now);
    else if (param < kChannels)
        d->src_step(static_cast<unsigned>(param), now);
}

void EeDmac::step_sif0(Cycles) {
    step_pending_ = false;
    step_ev_ = EventId{};
    ::ps2::sif::Transfer t;
    if (!sif_.sif0_front(t)) return;  // raced away (stopped/popped since the kick)
    Channel& c = ch_[kChSif0];
    u32 src_off = 0, dst_off = 0;
    if (iop_ram_offset(t.src, t.bytes, src_off) && ee_ram_offset(t.dest, t.bytes, dst_off)) {
        std::memcpy(ee_.ram + dst_off, iop_.ram + src_off, t.bytes);
    } else {
        LOG_ONCE(dma, "SIF0 (ch5) transfer out of range (src %08x dest %08x bytes %u): dropped", t.src, t.dest,
                  t.bytes);
        g_counters.bump(Cat::unmapped, t.dest, "sif0 dma dest out of range");
    }
    c.madr = (t.dest + t.bytes) & dmac::ADDR_MASK;  // TODO(verify): exact post-transfer MADR/SPR bit
    c.qwc = 0;
    sif_.sif0_pop();
    const bool irq_tag = (t.attr & ::ps2::sif::kAttrIntO) != 0;
    const bool tie = (c.chcr & dmac::chcr::TIE) != 0;
    if (irq_tag && tie) {
        // The EE tag's IRQ bit with CHCR.TIE set: stop ch5 and raise CIS5.
        // The kernel's DMAC dispatcher (hle_calls.cpp on_interrupt) acks it
        // and runs the channel's handler chain, which re-arms with
        // isceSifSetDChain to continue.
        c.chcr &= ~dmac::chcr::STR;
        set_cis(kChSif0);
        LOG(dma, "ch5: IRQ tag consumed, STR cleared, CIS5 set");
    } else {
        sif0_kick();  // keep draining the queue
    }
}

// --- save state ----------------------------------------------------------------

void EeDmac::serialize(Stream& s) {
    if (!s.section_begin("DMAC", 6)) return;
    for (Engine& e : eng_) {
        u16 f = static_cast<u16>((e.pending ? 1 : 0) | (e.in_tag ? 2 : 0) | (e.end_after ? 4 : 0) |
                                 (e.tte_sent ? 8 : 0) | (e.stalled ? 16 : 0) | (e.kick_seen ? 32 : 0) |
                                 (e.discard ? 64 : 0) | (e.in_ring ? 128 : 0) | (e.mfifo_empty ? 256 : 0));
        s.value(f);
        s.value(e.ev.slot);
        s.value(e.ev.gen);
        s.value(e.ilv_pos);
        if (s.loading()) {
            if (e.ilv_pos > 256u) e.ilv_pos = 0;  // TQWC <= 256: a corrupt value never over-counts
            e.pending = (f & 1) != 0;
            e.in_tag = (f & 2) != 0;
            e.end_after = (f & 4) != 0;
            e.tte_sent = (f & 8) != 0;
            e.stalled = (f & 16) != 0;
            e.kick_seen = (f & 32) != 0;
            e.discard = (f & 64) != 0;
            e.in_ring = (f & 128) != 0;
            e.mfifo_empty = (f & 256) != 0;
        }
    }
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
    u8 pending = step_pending_ ? 1 : 0;
    s.value(pending);
    s.value(step_ev_.slot);
    s.value(step_ev_.gen);
    if (s.loading()) step_pending_ = pending != 0;
    s.section_end();
}

}  // namespace ps2::ee
