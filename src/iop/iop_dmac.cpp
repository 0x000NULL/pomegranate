// IOP DMAC (ps2tek "IOP DMA"): register file, DPCR/DPCR2 channel enables,
// DICR/DICR2 flag/mask/master semantics and a transfer engine for the
// channels that have a device port attached (SPU2 core 0/1 -> ch 4/7, SIO2
// in/out -> ch 11/12; Machine wires these in machine.cpp). SIF0/SIF1 (ch
// 9/10) intentionally have no port (the HLE sifman moves SIF data through
// sif::Sif directly, DECISIONS.md "M3 interface amendments"); every other
// channel (MDEC in/out, SIF2, CDVD, PIO, OTC, DEV9) also has none at M3.
//
// Engine shape (M8, iop_dmac.h "M8 progress model"): scheduler steps
// (EventKind::IopDmaStep, param = channel number) of one burst, one slice
// block or one chain tag each, lasting words * kCyclesPerWord (TODO(verify):
// no cycle-accurate IOP DMA rate is documented by any allowed source, this
// is a plausible placeholder, not a hardware-measured number). Slice blocks
// advance MADR / BCR.count as they go; the device port's data call happens
// at the end of the last block (or of each chain tag).
//
// DICR/DICR2 (ps2tek): FLAG bits are write-1-to-clear; a channel's flag is
// only ever latched if its MASK bit is enabled at completion time ("INTRMAN
// relies on this" per the register doc in iop_regs.h); the MASTER bit
// (DICR.31, computed, never stored) is
//   bus_error | (DMACINTEN.CHANNEL_IRQ_ENABLE && MASTER_ENABLE && (DICR.FLAG || DICR2.FLAG))
// and DMACINTEN.SUPPRESS_INTC gates the actual wire to INTC line DMA (3)
// without touching the reported MASTER bit (both per iop_regs.h's DMACINTEN
// doc). DMACEN and each channel's DPCR/DPCR2 enable bit gate whether a
// started channel actually transfers at all, independent of DICR/DMACINTEN.
#include "iop/iop_dmac.h"

#include <algorithm>
#include <cstring>
#include <vector>

#include "common/log.h"
#include "common/memory.h"
#include "common/savestate.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"

namespace ps2::iop {

namespace {
/// EE cycles per word moved. TODO(verify): no hardware rate is documented by
/// ps2tek/ps2sdk; one IOP cycle (8 EE cycles) per word is a simple,
/// deterministic placeholder pending a measured value.
constexpr Cycles kCyclesPerWord = 8;
/// Defensive cap on a single transfer's byte count (a guest-controlled BCR
/// in slice mode can nominally request up to 0xFFFF * 0x10000 words): never
/// move more than one IOP RAM's worth of bytes in one block.
constexpr u32 kMaxTransferBytes = IopMemory::kRamSize;
/// After a kick(), the retry step is scheduled this many words out at most
/// (one SPU2 AutoDMA block, 1024 bytes) - the device only frees that much at
/// a time. TODO(verify): same placeholder rate as kCyclesPerWord.
constexpr u32 kKickWords = 256;
}  // namespace

IopDmac::IopDmac(Scheduler& sched, IopIntc& intc, IopMemory& mem) : sched_(&sched), intc_(intc), mem_(mem) {}

void IopDmac::bind(Scheduler& sched) {
    sched_ = &sched;
    sched.bind(EventKind::IopDmaStep, this, &IopDmac::on_step);
}

void IopDmac::reset() {
    for (unsigned c = 0; c < kChannels; ++c) {
        madr_[c] = bcr_[c] = chcr_[c] = tadr_[c] = pending_words_[c] = 0;
        xfer_madr_[c] = blocks_left_[c] = 0;
        stalled_[c] = wait_enable_[c] = tag_end_[c] = tag_irq_[c] = 0;
        sched_->cancel(step_[c]);
        step_[c] = EventId{};
    }
    dpcr_ = dpcr2_ = dicr_ = dicr2_ = dmacen_ = dmacinten_ = 0;
    master_level_ = false;
}

void IopDmac::attach_port(unsigned ch, IopDmaPort* port) {
    if (ch < kChannels) ports_[ch] = port;
}

u32 IopDmac::madr(unsigned ch) const { return ch < kChannels ? madr_[ch] : 0; }
u32 IopDmac::bcr(unsigned ch) const { return ch < kChannels ? bcr_[ch] : 0; }
u32 IopDmac::chcr(unsigned ch) const { return ch < kChannels ? chcr_[ch] : 0; }
bool IopDmac::busy(unsigned ch) const { return ch < kChannels && (chcr_[ch] & dma::chcr::START) != 0; }

// --- DICR/DICR2/master ---------------------------------------------------------

bool IopDmac::channel_enabled(unsigned ch) const {
    if (!(dmacen_ & dma::dmacen::ENABLE)) return false;
    return (dma::uses_dpcr2(ch) ? dpcr2_ : dpcr_) & dma::dpcr_enable_bit(ch);
}

u32 IopDmac::dicr_master() const {
    const bool bus_error = (dicr_ & dma::dicr::BUS_ERROR) != 0;  // never set at M3: no real bus errors modelled
    if (!(dmacinten_ & dma::dmacinten::CHANNEL_IRQ_ENABLE)) return bus_error;
    const bool en = (dicr_ & dma::dicr::MASTER_ENABLE) != 0;
    const bool any_flag = (dicr_ & dma::dicr::FLAG_MASK) != 0 || (dicr2_ & dma::dicr2::FLAG_MASK) != 0;
    return bus_error || (en && any_flag);
}

void IopDmac::recompute() {
    const bool level = dicr_master();
    if (level == master_level_) return;
    master_level_ = level;
    if (level && !(dmacinten_ & dma::dmacinten::SUPPRESS_INTC)) intc_.raise(intc::DMA);
}

void IopDmac::write_dicr(u32 v) {
    const u32 flags = (dicr_ & dma::dicr::FLAG_MASK) & ~(v & dma::dicr::FLAG_MASK);  // write 1 clears
    const u32 plain_mask = dma::dicr::SLICE_IRQ_MASK | dma::dicr::MASK_MASK | dma::dicr::MASTER_ENABLE;
    dicr_ = (v & plain_mask) | flags;  // BUS_ERROR (15) and MASTER (31) are never stored: read()-computed
    recompute();
}

void IopDmac::write_dicr2(u32 v) {
    const u32 flags = (dicr2_ & dma::dicr2::FLAG_MASK) & ~(v & dma::dicr2::FLAG_MASK);
    const u32 plain_mask = dma::dicr2::TAG_IRQ_MASK | dma::dicr2::MASK_MASK;
    dicr2_ = (v & plain_mask) | flags;
    recompute();
}

void IopDmac::latch_flag(unsigned ch) {
    // ps2tek / psx-spx: a flag is only raised if its mask bit is enabled.
    if (ch < 7) {
        if (dicr_ & dma::dicr::mask_bit(ch)) dicr_ |= dma::dicr::flag_bit(ch);
    } else {
        if (dicr2_ & dma::dicr2::mask_bit(ch)) dicr2_ |= dma::dicr2::flag_bit(ch);
    }
}

void IopDmac::complete_channel(unsigned ch) {
    chcr_[ch] &= ~dma::chcr::START;
    pending_words_[ch] = 0;
    blocks_left_[ch] = 0;
    stalled_[ch] = 0;
    wait_enable_[ch] = 0;
    latch_flag(ch);
    if (ports_[ch]) ports_[ch]->dma_done();
    LOG(iop_dma, "iop dmac ch%u complete (dicr %08x dicr2 %08x)", ch, dicr_, dicr2_);
    recompute();
}

// --- transfer engine (iop_dmac.h "M8 progress model") ----------------------------

void IopDmac::start_channel(unsigned ch) {
    if (!channel_enabled(ch)) {
        // START stays set; the transfer begins when DPCR/DPCR2/DMACEN enable
        // the channel (retry_waiting). TODO(verify): hardware keeps the
        // request pending across the enable.
        wait_enable_[ch] = 1;
        LOG(iop_dma, "iop dmac ch%u started while disabled: waits for the enable", ch);
        return;
    }
    begin_transfer(ch);
}

void IopDmac::retry_waiting() {
    for (unsigned ch = 0; ch < kChannels; ++ch)
        if (wait_enable_[ch] && (chcr_[ch] & dma::chcr::START) && channel_enabled(ch)) {
            wait_enable_[ch] = 0;
            begin_transfer(ch);
        }
}

void IopDmac::read_tag(unsigned ch) {
    const u32 a = tadr_[ch] & dma::TADR_MASK;
    u32 w0 = 0, w1 = 0;
    std::memcpy(&w0, mem_.ram + (a & mem::RAM_MASK), 4);
    std::memcpy(&w1, mem_.ram + ((a + 4u) & mem::RAM_MASK), 4);
    const bool payload = (chcr_[ch] & dma::chcr::CHOP) != 0;
    if (payload && ports_[ch]) STUB("iop.dmac", "chain tag payload words (CHCR.8) not sent to the device");
    tadr_[ch] = (a + (payload ? dma::tag::SIZE_BYTES_WITH_PAYLOAD : dma::tag::SIZE_BYTES)) & dma::TADR_MASK;
    xfer_madr_[ch] = w0 & dma::tag::ADDR_MASK;
    madr_[ch] = xfer_madr_[ch];
    u32 words = w1 & dma::tag::SIZE_MASK;
    if (static_cast<u64>(words) * 4u > kMaxTransferBytes) {
        STUB("iop.dmac", "transfer size clamped to one IOP RAM");
        words = kMaxTransferBytes / 4u;
    }
    pending_words_[ch] = words;
    tag_end_[ch] = (w0 & dma::tag::END) ? 1 : 0;
    tag_irq_[ch] = (w0 & dma::tag::IRQ) ? 1 : 0;
    blocks_left_[ch] = 1;
    LOG(iop_dma, "iop dmac ch%u tag %08x %08x (TADR now %08x)", ch, w0, w1, tadr_[ch]);
}

void IopDmac::begin_transfer(unsigned ch) {
    if (!ports_[ch]) STUB("iop.dmac", "channel with no attached device port: paced, data discarded");
    stalled_[ch] = 0;
    tag_end_[ch] = tag_irq_[ch] = 0;
    sched_->cancel(step_[ch]);
    step_[ch] = EventId{};
    const u32 mode = dma::chcr_mode(chcr_[ch]);
    u32 step_words = 0;
    if (mode == 1) {  // slice: count blocks of size words
        u32 size = dma::bcr::size_words(bcr_[ch]);
        u32 count = dma::bcr::count(bcr_[ch]);
        if (count == 0) count = 1;  // TODO(verify): psx-spx reads BA 0 as 0x10000 blocks
        if (static_cast<u64>(size) * count * 4u > kMaxTransferBytes) {
            STUB("iop.dmac", "transfer size clamped to one IOP RAM");
            size = std::min<u32>(size, kMaxTransferBytes / 4u);
            count = std::max<u32>(1u, (kMaxTransferBytes / 4u) / size);
        }
        blocks_left_[ch] = count;
        pending_words_[ch] = size * count;
        xfer_madr_[ch] = madr_[ch];
        step_words = size;
    } else if (mode == 3) {  // chain: tags from TADR
        read_tag(ch);
        step_words = pending_words_[ch];
    } else {  // burst (all at once); linked-list is not modelled
        if (mode == 2) STUB("iop.dmac", "linked-list DMA mode not modelled: one BCR block");
        u32 words = dma::bcr::size_words(bcr_[ch]);
        if (static_cast<u64>(words) * 4u > kMaxTransferBytes) {
            STUB("iop.dmac", "transfer size clamped to one IOP RAM");
            words = kMaxTransferBytes / 4u;
        }
        blocks_left_[ch] = 1;
        pending_words_[ch] = words;
        xfer_madr_[ch] = madr_[ch];
        step_words = words;
    }
    step_at(ch, sched_->now() + static_cast<Cycles>(std::max<u32>(step_words, 1u)) * kCyclesPerWord);
}

void IopDmac::step_at(unsigned ch, Cycles at) {
    step_time_[ch] = at;
    step_[ch] = sched_->schedule(EventKind::IopDmaStep, at, ch);
}

void IopDmac::schedule_step(unsigned ch) {
    const u32 words = std::min(pending_words_[ch], kKickWords);
    sched_->cancel(step_[ch]);
    step_at(ch, sched_->now() + static_cast<Cycles>(std::max<u32>(words, 1u)) * kCyclesPerWord);
}

void IopDmac::kick(unsigned ch) {
    if (ch >= kChannels || !stalled_[ch] || !(chcr_[ch] & dma::chcr::START) || pending_words_[ch] == 0) return;
    stalled_[ch] = 0;
    schedule_step(ch);
}

void IopDmac::stop_channel(unsigned ch) {
    sched_->cancel(step_[ch]);
    step_[ch] = EventId{};
    pending_words_[ch] = 0;
    blocks_left_[ch] = 0;
    stalled_[ch] = 0;
    wait_enable_[ch] = 0;
    LOG(iop_dma, "iop dmac ch%u stopped by CHCR write (MADR %08x)", ch, madr_[ch]);
}

void IopDmac::do_transfer(unsigned ch) {
    step_[ch] = EventId{};
    if (!(chcr_[ch] & dma::chcr::START)) return;
    const u32 mode = dma::chcr_mode(chcr_[ch]);
    const bool dec = (chcr_[ch] & dma::chcr::STEP) != 0;  // MADR step -4 instead of +4
    const u32 step = dec ? static_cast<u32>(0u - 4u) : 4u;

    if (mode == 1 && blocks_left_[ch] > 1) {
        // A slice block that is not the last: the registers progress (psx-spx).
        const u32 size = dma::bcr::size_words(bcr_[ch]);
        madr_[ch] = (madr_[ch] + step * size) & dma::MADR_MASK;
        const u32 count = dma::bcr::count(bcr_[ch]);
        bcr_[ch] = (bcr_[ch] & dma::bcr::SIZE_MASK) | ((count ? count - 1u : 0u) << dma::bcr::COUNT_SHIFT);
        --blocks_left_[ch];
        if (ch < 7 && (dicr_ & (1u << ch))) {  // DICR bits 0-6: an interrupt per slice
            latch_flag(ch);
            recompute();
        }
        // Timed from this step's own due time, not the dispatch time, so a
        // slice transfer's blocks never drift with the slice length.
        step_at(ch, step_time_[ch] + static_cast<Cycles>(size) * kCyclesPerWord);
        return;
    }

    // The data call: pending_words_ words at xfer_madr_ (the whole transfer,
    // or the current tag's block).
    const u32 words = pending_words_[ch];
    const u32 bytes = words * 4u;
    const bool from_ram = (chcr_[ch] & dma::chcr::DIR) != 0;  // 1 = memory -> device
    IopDmaPort* port = ports_[ch];
    const u32 base = xfer_madr_[ch] & dma::MADR_MASK;
    if (port && words != 0) {
        if (from_ram) {
            std::vector<u8> buf(bytes);
            u32 a = base;
            for (u32 i = 0; i < words; ++i) {
                std::memcpy(&buf[i * 4u], mem_.ram + (a & mem::RAM_MASK), 4);
                a += step;
            }
            // Flow control: a port that takes less than offered leaves the
            // channel busy and stalled until it calls kick().
            const u32 accepted_words = std::min(port->dma_to_device(buf.data(), bytes), bytes) / 4u;
            if (accepted_words < words) {
                xfer_madr_[ch] = (base + step * accepted_words) & dma::MADR_MASK;
                madr_[ch] = xfer_madr_[ch];
                pending_words_[ch] = words - accepted_words;
                stalled_[ch] = 1;
                return;
            }
        } else {
            std::vector<u8> buf(bytes, 0);
            const u32 produced = std::min(port->dma_from_device(buf.data(), bytes), bytes);
            const u32 produced_words = produced / 4u;
            u32 a = base;
            for (u32 i = 0; i < produced_words; ++i) {
                std::memcpy(mem_.ram + (a & mem::RAM_MASK), &buf[i * 4u], 4);
                a += step;
            }
        }
    }
    const u32 end = (base + step * words) & dma::MADR_MASK;
    xfer_madr_[ch] = end;
    pending_words_[ch] = 0;
    // MADR ends at the end address (psx-spx for slice mode; kept for burst
    // too, TODO(verify): psx-spx says a PS1 burst leaves MADR at its start).
    madr_[ch] = end;
    if (mode == 1) {
        bcr_[ch] &= dma::bcr::SIZE_MASK;  // psx-spx: BA decremented to zero
    } else if (mode == 3) {
        if (tag_irq_[ch] && (dicr2_ & dma::dicr2::tag_irq_bit(ch))) {
            // ps2tek: the tag interrupt works independently of the mask.
            if (ch < 7)
                dicr_ |= dma::dicr::flag_bit(ch);
            else
                dicr2_ |= dma::dicr2::flag_bit(ch);
            recompute();
        }
        if (!tag_end_[ch]) {
            read_tag(ch);
            step_at(ch, step_time_[ch] + static_cast<Cycles>(std::max<u32>(pending_words_[ch], 1u)) * kCyclesPerWord);
            return;
        }
    }
    complete_channel(ch);
}

void IopDmac::on_step(void* self, u64 param, Cycles) { static_cast<IopDmac*>(self)->do_transfer(static_cast<unsigned>(param)); }

// --- register file -----------------------------------------------------------

namespace {
/// Channel index and register offset for a channel register address, or
/// false for the control registers.
bool channel_reg(u32 a, unsigned& ch, unsigned& reg) {
    if (a >= 0x1F801080u && a < 0x1F8010F0u) {
        ch = (a - 0x1F801080u) >> 4;
        reg = a & 0xCu;
        return true;
    }
    if (a >= 0x1F801500u && a < 0x1F801570u) {
        ch = 7u + ((a - 0x1F801500u) >> 4);
        reg = a & 0xCu;
        return true;
    }
    return false;
}
}  // namespace

u32 IopDmac::read(u32 addr, unsigned bytes) {
    (void)bytes;
    const u32 a = addr & ~3u;
    const unsigned sh = 8u * (addr & 3u);  // narrow reads see their lane
    unsigned ch = 0, reg = 0;
    if (channel_reg(a, ch, reg)) {
        switch (reg) {
            case 0x0: return madr_[ch] >> sh;
            case 0x4: return bcr_[ch] >> sh;
            case 0x8: return chcr_[ch] >> sh;
            default: return tadr_[ch] >> sh;
        }
    }
    switch (a) {
        case dma::DPCR: return dpcr_;
        case dma::DICR: return dicr_ | (dicr_master() ? dma::dicr::MASTER_FLAG : 0u);
        case dma::DPCR2: return dpcr2_;
        case dma::DICR2: return dicr2_;
        case dma::DMACEN: return dmacen_;
        case dma::DMACINTEN: return dmacinten_;
        default: return 0;
    }
}

void IopDmac::write_channel_reg(unsigned ch, unsigned reg, u32 value) {
    switch (reg) {
        case 0x0: madr_[ch] = value & dma::MADR_MASK; break;
        case 0x4: bcr_[ch] = value; break;
        case 0x8: {
            const bool was_busy = (chcr_[ch] & dma::chcr::START) != 0;
            chcr_[ch] = value;
            LOG(iop_dma, "iop dmac ch%u CHCR <- %08x (MADR %08x BCR %08x)", ch, value, madr_[ch], bcr_[ch]);
            if (!was_busy && (value & dma::chcr::START)) start_channel(ch);
            if (was_busy && !(value & dma::chcr::START)) stop_channel(ch);
            break;
        }
        default: tadr_[ch] = value & dma::TADR_MASK; break;
    }
}

void IopDmac::write(u32 addr, unsigned bytes, u32 value) {
    const u32 a = addr & ~3u;
    unsigned ch = 0, reg = 0;
    if (channel_reg(a, ch, reg)) {
        if (bytes < 4) {
            // Narrow write: merge into the 32-bit register (libsd/libspu2
            // write BCR as two halfwords, size at +4 and count at +6).
            const u32 sh = 8u * (addr & 3u);
            const u32 m = ((1u << (8u * bytes)) - 1u) << sh;
            const u32 cur = reg == 0x0 ? madr_[ch] : reg == 0x4 ? bcr_[ch] : reg == 0x8 ? chcr_[ch] : tadr_[ch];
            value = (cur & ~m) | ((value << sh) & m);
        }
        write_channel_reg(ch, reg, value);
        return;
    }
    switch (a) {
        case dma::DPCR:
            dpcr_ = value;
            retry_waiting();
            break;
        case dma::DICR: write_dicr(value); break;
        case dma::DPCR2:
            dpcr2_ = value;
            retry_waiting();
            break;
        case dma::DICR2: write_dicr2(value); break;
        case dma::DMACEN:
            dmacen_ = value;
            retry_waiting();
            break;
        case dma::DMACINTEN: dmacinten_ = value; break;
        default: break;
    }
}

void IopDmac::serialize(Stream& s) {
    if (s.section_begin("IDMA", 3)) {
        s.array(madr_);
        s.array(bcr_);
        s.array(chcr_);
        s.array(tadr_);
        s.array(pending_words_);
        for (const u32 w : pending_words_)
            if (s.loading() && w > kMaxTransferBytes / 4u) s.fail("IDMA: pending transfer larger than IOP RAM");
        s.array(stalled_);
        s.value(dpcr_);
        s.value(dpcr2_);
        s.value(dicr_);
        s.value(dicr2_);
        s.value(dmacen_);
        s.value(dmacinten_);
        u8 ml = master_level_ ? 1 : 0;
        s.value(ml);
        master_level_ = ml != 0;
        for (auto& ev : step_) {
            s.value(ev.slot);
            s.value(ev.gen);
        }
        // v3 (M8).
        s.array(xfer_madr_);
        s.array(blocks_left_);
        s.array(wait_enable_);
        s.array(tag_end_);
        s.array(tag_irq_);
        s.array(step_time_);
        s.section_end();
    }
}

}  // namespace ps2::iop
