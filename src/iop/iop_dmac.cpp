// STEP 0 STUB (M3): registers store and read back; lane I adds the transfer
// engine, DICR/DICR2 semantics and the DMA interrupt.
#include "iop/iop_dmac.h"

#include "common/memory.h"
#include "common/savestate.h"
#include "iop/iop_intc.h"

namespace ps2::iop {

IopDmac::IopDmac(Scheduler& sched, IopIntc& intc, IopMemory& mem) : sched_(&sched), intc_(intc), mem_(mem) {}

void IopDmac::bind(Scheduler& sched) {
    sched_ = &sched;
    sched.bind(EventKind::IopDmaStep, this, &IopDmac::on_step);
}

void IopDmac::reset() {
    (void)intc_;
    (void)mem_;
    for (unsigned c = 0; c < kChannels; ++c) {
        madr_[c] = bcr_[c] = chcr_[c] = tadr_[c] = 0;
        step_[c] = EventId{};
    }
    dpcr_ = dpcr2_ = dicr_ = dicr2_ = dmacen_ = dmacinten_ = 0;
}

void IopDmac::attach_port(unsigned ch, IopDmaPort* port) {
    if (ch < kChannels) ports_[ch] = port;
}

u32 IopDmac::madr(unsigned ch) const { return ch < kChannels ? madr_[ch] : 0; }
u32 IopDmac::bcr(unsigned ch) const { return ch < kChannels ? bcr_[ch] : 0; }
u32 IopDmac::chcr(unsigned ch) const { return ch < kChannels ? chcr_[ch] : 0; }
bool IopDmac::busy(unsigned ch) const { return ch < kChannels && (chcr_[ch] & 0x01000000u) != 0; }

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
    unsigned ch = 0, reg = 0;
    if (channel_reg(a, ch, reg)) {
        switch (reg) {
            case 0x0: return madr_[ch];
            case 0x4: return bcr_[ch];
            case 0x8: return chcr_[ch];
            default: return tadr_[ch];
        }
    }
    switch (a) {
        case 0x1F8010F0u: return dpcr_;
        case 0x1F8010F4u: return dicr_;
        case 0x1F801570u: return dpcr2_;
        case 0x1F801574u: return dicr2_;
        case 0x1F801578u: return dmacen_;
        case 0x1F80157Cu: return dmacinten_;
        default: return 0;
    }
}

void IopDmac::write(u32 addr, unsigned bytes, u32 value) {
    (void)bytes;
    const u32 a = addr & ~3u;
    unsigned ch = 0, reg = 0;
    if (channel_reg(a, ch, reg)) {
        switch (reg) {
            case 0x0: madr_[ch] = value; break;
            case 0x4: bcr_[ch] = value; break;
            case 0x8: chcr_[ch] = value; break;
            default: tadr_[ch] = value; break;
        }
        return;
    }
    switch (a) {
        case 0x1F8010F0u: dpcr_ = value; break;
        case 0x1F8010F4u: dicr_ = value; break;
        case 0x1F801570u: dpcr2_ = value; break;
        case 0x1F801574u: dicr2_ = value; break;
        case 0x1F801578u: dmacen_ = value; break;
        case 0x1F80157Cu: dmacinten_ = value; break;
        default: break;
    }
}

void IopDmac::on_step(void*, u64, Cycles) {}

void IopDmac::serialize(Stream& s) {
    if (s.section_begin("IDMA", 1)) {
        s.array(madr_);
        s.array(bcr_);
        s.array(chcr_);
        s.array(tadr_);
        s.value(dpcr_);
        s.value(dpcr2_);
        s.value(dicr_);
        s.value(dicr2_);
        s.value(dmacen_);
        s.value(dmacinten_);
        s.section_end();
    }
}

}  // namespace ps2::iop
