#include "iop/spu2/spu2.h"

#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"

namespace ps2::iop {

// M6 step 0: the M3/M5 register-honest stub moved here unchanged; run_to()
// only advances the sample counter (silence). Lane S adds voices, AutoDMA,
// reverb and output.

unsigned Spu2::core_of(u32 addr) { return (addr - mem::SPU2_BASE) >= spu2::CORE_STRIDE ? 1u : 0u; }
u32 Spu2::core_offset(u32 addr) { return (addr - mem::SPU2_BASE) % spu2::CORE_STRIDE; }

u32 Spu2::Port::dma_to_device(const u8* src, u32 bytes) { return owner_.dma_write(core_, src, bytes); }
u32 Spu2::Port::dma_from_device(u8* dst, u32 bytes) { return owner_.dma_read(core_, dst, bytes); }

Spu2::Spu2(IopIntc& intc, const Cycles* clock)
    : intc_(intc), clock_(clock), ram_(new u8[kRamBytes]()), ports_{Port(*this, 0), Port(*this, 1)} {}
Spu2::~Spu2() { delete[] ram_; }

void Spu2::bind(Scheduler& sched) { sched_ = &sched; }

void Spu2::reset() {
    std::memset(regs_, 0, sizeof regs_);
    std::memset(ram_, 0, kRamBytes);
    tsa_[0] = tsa_[1] = 0;
    last_ = 0;
    samples_ = 0;
    keyons_ = 0;
}

IopDmaPort& Spu2::port(unsigned core) { return ports_[core & 1u]; }

void Spu2::run_to(Cycles t) {
    if (t <= last_) return;
    const u64 n = static_cast<u64>((t - last_) / kCyclesPerSample);
    samples_ += n;
    last_ += static_cast<Cycles>(n) * kCyclesPerSample;
}

void Spu2::check_irq(unsigned core, u32 byte_addr, u32 len) {
    const u32 idx_attr = (spu2::core::reg(core, spu2::core::ATTR) - mem::SPU2_BASE) >> 1;
    if (!(regs_[idx_attr] & kAttrIrqEnable)) return;
    const u32 idx_hi = (spu2::core::reg(core, spu2::core::IRQA_HI) - mem::SPU2_BASE) >> 1;
    const u32 idx_lo = (spu2::core::reg(core, spu2::core::IRQA_LO) - mem::SPU2_BASE) >> 1;
    const u32 irqa = ((static_cast<u32>(regs_[idx_hi]) << 16) | regs_[idx_lo]) & (kRamBytes - 1u);
    if (irqa >= byte_addr && irqa < byte_addr + len) intc_.raise(intc::SPU);
}

u32 Spu2::dma_write(unsigned core, const u8* src, u32 bytes) {
    const u32 a = tsa_[core] & (kRamBytes - 1u);
    for (u32 i = 0; i < bytes; ++i) ram_[(a + i) & (kRamBytes - 1u)] = src[i];
    check_irq(core, a, bytes);
    tsa_[core] += bytes;
    return bytes;
}

u32 Spu2::dma_read(unsigned core, u8* dst, u32 bytes) {
    const u32 a = tsa_[core] & (kRamBytes - 1u);
    for (u32 i = 0; i < bytes; ++i) dst[i] = ram_[(a + i) & (kRamBytes - 1u)];
    tsa_[core] += bytes;
    return bytes;
}

u32 Spu2::read(u32 addr, unsigned) {
    run_to(*clock_);
    const unsigned c = core_of(addr);
    switch (core_offset(addr)) {
        case spu2::core::TSA_HI: return (tsa_[c] >> 16) & 0xFFFFu;
        case spu2::core::TSA_LO: return tsa_[c] & 0xFFFFu;
        case spu2::core::DATA: {
            const u32 a = tsa_[c] & (kRamBytes - 1u);
            u16 v;
            std::memcpy(&v, ram_ + a, 2);
            tsa_[c] += 2u;
            return v;
        }
        case spu2::core::STATX: {
            // Transfers complete at once, so the status always reads idle:
            // bit 10 (ps2sdk libsd-common.h SD_IO_IN_PROCESS) clear, bit 7
            // set. Bit 7 is undocumented; Fantavision's libspu transfer-end
            // handler (_spu_FiDMA) waits up to 16M polls for it to become 1
            // after a DMA, so 1 = "ready" (TODO(verify)).
            const u32 idx = ((addr - mem::SPU2_BASE) >> 1) & 0x3FFu;
            return static_cast<u32>((regs_[idx] & ~0x480u) | 0x80u);
        }
        default: break;
    }
    const u32 idx = ((addr - mem::SPU2_BASE) >> 1) & 0x3FFu;
    return regs_[idx];
}

void Spu2::write(u32 addr, unsigned, u32 value) {
    run_to(*clock_);
    const unsigned c = core_of(addr);
    switch (core_offset(addr)) {
        case spu2::core::TSA_HI: tsa_[c] = (tsa_[c] & 0x0000FFFFu) | ((value & 0xFFFFu) << 16); return;
        case spu2::core::TSA_LO: tsa_[c] = (tsa_[c] & 0xFFFF0000u) | (value & 0xFFFFu); return;
        case spu2::core::DATA: {
            const u32 a = tsa_[c] & (kRamBytes - 1u);
            const u16 v16 = static_cast<u16>(value);
            std::memcpy(ram_ + a, &v16, 2);
            check_irq(c, a, 2);
            tsa_[c] += 2u;
            return;
        }
        case spu2::core::ADMAS:
            LOG(spu2, "core %u ADMAS <- %04x", c, value & 0xFFFFu);
            STUB("iop.spu2", "ADMA streaming not modelled");
            break;
        default: break;
    }
    const u32 idx = ((addr - mem::SPU2_BASE) >> 1) & 0x3FFu;
    regs_[idx] = static_cast<u16>(value);
}

void Spu2::serialize(Stream& s) {
    if (s.section_begin("SPU2", 2)) {
        s.array(regs_);
        s.bytes(ram_, kRamBytes);
        s.array(tsa_);
        s.value(last_);
        s.value(samples_);
        s.value(keyons_);
        s.section_end();
    }
}

}  // namespace ps2::iop
