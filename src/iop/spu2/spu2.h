// SPU2 (M6, lane S): two cores x 24 voices, 2 MB SPU RAM, 0x1F900000-
// 0x1F9007FF (iop_regs.h namespace spu2), DMA ch 4 (core 0) / ch 7 (core 1),
// INTC line SPU (9). Sources: ps2tek "SPU2", ps2sdk iop/sound/libsd and
// libspu2 (register usage), spu2regs.h / libsd-common.h (field names).
//
// Time: the SPU2 runs on a 48 kHz sample clock = 6144 EE cycles per sample
// (EE 294.912 MHz / 48000; TODO(verify) the real crystal ratio). It advances
// lazily: run_to(t) produces every sample up to EE-clock time t. Every
// register access first catches up to the IOP's current time (*clock), and
// a scheduler event (EventKind::Spu2Sample) keeps it moving between accesses
// so AutoDMA requests, voice-address IRQs and output happen on time even
// when the IOP is parked. Output samples go to the AudioSink (if any); the
// sink never feeds back.
//
// Everything is integer math (determinism rule: no host floats).
#pragma once
#include "common/audio.h"
#include "common/scheduler.h"
#include "common/types.h"
#include "iop/iop_device.h"
#include "iop/iop_dmac.h"

namespace ps2 {
class Stream;
}

namespace ps2::iop {

class IopIntc;

class Spu2 final : public IopDevice {
public:
    static constexpr u32 kRamBytes = 2u * 1024u * 1024u;
    static constexpr Cycles kCyclesPerSample = kSpu2SamplePeriod;

    /// `clock` is the IOP core's clock in EE cycles (IopCore::clock()).
    Spu2(IopIntc& intc, const Cycles* clock);
    ~Spu2() override;
    Spu2(const Spu2&) = delete;
    Spu2& operator=(const Spu2&) = delete;

    void bind(Scheduler& sched);
    void reset();
    IopDmaPort& port(unsigned core);  ///< core 0 = DMA ch 4, core 1 = ch 7
    u32 read(u32 addr, unsigned bytes) override;
    void write(u32 addr, unsigned bytes, u32 value) override;
    const char* name() const override { return "iop.spu2"; }
    void serialize(Stream& s);  ///< "SPU2" v2

    /// Produce every sample up to EE-clock time `t`.
    void run_to(Cycles t);
    /// Construction/frontend wiring, not saved. Null = discard samples.
    void set_sink(AudioSink* sink) { sink_ = sink; }
    /// The IOP DMAC, to request/continue AutoDMA transfers (not saved).
    void set_dmac(IopDmac* dmac) { dmac_ = dmac; }

    // Statistics (summary; serialized).
    u64 samples() const { return samples_; }
    u64 keyons() const { return keyons_; }
    const u8* ram() const { return ram_; }

private:
    /// A core's DMA port: bytes stream into SPU RAM at that core's transfer
    /// address (TSA), auto-incrementing, same as a DATA-register access.
    class Port final : public IopDmaPort {
    public:
        Port(Spu2& owner, unsigned core) : owner_(owner), core_(core) {}
        u32 dma_to_device(const u8* src, u32 bytes) override;
        u32 dma_from_device(u8* dst, u32 bytes) override;

    private:
        Spu2& owner_;
        unsigned core_;
    };

    static unsigned core_of(u32 addr);
    static u32 core_offset(u32 addr);
    u32 dma_write(unsigned core, const u8* src, u32 bytes);
    u32 dma_read(unsigned core, u8* dst, u32 bytes);
    /// IRQA hit test: a plain address-range compare, only while CORE_ATTR
    /// bit 6 (IRQ enable, ps2sdk libsd-common.h SD_ENABLE_IRQ) is set.
    /// Raises INTC line SPU (9).
    void check_irq(unsigned core, u32 byte_addr, u32 len);
    static constexpr u16 kAttrIrqEnable = 1u << 6;

    IopIntc& intc_;
    const Cycles* clock_;
    Scheduler* sched_ = nullptr;
    AudioSink* sink_ = nullptr;
    IopDmac* dmac_ = nullptr;
    u16 regs_[0x400]{};  ///< 0x800 bytes of 16-bit registers
    u8* ram_ = nullptr;  ///< kRamBytes
    /// Per-core transfer cursor (TSA_HI:TSA_LO combined; TODO(verify): a raw
    /// SPU-RAM byte offset, not the scaled "sound address" unit real
    /// hardware may use - nothing outside this stub observes the encoding).
    u32 tsa_[2]{};
    Port ports_[2];
    Cycles last_ = 0;  ///< EE-clock time of the last produced sample boundary
    u64 samples_ = 0;
    u64 keyons_ = 0;
};

}  // namespace ps2::iop
