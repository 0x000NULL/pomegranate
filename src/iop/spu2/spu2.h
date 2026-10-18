// SPU2 (M6, lane S): two cores x 24 voices, 2 MB SPU RAM, 0x1F900000-
// 0x1F9007FF (iop_regs.h namespace spu2), DMA ch 4 (core 0) / ch 7 (core 1),
// INTC line SPU (9). Sources: ps2tek "SPU2" (register map, AutoDMA/MEMIN),
// ps2sdk iop/sound/libsd (freesd), libspu2 and spu2_mmio_hwport.h (register
// usage, address units, voice-mask halves, effect register names),
// libsd-common.h (ADSR and ATTR fields), tools/adpenc (ADPCM block layout and
// the five prediction filters). Everything no allowed source states is
// marked as unverified at its site (voice.cpp, reverb.cpp, spu2.cpp).
//
// Time: the SPU2 runs on a 48 kHz sample clock = 6144 EE cycles per sample
// (EE 294.912 MHz / 48000; TODO(verify) the real crystal ratio). It advances
// lazily: run_to(t) produces every sample up to EE-clock time t. Every
// register access first catches up to the IOP's current time (*clock), the
// Machine calls run_to at every slice, and a scheduler event
// (EventKind::Spu2Sample) lands on every AutoDMA buffer-half boundary so the
// next block is requested on time even with no other activity. Output
// samples go to the AudioSink (if any); the sink never feeds back.
//
// Per sample: each core steps its 24 voices (pitch counter, ADPCM decode of
// a new 16-byte block whenever the counter crosses one, with the IRQA check
// on that block, loop flags/ENDX, ADSR envelope, volume sweeps, noise,
// PMON), mixes them per VMIXL/R/VMIXEL/R, adds the sound-data input (MEMIN,
// fed by AutoDMA) and the external input (core 1: core 0's output), runs the
// reverb on the effect bus, applies MMIX and the master volume; core 1's
// output is the stereo output.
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
    static constexpr u32 kRamHalfwords = kRamBytes / 2u;
    static constexpr Cycles kCyclesPerSample = kSpu2SamplePeriod;
    static constexpr unsigned kVoices = 24;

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
    void serialize(Stream& s);  ///< "SPU2" v4 (v3 + the capture pair hold)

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
    /// AutoDMA blocks (1024 bytes) taken into MEMIN, per core.
    u64 adma_blocks(unsigned core) const { return core_[core & 1u].adma.blocks; }
    /// IRQA hits that raised the SPU interrupt (both cores).
    u64 irqs() const { return irqs_; }

private:
    /// A core's DMA port: bytes stream into SPU RAM at that core's transfer
    /// address (TSA), auto-incrementing, same as a DATA-register access - or,
    /// while the core's AutoDMA bit is set in ADMAS, into MEMIN one 1024-byte
    /// block per free buffer half (fewer bytes than offered = the DMAC waits).
    class Port final : public IopDmaPort {
    public:
        Port(Spu2& owner, unsigned core) : owner_(owner), core_(core) {}
        u32 dma_to_device(const u8* src, u32 bytes) override;
        u32 dma_from_device(u8* dst, u32 bytes) override;

    private:
        Spu2& owner_;
        unsigned core_;
    };

    enum class Phase : u8 { Off, Attack, Decay, Sustain, Release };

    /// Envelope unit state shared by ADSR and volume sweeps.
    struct Env {
        s32 level = 0;   ///< 0..0x7FFF
        u32 counter = 0; ///< samples since the last step
    };

    struct Voice {
        u32 cur = 0;          ///< halfword address of the block being played
        u32 lsa = 0;          ///< loop start (halfword address)
        u32 counter = 0;      ///< 12-bit fraction; bits 12+ = sample index in the block (0..27)
        s32 hist1 = 0, hist2 = 0;  ///< ADPCM decoder history
        s16 buf[28]{};        ///< decoded samples of the current block
        s16 tail = 0;         ///< last sample of the previous block (interpolation)
        u8 flags = 0;         ///< loop flags of the current block (header byte 1)
        Phase phase = Phase::Off;
        u8 lsa_written = 0;   ///< software wrote LSAX since KON: loop-start flags don't override it
        u8 running = 0;       ///< keyed on at least once: the address keeps advancing
        Env adsr;
        Env vol[2];           ///< volume sweep units (L, R)
        s32 out = 0;          ///< last post-envelope sample (PMON source for voice + 1)
    };

    struct Adma {
        u8 active = 0;   ///< ADMAS bit for this core set
        u8 fill = 0;     ///< buffer halves holding data not yet played (0..2)
        u8 rd = 0;       ///< half being played
        u8 wr = 0;       ///< next half to fill
        u16 pos = 0;     ///< sample within the half being played
        u64 blocks = 0;  ///< statistics
        u64 underruns = 0;
    };

    struct Reverb {
        u32 cur = 0;          ///< work-area pointer (halfword address)
        u8 phase = 0;         ///< the effect unit runs on every other sample
        s16 out_l = 0, out_r = 0;  ///< held effect output
        s16 in_l = 0, in_r = 0;    ///< first input sample of the current pair
    };

    struct Core {
        Voice v[kVoices];
        Env mvol[2];
        u32 endx = 0;
        u32 irq_flag = 0;     ///< IRQA hit latched until ATTR bit 6 is cleared
        u32 noise = 1;        ///< noise shift register
        s32 noise_timer = 0;
        Reverb rev;
        Adma adma;
        s16 cap_hold[2]{};    ///< output capture: the even sample (L, R) waiting for its pair
    };

    static unsigned core_of(u32 addr);
    static u32 core_offset(u32 addr);
    u16& reg(u32 addr) { return regs_[((addr - 0x1F900000u) >> 1) & 0x3FFu]; }
    u16 reg(u32 addr) const { return regs_[((addr - 0x1F900000u) >> 1) & 0x3FFu]; }
    u16 creg(unsigned c, u32 off) const;
    u32 addr_pair(unsigned c, u32 off) const;  ///< HI:LO halfword address pair at core offset
    u32 mask24(unsigned c, u32 off) const;     ///< 24-bit voice mask at core offset
    u16 vreg(unsigned c, unsigned v, u32 off) const;
    u16 volreg(unsigned c, u32 off) const;

    u16 ram16(u32 hw) const;
    void wram16(u32 hw, u16 v);

    u32 dma_write(unsigned core, const u8* src, u32 bytes);
    u32 dma_read(unsigned core, u8* dst, u32 bytes);
    u32 adma_write(unsigned core, const u8* src, u32 bytes);
    void write_admas(unsigned core, u16 value);
    /// IRQA hit test for a SPU RAM access of `len` halfwords at halfword
    /// address `hw`: every core whose IRQA falls inside and whose ATTR bit 6
    /// (ps2sdk SD_ENABLE_IRQ) is set latches its flag (IRQINFO bit 2+core)
    /// and raises INTC line SPU (9). TODO(verify): any access matches either
    /// core's IRQA, not only the owning core's.
    void check_irq(u32 hw, u32 len);

    // voice.cpp
    void key_on(unsigned c, u32 bits);
    void key_off(unsigned c, u32 bits);
    void load_block(unsigned c, unsigned v);
    void finish_block(unsigned c, unsigned v);
    s32 voice_tick(unsigned c, unsigned v, s32 prev_out, s32 noise);
    void noise_tick(Core& k, unsigned c);
    s32 volume(unsigned c, unsigned v, unsigned lr);
    s32 master_volume(unsigned c, unsigned lr);
    void adsr_tick(unsigned c, unsigned v);

    // reverb.cpp
    void reverb_tick(unsigned c, s32 in_l, s32 in_r);

    // spu2.cpp
    void sample_tick();
    void flush_output();
    void schedule_event();
    static void on_event(void* self, u64 param, Cycles now);

    IopIntc& intc_;
    const Cycles* clock_;
    Scheduler* sched_ = nullptr;
    AudioSink* sink_ = nullptr;
    IopDmac* dmac_ = nullptr;
    u16 regs_[0x400]{};  ///< 0x800 bytes of 16-bit registers (plain storage)
    u8* ram_ = nullptr;  ///< kRamBytes
    u32 tsa_[2]{};       ///< per-core transfer address (halfwords)
    Core core_[2];
    Port ports_[2];
    Cycles last_ = 0;  ///< EE-clock time of the last produced sample boundary
    u64 samples_ = 0;
    u64 keyons_ = 0;
    u64 irqs_ = 0;
    EventId event_{};
    Cycles event_at_ = -1;
    /// Output staging (flushed at the end of every run_to; not state).
    static constexpr u32 kOutFrames = 512;
    s16 out_[kOutFrames * 2]{};
    u32 out_n_ = 0;
};

}  // namespace ps2::iop
