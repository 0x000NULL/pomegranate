// The remaining IOP devices, register-honest at M3 (PS2EMU_PROMPT.md 4.7,
// "Phase 1 = register-honest stub"). Each models exactly the protocol a
// driver's init waits for and stores/reads back everything else; every
// behaviour that is not the real device's is counted once under Cat::stub.
//
//   IopTimers  6 counters, 0x1F801100-0x1F80112F (16-bit, 0-2) and
//              0x1F801480-0x1F8014AF (32-bit, 3-5); lazy counting on the
//              sysclock / HBLANK grid like ee::EeTimers; INTC lines 4,5,6,
//              14,15,16 (iop_regs.h namespace timer).
//   Sio2       0x1F808200-0x1F80827F: SEND3[16], SEND1/2, FIFO in/out, CTRL,
//              RECV1-3, ISTAT. A transfer answers 0xFF on every byte = "no
//              device on any port" (DualShock / memory card protocol is M6);
//              DMA ch 11 (in) / 12 (out) ports; INTC line SIO2 (17).
//   Spu2       0x1F900000-0x1F9007FF: two cores' 16-bit register file, 2 MB
//              SPU RAM, status bits settle at once, DMA ch 4 / 7 ports
//              (data stored to SPU RAM), INTC line SPU (9); silence.
//   UsbOhci    0x1F801600-0x1F8016FF: HcRevision 0x10, HcCommandStatus.HCR
//              self-clears, 2 root-hub ports with nothing connected; the
//              USB line (22) is never raised.
//   IopDebugExit  0x1F80FFF0 (iop_regs.h debug::EXIT_PORT): a 32-bit store
//              stops the machine with that exit code (own IOP tests).
#pragma once
#include "common/scheduler.h"
#include "common/types.h"
#include "iop/iop_device.h"
#include "iop/iop_dmac.h"

namespace ps2 {
class Stream;
}

namespace ps2::iop {

class IopIntc;

class IopTimers final : public IopDevice {
public:
    IopTimers(Scheduler& sched, IopIntc& intc, const Cycles* clock);
    void bind(Scheduler& sched);
    void reset();
    u32 read(u32 addr, unsigned bytes) override;
    void write(u32 addr, unsigned bytes, u32 value) override;
    const char* name() const override { return "iop.timers"; }
    void serialize(Stream& s);  ///< "ITMR" v1

private:
    /// One counter. Lazy like ee::EeTimers::Timer, but simpler: the IOP has
    /// no software "counter enable" bit (ps2tek's mode-register layout has
    /// none), so every timer always counts from reset - there is no
    /// `paused` state to track.
    struct Timer {
        u32 mode = 0;
        u32 target = 0;
        u32 base = 0;         ///< count value at epoch_ticks
        s64 epoch_ticks = 0;
        s64 next_cmp_tick = 0;
        s64 next_ovf_tick = 0;
        EventId cmp_id{};
        EventId ovf_id{};
    };

    static void on_event(void* self, u64 param, Cycles now);
    void handle_event(unsigned n, u32 kind);
    u32 wrap_mask(unsigned n) const { return n < 3 ? 0xFFFFu : 0xFFFFFFFFu; }
    /// EE-cycle tick period for the sysclock/prescaler sources (everything
    /// except timer 0's pixel clock, which needs a Rational - see .cpp).
    Cycles sysclock_period(unsigned n) const;
    s64 ticks_at(unsigned n, Cycles t) const;
    Cycles tick_time(unsigned n, s64 k) const;
    u32 count_at_tick(unsigned n, s64 k) const;
    void anchor(unsigned n, s64 k, u32 count);
    void cancel_events(unsigned n);
    void reschedule(unsigned n, s64 k);
    s64 now_ticks(unsigned n) const { return ticks_at(n, *clock_); }
    u32 read_mode(unsigned n);
    void write_mode(unsigned n, u32 v);
    void write_target(unsigned n, u32 v);

    Scheduler* sched_;
    IopIntc& intc_;
    const Cycles* clock_;
    Timer t_[6];
};

class Sio2 final : public IopDevice {
public:
    explicit Sio2(IopIntc& intc);
    void reset();
    IopDmaPort& in_port();   ///< DMA ch 11 (memory -> SIO2)
    IopDmaPort& out_port();  ///< DMA ch 12 (SIO2 -> memory)
    u32 read(u32 addr, unsigned bytes) override;
    void write(u32 addr, unsigned bytes, u32 value) override;
    const char* name() const override { return "iop.sio2"; }
    void serialize(Stream& s);  ///< "SIO2" v1

private:
    /// ch11: memory -> SIO2. No real protocol at M3, just counts bytes.
    class InPort final : public IopDmaPort {
    public:
        explicit InPort(Sio2& owner) : owner_(owner) {}
        u32 dma_to_device(const u8* src, u32 bytes) override;
        u32 dma_from_device(u8* dst, u32 bytes) override;

    private:
        Sio2& owner_;
    };
    /// ch12: SIO2 -> memory. Every byte is 0xFF ("no device on any port").
    class OutPort final : public IopDmaPort {
    public:
        explicit OutPort(Sio2& owner) : owner_(owner) {}
        u32 dma_to_device(const u8* src, u32 bytes) override;
        u32 dma_from_device(u8* dst, u32 bytes) override;

    private:
        Sio2& owner_;
    };

    void complete_transfer();

    IopIntc& intc_;
    u32 send3_[16]{}, send1_[4]{}, send2_[4]{};
    u32 ctrl_ = 0, recv1_ = 0, recv2_ = 0, recv3_ = 0, istat_ = 0;
    u8 fifo_out_[256]{};
    u32 out_len_ = 0, out_pos_ = 0, in_count_ = 0;
    InPort in_port_{*this};
    OutPort out_port_{*this};
};

class Spu2 final : public IopDevice {
public:
    static constexpr u32 kRamBytes = 2u * 1024u * 1024u;
    explicit Spu2(IopIntc& intc);
    ~Spu2() override;
    Spu2(const Spu2&) = delete;
    Spu2& operator=(const Spu2&) = delete;
    void reset();
    IopDmaPort& port(unsigned core);  ///< core 0 = DMA ch 4, core 1 = ch 7
    u32 read(u32 addr, unsigned bytes) override;
    void write(u32 addr, unsigned bytes, u32 value) override;
    const char* name() const override { return "iop.spu2"; }
    void serialize(Stream& s);  ///< "SPU2" v1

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
    u16 regs_[0x400]{};  ///< 0x800 bytes of 16-bit registers
    u8* ram_ = nullptr;  ///< kRamBytes
    /// Per-core transfer cursor (TSA_HI:TSA_LO combined; TODO(verify): a raw
    /// SPU-RAM byte offset, not the scaled "sound address" unit real
    /// hardware may use - nothing outside this stub observes the encoding).
    u32 tsa_[2]{};
    Port ports_[2];
};

class UsbOhci final : public IopDevice {
public:
    UsbOhci() = default;
    void reset();
    u32 read(u32 addr, unsigned bytes) override;
    void write(u32 addr, unsigned bytes, u32 value) override;
    const char* name() const override { return "iop.usb"; }
    void serialize(Stream& s);  ///< "USBO" v1

private:
    u32 regs_[0x40]{};
};

/// Called once per exit-port store with the guest's code.
struct IopStopSink {
    void* self = nullptr;
    void (*fn)(void*, int code) = nullptr;
};

class IopDebugExit final : public IopDevice {
public:
    explicit IopDebugExit(IopStopSink sink) : sink_(sink) {}
    void reset() {
        exited_ = false;
        code_ = 0;
    }
    bool exited() const { return exited_; }
    s32 code() const { return code_; }
    u32 read(u32 addr, unsigned bytes) override;
    void write(u32 addr, unsigned bytes, u32 value) override;
    const char* name() const override { return "iop.debug_exit"; }
    void serialize(Stream& s);  ///< "IDBX" v1

private:
    IopStopSink sink_;
    bool exited_ = false;
    s32 code_ = 0;
};

}  // namespace ps2::iop
