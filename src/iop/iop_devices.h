// The remaining IOP devices, register-honest at M3 (the original spec 4.7,
// "Phase 1 = register-honest stub"). Each models exactly the protocol a
// driver's init waits for and stores/reads back everything else; every
// behaviour that is not the real device's is counted once under Cat::stub.
//
//   IopTimers  6 counters, 0x1F801100-0x1F80112F (16-bit, 0-2) and
//              0x1F801480-0x1F8014AF (32-bit, 3-5); lazy counting on the
//              sysclock / HBLANK grid like ee::EeTimers; INTC lines 4,5,6,
//              14,15,16 (iop_regs.h namespace timer).
//   Sio2, Spu2 moved to iop/sio2.h and iop/spu2/spu2.h at M6.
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
#include "iop/sio2.h"
#include "iop/spu2/spu2.h"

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
