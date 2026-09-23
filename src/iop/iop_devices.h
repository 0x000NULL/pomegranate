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
    static void on_event(void* self, u64 param, Cycles now);
    Scheduler* sched_;
    IopIntc& intc_;
    const Cycles* clock_;
    u32 count_[6]{}, mode_[6]{}, target_[6]{};
    Cycles base_[6]{};
    EventId ev_[6]{};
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
    IopIntc& intc_;
    u32 send3_[16]{}, send1_[4]{}, send2_[4]{};
    u32 ctrl_ = 0, recv1_ = 0, recv2_ = 0, recv3_ = 0, istat_ = 0;
    u8 fifo_out_[256]{};
    u32 out_len_ = 0, out_pos_ = 0, in_count_ = 0;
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
    IopIntc& intc_;
    u16 regs_[0x400]{};  ///< 0x800 bytes of 16-bit registers
    u8* ram_ = nullptr;  ///< kRamBytes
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
