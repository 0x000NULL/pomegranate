// SIO2 (M6, lane P): the IOP's serial controller for pads and memory cards,
// 0x1F808200-0x1F8082FF (iop_regs.h namespace sio2), DMA ch 11 (in) / 12
// (out), INTC line SIO2 (17).
//
// Transfer model: the driver (sio2man, LLE from the game disc) queues up to
// 16 command descriptors in SEND3 (port, TX/RX byte counts), pushes the
// command bytes through FIFO_IN or ch11, then writes CTRL.START. The
// controller walks the queue: for each descriptor it takes TX bytes of
// input, hands them to the peripheral on that port (ports 0/1 = controller
// ports, 2/3 = memory card slots, ps2sdk sio2man's convention), and appends
// the reply to the output FIFO, which FIFO_OUT / ch12 drain. RECV1..3 report
// presence per the last command (iop_regs.h sio2::recv1).
//
// Peripherals are pure byte-exchange state machines (Sio2Peripheral); they
// never see time. The transfer completes at once (TODO(verify): real SIO2
// timing, baud from SEND1/2), sets ISTAT.TR_COMP and raises INTC 17 when
// CTRL.TR_COMP_INTR_EN is set.
#pragma once
#include <span>

#include "common/types.h"
#include "iop/ds2pad.h"
#include "iop/iop_device.h"
#include "iop/iop_dmac.h"
#include "iop/memcard_port.h"

namespace ps2 {
class Stream;
}

namespace ps2::iop {

class IopIntc;

class Sio2 final : public IopDevice {
public:
    static constexpr unsigned kPorts = 4;

    explicit Sio2(IopIntc& intc);
    void reset();
    IopDmaPort& in_port();   ///< DMA ch 11 (memory -> SIO2)
    IopDmaPort& out_port();  ///< DMA ch 12 (SIO2 -> memory)
    u32 read(u32 addr, unsigned bytes) override;
    void write(u32 addr, unsigned bytes, u32 value) override;
    const char* name() const override { return "iop.sio2"; }
    void serialize(Stream& s);  ///< "SIO2" v2 (+ the pads' and cards' own sections)

    /// Controller ports 0/1 and memory card slots 0/1.
    Ds2Pad& pad(unsigned n) { return pads_[n & 1u]; }
    MemCardPort& card(unsigned n) { return cards_[n & 1u]; }
    /// SIO2 port 0..3 -> peripheral (0/1 pads, 2/3 cards).
    Sio2Peripheral& peripheral(unsigned port);

    /// Statistics (summary): commands sent to pads / card slots.
    u64 pad_commands() const { return pad_cmds_; }
    u64 card_commands() const { return card_cmds_; }

private:
    class InPort final : public IopDmaPort {
    public:
        explicit InPort(Sio2& owner) : owner_(owner) {}
        u32 dma_to_device(const u8* src, u32 bytes) override;
        u32 dma_from_device(u8* dst, u32 bytes) override;

    private:
        Sio2& owner_;
    };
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
    u8 fifo_in_[256]{};
    u8 fifo_out_[256]{};
    u32 in_len_ = 0;
    u32 out_len_ = 0, out_pos_ = 0, in_count_ = 0;
    u64 pad_cmds_ = 0, card_cmds_ = 0;
    Ds2Pad pads_[2];
    MemCardPort cards_[2];
    InPort in_port_{*this};
    OutPort out_port_{*this};
};

}  // namespace ps2::iop
