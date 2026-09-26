// SIO2 (M6, lane P): the IOP's serial controller for pads and memory cards,
// 0x1F808200-0x1F8082FF (iop_regs.h namespace sio2), DMA ch 11 (in) / 12
// (out), INTC line SIO2 (17).
//
// Transfer model: the driver (sio2man, LLE from the game disc) queues up to
// 16 command descriptors in SEND3 (port, TX/RX byte counts, DMA flags; a
// zero word ends the queue), pushes the command bytes through FIFO_IN or
// ch11, then writes CTRL.START. The controller walks the queue: for each
// descriptor it takes TX bytes of input, hands them to the peripheral on
// that port (ports 0/1 = controller ports, 2/3 = memory card slots, ps2sdk
// sio2man's convention), and appends RX bytes of reply to the output FIFO,
// which FIFO_OUT drains, or - for RX_DMA descriptors - to the ch12 buffer.
// RECV1 reports per queued command whether anything answered
// (iop_regs.h sio2::recv1).
//
// DMA: ps2sdk sio2man starts ch11/ch12 (slice mode, one block per queued
// command: mcman uses 0x90-byte blocks) before CTRL.START, and the IOP DMAC
// moves the data later. A transfer whose descriptors need ch11 input waits
// for it; one with RX_DMA descriptors completes when ch12 has drained the
// replies, block k holding the k-th RX_DMA descriptor's reply. Our IOP DMAC
// is not paced by device requests, so ch12 can run before CTRL.START when
// the driver thread is delayed between sceStartDMA and START; the SIO2 then
// runs the queue for that ch12 request (its input is already there) and
// completes the transfer at START. TODO(verify): hardware holds ch12 until
// the queue produces data; the bytes delivered are the same.
// TODO(verify): the per-block layout is inferred from ps2sdk mcman's reply
// offsets (p[0x94 + k * 0x90]); ps2tek does not describe SIO2 DMA.
//
// Presence (M8): RECV1 is rebuilt for every queue from what answered - 0x1100
// when every queued command was answered, plus 0xC000 and the per-slot bit
// 0x10000 << i for each command nobody answered. mcman drives one port per
// queue and tests only `(RECV1 & 0xF000) == 0x1000` after it (as ps2sdk's
// mcsio2.c does,
// after every card transfer); secrman's CardAuth.c additionally wants bits
// 13..15 clear. A MemCard with an image answers every 81-prefixed PS2
// command, so its port reads 0x1100; an empty slot never answers.
//
// Peripherals are pure byte-exchange state machines (Sio2Peripheral); they
// never see time. The queue runs at once (TODO(verify): real SIO2 timing,
// baud from SEND1/2); completion sets ISTAT.TR_COMP and raises INTC 17 when
// CTRL.TR_COMP_INTR_EN is set.
#pragma once
#include <span>

#include "common/types.h"
#include "iop/ds2pad.h"
#include "iop/iop_device.h"
#include "iop/iop_dmac.h"
#include "iop/memcard.h"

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
    void serialize(Stream& s);  ///< "SIO2" v3 (+ the pads' and cards' own sections)

    /// Controller ports 0/1 and memory card slots 0/1.
    Ds2Pad& pad(unsigned n) { return pads_[n & 1u]; }
    MemCard& card(unsigned n) { return cards_[n & 1u]; }
    const MemCard& card(unsigned n) const { return cards_[n & 1u]; }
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

    /// Transfer phase: idle, started but waiting for ch11 input, queue run
    /// but waiting for ch12 to drain the DMA replies, replies already
    /// drained by an early ch12 and waiting for CTRL.START.
    enum : u8 { kIdle = 0, kWaitInput = 1, kWaitOutDma = 2, kPreRun = 3 };
    static constexpr u32 kBufBytes = 2048;
    static constexpr unsigned kSlots = 16;

    unsigned queue_len() const;
    bool input_ready() const;
    void try_run();
    void run_queue();
    void complete_transfer();
    void reset_fifos();
    u32 dma_in(const u8* src, u32 bytes);
    u32 dma_out(u8* dst, u32 bytes);

    IopIntc& intc_;
    u32 send3_[kSlots]{}, send1_[4]{}, send2_[4]{};
    u32 ctrl_ = 0, recv1_ = 0, recv2_ = 0, recv3_ = 0, istat_ = 0;
    u8 phase_ = kIdle;
    /// Command bytes written to FIFO_IN (descriptors without TX_DMA).
    u8 in_fifo_[kBufBytes]{};
    u32 in_fifo_len_ = 0;
    /// Command bytes delivered by ch11 (descriptors with TX_DMA), raw.
    u8 in_dma_[kBufBytes]{};
    u32 in_dma_len_ = 0;
    u8 in_dma_seen_ = 0;
    /// Replies of descriptors without RX_DMA, drained through FIFO_OUT.
    u8 out_fifo_[kBufBytes]{};
    u32 out_fifo_len_ = 0, out_fifo_pos_ = 0;
    /// Replies of descriptors with RX_DMA, back to back, with each
    /// descriptor's length (0 for FIFO descriptors); ch12 lays them out
    /// one per block.
    u8 out_dma_[kBufBytes]{};
    u32 out_dma_len_[kSlots]{};
    u64 pad_cmds_ = 0, card_cmds_ = 0;
    Ds2Pad pads_[2];
    MemCard cards_[2];
    InPort in_port_{*this};
    OutPort out_port_{*this};
};

}  // namespace ps2::iop
