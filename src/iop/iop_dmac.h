// IOP DMAC (ps2tek "IOP DMA"): channels 0-6 at 0x1F801080 + ch*0x10, 7-13 at
// 0x1F801500 + (ch-7)*0x10 (MADR, BCR, CHCR, TADR), DPCR 0x1F8010F0, DICR
// 0x1F8010F4, DPCR2 0x1F801570, DICR2 0x1F801574, DMACEN 0x1F801578,
// DMACINTEN 0x1F80157C (constants: iop_regs.h namespace dma).
//
// Transfers: a channel runs when CHCR.start is written with its DPCR/DPCR2
// enable bit and DMACEN set (a start while disabled waits, START set, and
// begins when the enable is written). On completion it clears CHCR.start,
// sets the channel's DICR/DICR2 flag and, when the flag is enabled and the
// master enable is on, raises INTC line DMA (3).
//
// M8 (lane T), progress model (sources: ps2tek "IOP DMA"; nocash psx-spx
// "DMA Channels" for the PS1-lineage register behaviour):
//   * Rate: kCyclesPerWord = 8 EE cycles (one word per IOP cycle,
//     TODO(verify): no allowed source gives the IOP DMA rate).
//   * Burst (mode 0, "transfer data all at once"): one step of words * 8
//     cycles; BCR unchanged (psx-spx); MADR ends at the end address as
//     before M8 (TODO(verify): psx-spx says the PS1 leaves MADR at the start
//     address in this mode, unless chopping).
//   * Slice (mode 1, "transfer in units of BCR blocks"): one step per block
//     of BCR.size words (size * 8 cycles); after each block MADR advances by
//     the block and BCR.count decrements (psx-spx: "SyncMode=1 decrements BA
//     to zero", MADR "will contain the start address of the currently
//     transferred block; at transfer end, it'll hold the end-address"). A
//     block that is not the last raises the channel's flag when DICR bit ch
//     (ch 0-6, "interrupts can occur for every slice") and its mask are set.
//   * Chain (mode 3, ps2tek "Chain Mode Tag Format"): a tag (ADDR, IRQ, END;
//     SIZE; with CHCR.8 two more words sent first) is read from TADR (TADR
//     += 8, or 16 with CHCR.8) at the start of each tag step; the step lasts
//     SIZE * 8 cycles; an IRQ tag raises the channel's flag when DICR2 bit
//     ch is set ("works independently of the channel's interrupt mask");
//     END completes the transfer. Linked-list mode 2 is a counted STUB moving
//     one BCR block.
//   * Device ports see one data call per transfer (burst, slice) or per tag
//     (chain), made at the end of the transfer's last step - the port
//     protocols (SIO2 descriptor blocks, SPU2 AutoDMA) are whole-transfer -
//     so a slice transfer's registers progress block by block while its data
//     reaches the device when the last block's time is up (TODO(verify):
//     per-block device delivery once the ports take partial transfers).
//     A channel with no port runs the same steps with its data discarded
//     (counted STUB).
//
// Flow control (M6, SPU2 AutoDMA): a port may accept fewer bytes than it is
// offered (dma_to_device's return value). The channel then stays busy with
// MADR/the remaining word count advanced past what was taken and waits,
// without a scheduled step, until the device calls kick(ch) when it can take
// more. Writing CHCR with START clear while a transfer is in flight stops it
// (no completion flag/IRQ; TODO(verify): what a real stop does to DICR).
// Channel registers accept 8/16-bit accesses merged into the 32-bit value
// (libspu2/libsd write BCR's block size and count as two halfwords at +4/+6).
//
// SIF channels 9/10 have no port: the HLE sifman moves SIF data through
// sif::Sif directly (DECISIONS.md "M3 interface amendments"); only their
// registers exist here.
#pragma once
#include "common/scheduler.h"
#include "common/types.h"
#include "iop/iop_device.h"

namespace ps2 {
class Stream;
struct IopMemory;
}  // namespace ps2

namespace ps2::iop {

class IopIntc;

/// A device end of a DMA channel. Sizes are in bytes, multiples of 4.
class IopDmaPort {
public:
    virtual ~IopDmaPort() = default;
    /// Memory -> device (CHCR direction "from RAM"). Returns bytes accepted.
    virtual u32 dma_to_device(const u8* src, u32 bytes) = 0;
    /// Device -> memory. Returns bytes produced (the rest is left untouched).
    virtual u32 dma_from_device(u8* dst, u32 bytes) = 0;
    /// Called once when the channel finishes a transfer.
    virtual void dma_done() {}
};

class IopDmac final : public IopDevice {
public:
    static constexpr unsigned kChannels = 14;

    IopDmac(Scheduler& sched, IopIntc& intc, IopMemory& mem);

    void bind(Scheduler& sched);
    void reset();
    /// Construction-time: attach a device to channel `ch` (not saved).
    void attach_port(unsigned ch, IopDmaPort* port);

    /// A stalled channel (its port took less than offered) retries: the next
    /// step is scheduled at once (after the remaining-words duration, capped
    /// at one flow-control block). No-op when the channel is idle or already
    /// has a step pending.
    void kick(unsigned ch);
    /// Remaining words of the in-flight transfer (0 when idle).
    u32 pending_words(unsigned ch) const { return ch < kChannels ? pending_words_[ch] : 0; }

    u32 madr(unsigned ch) const;
    u32 bcr(unsigned ch) const;
    u32 chcr(unsigned ch) const;
    bool busy(unsigned ch) const;

    u32 read(u32 addr, unsigned bytes) override;
    void write(u32 addr, unsigned bytes, u32 value) override;
    const char* name() const override { return "iop.dmac"; }

    void serialize(Stream& s);  ///< "IDMA" v3 (v2 + the M8 progress state)

private:
    static void on_step(void* self, u64 param, Cycles now);
    void start_channel(unsigned ch);
    void schedule_step(unsigned ch);
    void stop_channel(unsigned ch);
    void write_channel_reg(unsigned ch, unsigned reg, u32 value);
    void do_transfer(unsigned ch);
    void complete_channel(unsigned ch);
    bool channel_enabled(unsigned ch) const;
    u32 dicr_master() const;
    void recompute();
    void write_dicr(u32 v);
    void write_dicr2(u32 v);

    Scheduler* sched_;
    IopIntc& intc_;
    IopMemory& mem_;
    IopDmaPort* ports_[kChannels]{};
    u32 madr_[kChannels]{};
    u32 bcr_[kChannels]{};
    u32 chcr_[kChannels]{};
    u32 tadr_[kChannels]{};
    /// Word count frozen at start_channel() time, so a later register write
    /// (which shouldn't happen while CHCR.START is set, but is not itself
    /// bounds-checked against the guest) can't corrupt an in-flight transfer.
    u32 pending_words_[kChannels]{};
    /// 1 while a started channel waits for its port (kick()) with no step
    /// scheduled.
    u8 stalled_[kChannels]{};
    u32 dpcr_ = 0, dpcr2_ = 0, dicr_ = 0, dicr2_ = 0, dmacen_ = 0, dmacinten_ = 0;
    bool master_level_ = false;
    EventId step_[kChannels]{};
    // M8 progress model (iop_dmac.h top comment).
    /// RAM address of the data call still to be made (pending_words_ words).
    u32 xfer_madr_[kChannels]{};
    /// Slice mode: blocks still to step through (the data call is made at
    /// the last one); chain mode: 1 while a tag's step is running.
    u32 blocks_left_[kChannels]{};
    /// 1 = START written while the channel was disabled: begins on enable.
    u8 wait_enable_[kChannels]{};
    /// Chain mode: the current tag had END / IRQ set.
    u8 tag_end_[kChannels]{};
    u8 tag_irq_[kChannels]{};
    void begin_transfer(unsigned ch);
    void read_tag(unsigned ch);
    void latch_flag(unsigned ch);
    void retry_waiting();
    /// Schedules channel `ch`'s next step at `at` (remembered in step_time_).
    void step_at(unsigned ch, Cycles at);
    Cycles step_time_[kChannels]{};  ///< due time of the scheduled step
};

}  // namespace ps2::iop
