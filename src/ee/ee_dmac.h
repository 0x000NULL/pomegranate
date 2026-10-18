// EE DMAC (ps2tek "EE DMAC"): channel register blocks at 0x10008000 (VIF0),
// 0x10009000 (VIF1), 0x1000A000 (GIF), 0x1000B000 (fromIPU), 0x1000B400
// (toIPU), 0x1000C000 (SIF0), 0x1000C400 (SIF1), 0x1000C800 (SIF2),
// 0x1000D000 (fromSPR), 0x1000D400 (toSPR); control at 0x1000E000 (D_CTRL,
// D_STAT, D_PCR, D_SQWC, D_RBSR, D_RBOR, D_STADR); D_ENABLER 0x1000F520 /
// D_ENABLEW 0x1000F590 (constants: ee_regs.h namespace dmac).
//
// M3 scope: every register stores and reads back; only ch5 (SIF0,
// IOP -> EE, dest-chain) moves data, fed by sif::Sif.
//
// M4 (lane D): a source engine for every channel with an attached DmaSink
// (VIF0 ch0, VIF1 ch1, GIF ch2), normal and source-chain modes:
//   normal: QWC quadwords from MADR (bit 31 or a 0x70000000 address =
//     scratchpad), then STR clears and CIS sets.
//   chain: tags from TADR (dmatag:: ids REFE/CNT/NEXT/REF/REFS/CALL/RET/
//     END, ASR0/ASR1 stack via CHCR.ASP); CHCR bits 31..16 = tag bits
//     31..16; with CHCR.TTE the tag's upper 64 bits go to the sink first as
//     one quadword {0, tag_hi} (the VIF decodes the low zero words as two
//     NOPs, then the tag's two VIFcodes); an IRQ tag with CHCR.TIE ends the
//     transfer after its data; REFE/END (and RET at ASP 0) end it.
//   Each DmaStep event moves at most kDmaChunkQw quadwords into the sink and
//   schedules the next step at now + accepted * kEeCyclesPerQw
//   (TODO(verify) rate), or kDmaStallPoll later if the sink accepted fewer.
//   Completion: STR clears, CIS sets (-> INT1 if CIM), CPCOND0 recomputes.
//   Stall control drains (STD) are a counted STUB; interleave mode on a
//   non-SPR channel is a counted STUB.
// M8 (lane T), the transfer-progress model. Every number and its source:
//   * Rate: one quadword per bus cycle = kEeCyclesPerQw = 2 EE cycles
//     (ps2tek "DMA Controller": "It can transfer one quadword (16 bytes) at
//     bus speed (half the rate of the EE's clock)"; bus = 147.456 MHz,
//     scheduler.h bus_cycles). A tag read costs the same (TODO(verify)).
//   * Granularity: a DmaStep moves at most kDmaChunkQw = 64 quadwords and
//     reads at most 64 tags (common/dma.h), so a polling EE sees MADR, QWC,
//     TADR and CHCR.TAG advance in steps of at most 64 quadwords / 128 EE
//     cycles, and CHCR.STR stays set until the step after the last data
//     (ps2tek: "MADR and TADR update while a transfer is ongoing ... Certain
//     games expect MADR and TADR to increment during a transfer"). The step
//     size is a model choice, not hardware (TODO(verify): the DMAC's burst
//     length / D_CTRL.RCYC arbitration with the EE is not modelled).
//   * Back-pressure: a sink that is full accepts fewer quadwords; the
//     channel keeps STR set and retries after kDmaStallPoll = 128 EE cycles
//     or at kick(). The GIF (PATH3, 16 quadwords) and VIF0/VIF1 (8/16)
//     FIFOs sit behind the sinks (gif.h, vif.h), so e.g. a GIF DMA with
//     PATH3 masked moves 16 quadwords (GIF_STAT.FQC = 16) and then stalls.
//   * Start (M8 lane X): the first step (up to 64 quadwords / 64 tags)
//     runs at the CHCR.STR write, in the EE's instruction order, and the
//     rest follows at bus pace from there. The DMAC begins a transfer as
//     soon as STR is set (ps2tek Dn_CHCR bit 8 "STR - Start/busy";
//     TODO(verify) the start latency, taken as 0), while the EE
//     runs a scheduler slice (up to 2048 cycles) ahead of the event queue;
//     with the first read deferred to the slice's end, stores the EE made
//     after the kick reached RAM first. On hardware they would not have:
//     a short transfer is over within tens of cycles, and the EE's
//     write-back data cache (not modelled) keeps such stores out of RAM
//     anyway. Final Fantasy X builds a 9-quadword GIF packet on its stack,
//     kicks channel 2 and calls a VIF1 wait loop whose locals (1234, 4660)
//     overwrite the packet; read late, the GIFtag said NLOOP 1234 and PATH3
//     lost packet sync for good (every later packet parsed as A+D writes to
//     undefined registers). Completion (STR clear, CIS) still happens at a
//     later step (except for the at-once cases: QWC 0, a bad address, and
//     a CHCR write after the data, below).
//   * CHCR write after the data (M8 lane X2): a CHCR write to a channel
//     whose transfer has moved all its data (only its completion step is
//     pending) first completes that transfer (STR clear, CIS); the write is
//     then taken as for an idle channel (STR set starts a new transfer from
//     the registers as written). The data moved at the first step is
//     instantaneous here, so only the model's completion latency is left,
//     and that step is dispatched at the end of the EE's scheduler slice,
//     up to 2048 cycles late; on hardware a short transfer is over by the
//     time the EE's next DMAC register store arrives (TODO(verify) the
//     EE/DMAC bus arbitration). A CHCR write while data is still to move
//     (a long, stalled or held transfer) is handled as before. Beyond Good
//     & Evil kicks VIF0 twice, 10 EE cycles apart with no wait between: an
//     8-transfer UNPACK chain, then QWC/TADR/CHCR again for the VU0
//     microcode MPG chain; with STR still set the MPG was never sent and
//     VU0 later ran zeroed micro memory forever (every COP2 wait ran it to
//     the 16M-pair cap, so the game crawled at about one frame per minute:
//     the regress "hang"). Before the first step moved to the STR write it
//     was the UNPACK chain that was lost (the deferred step read the
//     rewritten TADR). Sony's IPU library (We Love Katamari) waits for the
//     IPU, not STR, after a 4-quadword toIPU transfer and then restarts
//     the toIPU chain under D_ENABLER.CPND: without the completion first,
//     the restart met STR still set and kept the old normal-mode CHCR
//     (DECISIONS #77's mask) and the movie starved.
//   * Hold (M8 lane X2): while D_ENABLER.CPND (bit 16, "DMAC disabled",
//     ps2tek D_ENABLER/D_ENABLEW) is set no channel step runs: an STR
//     write starts nothing yet and a running transfer moves nothing and
//     does not complete. The channel waits like a stalled one
//     (kDmaStallPoll) and a D_ENABLEW write that clears CPND kicks it at
//     once. Sony's IPU library restarts toIPU under CPND; with the first
//     step at the STR write the chain would run while the DMAC is
//     disabled. SIF0 (ch5) is not held (TODO(verify)).
//   * A channel with no device behind it (SIF2, SIF1 started by the guest,
//     VIF1 with DIR = 0 and no source attached) runs at the same pace with
//     its data discarded (counted STUB) instead of completing at once.
//   * MFIFO (ps2tek "DMAC MFIFO"): with D_CTRL.MFD = VIF1/GIF, fromSPR's
//     RAM writes wrap in the ring D_RBOR | (addr & D_RBSR) (MADR follows);
//     the drain channel in chain mode reads its tags and in-ring data from
//     the ring (TADR, and MADR for non-REF tags with QWC != 0, wrapped the
//     same way), never past fromSPR's MADR. A tag read with TADR ==
//     fromSPR's MADR finds the ring empty: D_STAT.MEIS is set (once per
//     empty spell) and the drain stalls, STR set, until fromSPR writes more
//     (it kicks the drain). A REF/REFE/REFS tag that leaves the ring empty
//     raises MEIS but its data (outside the ring) still goes. MEIS/SIS do
//     not drive INT1 here: the HLE kernel's INT1 dispatcher takes channel
//     lines only (TODO(verify) the BIOS's MEIS handling); a full ring is not
//     detected (fromSPR overwrites, as software is expected to prevent).
// M5 (lane D):
//   kick(ch): a channel whose last step stalled (the sink accepted fewer
//     quadwords than offered) has its pending DmaStep moved to now + 1.
//   Scratchpad channels 8 (fromSPR, SPR -> RAM) and 9 (toSPR, RAM -> SPR)
//     need no sink: the SPR side is SADR (masked to 0x3FF0 on write,
//     advancing 16 per quadword and wrapping inside the 16 KB SPR), the
//     memory side is MADR (bit 31 is not stored: D8/D9 always address RAM).
//     Normal mode; chain mode (ch9 = the source-chain walker above, tags
//     from TADR in RAM; ch8 = destination chain, each tag read from the SPR
//     stream at SADR: CNT/CNTS/END set MADR = ADDR and QWC, END or IRQ+TIE
//     end after the data); interleave mode (D_SQWC: after every TQWC
//     quadwords, MADR skips SQWC quadwords; SADR does not skip; both fields
//     8 bits, TQWC 0 = 256). D_CTRL.STS = fromSPR: D_STADR follows ch8's
//     MADR.
// M5 (lane I): attach_source(ch, DmaSource*) for device -> memory channels
//   (ch3 fromIPU): normal mode, each step pulls up to kDmaChunkQw quadwords
//   from the source into MADR; a short pull is a stall (retried after
//   kDmaStallPoll or at kick(ch)). Chain/interleave on a source channel is
//   a counted STUB that completes. D_CTRL.STS = fromIPU: D_STADR follows
//   ch3 MADR.
// CPCOND0 (COP0 condition for BC0F/BC0T, ee_regs.h D_PCR) = ((~D_PCR.CPC |
// D_STAT.CIS) & 0x3FF) == 0x3FF, pushed to the core on every change of
// D_PCR or D_STAT (set_cpcond_line).
//
// D_STAT: bits 0-9 CIS (write 1 clears), 16-25 CIM (write 1 toggles), bit 13
// SIS, 14 MEIS, 15 BEIS. INT1 (COP0 IP3) level = (CIS & CIM) != 0 (plus
// the SIS/MEIS/BEIS masks when implemented).
//
// ch5 engine: while CHCR.STR && MOD = chain (dest-chain, CHCR 0x184 from
// SifSetDChain), consume the head SIF0 transfer after a size-proportional
// delay (EventKind::DmaStep): copy to EE RAM at its dest, account QWC/MADR,
// and if the transfer's EE tag had the IRQ bit and CHCR.TIE is set, clear
// STR and set CIS5.
#pragma once
#include "common/dma.h"
#include "common/scheduler.h"
#include "common/types.h"
#include "ee/ee_intc.h"
#include "ee/ee_regs.h"
#include "ee/io_device.h"

namespace ps2 {
class Stream;
struct EeMemory;
struct IopMemory;
}  // namespace ps2

namespace ps2::sif {
class Sif;
}

namespace ps2::ee {

class EeDmac final : public IoDevice {
public:
    static constexpr unsigned kChannels = 10;
    static constexpr unsigned kChSif0 = 5;
    static constexpr unsigned kChSif1 = 6;

    EeDmac(Scheduler& sched, IrqLine int1, EeMemory& ee, IopMemory& iop, ::ps2::sif::Sif& sif);

    void bind(Scheduler& sched);
    void reset();

    // --- the kernel's view (HLE syscalls) -----------------------------------------
    u32 stat() const { return stat_; }
    u32 chcr(unsigned ch) const;
    /// M8 hang triage (read-only views of the channel / control registers).
    u32 madr(unsigned ch) const { return ch < kChannels ? ch_[ch].madr : 0; }
    u32 qwc(unsigned ch) const { return ch < kChannels ? ch_[ch].qwc : 0; }
    u32 tadr(unsigned ch) const { return ch < kChannels ? ch_[ch].tadr : 0; }
    u32 ctrl() const { return ctrl_; }
    u32 pcr() const { return pcr_; }
    /// _EnableDmac / _DisableDmac: set / clear CIM bit `ch`.
    void set_irq_enabled(unsigned ch, bool on);
    /// The kernel's DMAC dispatcher acknowledges CIS bit `ch`.
    void ack(unsigned ch);
    /// SifSetDChain: ch5 CHCR = 0x184 (dest chain, TIE, STR) and kick.
    void sif0_set_dchain();
    /// SifStopDma: clear ch5 STR.
    void sif0_stop();
    /// sif::Sif queued SIF0 data: start consuming if ch5 is running.
    void sif0_kick();
    bool int1_level() const;
    void sync();  ///< push INT1 and CPCOND0 unconditionally (after load)

    // --- M4: source channels ----------------------------------------------------------
    /// EE cycles per quadword moved (2: one qword per 147.456 MHz bus cycle,
    /// ps2tek "DMA Controller").
    static constexpr Cycles kEeCyclesPerQw = 2;
    /// The device behind channel `ch` (0 VIF0, 1 VIF1, 2 GIF). Null = no
    /// device (STUB completion). Construction-time wiring, not saved.
    void attach_sink(unsigned ch, DmaSink* sink);
    /// M5 (lane I): the device a device-to-memory channel pulls from (ch3
    /// fromIPU). Normal mode only; the channel writes what the source yields
    /// to MADR and stalls (kDmaStallPoll, or kick(ch)) while it yields nothing.
    /// Construction-time wiring, not saved.
    void attach_source(unsigned ch, DmaSource* src);
    /// Where CPCOND0 goes (Machine -> EeCore state); level = CPCOND0.
    void set_cpcond_line(IrqLine line) { cpcond_ = line; }
    bool cpcond0() const;
    /// M5: the sink behind channel `ch` can accept data again (VIF stall
    /// cleared, VU program ended, GIF path freed). A channel whose last step
    /// stalled is retried at now + 1 instead of waiting for the
    /// kDmaStallPoll fallback; otherwise a no-op. Deterministic: callers are
    /// devices acting on scheduler time.
    void kick(unsigned ch);

    u32 read32(u32 addr) override;
    void write32(u32 addr, u32 value) override;
    const char* name() const override { return "ee.dmac"; }

    void serialize(Stream& s);  ///< "DMAC" v6 (v5 + M8 engine flags: discard, MFIFO ring data / empty)

private:
    static void on_step(void* self, u64 param, Cycles now);
    void recompute();
    /// Channel register block (offset 0x00..0xFF from the channel base).
    u32 read_channel(unsigned ch, u32 off) const;
    void write_channel(unsigned ch, u32 off, u32 v);
    /// Control block (D_CTRL.. D_STADR, offset 0x00..0xFF from D_CTRL).
    u32 read_ctrl(u32 off) const;
    void write_ctrl(u32 off, u32 v);
    /// Sets D_STAT CIS bit `ch` and recomputes INT1.
    void set_cis(unsigned ch);
    /// The scheduled DmaStep event fired: consume the head SIF0 transfer.
    void step_sif0(Cycles now);
    /// M4 source engine (lane D): start / step / finish channel `ch`.
    void src_start(unsigned ch);
    void src_step(unsigned ch, Cycles now);
    void src_finish(unsigned ch);
    /// An out-of-range guest address: counted, logged once, transfer ended.
    void src_fail(unsigned ch, u32 addr, const char* what);
    void push_cpcond();

    Scheduler* sched_;
    IrqLine int1_;
    EeMemory& ee_;
    IopMemory& iop_;
    ::ps2::sif::Sif& sif_;

    struct Channel {
        u32 chcr = 0, madr = 0, qwc = 0, tadr = 0, asr0 = 0, asr1 = 0, sadr = 0;
    };
    Channel ch_[kChannels]{};
    u32 ctrl_ = 0, stat_ = 0, pcr_ = 0, sqwc_ = 0, rbsr_ = 0, rbor_ = 0, stadr_ = 0;
    u32 enable_ = 0x1201u;  ///< D_ENABLER at boot (ps2tek "D_ENABLER": "SCPH-39001 (and other BIOSes?) seems to expect D_ENABLER to be set to 1201h upon boot")
    bool level_ = false;
    bool step_pending_ = false;
    EventId step_ev_{};

    // M4: per-channel source engine state (ch5 keeps step_pending_/step_ev_).
    // Lane D may add fields; all of it is serialized.
    struct Engine {
        bool pending = false;    ///< a DmaStep event is scheduled
        EventId ev{};
        bool in_tag = false;     ///< chain: the current tag's data is being sent
        bool end_after = false;  ///< chain: the transfer ends after this tag's data
        bool tte_sent = false;   ///< chain: the tag quadword went to the sink
        bool stalled = false;    ///< M5: the last step moved fewer quadwords than offered
        u32 ilv_pos = 0;         ///< M5: interleave: quadwords moved in the current TQWC block
        bool kick_seen = false;  ///< M5: kick() arrived during this channel's own step
        bool discard = false;    ///< M8: no device behind the channel: paced, data not moved
        bool in_ring = false;    ///< M8: MFIFO drain: the current tag's data lies in the ring
        bool mfifo_empty = false;  ///< M8: MFIFO drain stalled on an empty ring (MEIS raised once)
    };
    /// M8: MFIFO ring address (ps2tek: D_RBOR | (addr & D_RBSR)) and the
    /// ring position of an address.
    u32 ring(u32 addr) const { return (rbor_ & dmac::ADDR_MASK) | (addr & rbsr_mask()); }
    u32 rbsr_mask() const { return rbsr_ & dmac::ADDR_MASK; }
    /// M8: the MFIFO drain channel (D_CTRL.MFD) is `ch` and runs in chain mode.
    bool mfifo_drain(unsigned ch) const;
    /// M8: fromSPR writes into the MFIFO ring (D_CTRL.MFD selects a drain).
    bool mfifo_fill(unsigned ch) const;
    /// M5: the memory side of a transfer at `addr` (RAM only for ch8/9).
    u8* mem_qw(unsigned ch, u32 addr);
    /// M5: moves up to `budget` quadwords of the current tag's data; returns
    /// false if the transfer failed (already finished).
    bool move_data(unsigned ch, size_t budget, size_t& moved, bool& stalled);
    Engine eng_[kChannels]{};
    DmaSink* sink_[kChannels]{};
    DmaSource* source_[kChannels]{};  ///< M5 lane I: device -> memory channels (ch3)
    IrqLine cpcond_{};
    bool cpcond_level_ = true;
};

}  // namespace ps2::ee
