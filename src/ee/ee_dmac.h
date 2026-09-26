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
//   MFIFO (D_CTRL.MFD) and stall control drains (STD) are counted STUBs;
//   interleave mode on a non-SPR channel is a counted STUB; a channel with
//   no sink (other than 8/9) keeps the M3 behaviour (completes at once,
//   counted STUB).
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
    /// EE cycles per quadword moved (2: one qword per 147 MHz bus cycle,
    /// TODO(verify)).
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

    void serialize(Stream& s);  ///< "DMAC" v5 (v4 + source channels: same fields, fromIPU MADR/D_STADR semantics)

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
    u32 enable_ = 0x1201u;  ///< D_ENABLER reset value (TODO(verify))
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
    };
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
