// EE DMAC (ps2tek "EE DMAC"): channel register blocks at 0x10008000 (VIF0),
// 0x10009000 (VIF1), 0x1000A000 (GIF), 0x1000B000 (fromIPU), 0x1000B400
// (toIPU), 0x1000C000 (SIF0), 0x1000C400 (SIF1), 0x1000C800 (SIF2),
// 0x1000D000 (fromSPR), 0x1000D400 (toSPR); control at 0x1000E000 (D_CTRL,
// D_STAT, D_PCR, D_SQWC, D_RBSR, D_RBOR, D_STADR); D_ENABLER 0x1000F520 /
// D_ENABLEW 0x1000F590 (constants: ee_regs.h namespace dmac).
//
// M3 scope: every register stores and reads back; only ch5 (SIF0,
// IOP -> EE, dest-chain) moves data, fed by sif::Sif. Starting any other
// channel is counted once under Cat::stub and completes immediately (M4 owns
// GIF/VIF/SPR transfers).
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
    void sync();  ///< push INT1 unconditionally (after load)

    u32 read32(u32 addr) override;
    void write32(u32 addr, u32 value) override;
    const char* name() const override { return "ee.dmac"; }

    void serialize(Stream& s);  ///< "DMAC" v1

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
};

}  // namespace ps2::ee
