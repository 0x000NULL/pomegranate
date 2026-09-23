// SIF: the EE <-> IOP subsystem interface (ps2tek "SIF"; ps2sdk
// common/include/sifdma.h, iop/system/sifman). One object owns the shared
// registers and both DMA directions; the EE and the IOP each see it through
// a register view (EE 0x1000F200 block, IOP 0x1D000000).
//
// Registers (offset / who writes / write semantics):
//   +0x00 MSCOM  EE          plain store
//   +0x10 SMCOM  IOP         plain store
//   +0x20 MSFLG  EE sets     EE write: flg |= v;  IOP write: flg &= ~v
//   +0x30 SMFLG  IOP sets    IOP write: flg |= v; EE write: flg &= ~v
//   +0x40 CTRL   both        stored (TODO(verify) bit semantics; ps2sdk
//                            sifman pulses bits 0x20/0x40/0x80/1/2)
//   +0x60 BD6    both        stored
//
// SIF1 (EE -> IOP): queued by the EE HLE kernel's SifSetDma (the guest never
// programs EE DMAC ch6 itself). A transfer copies `bytes` from EE RAM to IOP
// RAM, one at a time in queue order, each taking a size-proportional delay
// (kEeCyclesPerByte, TODO(verify)); ids increase monotonically; ee_dma_stat
// is >= 0 while the id is queued or moving and -1 once done. A completed
// transfer whose attr has INT_O (0x4) is reported to the IOP sink.
//
// SIF0 (IOP -> EE): queued by the IOP HLE sifman (sceSifSetDma). Each entry
// carries its EE destination (the EE dmatag ADDR) and whether the EE tag has
// the IRQ bit (attr INT_O). The EE DMAC ch5 engine consumes the queue while
// ch5 runs in chain mode: it copies IOP RAM -> EE RAM and, after an IRQ tag
// with CHCR.TIE, stops ch5 and raises D_STAT CIS5. Entries wait while ch5 is
// stopped, which is what serializes the EE's single command buffer.
#pragma once
#include "common/scheduler.h"
#include "common/types.h"
#include "ee/io_device.h"
#include "iop/iop_device.h"

namespace ps2 {
class Stream;
struct EeMemory;
struct IopMemory;
}  // namespace ps2

namespace ps2::ee {
class EeDmac;
}

namespace ps2::sif {

/// Register indices as SifSetReg/SifGetReg number them (sifdma.h).
enum Reg : u32 { MAINADDR = 1, SUBADDR = 2, MSFLAG = 3, SMFLAG = 4 };

inline constexpr u32 kStatSifInit = 0x10000u;
inline constexpr u32 kStatCmdInit = 0x20000u;
inline constexpr u32 kStatBootEnd = 0x40000u;

/// SifDmaTransfer_t attr bits (EE side sifdma.h; IOP side sifman.h).
inline constexpr u32 kAttrIntI = 0x2u;
inline constexpr u32 kAttrIntO = 0x4u;
inline constexpr u32 kAttrErt = 0x40u;

inline constexpr unsigned kQueueDepth = 32;
/// SIF DMA pacing (TODO(verify), DECISIONS.md): EE cycles per byte moved.
inline constexpr Cycles kEeCyclesPerByte = 1;

struct Transfer {
    u32 src = 0;   ///< source address in the sender's memory
    u32 dest = 0;  ///< destination address in the receiver's memory
    u32 bytes = 0; ///< rounded up to 16 when queued
    u32 attr = 0;
    s32 id = 0;
};

/// SIF1 arrival notification to the IOP HLE kernel (attr has INT_O).
struct IopSink {
    void* self = nullptr;
    void (*fn)(void*, const Transfer& t) = nullptr;
};

class Sif;

/// The EE's view of the registers (hub block 0xF2): offset = addr & 0xFF.
class SifEeView final : public ee::IoDevice {
public:
    explicit SifEeView(Sif& s) : s_(s) {}
    u32 read32(u32 addr) override;
    void write32(u32 addr, u32 v) override;
    const char* name() const override { return "ee.sif"; }

private:
    Sif& s_;
};

/// The IOP's view of the registers (0x1D000000): offset = addr & 0xFF.
class SifIopView final : public iop::IopDevice {
public:
    explicit SifIopView(Sif& s) : s_(s) {}
    u32 read(u32 addr, unsigned bytes) override;
    void write(u32 addr, unsigned bytes, u32 v) override;
    const char* name() const override { return "iop.sif"; }

private:
    Sif& s_;
};

class Sif {
public:
    Sif(Scheduler& sched, EeMemory& ee, IopMemory& iop);

    void bind(Scheduler& sched);
    void reset();
    /// Construction-time wiring (not saved).
    void set_iop_sink(IopSink sink) { iop_sink_ = sink; }
    void set_ee_dmac(ee::EeDmac* dmac) { dmac_ = dmac; }

    // --- registers ------------------------------------------------------------
    /// reg = Reg (1..4), or 0x100 | byte offset (0x00..0x6F) from a view.
    u32 ee_read_reg(u32 reg) const;
    void ee_write_reg(u32 reg, u32 v);
    u32 iop_read_reg(u32 reg) const;
    void iop_write_reg(u32 reg, u32 v);
    u32 mscom() const { return mscom_; }
    u32 smcom() const { return smcom_; }
    u32 msflg() const { return msflg_; }
    u32 smflg() const { return smflg_; }

    // --- SIF1: EE -> IOP --------------------------------------------------------
    /// Queue `n` transfers (EE addresses in src, IOP in dest). Returns the id
    /// of the batch (> 0), or 0 if the queue lacks room for all of them.
    s32 ee_set_dma(const Transfer* list, unsigned n);
    /// >= 0: queued or moving; -1: done.
    s32 ee_dma_stat(s32 id) const;

    // --- SIF0: IOP -> EE ----------------------------------------------------------
    /// Queue `n` transfers (IOP src, EE dest). Returns the batch id (> 0) or 0.
    s32 iop_set_dma(const Transfer* list, unsigned n);
    /// -1 done, 0 moving, 1 queued (ps2sdk sifman sceSifDmaStat).
    s32 iop_dma_stat(s32 id) const;
    /// For the EE DMAC ch5 engine: the head SIF0 transfer, if any.
    bool sif0_front(Transfer& out) const;
    /// The EE DMAC finished the head SIF0 transfer (data already copied).
    void sif0_pop();

    ee::IoDevice& ee_view() { return ee_view_; }
    iop::IopDevice& iop_view() { return iop_view_; }

    void serialize(Stream& s);  ///< "SIF " v1

private:
    static void on_sif1(void* self, u64 param, Cycles now);
    /// If nothing is currently moving and the queue is non-empty, copy the
    /// head transfer now and schedule its completion.
    void kick_sif1();
    /// A moving SIF1 transfer's pacing delay elapsed: notify, advance
    /// sif1_done_id_ once the whole batch has drained, then kick the next.
    void finish_sif1();

    Scheduler* sched_;
    EeMemory& ee_;
    IopMemory& iop_;
    ee::EeDmac* dmac_ = nullptr;
    IopSink iop_sink_{};

    u32 mscom_ = 0, smcom_ = 0, msflg_ = 0, smflg_ = 0, ctrl_ = 0, bd6_ = 0;

    Transfer sif1_[kQueueDepth]{};
    unsigned sif1_head_ = 0, sif1_count_ = 0;
    s32 sif1_next_id_ = 1;
    s32 sif1_done_id_ = 0;  ///< every id <= this is done
    Transfer sif0_[kQueueDepth]{};
    unsigned sif0_head_ = 0, sif0_count_ = 0;
    s32 sif0_next_id_ = 1;
    s32 sif0_done_id_ = 0;
    EventId sif1_ev_{};

    SifEeView ee_view_{*this};
    SifIopView iop_view_{*this};
};

}  // namespace ps2::sif
