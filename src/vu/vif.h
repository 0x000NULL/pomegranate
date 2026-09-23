// VIF0 / VIF1 (lane D at M4, extended by M5): the VU interface units.
// Register-honest at M4: every register stores/reads back, the VIFcode
// stream arriving by DMA (channel 0 / 1) or the FIFO (0x10004000 /
// 0x10005000, 128-bit stores) is decoded with correct lengths so the
// stream stays in sync, and the commands that need no VU work are
// implemented; the VU-side ones consume their data and count a STUB (M5).
//
// Registers (ee_regs.h ee::vif, offsets from 0x10003800 / 0x10003C00):
//   STAT  VPS (0 idle once a command completes; 1 waiting for data mid-
//         command), VEW/VGW 0 (nothing to wait for at M4), MRK set by MARK
//         (cleared by writing MARK / FBRST.STC), DBF (VIF1), INT/VIS set by
//         a VIFcode with the I bit (VIS stall unless ERR.MII; cleared by
//         FBRST.STC), ER0/ER1 unused, FDR (VIF1 bit 23, set by
//         CHCR.DIR = 0 transfers, M5), FQC 0.
//   FBRST RST resets the VIF (registers except ERR, decoder, FIFO), FBK/STP
//         set VFS/VSS (stall), STC clears VSS/VFS/VIS/INT/ER0/ER1 and resumes.
//   ERR   MII/ME0/ME1 stored.
//   MARK  write sets MARK and clears STAT.MRK.
//   CYCLE, MODE, NUM, MASK, CODE, ITOPS, ITOP, BASE/OFST/TOPS/TOP (VIF1),
//   R0-R3, C0-C3: read back what the decoder set.
// Commands (vif::cmd): NOP; STCYCL; OFFSET (VIF1: OFST, DBF = 0, TOPS =
// BASE); BASE; ITOP; STMOD; MSKPATH3 (VIF1 -> Gif::set_path3_vif_mask);
// MARK; FLUSHE/FLUSH/FLUSHA (no VU running at M4, GIF synchronous: complete
// at once); STMASK (+1 word); STROW/STCOL (+4 words); DIRECT/DIRECTHL (VIF1:
// IMM quadwords, 0 = 65536, to Gif::push(2, ...), stalling when refused);
// MPG (NUM*2 words, 0 = 512, written to VU micro memory - M4 stores it
// without running anything); UNPACK (length from vn/vl/NUM/CL/WL, data
// consumed, STUB "vif: UNPACK (M5)"); MSCAL/MSCALF/MSCNT (STUB (M5),
// complete at once). An unknown command sets STAT.ER1 and, unless ERR.ME1,
// stalls (counted).
// A VIFcode with bit 31 (I) raises INTC VIF0/VIF1 after the command.
#pragma once
#include <span>

#include "common/dma.h"
#include "common/types.h"
#include "ee/io_device.h"

namespace ps2 {
class Stream;
struct EeMemory;
}  // namespace ps2

namespace ps2::gs {
class Gif;
}

namespace ps2::ee {
class Intc;
class EeDmac;
}

namespace ps2::vu {

class Vu;

class Vif final : public ee::IoDevice, public DmaSink {
public:
    /// n = 0 or 1. `gif` is used by VIF1 only (DIRECT, MSKPATH3); null for
    /// VIF0. `mem` gives the VU micro/data memories (MPG at M4, UNPACK M5).
    Vif(unsigned n, EeMemory& mem, ee::Intc& intc, gs::Gif* gif);

    void reset();

    // --- M5 wiring (construction time, not saved; null = M4 behaviour) --------------
    /// The VU this VIF feeds (MPG/UNPACK memories, MSCAL start, FLUSHE wait,
    /// ITOP/TOP for XITOP/XTOP).
    void set_vu(Vu* vu) { vu_ = vu; }
    /// The DMAC, to kick channel n when a stall clears.
    void set_dmac(ee::EeDmac* dmac) { dmac_ = dmac; }
    /// The VU's program ended (Machine routes Vu's end hook here): clear VEW,
    /// resume a waiting MSCAL/MPG/FLUSH*, kick the DMAC.
    void vu_ended();
    /// A GIF path became free (Machine routes Gif's hook here, VIF1): resume
    /// a DIRECT/DIRECTHL/FLUSH/FLUSHA that was waiting, kick the DMAC.
    void gif_path_free();

    // DmaSink (DMAC channel 0 / 1, and the FIFO).
    size_t push(std::span<const u128> qw) override;

    // IoDevice: the register block (0x10003800 / 0x10003C00, 1 KB) and the
    // FIFO block (0x10004000 / 0x10005000) via write128.
    u32 read32(u32 addr) override;
    void write32(u32 addr, u32 value) override;
    void write128(u32 addr, const u128& v) override;
    const char* name() const override { return n_ ? "vif1" : "vif0"; }

    u32 stat() const { return stat_; }

    void serialize(Stream& s);  ///< "VIF0" / "VIF1" v1

private:
    unsigned n_;
    EeMemory& mem_;
    ee::Intc& intc_;
    gs::Gif* gif_;

    // Registers.
    u32 stat_ = 0, err_ = 0, mark_ = 0, cycle_ = 0, mode_ = 0, num_ = 0, mask_ = 0, code_ = 0;
    u32 itops_ = 0, itop_ = 0, base_ = 0, ofst_ = 0, tops_ = 0, top_ = 0;
    u32 row_[4]{}, col_[4]{};

    // Decoder: the command in progress and how many 32-bit words of data it
    // still expects (DIRECT counts quadwords, see vif.cpp).
    u32 cmd_ = 0;
    u32 words_left_ = 0;
    u32 subpos_ = 0;  ///< position inside the command's data (STROW/STCOL/MPG address)
    bool stalled_ = false;

    // M5 wiring.
    Vu* vu_ = nullptr;
    ee::EeDmac* dmac_ = nullptr;
};

}  // namespace ps2::vu
