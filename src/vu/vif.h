// VIF0 / VIF1 (lane D at M4, lane F at M5): the VU interface units.
// Every register stores/reads back; the VIFcode stream arriving by DMA
// (channel 0 / 1) or the FIFO (0x10004000 / 0x10005000, 128-bit stores) is
// decoded with correct lengths so the stream stays in sync, and every
// command is implemented (vif.cpp's file comment has the details and the
// TODO(verify) choices).
//
// Registers (ee_regs.h ee::vif, offsets from 0x10003800 / 0x10003C00):
//   STAT  VPS (0 idle; 1 waiting for data mid-command; 2 a decoded VIFcode
//         is held: the I-bit stall, or a VU/GIF wait), VEW (waiting for the
//         VU: MSCAL/MSCALF/MSCNT/MPG/FLUSH*), VGW (waiting for the GIF: a
//         refused DIRECT, DIRECTHL behind a PATH3 IMAGE, FLUSH/FLUSHA/MSCALF
//         with a path busy), MRK set by MARK (cleared by writing MARK), DBF
//         (VIF1), INT set by a VIFcode with the I bit, VIS (the stall on the
//         next VIFcode that follows it, unless the I-bit command was MARK or
//         ERR.MII), VSS/VFS (FBRST STP/FBK), ER1 (invalid VIFcode; stalls
//         unless ERR.ME1), ER0 unused, FDR 0, FQC = quadwords queued in the
//         FIFO while the VIF waits (0 in an FBRST-cleared stall: intstall).
//   FBRST RST resets the VIF (registers except ERR, decoder, FIFO), FBK/STP
//         set VFS/VSS (stall), STC clears VSS/VFS/VIS/INT/ER0/ER1 and resumes
//         (what the FIFO holds is decoded at once, then the DMAC is kicked).
//   ERR   MII/ME0/ME1 stored.
//   MARK  write sets MARK and clears STAT.MRK.
//   CYCLE, MODE, MASK, CODE, ITOPS, ITOP, BASE/OFST/TOPS/TOP (VIF1),
//   R0-R3, C0-C3: read back what the decoder set. NUM: vectors (UNPACK) /
//   doublewords (MPG) still to come.
// Commands (vif::cmd): NOP; STCYCL; OFFSET (VIF1: OFST, DBF = 0, TOPS =
// BASE); BASE; ITOP; STMOD; MSKPATH3 (VIF1 -> Gif::set_path3_vif_mask);
// MARK; FLUSHE (wait for the VU program to end), FLUSH (VIF1: + PATH1/PATH2
// idle and no pending XGKICK), FLUSHA (VIF1: + the whole GIF idle); STMASK
// (+1 word); STROW/STCOL (+4 words); DIRECT/DIRECTHL (VIF1: IMM quadwords,
// 0 = 65536, to Gif::push(2, ...), stalling when refused; DIRECTHL first
// waits while a PATH3 IMAGE transfer is active); MPG (NUM*2 words, 0 = 512;
// waits for the VU, then writes micro memory); UNPACK (every format, sign /
// zero extension, STMOD, STMASK, CL/WL skipping and filling, FLG, written
// to the VU's data memory); MSCAL/MSCALF/MSCNT (wait for the VU - MSCALF
// also for PATH1/PATH2 -, ITOP/TOP/DBF/TOPS bookkeeping, Vu::set_vif_tops,
// Vu::start). An unknown command sets STAT.ER1 and, unless ERR.ME1, stalls
// (counted).
// A wait never consumes the waiting VIFcode; the data behind it queues in
// the FIFO (8 / 16 quadwords, M8), push() returns what was decoded or queued
// and the DMAC retries the rest; vu_ended() / gif_path_free() re-check the
// condition, decode the FIFO and kick the DMAC.
// A VIFcode with bit 31 (I) raises INTC VIF0/VIF1 after the command.
// M8 (lane X): VIF1 is also the device -> memory end of DMAC channel 1
// (CHCR.DIR = 0, a GS local->host download, ps2sdk screenshot.c): pull()
// passes on what Gif::read_fifo yields. STAT.FDR (bit 23, VIF1) is written
// by the EE around such a transfer (screenshot.c sets it before the DMA and
// clears it after) and reads back; pull() does not depend on it
// (TODO(verify) what a DIR = 0 DMA sees with FDR clear).
// M8 (lane L1): the EE can also take the download by PIO. With STAT.FDR set
// (VIF -> memory), STAT.FQC reads the quadwords the download has left, up to
// the 16-quadword FIFO, and a 128-bit load from the VIF1 FIFO (0x10005000)
// returns the next one (zero once nothing is left). Sony's store-image
// routine (Kingdom Hearts II) moves the whole quadwords by DMA and then
// polls FQC and reads the rest from the FIFO; it resets the GIF and VIF1
// when FQC stays 0. TODO(verify): FQC during a DMA-driven download.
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

class Vif final : public ee::IoDevice, public DmaSink, public DmaSource {
public:
    /// n = 0 or 1. `gif` is used by VIF1 only (DIRECT, MSKPATH3); null for
    /// VIF0. `mem` gives the VU micro/data memories (MPG at M4, UNPACK M5).
    Vif(unsigned n, EeMemory& mem, ee::Intc& intc, gs::Gif* gif);

    void reset();
    /// M9: UNPACK data straight from the input words when nothing is
    /// buffered (the default), or word by word (tests compare the two).
    /// Not thread safe against decoding.
    static void set_unpack_runs(bool on);
    /// M12 S5: the unmasked MODE 0 UNPACK loop (unpack_plain) on / off, for
    /// the test that checks it against the generic loop.
    static void set_unpack_plain(bool on);

    // --- M5 wiring (construction time, not saved; null = M4 behaviour) --------------
    /// The VU this VIF feeds (MPG/UNPACK memories, MSCAL start, FLUSHE wait,
    /// ITOP/TOP for XITOP/XTOP).
    void set_vu(Vu* vu) { vu_ = vu; }
    /// The DMAC, to kick channel n when a stall clears. VIF1 also attaches
    /// itself as channel 1's device -> memory source (M8).
    void set_dmac(ee::EeDmac* dmac);
    /// C2: called before an UNPACK writes the `qw`-th quadword of the data
    /// at hand while the VU runs, so the VU is first brought up to the time
    /// that quadword reaches the VIF (now + qw bus cycles; Machine). Null:
    /// UNPACK writes at once (unit tests).
    void set_catch_up(void* self, void (*fn)(void*, u32 qw)) {
        cu_self_ = self;
        cu_fn_ = fn;
    }
    /// The VU's program ended (Machine routes Vu's end hook here): clear VEW,
    /// resume a waiting MSCAL/MPG/FLUSH*, kick the DMAC.
    void vu_ended();
    /// A GIF path became free (Machine routes Gif's hook here, VIF1): resume
    /// a DIRECT/DIRECTHL/FLUSH/FLUSHA that was waiting, kick the DMAC.
    void gif_path_free();

    // DmaSink (DMAC channel 0 / 1, and the FIFO).
    size_t push(std::span<const u128> qw) override;
    // DmaSource (M8, VIF1: channel 1 with CHCR.DIR = 0): GS local->host data.
    size_t pull(std::span<u128> out) override;

    // IoDevice: the register block (0x10003800 / 0x10003C00, 1 KB) and the
    // FIFO block (0x10004000 / 0x10005000) via write128.
    u32 read32(u32 addr) override;
    void write32(u32 addr, u32 value) override;
    void write128(u32 addr, const u128& v) override;
    void read128(u32 addr, u128& out) override;
    const char* name() const override { return n_ ? "vif1" : "vif0"; }

    u32 stat() const { return stat_; }

    void serialize(Stream& s);  ///< "VIF0" / "VIF1" v2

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
    void* cu_self_ = nullptr;
    void (*cu_fn_)(void*, u32) = nullptr;
    bool catching_up() const;  ///< an UNPACK must call cu_fn_ quadword by quadword

    // M5 (lane F): the UNPACK in progress (vif.cpp "UNPACK").
    u32 up_addr_ = 0;    ///< next write, quadword index (wrapped when used)
    u32 up_cyc_ = 0;     ///< write index inside the CL/WL block
    u32 up_left_ = 0;    ///< vectors still to write
    u32 up_nbytes_ = 0;  ///< bytes pending in up_buf_
    u8 up_buf_[24]{};    ///< input bytes not yet forming a whole vector
    // FIFO (vif.cpp "FIFO"): quadwords taken while an FBRST-cleared stall
    // (VIS/VSS/VFS/ER1) holds the decoder; fifo_[0] is the partly decoded
    // one (its word position is in cmd_).
    static constexpr u32 kFifoMax = 16;
    /// STAT.FQC (M8 lane L1: the download's quadwords with FDR set).
    u32 fifo_count() const;
    u128 fifo_[kFifoMax]{};
    u32 fifo_n_ = 0;
    bool in_push_ = false;  ///< re-entrancy guard (transient, not saved)

    u32 fifo_cap() const { return n_ ? 16u : 8u; }
    size_t decode(std::span<const u128> qw);
    size_t absorb(std::span<const u128> qw);
    bool blocked() const;  ///< M8: stalled, waiting, or a DIRECT refused by the GIF (the FIFO fills)
    void drain_fifo();
    bool wait_clear(u32 code);  ///< the held VIFcode may run now (sets VEW/VGW)
    void resume();
    void update_vps();
    void unpack_begin(u32 code);
    bool unpack_drain();  ///< writes what it can; true = every vector written
    /// The vectors of the UNPACK in progress from the `n` input bytes at `b`
    /// (and the fill cycles), as many as they hold; returns the bytes used.
    u32 unpack_vectors(const u8* b, u32 n);
    /// M12 S5: unpack_vectors for an unmasked MODE 0 non-filling UNPACK of
    /// format VN-VL (vif.cpp).
    template <u32 VN, u32 VL>
    u32 unpack_plain(const u8* b, u32 nbytes, u32 cl, u32 wl);
    /// up_buf_ / up_nbytes_ exactly as feeding the `nw` words at `src` one
    /// at a time from an empty buffer leaves them, `used` bytes of which
    /// became vectors (the stale bytes past up_nbytes_ are saved state).
    void unpack_rest(const u8* src, u32 nw, u32 used, u32 vb);
    void unpack_write(const u32* d, bool fill);
    void start_vu(u32 c, u32 imm);
    u8* data_mem();
    u32 data_qw_mask() const;
    u8* micro_mem();
    u32 micro_words() const;
};

}  // namespace ps2::vu
