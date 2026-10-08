// GIF (lane G): the GS interface unit. Parses GIFtag packets arriving on
// PATH1 (VU1 XGKICK, M5), PATH2 (VIF1 DIRECT/DIRECTHL) and PATH3 (DMAC
// channel 2, or the GIF FIFO at 0x10006000) and turns them into GS
// register writes / image data.
//
// GIFtag (ee_regs.h ee::giftag): NLOOP, EOP, PRE+PRIM, FLG, NREG, REGS.
//   PACKED (FLG 0): NLOOP x NREG quadwords, one per descriptor:
//     PRIM   -> PRIM = data bits 10..0
//     RGBAQ  -> RGBAQ = R w0[7..0], G w1[7..0], B w2[7..0], A w3[7..0], Q = the
//               internal Q (GsRegs::q)
//     ST     -> ST = S w0, T w1; internal Q = w2
//     UV     -> UV = U w0[13..0], V w1[13..0]
//     XYZF2  -> X w0[15..0], Y w1[15..0], Z w2[27..4], F w3[11..4];
//               ADC (w3 bit 15) = 1 makes it XYZF3 (no kick)
//     XYZ2   -> X w0[15..0], Y w1[15..0], Z w2; ADC (w3 bit 15) -> XYZ3
//     TEX0_1/2, CLAMP_1/2 -> the 64-bit low half
//     FOG    -> FOG = w3[11..4] << 56
//     XYZF3/XYZ3 -> as above without kick
//     A+D    -> register (bits 71..64) = data (bits 63..0)
//     NOP    -> nothing
//   REGLIST (FLG 1): NLOOP x NREG doublewords, written raw to the
//     descriptor's register (A+D and NOP descriptors write nothing); an odd
//     count pads the last quadword's upper half.
//   IMAGE (FLG 2/3): NLOOP quadwords to Gs::image_write.
// Every GIFtag resets the internal Q to 1.0f. PRE=1 writes PRIM before the
// data. NLOOP = 0 transfers nothing (EOP still ends the packet). A packet
// ends at the tag with EOP once its data is consumed.
//
// Arbitration: a path that has started a packet owns the GIF until its EOP
// (then the next queued path is served, PATH1 > PATH2 > PATH3); a push on
// another path returns 0 accepted (a stall the DMAC/VIF retries). PATH3 is
// also refused while masked by GIF_MODE.M3R or VIF1 MSKPATH3.
//
// M5 (lane D): a refused path is told when it may retry (set_path_free_hook)
// - at the EOP that releases the GIF, when a path is held at a packet
// boundary for a higher-priority waiter, when CTRL.PSE clears, CTRL.RST,
// GIF_MODE.M3R or MSKPATH3 lifts. Notifications are queued and delivered
// PATH1 first after the outermost push() / register write returns, never
// from inside push() (the hook may push again). PATH3 masking applies at a
// PATH3 packet boundary only (ps2tek: "once GIF DMA ends its transfer";
// TODO(verify) packet vs DMA-transfer granularity).
//
// M8 (lane T): the PATH3 FIFO (ps2tek "GIF PATH3 Masking": "PATH1 and
// PATH2 transfer to the GS without any internal buffering. However, PATH3
// has a 16-quadword GIF FIFO. When PATH3 masking is enabled, data sent by
// PATH3 will reside in the FIFO until the mask is lifted"; GIF_STAT bits
// 24-28 "Data in GIF FIFO (in quadwords, max 16)"). Everything that enters
// PATH3 from outside - DMAC channel 2 (path3_sink) and EE stores to the
// FIFO register 0x10006000 - goes through path3_in(): quadwords the parser
// can take now go straight through; quadwords it refuses (PATH3 masked by
// M3R/MSKPATH3, another path owns the GIF, PSE, held at a packet boundary)
// queue in the FIFO, up to 16; only the rest is refused (the DMAC stalls
// with STR still set). The FIFO drains, oldest first, the moment PATH3 may
// be served again (at the deferred path-3 notification, before the DMAC
// is kicked to refill it). Drain rate: the GIF -> GS side is modelled as
// never slower than the DMA feeding it (one quadword per bus cycle,
// ps2tek "DMAC"), so the FIFO holds data only while PATH3 is blocked and
// FQC is the number of quadwords waiting there (TODO(verify): the GS
// host-interface rate for PACKED/IMAGE data; if it is slower the FIFO also
// fills during unblocked transfers). push(3, ...) is the parser's own entry
// (no FIFO), kept for the device-level tests. GIF_CTRL.RST empties the FIFO
// (TODO(verify)).
//
// M8 (lane X): local->host. read_fifo() is the GS -> host direction of the
// GIF (ps2tek GIF_STAT bit 12 "Transfer direction (0=EE->GS, 1=GS->EE)",
// which reads GS BUSDIR.DIR): while BUSDIR.DIR is set and a TRXDIR 1
// download is in progress it hands out the download's data as quadwords
// (VIF1 -> DMAC channel 1, CHCR.DIR = 0). A final partial quadword is
// padded with zero bytes (TODO(verify): the SDK always sizes the DMA to
// whole quadwords of pixels). With BUSDIR.DIR clear, or nothing to
// download, it yields nothing and the reading DMA waits.
//
// Registers (0x10003000 block, ee_regs.h ee::gif): CTRL (RST resets the GIF
// state and every path's packet; PSE pauses: every push returns 0), MODE
// (M3R, IMT stored), STAT (M3R, M3P, IMT, PSE, P3Q/P2Q/P1Q = that path is
// waiting (PATH3: also while its FIFO holds data), OPH = a packet is in
// progress, APATH = the owning path, FQC = PATH3 FIFO occupancy), TAG0-3
// (last GIFtag), CNT, P3CNT, P3TAG read back what the parser holds.
#pragma once
#include <span>

#include "common/dma.h"
#include "common/types.h"
#include "ee/io_device.h"

namespace ps2 {
class Stream;
}

namespace ps2::gs {

class Gs;

class Gif final : public ee::IoDevice {
public:
    explicit Gif(Gs& gs);

    void reset();

    /// Quadwords from a path; returns how many leading quadwords were
    /// accepted (0 = the GIF is owned by another path / paused / PATH3
    /// masked). path is 1, 2 or 3.
    size_t push(unsigned path, std::span<const u128> qw);
    /// The DMAC channel 2 endpoint (PATH3, through the FIFO).
    DmaSink& path3_sink() { return path3_; }
    /// M8: PATH3 input through the 16-quadword FIFO (DMAC ch2 and the FIFO
    /// register): returns the quadwords parsed or queued; fewer than offered
    /// only when the FIFO is full.
    size_t path3_in(std::span<const u128> qw);
    /// M8: PATH3 FIFO depth and occupancy (GIF_STAT.FQC).
    static constexpr u32 kFifoQw = 16;
    u32 fifo_count() const { return fifo_n_; }
    /// M8: local->host data (see the file comment); returns the quadwords filled.
    size_t read_fifo(std::span<u128> out);
    /// M8 (lane L1): quadwords read_fifo can still yield (0 with BUSDIR.DIR
    /// clear); VIF1 STAT.FQC in the local->host direction.
    u64 read_fifo_left() const;

    /// VIF1 MSKPATH3.
    void set_path3_vif_mask(bool masked);
    /// No path owns the GIF and nothing is queued (FLUSHA / SyncPath view).
    /// M8: a masked PATH3 between packets does not count as queued, even
    /// with data in its FIFO.
    bool idle() const;

    // --- M5 ------------------------------------------------------------------------------
    /// Called (path = 1..3) whenever a path that was refused (`waiting`) may
    /// now be served: the owner released the GIF at EOP, PSE cleared, or a
    /// PATH3 mask was lifted. Machine routes it to VU1 (XGKICK retry) and
    /// DMAC kick(VIF1 / GIF). Construction-time wiring, not saved.
    void set_path_free_hook(void* self, void (*fn)(void* self, unsigned path)) {
        free_self_ = self;
        free_fn_ = fn;
    }
    /// M12 S4 (DECISIONS #125): called, after the path notifications, when
    /// something VIF1's FLUSH / FLUSHA / DIRECTHL waits read may have changed
    /// (a packet ended, a PATH3 IMAGE tag's data ended, the PATH3 FIFO
    /// emptied, CTRL / MODE / MSKPATH3 written). Machine re-checks VIF1's wait
    /// there; without it a VIF1 held on one of those waits never hears of
    /// the change when no GIF path was refused (the DMA stall poll used to
    /// catch it). Construction-time wiring, not saved.
    void set_state_hook(void* self, void (*fn)(void* self)) {
        state_self_ = self;
        state_fn_ = fn;
    }
    /// Path `path` (1..3) owns the GIF or has a packet in progress.
    bool path_busy(unsigned path) const;
    /// A PATH3 IMAGE transfer is in progress (VIF1 DIRECTHL waits for it).
    bool path3_image_active() const;
    /// GS primitives drawn from data pushed on each path (statistic, not
    /// saved; index 1..3).
    u64 prims_by_path(unsigned path) const { return path < 4 ? prims_path_[path] : 0; }

    // IoDevice: 0x10003000 register block; FIFO 0x10006000 via write128.
    u32 read32(u32 addr) override;
    void write32(u32 addr, u32 value) override;
    void write128(u32 addr, const u128& v) override;
    const char* name() const override { return "gif"; }

    void serialize(Stream& s);  ///< "GIF " v3 (v2 + the PATH3 FIFO)

private:
    class Path3Sink final : public DmaSink {
    public:
        explicit Path3Sink(Gif& g) : gif_(g) {}
        size_t push(std::span<const u128> qw) override { return gif_.path3_in(qw); }
        const char* name() const override { return "gif.path3"; }

    private:
        Gif& gif_;
    };

    /// Per-path packet parser state.
    struct PathState {
        bool in_packet = false;  ///< a tag was read and its packet has not ended
        u64 tag_lo = 0, tag_hi = 0;
        u32 nloop = 0;           ///< loops remaining for the current tag
        u32 reg = 0;             ///< descriptor index inside the loop
        bool tag_pending = true; ///< the next quadword is a GIFtag
        bool reglist_half = false;
        bool waiting = false;    ///< refused since its last accepted push
    };

    Gs& gs_;
    Path3Sink path3_;
    PathState path_[4];  ///< [1..3] used
    unsigned owner_ = 0; ///< 0 = idle, else the path mid-packet
    u32 ctrl_ = 0, mode_ = 0;
    bool vif_m3p_ = false;

    // M5.
    size_t push_packets(unsigned path, std::span<const u128> qw);
    /// push_packets plus the per-path primitive statistic.
    size_t push_counted(unsigned path, std::span<const u128> qw);
    /// M8: hands queued FIFO quadwords to the parser (as far as PATH3 may go).
    void drain_fifo();
    u128 fifo_[kFifoQw]{};  ///< M8: PATH3 FIFO, fifo_[0] oldest (saved)
    u32 fifo_n_ = 0;
    void notify_free(unsigned path);
    bool path3_masked() const;
    /// Marks every waiting (and servable) path except `except` for a
    /// deferred notify_free.
    void queue_waiters(unsigned except = 0);
    /// Delivers the queued notifications (PATH1 first) unless a push() is
    /// in progress or a delivery is already running further up the stack.
    void flush_notify();
    u8 notify_mask_ = 0;        ///< bit n: path n gets notify_free; bit 0: the state hook (saved)
    unsigned push_depth_ = 0;   ///< push() nesting (0 between pushes)
    bool flushing_ = false;     ///< flush_notify is running
    void* free_self_ = nullptr;
    void (*free_fn_)(void*, unsigned) = nullptr;
    void* state_self_ = nullptr;
    void (*state_fn_)(void*) = nullptr;
    u64 prims_path_[4]{};
};

}  // namespace ps2::gs
