// The GS front end (lane G): general-register writes arriving from the GIF
// (A+D, PACKED/REGLIST decode, HWREG), the vertex queue and drawing kick,
// host<->local transfers, and the privileged register block at
// 0x12000000-0x12001FFF (as an MmioHandler on the three EE aliases).
//
// Vertex queue (ps2tek "GS Primitives"): XYZ2/XYZF2 latch a vertex from the
// current RGBAQ/ST/UV/FOG/Q and kick when the queue holds enough vertices
// for the primitive (point 1, line 2, line strip 2 then 1 per vertex,
// triangle 3, strip 3 then 1, fan 3 then 1 keeping vertex 0, sprite 2).
// XYZ3/XYZF3 latch without kicking. A PRIM write resets the queue. The
// attributes in effect are PRIM's (PRMODECONT.AC = 1) or PRMODE's (AC = 0);
// the primitive TYPE always comes from PRIM. PRIM type 7 is counted and
// drawn as nothing. Strips/fans reach the rasterizer as independent
// LINE/TRIANGLE prims.
//
// Transfers: a TRXDIR write starts BITBLTBUF/TRXPOS/TRXREG as
// GsMemory::Trx (dir 0 host->local fed by image_write; 2 local->local done
// at once; 1 local->host completes immediately as a counted STUB unless a
// test needs data; 3 cancels).
//
// Privileged registers (ee_regs.h ee::gs): PMODE..BGCOLOR store and read
// back. CSR:
//   * SIGNAL/FINISH/HSINT/VSINT/EDWINT are set by the GS and cleared by
//     writing 1 (csr::EVENT_MASK);
//   * RESET (bit 9) resets the drawing state (general registers, queue,
//     transfer) but not local memory or the display registers,
//     TODO(verify) exact extent;
//   * FLUSH (bit 8) is accepted and reads 0 (drawing is synchronous);
//   * FIELD (bit 13) / NFIELD (bit 12) follow the vblank field parity;
//   * FIFO (15..14) reads "empty" (1);
//   * REV (23..16) / ID (31..24) read kCsrRevId. Disgaea's
//     sceGsResetGraph stores REV and its PutDispEnv takes a different
//     register path when REV == 1, so REV must not be 1 (TODO(verify)
//     the real value).
// IMR: bits 8..12 mask SIGNAL..EDWINT; bits 13/14 read as written.
// The GS interrupt (EE INTC line 0) is raised when an event bit becomes set
// while its IMR bit is clear (edge into the INTC's latch), and when an IMR
// write unmasks an already-set event.
// SIGNAL (reg 0x60): SIGLBLID.SIGID = (SIGID & ~IDMSK) | (ID & IDMSK),
// set CSR.SIGNAL; FINISH (0x61): set CSR.FINISH (drawing is synchronous, so
// at once); LABEL (0x62): LBLID updated the same way, no event.
#pragma once
#include <span>

#include "common/bus.h"
#include "common/types.h"
#include "gs/gs_mem.h"
#include "gs/gs_state.h"

namespace ps2 {
class Stream;
}

namespace ps2::ee {
class Intc;
}

namespace ps2::gs {

class Rasterizer;
class GsThread;

class Gs final : public MmioHandler {
public:
    /// CSR bits 31..16 (ID 0x55, REV 0x1B), TODO(verify): chosen, not
    /// pinned by ps2tek/psdevwiki; REV only has to be != 1 (see above).
    static constexpr u64 kCsrRevId = 0x551Bull << 16;

    Gs(GsMemory& mem, Rasterizer& raster, ee::Intc& intc);

    /// M7 (lane T): hand the work that touches GS memory (draws, transfers,
    /// copies, CLUT loads) to a GS thread instead of doing it here; every
    /// register stays on this side (gs_thread.h). nullptr = synchronous.
    /// Construction-time wiring, not saved.
    void set_async(GsThread* t) { async_ = t; }

    void reset();  ///< power-on: general + privileged registers, queue, transfer

    // --- GIF side ------------------------------------------------------------------------

    /// A general-register write (A+D, REGLIST, PACKED after decode, or a
    /// direct call). `reg` outside 0x00..0x63 or a hole in the map addresses
    /// no register: the write is a no-op (hardware), logged once per address
    /// and counted under the informational Cat::gs_undef.
    void write_reg(u32 reg, u64 value);
    /// PACKED ST writes the internal Q as well (GsRegs::q); the GIF calls
    /// this for that descriptor. Also called with 1.0f at each GIFtag.
    void set_q(u32 q_bits) { regs_.q = q_bits; }
    /// Host->local data (IMAGE mode quadwords, HWREG doublewords as bytes).
    /// Returns bytes consumed; data beyond the end of the transfer region is
    /// dropped by the caller (logged once).
    size_t image_write(std::span<const u8> bytes);
    bool trx_active() const { return trx_.active && trx_.dir == 0; }

    // --- privileged registers -----------------------------------------------------------

    /// map_mmio(0x12000000 | seg, 0x2000, this) for seg in {0, 0x8.., 0xA..}.
    void attach(EeBus& bus);
    u64 read(u32 phys, unsigned bytes) override;
    void write(u32 phys, unsigned bytes, u64 value) override;
    const char* name() const override { return "gs.priv"; }

    /// Current CSR as the EE reads it (events, FIELD/NFIELD, FIFO, REV/ID).
    u64 csr() const;
    u64 imr() const { return priv_.imr; }
    /// The HLE kernel's GsPutIMR.
    void put_imr(u64 v);

    // --- timing hooks (Machine / VblankSource) ------------------------------------------

    /// VBLANK start of field `field`: FIELD/NFIELD = field parity, set
    /// CSR.VSINT (-> GS interrupt unless IMR.VSMSK).
    void on_vblank_start(u64 field);
    void on_vblank_end(u64 field);

    const GsRegs& regs() const { return regs_; }
    /// Primitives handed to the rasterizer since reset (statistic, not saved).
    u64 prims_drawn() const { return prims_drawn_; }
    const GsPriv& priv() const { return priv_; }
    GsMemory& mem() { return mem_; }
    const GsMemory& mem() const { return mem_; }

    void serialize(Stream& s);  ///< "GS  " v1 (+ GSRG, GSPR, GSTX sections)

private:
    void set_events(u64 bits);  ///< CSR |= bits, raise the GS line if unmasked
    void vertex_kick(bool draw);

    GsMemory& mem_;
    Rasterizer& raster_;
    ee::Intc& intc_;
    GsThread* async_ = nullptr;
    GsRegs regs_;
    GsPriv priv_;
    GsMemory::Trx trx_;

    // Vertex queue: up to 3 latched vertices of the current primitive plus
    // the strip/fan position.
    Vertex queue_[3];
    unsigned queued_ = 0;
    unsigned strip_n_ = 0;  ///< vertices seen since PRIM (strips/fans)
    u64 prims_drawn_ = 0;
    /// Undefined register addresses already logged (diagnostic, not saved).
    u8 undef_seen_[32]{};
};

}  // namespace ps2::gs
