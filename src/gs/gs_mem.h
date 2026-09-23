// GS local memory (4 MB) with the per-format address swizzles, the
// transmission (BITBLT) packers and the CLUT buffer. Pure data: no
// scheduler, no bus, no rasterizer - lane M owns gs_mem.cpp and its tests.
//
// Organisation (ps2tek "GS Local Memory"): memory is 512 pages of 8 KB;
// a page is 32 blocks of 256 bytes; a block is 4 columns of 64 bytes. Each
// pixel format arranges pixels inside a page (page size in pixels: CT32/
// CT24/Z32/Z24 64x32, CT16/CT16S/Z16/Z16S 64x64, T8 128x64, T4 128x128),
// blocks inside a page, and pixels inside a block/column by its own
// tables. T8H/T4HL/T4HH use the CT32 layout and live in bits 31..24 /
// 27..24 / 31..28 of the 32-bit word, so they alias CT24's unused byte.
//
// Addressing parameters (all from guest registers, all untrusted):
//   bp  block pointer (256-byte units, 0..16383); a page-aligned base is
//       bp % 32 == 0 but any bp is legal (the block index is added
//       inside the page table order, wrapping at 4 MB).
//   bw  buffer width in 64-pixel units (0 is legal and means "width 0":
//       every row aliases row 0 - hardware behaviour, TODO(verify)).
//   x,y pixel coordinates inside the buffer (any u32; wrap per the format's
//       page arithmetic, never out of the 4 MB).
// Everything wraps inside the 4 MB; nothing here can index out of range.
#pragma once
#include <span>

#include "common/types.h"
#include "gs/gs_state.h"

namespace ps2 {
class Stream;
}

namespace ps2::gs {

class GsMemory {
public:
    static constexpr u32 kBytes = 4u * 1024u * 1024u;
    static constexpr u32 kWords = kBytes / 4u;
    static constexpr u32 kClutHalfwords = 512;  ///< 1 KB CLUT buffer

    GsMemory();
    ~GsMemory();
    GsMemory(const GsMemory&) = delete;
    GsMemory& operator=(const GsMemory&) = delete;

    void reset();  ///< zero memory, CLUT, CBP0/CBP1

    /// Raw 32-bit words (little-endian host order, word i = bytes 4i..4i+3).
    u32* words() { return words_; }
    const u32* words() const { return words_; }

    // --- per-pixel access ---------------------------------------------------------------

    /// Where pixel (x, y) of a `psm` buffer lives: word index into words(),
    /// bit shift of the pixel inside that word, and its width in bits
    /// (32, 24, 16, 8 or 4). CT24/Z24 report 24 at shift 0.
    struct Loc {
        u32 word = 0;
        u8 shift = 0;
        u8 bits = 0;
    };
    /// psm must be psm::valid(); an invalid psm returns {0, 0, 0}.
    static Loc locate(u32 psm, u32 bp, u32 bw, u32 x, u32 y);

    /// The pixel's raw value right-aligned (CT32 ABGR8888 as R in bits 7..0;
    /// CT16 as ABGR1555; T8 index; Z value ...). 0 for an invalid psm.
    u32 read(u32 psm, u32 bp, u32 bw, u32 x, u32 y) const;
    /// Stores the low `bits` of `v`, leaving the word's other bits alone
    /// (CT24/Z24 keep bits 31..24; T8H/T4HL/T4HH keep the rest). No-op for an
    /// invalid psm.
    void write(u32 psm, u32 bp, u32 bw, u32 x, u32 y, u32 v);
    /// read() for texture sampling (M6, DECISIONS #57b): also counts a
    /// cross-format read - the texel's 8 KB page was last written with a
    /// different memory layout (e.g. drawn as CT32, sampled as T8), which is
    /// exactly where the unverified swizzle tables (#47) become visible.
    /// T8H/T4HL/T4HH count as the 32-bit layout they live in.
    u32 read_tex(u32 psm, u32 bp, u32 bw, u32 x, u32 y);
    u64 cross_format_reads() const { return cross_reads_; }

    // --- transmission (BITBLTBUF / TRXPOS / TRXREG / TRXDIR) ------------------------------

    /// One host<->local transfer in progress. Pixel order is row-major from
    /// (x0, y0), width w, height h; the GS walks it left to right, top to
    /// bottom (TRXPOS.DIR only affects local->local).
    struct Trx {
        bool active = false;
        u32 dir = 0;  ///< 0 host->local, 1 local->host
        u32 psm = 0, bp = 0, bw = 0;
        u32 x0 = 0, y0 = 0, w = 0, h = 0;
        u32 x = 0, y = 0;  ///< cursor relative to (x0, y0)
        /// Bytes of a pixel split across pushes (CT24 streams are 3 bytes
        /// per pixel; T4 is two pixels per byte, low nibble first).
        u8 carry[8]{};
        u32 carry_n = 0;
        void serialize(Stream& s);  ///< "GSTX" v1
    };

    /// Starts a transfer from raw register values. dir 0 uses the D* half of
    /// BITBLTBUF and TRXPOS.DSAX/DSAY, dir 1 the S* half. Returns false
    /// (and leaves `t` inactive) for an invalid psm or a zero-sized region;
    /// the caller counts that.
    static bool trx_begin(Trx& t, u32 dir, u64 bitbltbuf, u64 trxpos, u64 trxreg);
    /// Host->local: consumes up to data.size() bytes of the IMAGE/HWREG
    /// stream, returns how many were consumed (all of them unless the
    /// region completed first; the rest of the qword is discarded by the
    /// caller). Sets t.active = false when the region is complete.
    size_t trx_write(Trx& t, std::span<const u8> data);
    /// Local->host: fills up to out.size() bytes, returns how many.
    size_t trx_read(Trx& t, std::span<u8> out) const;
    /// TRXDIR = 2: a local->local copy, done at once (TRXPOS.DIR order,
    /// source and destination formats from BITBLTBUF; mismatched formats
    /// copy raw values of the destination's width, TODO(verify)).
    void copy_local(u64 bitbltbuf, u64 trxpos, u64 trxreg);

    // --- CLUT ---------------------------------------------------------------------------

    /// Applies TEX0.CLD (0 no load; 1 load; 2 load, CBP0 = CBP; 3 load,
    /// CBP1 = CBP; 4 load if CBP != CBP0, then CBP0 = CBP; 5 load if
    /// CBP != CBP1, then CBP1 = CBP) for a TEX0_n / TEX2_n write. Only
    /// T8/T4/T8H/T4HL/T4HH textures load. CSM1 loads 256 (T8*) or 16 (T4*)
    /// entries from the CPSM buffer at CBP with the CSM1 swizzle; CSM2 loads
    /// a line from TEXCLUT (CBW/COU/COV) as CT16. Returns true if it loaded.
    bool clut_maybe_load(u64 tex0, u64 texclut);
    /// The raw CLUT entry for texel index `index` (0..255 for T8, 0..15 for
    /// T4) with the entry offset CSA applied (T4 only, CSA*16): 32-bit colour
    /// for CPSM CT32, 16-bit ABGR1555 (low 16 bits) for CT16/CT16S.
    u32 clut_entry(u32 cpsm, u32 csa, u32 index) const;

    void serialize(Stream& s);  ///< "GSMM" v1 (4 MB + CLUT + CBP0/1)

private:
    static constexpr u32 kPages = 512;
    u32* words_;  ///< kWords, heap-allocated (4 MB)
    u16 clut_[kClutHalfwords]{};
    u32 cbp0_ = 0, cbp1_ = 0;
    /// Layout class of the last write per 8 KB page (0 = never written).
    u8 page_class_[kPages]{};
    u64 cross_reads_ = 0;
    u32 cross_seen_ = 0;  ///< (from, to) class pairs already logged, one bit each
};

}  // namespace ps2::gs
