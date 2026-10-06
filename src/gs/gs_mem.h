// GS local memory (4 MB) with the per-format address swizzles, the
// transmission (BITBLT) packers and the CLUT buffer. Pure data: no
// scheduler, no bus, no rasterizer - lane M owns gs_mem.cpp and its tests.
//
// Organisation (ps2tek "GS Local Memory"): memory is 512 pages of 8 KB;
// a page is 32 blocks of 256 bytes; a block is 4 columns of 64 bytes. Each
// pixel format arranges pixels inside a page (page size in pixels: CT32/
// CT24/Z32/Z24 64x32, CT16/CT16S/Z16/Z16S 64x64, T8 128x64, T4 128x128),
// blocks inside a page, and pixels inside a block/column by its own
// tables - data with a citation each in gs/gs_swizzle_tables.h. T8H/T4HL/
// T4HH use the CT32 layout and live in bits 31..24 / 27..24 / 31..28 of the
// 32-bit word, so they alias CT24's unused byte.
//
// Addressing parameters (all from guest registers, all untrusted):
//   bp  block pointer (256-byte units, 0..16383); a page-aligned base is
//       bp % 32 == 0 but any bp is legal (it is added to the block number
//       from the page table, wrapping at 4 MB).
//   bw  buffer width in 64-pixel units (0 is legal and means "width 0":
//       every row aliases row 0 - hardware behaviour, TODO(verify)).
//   x,y pixel coordinates inside the buffer (any u32; wrap per the format's
//       page arithmetic, never out of the 4 MB).
// Everything wraps inside the 4 MB; nothing here can index out of range.
#pragma once
#include <atomic>
#include <span>
#include <vector>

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

    // --- precomputed addressing (M7 fast path) ------------------------------------------
    //
    // The same word / shift / width as locate() (tests/unit/gs_mem_test.cpp
    // checks every format against it), with the per-format swizzle folded
    // into one in-page lookup table: for loops that touch many pixels of
    // one buffer (the rasterizer, transfers, CRTC scanout). Derived data
    // only - nothing here is saved.

    /// Where a pixel lives: word index (already wrapped into the 4 MB) and
    /// the pixel's bit shift inside that word.
    struct Where {
        u32 word = 0;
        u32 shift = 0;
    };
    /// Addressing of one (psm, bp, bw) buffer.
    struct Swz {
        const u16* lut = nullptr;  ///< in-page ((py << pw_log) | px) -> word in page | shift << 11
        u32 pw_log = 0, ph_log = 0;
        u32 ppr = 0;     ///< pages per buffer row
        u32 base = 0;    ///< bp * 64 (words)
        u32 mask = 0;    ///< the pixel's value mask (0 = invalid psm: reads 0, writes nothing)
        u32 xshift = 0;  ///< added to the table shift (T8H 24, T4HL 24, T4HH 28)
        u32 psm = 0;
        u8 cls = 0;  ///< layout class (page_class_)
        bool valid() const { return mask != 0; }
        /// at() in two halves: the row part (per y) and the column part, for
        /// loops that fetch several pixels of one row. psm must be valid.
        struct Row {
            u32 base;  ///< base + page row offset (words)
            u32 lut;   ///< in-page row offset into the table
        };
        Row row(u32 y) const {
            return {base + (((y >> ph_log) * ppr) << 11), (y & ((1u << ph_log) - 1u)) << pw_log};
        }
        struct Col {
            u32 off;  ///< page column offset (words)
            u32 lut;  ///< in-page column index into the table
        };
        Col col(u32 x) const { return {(x >> pw_log) << 11, x & ((1u << pw_log) - 1u)}; }
        Where at(Row r, Col c) const {
            const u32 e = lut[r.lut | c.lut];
            return {(r.base + c.off + (e & 0x7FFu)) & (kWords - 1u), (e >> 11) + xshift};
        }
        Where at(Row r, u32 x) const { return at(r, col(x)); }
        Where at(u32 x, u32 y) const { return at(row(y), x); }
    };
    static Swz swz(u32 psm, u32 bp, u32 bw);

    /// read()/write()/read_tex() through a Swz (same results and side effects).
    u32 get(const Swz& s, Where w) const { return (words_[w.word] >> w.shift) & s.mask; }
    void put(const Swz& s, Where w, u32 v) {
        // Relaxed atomic (a plain byte store on every target): GS raster
        // workers (gs_thread.h) drawing different rows of one buffer may
        // stamp the same page with the same class at the same time.
        std::atomic_ref<u8>(page_class_[w.word >> 11]).store(s.cls, std::memory_order_relaxed);
        const u32 m = s.mask << w.shift;
        words_[w.word] = (words_[w.word] & ~m) | ((v << w.shift) & m);
    }
    u32 read(const Swz& s, u32 x, u32 y) const { return s.valid() ? get(s, s.at(x, y)) : 0u; }
    void write(const Swz& s, u32 x, u32 y, u32 v) {
        if (s.valid()) put(s, s.at(x, y), v);
    }
    /// A page's layout class by a relaxed atomic load (a plain byte load on
    /// every target), for readers that may look at pages other GS raster
    /// lanes are stamping (the span path's conservative texture interval,
    /// gs_raster.cpp Pipe::begin).
    u8 class_at(u32 page) {
        return std::atomic_ref<u8>(page_class_[page & (kPages - 1u)]).load(std::memory_order_relaxed);
    }
    u32 read_tex(const Swz& s, u32 x, u32 y) { return s.valid() ? read_tex(s, s.at(x, y)) : 0u; }
    /// psm must be valid.
    u32 read_tex(const Swz& s, Where w) {
        const u8 was = page_class_[w.word >> 11];
        if (was != 0 && was != s.cls) [[unlikely]]
            note_cross(w.word >> 11, was, s.cls, s.psm);
        return get(s, w);
    }

    // --- cross-format reads from GS raster workers (M7 lane T) ------------------------------
    //
    // A worker drawing some rows of a prim records its cross-format reads in
    // its own CrossLog instead of the counters above; merge_cross() then
    // applies every worker's log exactly as the reads would have been counted
    // one at a time in drawing order (prims in order, rows top to bottom,
    // pixels left to right): the count is a sum, and the first occurrence of
    // each (from, to) pair is the one with the smallest (job, y, seq).

    /// Where a cross-format read happened: its order key and the log line.
    struct CrossNote {
        u64 job = 0;  ///< GS job sequence number (GsThread)
        s32 y = 0;    ///< pixel row
        u32 seq = 0;  ///< the worker's note counter (orders the notes of one row)
        u32 page = 0;
        u8 was = 0;
        u32 psm = 0;
    };
    /// (from, to) layout-class pairs: 8 classes x 8.
    static constexpr unsigned kCrossPairs = 64;
    struct CrossLog {
        u64 reads = 0;
        u64 seen = 0;  ///< pair bits noted since the last merge
        u64 job = 0;   ///< the job being drawn (set by the GS thread)
        s32 y = 0;     ///< the row being drawn (set by the rasterizer)
        u32 seq = 0;
        CrossNote first[kCrossPairs];  ///< by pair bit, valid where `seen` has the bit
    };
    /// read_tex() noting into `log` (nullptr: the counters above, at once).
    u32 read_tex(const Swz& s, Where w, CrossLog* log) {
        const u8 was = page_class_[w.word >> 11];
        if (was != 0 && was != s.cls) [[unlikely]] {
            if (log)
                note_cross_log(*log, w.word >> 11, was, s.cls, s.psm);
            else
                note_cross(w.word >> 11, was, s.cls, s.psm);
        }
        return get(s, w);
    }
    /// M9: read_tex(s, w, log)'s bookkeeping alone, for the rasterizer's
    /// span path that reads the texel words itself: `was` is
    /// page_class(w.word >> 11) at the time of the read.
    void note_tex(const Swz& s, u32 word, u8 was, CrossLog* log) {
        if (was != 0 && was != s.cls) {
            if (log)
                note_cross_log(*log, word >> 11, was, s.cls, s.psm);
            else
                note_cross(word >> 11, was, s.cls, s.psm);
        }
    }
    /// The layout class last written to each 8 KB page (kPages of them).
    const u8* page_classes() const { return page_class_; }
    /// M12: a GS backend that drew a page elsewhere (the GPU) hands back the
    /// class its writes left there.
    void set_page_class(u32 page, u8 cls) { page_class_[page & (kPages - 1u)] = cls; }
    /// M9: true when a read by class `cls` of a page of class `was` (both
    /// nonzero, different) would only be counted: its (from, to) pair was
    /// already noted where the read would go (`log`, or the counters here).
    bool cross_noted(u8 was, u8 cls, const CrossLog* log) const {
        const u64 bit = u64{1} << ((was - 1u) * 8u + (cls - 1u));
        return ((log ? log->seen : cross_seen_) & bit) != 0;
    }
    /// `n` such reads at once: exactly what n note_tex() calls count then.
    void count_cross(u64 n, CrossLog* log) {
        if (log) {
            log->reads += n;
            log->seq += static_cast<u32>(n);
        } else {
            cross_reads_ += n;
        }
    }
    /// Applies `n` worker logs (and clears them). The first occurrences that
    /// are new are appended to `out` in drawing order when `out` is given
    /// (the caller logs them later with log_cross, from the emulation
    /// thread), else logged at once.
    void merge_cross(CrossLog* const* logs, unsigned n, std::vector<CrossNote>* out);
    /// The "cross-format texture read" log line of one first occurrence.
    static void log_cross(const CrossNote& c);

    /// Changes whenever the CLUT buffer may have changed (a load, reset, a
    /// state load); globally unique, so caches keyed on it never confuse two
    /// GsMemory instances. Derived, not saved.
    u64 clut_generation() const { return clut_gen_; }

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
    /// store = false only advances `t` (the byte count and the cursor never
    /// depend on memory): with a GS thread the emulation side answers the
    /// GIF at once and hands the bytes over (GsThread::image).
    size_t trx_write(Trx& t, std::span<const u8> data, bool store = true);
    /// Local->host: fills up to out.size() bytes, returns how many.
    size_t trx_read(Trx& t, std::span<u8> out) const;
    /// M8: bytes of the local->host stream trx_read has still to hand out
    /// (the pixels after the cursor in stream packing, plus a split pixel).
    static u64 trx_left(const Trx& t);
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
    /// clut_maybe_load in two halves (M12, the GPU GS loads on the GPU):
    /// the CLD decision, which updates CBP0/CBP1 and returns whether a load
    /// happens (then the CLUT generation changes), and the load itself.
    bool clut_decide(u64 tex0);
    void clut_fill(u64 tex0, u64 texclut);
    /// The CLUT buffer's 512 halfwords (entry layout: clut_entry), and a
    /// store of all of them (a copy loaded elsewhere; bumps the generation).
    const u16* clut_halfwords() const { return clut_; }
    void set_clut(const u16* halfwords);
    /// The raw CLUT entry for texel index `index` (0..255 for T8, 0..15 for
    /// T4) with the entry offset CSA applied (T4 only, CSA*16): 32-bit colour
    /// for CPSM CT32, 16-bit ABGR1555 (low 16 bits) for CT16/CT16S.
    u32 clut_entry(u32 cpsm, u32 csa, u32 index) const;

    void serialize(Stream& s);  ///< "GSMM" v2 (4 MB + CLUT + CBP0/1 + cross-format tracking, pair mask saved folded to 32 bits)

private:
    static constexpr u32 kPages = 512;
    void note_cross(u32 page, u8 was, u8 now, u32 psm);  ///< counts (and logs once) a cross-format read
    static void note_cross_log(CrossLog& log, u32 page, u8 was, u8 now, u32 psm);
    void bump_clut_gen();
    u32* words_;  ///< kWords, heap-allocated (4 MB)
    u16 clut_[kClutHalfwords]{};
    u32 cbp0_ = 0, cbp1_ = 0;
    /// Layout class of the last write per 8 KB page (0 = never written).
    u8 page_class_[kPages]{};
    u64 cross_reads_ = 0;
    u64 cross_seen_ = 0;  ///< (from, to) class pairs already logged, one bit each
    u64 clut_gen_ = 0;    ///< see clut_generation(); not saved
};

}  // namespace ps2::gs
