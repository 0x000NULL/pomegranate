// The GPU GS backend (M12, DECISIONS #111): `--gs gpu`. GS local memory
// lives in a Vulkan storage buffer and the work Gs hands over (gs_backend.h)
// runs as compute kernels, giving the same bits as the software GS - the
// ledger, regress and save states are unchanged by it.
//
// G2: host->local transfers and local->local copies run on the GPU; CRTC
// captures run on the GPU too (capture.comp over Crtc::layout, read back up
// to kCaptureLag frames later, #123; on the CPU through the reference code
// only when the frame is too large for a slot's region). The
// machine's GsMemory stays the mirror the rest of the emulator reads
// (downloads, save states, state_hash, the accessors). CLUT loads run where
// their source is current (clut_load): on the CPU mirror when the mirror
// holds the source and the CLUT, else on the GPU (clut.comp), whose CLUT
// then is the newest; a GPU draw reads a version of it copied for the
// prim, a CPU draw or sync() downloads it first. G3: draws run on the GPU
// (gpu/shaders/draw.comp) when the
// kernel covers the prim (every type) and its pixels can run in any
// order (GsThread's serial conditions: rows one to one in memory, frame,
// Z and texture pages apart), batched into one dispatch over 8x8 tiles
// with each tile's prims in kick order (flush_draws; the batch rules are
// draw.comp's header). A sprite or UV triangle that samples pages it
// writes runs there too when no pixel reads a word an earlier pixel of
// it writes (self_order_ok): it reads its texels from a snapshot of those
// pages taken before its batch, the page classes it sees mid-prim from a
// first-writer table or, when a test may stop writes, only where every
// class it could see gives the same notes. One whose pixels do read what
// earlier pixels wrote (God of War II's recursive blur, KH2's in-place
// rescales) runs alone in draw_wave.comp when self_order_walk proves a
// schedule - rows, columns or anti-diagonals, a barrier between levels -
// that gives every read the CPU's value (#124). Every other prim is drawn
// on the CPU by the Rasterizer; prims keep program order either way. A GPU
// draw's pixel and texel counts and cross-format reads come back at the
// next submit (flush) into Rasterizer::stats and GsMemory, its layout
// classes with its pages.
//
// Page ownership. Every 8 KB page is current on the CPU, on the GPU, or on
// both. A GPU op first uploads the pages it touches that only the CPU holds
// (their words and layout class), then its writes leave those pages newer
// on the GPU. A CPU op first downloads the pages it touches that are newer
// on the GPU (a draw its footprint, a capture the pages shown, a
// local->host transfer the pages it reads - sync_read, #131; sync() every
// page); a CLUT load whose source is newer on the GPU runs there. After a
// CPU draw the pages it may write count as newer on the CPU, and after
// sync() every page does: the emulator may change the mirror then (state
// load, reset). So whichever side runs an op sees memory as the one
// synchronous GS would - every result is the reference's.
//
// Exactness of the kernels. A transfer runs on the GPU only when its pixels
// map to distinct memory bits (no 2048 wrap, x inside the buffer width, page
// rows not wrapping the 4 MB: then pixel -> bits is one to one) and a copy
// also only when its source pages are not among its destination pages;
// anything else runs on the CPU (GsMemory's own loops, in their order).
//
// Everything is recorded on the emulation thread. G5: command buffers go to
// the queue without waiting (when a batch closes after kSubmitPrims prims, or
// a slot's staging, records or tile lists are full), round a ring of
// gpu::Context::kSlots, each with its own host regions; the emulation
// thread waits only when the CPU needs memory (to_cpu: a CPU draw, a
// capture, sync), and then for every submission. The draw counters
// come back at those waits, when the GPU is idle.
#pragma once
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "gpu/vk.h"
#include "gs/gs_backend.h"
#include "gs/gs_crtc.h"
#include "gs/gs_mem.h"
#include "gs/gs_pages.h"
#include "gs/gs_raster.h"
#include "gs/gs_raster_state.h"

namespace ps2::gs {

class GpuGs final : public GsBackend {
public:
    /// nullptr and `err` set when there is no usable Vulkan device.
    static std::unique_ptr<GpuGs> create(GsMemory& mem, Rasterizer& raster, std::string* err);
    ~GpuGs() override;
    GpuGs(const GpuGs&) = delete;
    GpuGs& operator=(const GpuGs&) = delete;

    void draw(const Prim& p, const GsRegs& regs, bool ok) override;
    void clut_load(u64 tex0, u64 texclut) override;
    void copy_local(u64 bitbltbuf, u64 trxpos, u64 trxreg) override;
    void image(const GsMemory::Trx& before, const GsMemory::Trx& after, std::span<const u8> bytes) override;
    void capture(const GsPriv& priv, bool odd_field, u64 index) override;
    void sync(u8 wait_tag = phase::GsWaitSync) override;
    void sync_read(const PageSet& pages, u8 wait_tag) override;
    bool take_capture(Frame& out, u64& index) override;
    u64 captures_in_flight() const override { return caps_.size(); }
    void wait_capture() override;

    const std::string& device_name() const { return vk_->device_name(); }
    /// The device was lost (a driver reset or update): GS memory on the GPU
    /// is gone, so nothing can continue exactly. Every later call does
    /// nothing; the frontend ends the game (H1, #146).
    bool lost() const { return lost_; }

    /// Host-side counters (bench --gs-stats).
    struct Diag {
        u64 gpu_images = 0, cpu_images = 0;  ///< transfer chunks by where they ran
        u64 gpu_copies = 0, cpu_copies = 0;
        u64 gpu_draws = 0, cpu_draws = 0;    ///< prims by where they ran (culled ones not counted)
        u64 batches = 0;                      ///< draw dispatches (each a batch of GPU prims)
        u64 tiles = 0, tile_prims = 0;        ///< workgroups dispatched, and the prims they walk
        u64 tex_prims = 0, nocross_prims = 0;  ///< textured GPU prims, and those that skip the cross check
        u64 chain = 0;                        ///< per batch, the most prims one tile walks (summed)
        u64 snap_draws = 0;                   ///< GPU prims sampling their own pages from a snapshot
        u64 selfo_pixels = 0;                 ///< pixels self_order_ok walked (each pass counted once)
        u64 selfo_hits = 0;                   ///< self_order_ok calls answered from its memo
        u64 wave_draws[3]{};  ///< prims drawn by draw_wave.comp in rows, columns, anti-diagonals (#124)
        u64 wave_steps = 0;   ///< their levels times their 256-pixel steps
        u64 wave_joined = 0;  ///< wave prims drawn in an earlier one's dispatch (#130)
        u64 bin_tested = 0;                   ///< tiles in the binned prims' boxes (flush_draws)
        u64 cpu_draw_why[4]{};  ///< CPU: kernel lacks the type, serial pixels, no shaderInt64, 64-bit range
        u64 serial_why[3]{};    ///< serial: frame/Z rows not one to one, frame meets Z, texture meets frame/Z
        u64 submits = 0;
        /// Submits by cause: a CPU draw, a CPU draw needing the GPU's CLUT, a
        /// CPU copy, a CPU transfer, a capture, sync(), staging full,
        /// records / bins / CLUT versions full, and (not waited for)
        /// kSubmitPrims recorded.
        u64 submit_why[9]{};
        u64 pages_up = 0, pages_down = 0;
        u64 pages_down_why[6]{};  ///< pages_down by submit_why's first six causes
        u64 gpu_cluts = 0, cpu_cluts = 0;  ///< CLUT loads by where they ran
        u64 gpu_captures = 0, cpu_captures = 0;  ///< captures by where they ran
        u64 clut_ups = 0, clut_downs = 0, clut_vers = 0;  ///< CLUT moves, and versions copied for draws
    };
    const Diag& diag() const { return diag_; }
    /// G5 diagnostics: GPU time by kind (bench --gs-stats); false if the
    /// device has no timestamps.
    enum GpuTimer : u32 { TDraw, TSnap, TUpload, TImage, TCopy, TDownload, TClut, TCapture, TWave, TCount };
    bool enable_timers() { return vk_->enable_timers(); }
    double gpu_ns(GpuTimer t) const { return vk_->gpu_ns(t); }

private:
    GpuGs(GsMemory& mem, Rasterizer& raster) : mem_(mem), raster_(raster) {}
    bool init(std::string* err);

    /// The command buffer, begun if it is not.
    void record();
    /// Queues what is recorded without waiting (G5) and moves to the next
    /// slot's host regions (staging, records, bins).
    void submit();
    /// submit(), then waits for every submission and folds the draw
    /// counters back (take_stats).
    void flush();
    /// The current slot's host regions, empty.
    void reset_slot();
    /// Every page newer on the GPU into the mirror (words and classes).
    void to_cpu();  ///< and the CLUT
    /// The pages of `need` newer on the GPU into the mirror (a CPU op
    /// touching only those), and with `clut` the CLUT if the GPU's is newer.
    void to_cpu(const PageSet& need, bool clut = false);
    /// The mirror's CLUT into the GPU's current one if the GPU's is stale.
    void clut_to_gpu();
    /// The word in cluts_ of a version of the current CLUT for the prim
    /// being recorded (copied once per slot and CLUT).
    u32 clut_version();
    /// Records uploads of the pages in `ps` the GPU does not hold.
    void to_gpu(const PageSet& ps);
    /// Room for `n` bytes in the staging buffer (flushing if it is full);
    /// returns the offset.
    u64 stage(u64 n);
    /// Records the open transfer's dispatch (chunks are coalesced until a
    /// different command, a different transfer or a full staging buffer).
    void flush_image();
    /// Draws `p` on the GPU if the kernel can (see the header); false: it
    /// must run on the CPU, with `written` the pages it may write,
    /// `touched` those plus the ones it may read, and `clut` whether it
    /// reads the CLUT.
    bool draw_gpu(const Prim& p, const GsRegs& regs, PageSet& written, PageSet& touched, bool& clut);
    /// The draw counters the last submit's kernels left in stats_, into
    /// Rasterizer::stats and GsMemory, then cleared.
    void take_stats();
    /// Records the open batch of GPU prims as one dispatch over its tiles.
    void flush_draws();
    /// Records one copy of the pages `ps` from `src` to the same offsets in
    /// `dst` (runs of pages as one region; the command buffer is open).
    void copy_pages(const PageSet& ps, const gpu::Buffer& src, const gpu::Buffer& dst);
    /// The layout classes page `p` may have (bit c: class c): exact unless
    /// a GPU draw may or may not have written the page since the mirror
    /// last held it.
    u16 classes_of(u32 p) const;
    /// Whether every page of `ps` may hold only classes in `ok` (bit c:
    /// class c): classes_of over the pages, a word at a time.
    bool classes_within(const PageSet& ps, u16 ok) const;
    /// The pages of `ps` newer on the GPU, written as layout class `cls`
    /// by at most some of their words.
    void newer_on_gpu(const PageSet& ps, u8 cls);
    /// Whether a prim that samples pages it writes can read its texels from
    /// a snapshot of them taken before it: no pixel reads a word an earlier
    /// pixel of the prim (in the CPU's order) writes. `tri` picks `tr`,
    /// else `sp`. With `tab`, also each page's first writer (DR_SNAP_TAB).
    /// Answered from memo_ when the same inputs came before (#122). When
    /// it fails, `waves` holds the schedules draw_wave.comp may draw the
    /// prim in (self_order_walk, #124).
    bool self_order_ok(const detail::State& st, bool zacc, bool tri, const Rasterizer::SpriteSetup& sp,
                       const Rasterizer::TriSetup& tr, std::vector<u32>* tab, u8& waves, PageSet& reads);
    /// self_order_ok's two passes over the pixels.
    bool self_order_walk(const detail::State& st, bool zacc, bool tri, const Rasterizer::SpriteSetup& sp,
                         const Rasterizer::TriSetup& tr, std::vector<u32>* tab, u8* waves, PageSet* reads);

    // M12 (DECISIONS #130): the open group of wave prims - consecutive
    // prims draw_wave.comp draws in one dispatch, in levels over their
    // union box. They share one frame, Z and texture buffer (so a page's
    // writers all leave one class), their boxes are disjoint, and either
    // every member is `sure` and they share one first-writer table whose
    // orders run on from member to member (DR_KBASE), or none needs one
    // (DR_NOCROSS). While a group is open the batch
    // is empty and batch_w_ / batch_r_ hold the group's pages, so whatever
    // must come after it calls flush_draws, which dispatches it first.
    struct WaveMember {
        detail::State st;
        bool zacc = false, tri = false;
        Rasterizer::SpriteSetup sp;
        Rasterizer::TriSetup tr;
        u32 base = 0;
        s64 x0 = 0, y0 = 0, x1 = 0, y1 = 0;
        std::vector<u32> tab;  ///< its own first-writer table (a table group)
    };
    static constexpr unsigned kWaveGroup = 16;              ///< draw_wave.comp's push constants
    static constexpr u64 kWaveGroupPixels = u64{1} << 18;  ///< bounds a group walk's cost
    std::vector<WaveMember> group_;
    u8 group_waves_ = 0;          ///< the schedules standing for the whole group
    u8 group_mode_ = 0;           ///< 2: every member `sure`, one first-writer table (DR_SNAP 2); 1: DR_NOCROSS
    u32 group_tab_at_ = 0;        ///< the group's table in bins_, plus one (written when it closes)
    u64 group_pixels_ = 0;        ///< the members' box pixels
    std::vector<u64> group_key_;  ///< the members' self_order_ok keys, each followed by its length
    struct GroupMemo {
        std::vector<u64> key;  ///< empty: unused
        u64 used = 0;          ///< memo_tick_ at its last use (LRU)
        u8 waves = 0;
    };
    static constexpr u32 kGroupMemo = 64;  ///< 16 sets of kMemoWays
    std::vector<GroupMemo> gmemo_;
    std::vector<u64> gkey_;         ///< scratch: the candidate group's key
    std::vector<u32> gtab_;         ///< scratch: the group's first-writer table
    std::vector<u32> posf_, posl_;  ///< group_walk: by word, x | y << 16 of the first / last writer
    /// Dispatches the open group, if any.
    void close_wave_group();
    /// The schedules standing for the open group with `m` appended, its key
    /// in gkey_ (0: none); memoized like self_order_ok.
    u8 group_order(const WaveMember& m);
    /// self_order_walk's schedule conditions over the open group plus `m`
    /// as one sequence in CPU order, levels a * x + b * y on the buffer.
    u8 group_walk(const WaveMember& m);

    GsMemory& mem_;
    Rasterizer& raster_;
    Crtc crtc_;
    std::unique_ptr<gpu::Context> vk_;
    gpu::Buffer vram_, classes_, lut_, staging_, readback_;
    gpu::Buffer recs_;   ///< draw records (draw_rec.h), host-visible, refilled after each submit
    std::vector<u32> rec_host_;  ///< the current slot's records as built, copied to recs_ by submit() (#133)
    gpu::Buffer stats_;  ///< the draw kernels' counters (draw_rec.h ST_*), host-visible
    gpu::Kernel upload_k_, copy_k_, draw_k_, clut_k_, wave_k_;
    /// The GPU's CLUT (clut.comp's layout): the current one, then per slot
    /// the versions recorded draws read. Where the newest CLUT is: both
    /// sides, the mirror only (the GPU's is stale) or the GPU only.
    gpu::Buffer cluts_;
    enum class ClutAt : u8 { Both, Cpu, Gpu };
    ClutAt clut_at_ = ClutAt::Cpu;
    u32 clut_ver_ = 0;       ///< the current CLUT's version in this slot, plus one; 0: none yet
    u32 clut_vers_used_ = 0;  ///< the next free version (absolute, in the current slot's region)
    u32 recs_used_ = 0;  ///< the next record (absolute: the slot's first plus those written since the last submit)
    u32 slot_prims_ = 0;  ///< GPU prims recorded since the last submit
    bool stats_dirty_ = false;
    // The open batch of GPU prims (draw.comp's header): their records and
    // tile boxes in kick order, the pages they write and read, and which
    // buffer (psm, base, width) wrote each written page.
    struct BatchPrim {
        u32 base;
        u16 tx0, ty0, tx1, ty1;
        s32 tri;  ///< its TriCull in batch_tri_, or -1
    };
    /// A triangle's edge functions in pixels, w_i = a x + b y + c (draw.comp's
    /// E_i(x * 16, y * 16) * sign), its bias and clipped box: a tile where
    /// some w_i < bias_i at all four corners of its pixels has no pixel of
    /// it (w is linear), and is not binned.
    struct TriCull {
        s64 a[3], b[3], c[3], bias[3];
        s64 x0, x1, y0, y1;
    };
    std::vector<BatchPrim> batch_;
    std::vector<TriCull> batch_tri_;
    PageSet batch_w_, batch_r_;
    /// The open batch's written pages by the buffer (psm, base, width)
    /// that wrote them: one each, or the batch would have closed (#133);
    /// and the page rows its prims cover, which must not wrap the 4 MB
    /// together (span_disjoint, as GsThread's surfaces; #144).
    struct SurfPages {
        u64 key;
        PageSet ps;
        u32 pr_lo, pr_hi;
    };
    std::vector<SurfPages> batch_surf_;
    u64 batch_entries_ = 0;       ///< tile entries of the open batch
    gpu::Buffer bins_;            ///< tile lists (draw_rec.h's Bins), host-visible, refilled after each submit
    u32 bins_used_ = 0;           ///< the next free word (absolute, in the current slot's region)
    std::vector<u32> tile_count_, tile_pos_, tile_list_;  ///< binning scratch (256 x 256 tiles)
    std::vector<u64> bin_hits_;   ///< binning: tile << 32 | record base, in kick order
    std::vector<u32> bin_words_;  ///< binning: tile headers then index, before the copy to bins_
    std::vector<VkBufferCopy> copy_regions_;  ///< copy_pages scratch
    // Prims sampling their own pages read texels and classes from snap_, a
    // copy of the batch's snapshot pages (and of every page class) taken
    // before the batch's dispatch.
    gpu::Buffer snap_;
    PageSet batch_snap_;
    /// By layout class c, the pages of gpu_newer_ that may hold class c
    /// (classes_of; a page outside gpu_newer_ is stale here, never read):
    /// sets, so a prim's pages are noted and checked a word at a time (#133).
    static constexpr u32 kClassBits = 16;
    PageSet gcls_[kClassBits];
#if defined(PS2EMU_CHECK)
    std::vector<u16> gcls_ref_;  ///< the same by page, as before #133: checked against gcls_
    u16 classes_ref(u32 p) const;
#endif
    std::vector<u64> ord_;   ///< self_order_ok: by word, generation << 32 | first writer's order
    std::vector<u32> ordl_;  ///< and the last writer's order (valid with ord_'s generation)
    u32 ord_gen_ = 0;
    std::vector<u32> snap_tab_;  ///< self_order_ok's first-writer table
    // self_order_ok's answers by every input it reads (#122): its result is
    // a function of the prim's registers and vertices alone, never of GS
    // memory, and post effects repeat the same prims every frame. Direct
    // mapped by a hash, the key compared in full. Derived, never saved.
    struct OrderMemo {
        std::vector<u64> key;  ///< empty: unused
        u64 used = 0;          ///< memo_tick_ at its last use (LRU)
        bool ok = false;
        u8 waves = 0;          ///< when not ok: self_order_walk's schedules
        PageSet reads;         ///< and the pages its texel taps read
        std::vector<u32> tab;  ///< the first-writer table (keys with a table)
    };
    static constexpr u32 kOrderMemo = 512;  ///< 128 sets of kMemoWays
    /// Both memos are set associative (#132): a set is picked by a hash of
    /// the key, its entries compared in full, the least recently used one
    /// replaced. Direct mapped, the ~60 keys a God of War II frame repeats
    /// collided every frame.
    static constexpr u32 kMemoWays = 4;
    u64 memo_tick_ = 0;
    std::vector<OrderMemo> memo_;
    std::vector<u64> memo_key_;  ///< scratch
    u32 lut_off_[8]{};  ///< per swizzle layout (swz::kLayouts), into lut_
    bool recording_ = false;
    bool lost_ = false;  ///< lost(); set by lose()
    /// Reports `err` once and turns the backend off (lost()).
    void lose(const std::string& err);
    u8 cause_ = 0;  ///< Diag::submit_why's index for the next submit
    u64 staged_ = 0;
    PageSet gpu_newer_;  ///< the GPU holds the newest data
    PageSet cpu_only_;   ///< the GPU's copy is stale
    // The open host->local transfer: its bytes staged at img_off_.
    bool img_open_ = false;
    GsMemory::Trx img_before_, img_after_;
    u64 img_off_ = 0, img_len_ = 0;
    PageSet img_dst_;
    // Captures in issue order. A GPU one (#123) is drawn into its slot's
    // region of cap_ and read back once that slot's submission is done:
    // when take_capture finds it done, wait_capture waits for it, or at the
    // latest before the slot is recorded again (reset_slot).
    struct Capture {
        Frame frame;
        u64 index = 0;
        bool pending = false;  ///< on the GPU, frame not read back yet
        u32 slot = 0;
    };
    std::deque<Capture> caps_;
    gpu::Kernel cap_k_;
    gpu::Buffer cap_;  ///< per slot kCapWords: the layout tables, then the frame
    CrtcLayout cap_layout_;
    /// Reads back the GPU captures of slot `s`, which must be done.
    void retire_slot_captures(u32 s);
    Diag diag_;
};

}  // namespace ps2::gs
