// GS threading (M7 lane T, DECISIONS #67): MachineConfig::gs_threads = N >= 1
// moves everything that touches GS local memory off the emulation thread.
//
// Emulation thread (Gs, Machine). The GS front end keeps every register -
// general, privileged, CSR events, the vertex queue, the transfer cursor -
// on the emulation thread, so SIGNAL/FINISH/LABEL, CSR/IMR and every other
// register read behave exactly as before (drawing is still "synchronous"
// as far as the guest can tell). What it hands over, in program order, is
// the work that reads or writes GS memory: primitive draws, host->local
// transfer bytes (the cursor already advanced by GsMemory::trx_write(store =
// false)), local->local copies, CLUT loads and CRTC captures. Guest-error
// counters of a prim are counted at the kick (Rasterizer::precheck), and
// RasterStats::prims there too, so a prim that cannot draw a pixel (precheck
// false, nothing inside the scissor, too few vertices) never leaves the
// emulation thread (M7 lane G). Before anything reads GS memory or the
// raster statistics - save/load state, state_hash, reset, Machine::run
// returning (summary, bench, frontends), the gs_mem()/raster() accessors -
// the emulation thread calls sync(), which returns once every command is
// done.
//
// Hand-over (lane G): a single-producer / single-consumer ring of fixed-size
// commands plus a byte ring for image data, published in groups with one
// atomic store; nobody takes a lock per command, and a side only sleeps
// (and is woken) after spinning dry. A draw carries only its Prim: the
// drawing context and the global registers it uses travel in a separate
// state command, sent only when they differ from the last one sent.
// Consecutive image chunks of one transfer are coalesced into one command.
//
// GS front thread. Executes the commands in order. A draw is decoded once
// (detail::decode_state, the CLUT decoded into a ring slot) and published as
// a job to N raster workers. The rows are dealt to L = 2N lanes (1 for
// N = 1): lane k holds the rows y with ((y >> kRowShift) % L) == k, and
// draws them for every job in job order; a worker takes whichever lane has
// jobs left and nobody holds (preferring the last one it held), so a slow
// or descheduled worker delays one lane, not a fixed share (lane G). Pixels in
// different rows never interact inside a buffer, so this is exact as long as
// the jobs in flight cannot see each other across rows. Dependencies are
// tracked per 8 KB page (lane G; lane T used one "epoch" of page sets
// emptied by full barriers): the last job writing each page (and which
// buffer it drew), the last job reading it as texture. A new job, transfer,
// copy, CLUT load or capture waits only until the workers are past the
// jobs it depends on - a texture read of a page some job writes (render to
// texture), a write to a page a job reads or another buffer writes, a
// capture of a page being drawn - which are usually long finished. A frame
// or Z buffer drawn by several jobs in flight must keep their rows apart in
// memory (a non-zero width, x inside it, the page rows spanned by the jobs
// in flight not wrapping the 4 MB), else the new job waits for the older
// ones. A prim that conflicts with itself (its texture or Z inside its own
// frame pages, or rows that alias) is drawn whole by the front after a full
// barrier (all workers idle).
//
// Order-dependent side state is merged in drawing order at each full
// barrier (sync, a serial prim): per-lane RasterStats are summed;
// cross-format reads go through per-lane GsMemory::CrossLogs whose first
// occurrences are ordered by (job, row, sequence) - the order a single pass
// visits them - before cross_seen_ / the log lines are updated (only the
// rasterizer notes cross-format reads, so a later merge sees the same
// firsts). Result: memory, page classes, CLUT state, every counter and the
// save state are the same for every N (tests/unit/gs_thread_test.cpp, the
// determinism ledger). Log lines of the gs channel from the GS thread are
// printed by the emulation thread at the next sync (their cycle stamp is
// that of the sync).
#pragma once
#include <atomic>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <span>
#include <thread>
#include <vector>

#include "common/phase.h"
#include "common/types.h"
#include "gs/gs_crtc.h"
#include "gs/gs_mem.h"
#include "gs/gs_raster.h"
#include "gs/gs_raster_state.h"
#include "gs/gs_state.h"

namespace ps2::gs {

class GsThread {
public:
    /// log2 of the rows per block dealt round-robin to the workers.
    static constexpr u32 kRowShift = 3;
    /// Global registers detail::decode_state reads besides the context.
    static constexpr unsigned kGlobalRegs = 7;

    /// Starts the front thread and `workers` (>= 1) raster workers drawing
    /// into `mem`; `raster.stats` receives the statistics (only read it
    /// after sync()).
    /// after sync()). `cmd_ring` / `byte_ring`: the hand-over ring sizes in
    /// commands / image bytes (tests shrink them to exercise wrap-around).
    GsThread(GsMemory& mem, Rasterizer& raster, unsigned workers, u64 cmd_ring = 16384, u64 byte_ring = u64{8} << 20);
    /// sync(), then joins every thread.
    ~GsThread();
    GsThread(const GsThread&) = delete;
    GsThread& operator=(const GsThread&) = delete;

    // --- emulation thread: commands in program order ------------------------------------

    /// A drawing kick; `ok` = Rasterizer::precheck's verdict (false: only
    /// counted in stats.prims). Counts stats.prims here.
    void draw(const Prim& p, const GsRegs& regs, bool ok);
    /// A TEX0/TEX2 write (GsMemory::clut_maybe_load).
    void clut_load(u64 tex0, u64 texclut);
    /// TRXDIR 2 (GsMemory::copy_local).
    void copy_local(u64 bitbltbuf, u64 trxpos, u64 trxreg);
    /// Host->local bytes: `before` is the transfer as it was before the
    /// caller advanced it over exactly `bytes`, `after` as it is now.
    void image(const GsMemory::Trx& before, const GsMemory::Trx& after, std::span<const u8> bytes);
    /// A CRTC readback of the memory as of this point (Crtc::readback with
    /// `priv`); collected in order with take_capture().
    void capture(const GsPriv& priv, bool odd_field, u64 index);
    /// Returns when every command so far is done: GS memory, the CLUT, the
    /// page classes, cross-format counters and raster.stats are final and
    /// the GS threads are idle until the next command. Prints the deferred
    /// gs log lines.
    /// `wait_tag` is the bench phase tag (common/phase.h) shown while waiting.
    void sync(u8 wait_tag = phase::GsWaitSync);

    /// The oldest finished capture, if any.
    bool take_capture(Frame& out, u64& index);
    /// Captures handed over and not yet taken.
    u64 captures_in_flight() const { return caps_issued_ - caps_taken_; }
    /// Blocks until the oldest capture in flight is finished.
    void wait_capture();

    unsigned workers() const { return static_cast<unsigned>(threads_.size()); }

    /// Why the front waited for the lanes (diagnostics; bench --gs-stats).
    enum WaitWhy : u8 {
        WaitTexture = 0,  ///< a texture page a job in flight writes (render to texture)
        WaitReadBy,       ///< writing a page a job in flight reads as texture
        WaitOtherBuf,     ///< writing a page a job in flight draws as another buffer
        WaitRows,         ///< same buffer, page rows of the jobs in flight no longer apart
        WaitEvict,        ///< a buffer slot reused (kSurfs)
        WaitClut,         ///< a CLUT load reading pages being drawn
        WaitCopy,         ///< a local->local copy
        WaitImage,        ///< a host->local transfer
        WaitCapture,      ///< a CRTC capture
        WaitClutSlot,     ///< a decoded-CLUT ring slot still in use
        WaitRing,         ///< the job ring full
        WaitSync,         ///< sync (barrier)
        WaitSerial,       ///< barrier before a serial prim
        WaitWhyCount
    };
    static constexpr const char* kWaitNames[WaitWhyCount] = {
        "texture", "read_by", "other_buf", "rows", "evict", "clut", "copy",
        "image", "capture", "clut_slot", "ring", "sync", "serial"};
    /// Why a prim was drawn serially (the first condition that held).
    enum SerialWhy : u8 { SerialFrameRows = 0, SerialZRows, SerialFrameZ, SerialTexFrame, SerialTexZ, SerialWhyCount };
    static constexpr const char* kSerialNames[SerialWhyCount] = {"frame_rows", "z_rows", "frame_z", "tex_frame",
                                                                 "tex_z"};

    /// Diagnostics (host-side only; read after sync()).
    struct Diag {
        u64 wait_why[WaitWhyCount]{};      ///< waits by reason (waits = their sum)
        u64 serial_why[SerialWhyCount]{};  ///< serial prims by reason
        u64 jobs = 0;      ///< prims published to the workers
        u64 serial = 0;    ///< prims drawn whole by the front
        u64 barriers = 0;  ///< waits for the workers to drain completely
        u64 waits = 0;     ///< waits for the workers to pass a dependency
        u64 empty = 0;     ///< prims with nothing inside the scissor (emulation thread)
        u64 states = 0;    ///< state commands (emulation thread)
        u64 cmds = 0;      ///< commands handed over (emulation thread)
    };
    Diag diag() const { return diag_; }

private:
    struct Cmd;
    struct Job;
    struct Lane;
    struct PageSet;
    struct Deps;

    /// Spin briefly, then block, until `ready()`; notify() wakes blocked
    /// waiters. Both sides use seq_cst atomics, so a waiter that decides to
    /// block either sees the new state or is woken.
    class Waiter {
    public:
        template <class Ready>
        void wait(Ready ready);
        void notify();

    private:
        std::mutex mu_;
        std::condition_variable cv_;
        std::atomic<int> sleepers_{0};
    };

    // Emulation side.
    Cmd& push(u8 kind);
    /// Makes every command pushed so far visible to the front thread.
    void publish_cmds();
    /// Publishes when enough has accumulated.
    void maybe_publish();

    // Front thread.
    void front_main();
    void exec(const Cmd& c);
    void exec_draw(const Cmd& c);
    /// Waits until every lane has finished all jobs with sequence < need.
    void wait_done(u64 need, WaitWhy why);
    u64 min_done() const;
    /// Waits for the workers to finish every published job, merges their
    /// statistics and cross-format logs.
    void barrier(WaitWhy why = WaitSync);
    void publish(Job& j);
    const u32* clut_slot(const detail::State& st);
    /// Waits for the jobs that write `pages_read` or read / write
    /// `pages_written` (a front-side access to GS memory).
    void clear_for(const PageSet* pages_read, const PageSet* pages_written, WaitWhy why);

    // Workers.
    void worker_main(unsigned k);

    GsMemory& mem_;
    Rasterizer& raster_;
    Crtc crtc_;

    // --- emulation thread -> front thread ------------------------------------------------
    const u64 cmd_cap_, byte_cap_;
    std::unique_ptr<Cmd[]> cmds_;   ///< ring of cmd_cap_
    std::unique_ptr<u8[]> bytes_;   ///< ring of byte_cap_ image bytes
    alignas(64) std::atomic<u64> cmd_pub_{0};   ///< commands published (emulation thread stores)
    alignas(64) std::atomic<u64> cmd_done_{0};  ///< commands executed (front stores)
    std::atomic<u64> bytes_done_{0};             ///< image bytes consumed (front stores)
    std::atomic<bool> stop_{false};
    Waiter cmd_wait_;    ///< the front waits for commands
    Waiter space_wait_;  ///< the emulation thread waits for ring space
    // Emulation-thread state.
    u64 head_ = 0;       ///< commands pushed
    u64 pub_head_ = 0;   ///< commands published
    u64 bhead_ = 0;      ///< image bytes written
    u64 unpub_bytes_ = 0;
    Cmd* open_img_ = nullptr;  ///< the last command, an unpublished image that may grow
    GsMemory::Trx img_after_;  ///< the transfer after open_img_'s bytes
    GsRegs::Ctx sent_ctx_[2]{};
    u64 sent_glob_[kGlobalRegs]{};
    bool sent_valid_[2] = {false, false};

    std::mutex done_mu_;
    std::condition_variable done_cv_;
    u64 sync_issued_ = 0;  ///< emulation thread
    u64 sync_done_ = 0;    ///< under done_mu_
    struct Capture {
        Frame frame;
        u64 index = 0;
    };
    std::deque<Capture> caps_;                 ///< finished, under done_mu_
    std::vector<GsMemory::CrossNote> notes_;   ///< deferred log lines, under done_mu_
    u64 caps_issued_ = 0, caps_taken_ = 0;     ///< emulation thread

    // --- front thread <-> workers ---------------------------------------------------------
    std::unique_ptr<Job[]> ring_;
    std::atomic<u64> pub_{0};           ///< jobs published
    std::atomic<bool> workers_stop_{false};
    Waiter work_;   ///< workers wait for jobs
    Waiter drain_;  ///< the front waits for workers
    std::vector<std::unique_ptr<Lane>> lanes_;
    std::vector<std::thread> threads_;  ///< raster workers
    std::thread front_;

    // Front-thread state.
    u64 seq_ = 0;       ///< next job sequence number (= pub_ as the front sees it)
    u64 min_done_ = 0;  ///< a lower bound of every lane's done count
    std::unique_ptr<Deps> deps_;
    std::unique_ptr<GsRegs> front_regs_;  ///< contexts + globals as of the command being executed
    std::unique_ptr<u32[]> clut_ring_;  ///< kClutSlots x 256 decoded entries
    std::vector<u64> clut_use_;         ///< last job seq using each slot (+1; 0 = never)
    unsigned clut_cur_ = 0;
    bool clut_valid_ = false;
    u64 clut_gen_ = 0;
    u32 clut_key_ = 0, clut_texa_ = 0;
    RasterStats front_stats_;
    GsMemory::CrossLog front_xlog_;
    std::vector<GsMemory::CrossNote> front_notes_;
    Diag diag_;
};

}  // namespace ps2::gs
