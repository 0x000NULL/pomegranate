// GS threading (M7 lane T, DECISIONS #67): MachineConfig::gs_threads = N >= 1
// moves everything that touches GS local memory off the emulation thread.
//
// Emulation thread (Gs, Machine). The GS front end keeps every register -
// general, privileged, CSR events, the vertex queue, the transfer cursor -
// on the emulation thread, so SIGNAL/FINISH/LABEL, CSR/IMR and every other
// register read behave exactly as before (drawing is still "synchronous"
// as far as the guest can tell). What it hands over, in program order, is
// the work that reads or writes GS memory: primitive draws (with a copy of
// the registers they use), host->local transfer bytes (the cursor already
// advanced by GsMemory::trx_write(store = false)), local->local copies,
// CLUT loads and CRTC captures. Guest-error counters of a prim are counted
// at the kick (Rasterizer::precheck), so g_counters is only ever touched by
// the emulation thread. Before anything reads GS memory or the raster
// statistics - save/load state, state_hash, reset, Machine::run returning
// (summary, bench, frontends), the gs_mem()/raster() accessors - the
// emulation thread calls sync(), which returns once every command is done.
//
// GS front thread. Executes the commands in order. A draw is decoded once
// (detail::decode_state, the CLUT decoded into a ring slot) and published as
// a job to N raster workers; worker k draws only the rows y with
// ((y >> kRowShift) % N) == k of every job, in job order. Pixels in
// different rows never interact inside a buffer, so this is exact as long as
// the jobs in flight cannot see each other across rows. The front keeps an
// "epoch" of what the in-flight jobs touch (8 KB page sets: pages owned by
// each frame/Z buffer, pages read as texture) and waits for the workers to
// drain (a barrier) before anything that could: a texture read of a page
// written in the epoch (render to texture), a buffer write to a page read or
// owned by another buffer, a buffer whose rows could alias in memory (FBW 0,
// x beyond the buffer width, a row span that wraps the 4 MB). A prim that
// conflicts with itself (its texture or Z inside its own frame pages) is
// drawn whole by the front after a barrier. Transfers, copies and CLUT
// loads run on the front at once when their pages are clear of the epoch,
// else after a barrier; captures always after a barrier.
//
// Order-dependent side state is merged in drawing order at each barrier:
// per-worker RasterStats are summed; cross-format reads go through
// per-worker GsMemory::CrossLogs whose first occurrences are ordered by
// (job, row, sequence) - the order a single pass visits them - before
// cross_seen_ / the log lines are updated. Result: memory, page classes,
// CLUT state, every counter and the save state are the same for every N
// (tests/unit/gs_thread_test.cpp, the determinism ledger). Log lines of the
// gs channel from the GS thread are printed by the emulation thread at the
// next sync (their cycle stamp is that of the sync).
#pragma once
#include <atomic>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <span>
#include <thread>
#include <vector>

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

    /// Starts the front thread and `workers` (>= 1) raster workers drawing
    /// into `mem`; `raster.stats` receives the statistics (only read it
    /// after sync()).
    GsThread(GsMemory& mem, Rasterizer& raster, unsigned workers);
    /// sync(), then joins every thread.
    ~GsThread();
    GsThread(const GsThread&) = delete;
    GsThread& operator=(const GsThread&) = delete;

    // --- emulation thread: commands in program order ------------------------------------

    /// A drawing kick; `ok` = Rasterizer::precheck's verdict (false: only
    /// counted in stats.prims).
    void draw(const Prim& p, const GsRegs& regs, bool ok);
    /// A TEX0/TEX2 write (GsMemory::clut_maybe_load).
    void clut_load(u64 tex0, u64 texclut);
    /// TRXDIR 2 (GsMemory::copy_local).
    void copy_local(u64 bitbltbuf, u64 trxpos, u64 trxreg);
    /// Host->local bytes: `before` is the transfer as it was before the
    /// caller advanced it over exactly `bytes`.
    void image(const GsMemory::Trx& before, std::span<const u8> bytes);
    /// A CRTC readback of the memory as of this point (Crtc::readback with
    /// `priv`); collected in order with take_capture().
    void capture(const GsPriv& priv, bool odd_field, u64 index);
    /// Returns when every command so far is done: GS memory, the CLUT, the
    /// page classes, cross-format counters and raster.stats are final and
    /// the GS threads are idle until the next command. Prints the deferred
    /// gs log lines.
    void sync();

    /// The oldest finished capture, if any.
    bool take_capture(Frame& out, u64& index);
    /// Captures handed over and not yet taken.
    u64 captures_in_flight() const { return caps_issued_ - caps_taken_; }
    /// Blocks until the oldest capture in flight is finished.
    void wait_capture();

    unsigned workers() const { return static_cast<unsigned>(workers_.size()); }

    /// Diagnostics (host-side only; read after sync()).
    struct Diag {
        u64 jobs = 0;      ///< prims published to the workers
        u64 serial = 0;    ///< prims drawn whole by the front
        u64 barriers = 0;  ///< waits for the workers to drain
        u64 empty = 0;     ///< prims with nothing inside the scissor
    };
    Diag diag() const { return diag_; }

private:
    struct Cmd;
    struct Batch;
    struct Job;
    struct Worker;
    struct Epoch;
    struct PageSet;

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
    void submit();
    Batch* get_batch();

    // Front thread.
    void front_main();
    void exec(const Cmd& c, const Batch& b);
    void exec_draw(const Cmd& c);
    /// Waits for the workers to finish every published job, merges their
    /// statistics and cross-format logs, and empties the epoch.
    void barrier();
    void publish(Job& j);
    const u32* clut_slot(const detail::State& st);
    /// Pages `pages_read` / `pages_written` against the epoch; barrier if needed.
    void clear_for(const PageSet* pages_read, const PageSet* pages_written);

    // Workers.
    void worker_main(unsigned k);

    GsMemory& mem_;
    Rasterizer& raster_;
    Crtc crtc_;

    // --- emulation thread <-> front thread -----------------------------------------------
    std::mutex q_mu_;
    std::condition_variable q_cv_;     ///< front: batches queued / stop
    std::condition_variable free_cv_;  ///< emulation: a batch came back
    std::deque<Batch*> queue_;
    std::vector<Batch*> free_;
    std::vector<std::unique_ptr<Batch>> batches_;
    bool stop_ = false;
    Batch* cur_ = nullptr;  ///< being filled (emulation thread)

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
    std::vector<std::unique_ptr<Worker>> workers_;
    std::thread front_;

    // Front-thread state.
    u64 seq_ = 0;  ///< next job sequence number (= pub_ as the front sees it)
    std::unique_ptr<Epoch> epoch_;
    std::unique_ptr<GsRegs> front_regs_;  ///< a draw's context + globals, for decode_state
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
