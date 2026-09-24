// GS threading (M7 lane T): see gs_thread.h for the model and DECISIONS #67.
#include "gs/gs_thread.h"

#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <utility>

#include "common/log.h"
#include "ee/ee_regs.h"

namespace ps2::gs {

namespace {

constexpr unsigned kBatchCmds = 64;          ///< commands per emulation->front batch
constexpr size_t kBatchBytes = 512 * 1024;   ///< image bytes per batch (soft limit)
constexpr unsigned kMaxBatches = 64;         ///< batches in flight before the emulation thread waits
constexpr u64 kRing = 1024;                  ///< published jobs the workers may lag behind
constexpr unsigned kClutSlots = 64;          ///< decoded CLUTs the jobs in flight may use
constexpr unsigned kSpin = 256;              ///< yields before a waiter blocks
constexpr u32 kPages = 512;

enum Kind : u8 { kDraw, kClut, kCopy, kImage, kCapture, kSync };

namespace R = ::ps2::ee::gs::reg;
/// The global registers detail::decode_state reads (besides the prim's
/// context): a draw carries only these and its context, not all of GsRegs.
constexpr u32 kGlobals[] = {R::PABE, R::COLCLAMP, R::DTHE, R::DIMX, R::SCANMSK, R::FOGCOL, R::TEXA};
constexpr unsigned kNumGlobals = sizeof kGlobals / sizeof kGlobals[0];

constexpr s64 floor_div(s64 a, s64 b) {  // b > 0
    const s64 q = a / b;
    return (a % b != 0 && a < 0) ? q - 1 : q;
}
constexpr s64 ceil_div(s64 a, s64 b) { return -floor_div(-a, b); }

}  // namespace

// --- data ---------------------------------------------------------------------------------

/// A set of 8 KB pages of GS memory.
struct GsThread::PageSet {
    u64 w[kPages / 64]{};
    void set(u32 p) {
        p &= kPages - 1u;
        w[p >> 6] |= u64{1} << (p & 63u);
    }
    void all() {
        for (u64& x : w) x = ~u64{0};
    }
    void clear() {
        for (u64& x : w) x = 0;
    }
    bool any() const {
        for (u64 x : w)
            if (x) return true;
        return false;
    }
    bool meets(const PageSet& o) const {
        for (unsigned i = 0; i < kPages / 64; ++i)
            if (w[i] & o.w[i]) return true;
        return false;
    }
    PageSet& operator|=(const PageSet& o) {
        for (unsigned i = 0; i < kPages / 64; ++i) w[i] |= o.w[i];
        return *this;
    }
};

namespace {

/// The pages holding pixels (x, y), x0 <= x <= x1, y0 <= y <= y1, of the
/// buffer `sw` (block pointer `bp`): page = bp / 32 + (y >> ph) * ppr +
/// (x >> pw), plus the next page when bp is not page aligned (GsMemory::Swz).
template <class Set>
void add_rect(Set& ps, const GsMemory::Swz& sw, u32 bp, u32 x0, u32 x1, u32 y0, u32 y1) {
    if (!sw.valid() || x0 > x1 || y0 > y1) return;
    const u32 pr0 = y0 >> sw.ph_log, pr1 = y1 >> sw.ph_log, pc0 = x0 >> sw.pw_log, pc1 = x1 >> sw.pw_log;
    if (u64{pr1 - pr0 + 1u} * u64{pc1 - pc0 + 1u} >= kPages) {
        ps.all();
        return;
    }
    const u32 base = bp >> 5;
    const bool spill = (bp & 31u) != 0;
    for (u32 pr = pr0; pr <= pr1; ++pr)
        for (u32 pc = pc0; pc <= pc1; ++pc) {
            const u32 pg = base + pr * sw.ppr + pc;
            ps.set(pg);
            if (spill) ps.set(pg + 1u);
        }
}

/// add_rect for a transfer region: w x h pixels from (x, y), wrapping at
/// 2048 (ps2tek "GS Transfers").
template <class Set>
void add_rect_wrap(Set& ps, const GsMemory::Swz& sw, u32 bp, u32 x, u32 w, u32 y, u32 h) {
    if (w == 0 || h == 0) return;
    u32 xs[2][2], ys[2][2];
    unsigned nx = 0, ny = 0;
    auto split = [](u32 a, u32 n, u32 (&out)[2][2], unsigned& k) {
        a %= 2048u;
        if (n >= 2048u) {
            out[k][0] = 0;
            out[k++][1] = 2047u;
        } else if (a + n > 2048u) {
            out[k][0] = a;
            out[k++][1] = 2047u;
            out[k][0] = 0;
            out[k++][1] = a + n - 1u - 2048u;
        } else {
            out[k][0] = a;
            out[k++][1] = a + n - 1u;
        }
    };
    split(x, w, xs, nx);
    split(y, h, ys, ny);
    for (unsigned i = 0; i < nx; ++i)
        for (unsigned j = 0; j < ny; ++j) add_rect(ps, sw, bp, xs[i][0], xs[i][1], ys[j][0], ys[j][1]);
}

/// True if the rows of buffer `sw` in [y0, y1] (x <= x1) can never share a
/// memory word: a non-zero width, x inside it and a row span that does not
/// wrap the 512 pages. (Then pixel -> word is one to one over the box, so
/// workers drawing different rows touch different words.)
bool rows_disjoint(const GsMemory::Swz& sw, u32 x1, u32 pr_lo, u32 pr_hi) {
    return sw.ppr >= 1 && (x1 >> sw.pw_log) < sw.ppr && u64{pr_hi - pr_lo + 1u} * sw.ppr <= kPages;
}

/// A superset of the pixels a prim can draw (inclusive, inside the
/// scissor); false if there are none (then drawing it has no effect).
bool prim_box(const Prim& p, const detail::State& st, s64 ofx, s64 ofy, s64& x0, s64& x1, s64& y0, s64& y1) {
    unsigned need = 0;
    switch (p.type) {
        case prim_type::POINT: need = 1; break;
        case prim_type::LINE: case prim_type::SPRITE: need = 2; break;
        case prim_type::TRIANGLE: need = 3; break;
        default: return false;
    }
    if (p.nverts < need) return false;
    s64 lx = 0, hx = 0, ly = 0, hy = 0;
    for (unsigned i = 0; i < need; ++i) {
        const s64 x = static_cast<s64>(p.v[i].x) - ofx, y = static_cast<s64>(p.v[i].y) - ofy;
        if (i == 0 || x < lx) lx = x;
        if (i == 0 || x > hx) hx = x;
        if (i == 0 || y < ly) ly = y;
        if (i == 0 || y > hy) hy = y;
    }
    switch (p.type) {
        case prim_type::POINT:
            x0 = x1 = ceil_div(lx, 16);
            y0 = y1 = ceil_div(ly, 16);
            break;
        case prim_type::SPRITE:
            x0 = ceil_div(lx, 16);
            x1 = ceil_div(hx, 16) - 1;
            y0 = ceil_div(ly, 16);
            y1 = ceil_div(hy, 16) - 1;
            break;
        case prim_type::TRIANGLE:
            x0 = ceil_div(lx, 16);
            x1 = floor_div(hx, 16);
            y0 = ceil_div(ly, 16);
            y1 = floor_div(hy, 16);
            break;
        default:  // LINE: major pixels at ceil(m/16), minor ones rounded to nearest
            x0 = floor_div(lx, 16) - 1;
            x1 = floor_div(hx, 16) + 1;
            y0 = floor_div(ly, 16) - 1;
            y1 = floor_div(hy, 16) + 1;
            break;
    }
    if (x0 < st.sx0) x0 = st.sx0;
    if (x1 > st.sx1) x1 = st.sx1;
    if (y0 < st.sy0) y0 = st.sy0;
    if (y1 > st.sy1) y1 = st.sy1;
    return x0 <= x1 && y0 <= y1;
}

/// The pages a TEX0/TEX2 write's CLUT load reads (false: it loads nothing).
/// Conservative: CLD 4/5 count as loading.
template <class Set>
bool clut_src_pages(u64 tex0, u64 texclut, Set& ps) {
    const u32 tp = f::tex0_psm(tex0);
    const bool t8 = tp == psm::T8 || tp == psm::T8H;
    const bool t4 = tp == psm::T4 || tp == psm::T4HL || tp == psm::T4HH;
    const u32 cld = f::tex0_cld(tex0);
    if ((!t8 && !t4) || cld == 0 || cld > 5) return false;
    const u32 cbp = f::tex0_cbp(tex0), cpsm = f::tex0_cpsm(tex0);
    const u32 n = t8 ? 256u : 16u;
    if (f::tex0_csm(tex0) != 0) {
        const u32 x0 = f::texclut_cou(texclut) * 16u, y0 = f::texclut_cov(texclut);
        add_rect(ps, GsMemory::swz(psm::CT16, cbp, f::texclut_cbw(texclut)), cbp, x0, x0 + n - 1u, y0, y0);
        return true;
    }
    const bool c16 = cpsm == psm::CT16 || cpsm == psm::CT16S;
    add_rect(ps, GsMemory::swz(c16 ? cpsm : psm::CT32, cbp, 1), cbp, 0, t8 ? 15u : 7u, 0, t8 ? 15u : 1u);
    return true;
}

}  // namespace

struct GsThread::Cmd {
    u8 kind = kDraw;
    bool ok = false;
    bool odd = false;
    u32 off = 0, len = 0;  ///< image bytes in Batch::bytes
    u64 a = 0, b = 0, c = 0;
    Prim p;
    GsRegs::Ctx ctx{};         ///< the prim's drawing context
    u64 glob[kNumGlobals]{};  ///< kGlobals
    GsMemory::Trx trx;
    GsPriv priv;
};

struct GsThread::Batch {
    std::unique_ptr<Cmd[]> cmds{new Cmd[kBatchCmds]};
    unsigned n = 0;
    std::vector<u8> bytes;
};

struct GsThread::Job {
    u64 seq = 0;
    Prim p;
    detail::State st;
    s64 ofx = 0, ofy = 0;
    const u32* clut = nullptr;
    s32 y0 = 0, y1 = -1;  ///< the prim's rows (prim_box)
};

struct GsThread::Worker {
    std::thread th;
    RowSel rows;
    RasterStats stats;
    GsMemory::CrossLog xlog;
    alignas(64) std::atomic<u64> done{0};  ///< jobs finished (all of 0..done-1)
};

/// What the jobs in flight touch.
struct GsThread::Epoch {
    /// A frame or Z buffer drawn by the jobs in flight: the pages it owns and
    /// the page rows its boxes span (rows_disjoint over the whole epoch).
    struct Surf {
        u32 psm = 0, bp = 0, bw = 0;
        u32 pr_lo = 0, pr_hi = 0;
        PageSet pages;
    };
    static constexpr unsigned kSurfs = 8;
    PageSet written;  ///< union of every Surf::pages
    PageSet read;     ///< texture pages of the jobs in flight
    Surf surf[kSurfs];
    unsigned nsurf = 0;
    bool idle = true;  ///< nothing published since the last barrier

    void clear() {
        written.clear();
        read.clear();
        nsurf = 0;
        idle = true;
    }
    int find(u32 psm, u32 bp, u32 bw) const {
        for (unsigned i = 0; i < nsurf; ++i)
            if (surf[i].psm == psm && surf[i].bp == bp && surf[i].bw == bw) return static_cast<int>(i);
        return -1;
    }
};

// --- Waiter -------------------------------------------------------------------------------

template <class Ready>
void GsThread::Waiter::wait(Ready ready) {
    for (unsigned i = 0; i < kSpin; ++i) {
        if (ready()) return;
        std::this_thread::yield();
    }
    std::unique_lock<std::mutex> lk(mu_);
    sleepers_.fetch_add(1);
    while (!ready()) cv_.wait(lk);
    sleepers_.fetch_sub(1);
}

void GsThread::Waiter::notify() {
    if (sleepers_.load() != 0) {
        std::lock_guard<std::mutex> lk(mu_);
        cv_.notify_all();
    }
}

// --- lifetime -----------------------------------------------------------------------------

GsThread::GsThread(GsMemory& mem, Rasterizer& raster, unsigned workers)
    : mem_(mem),
      raster_(raster),
      ring_(new Job[kRing]),
      epoch_(new Epoch),
      front_regs_(new GsRegs),
      clut_ring_(new u32[kClutSlots * 256u]()),
      clut_use_(kClutSlots, 0) {
    if (workers == 0) workers = 1;
    if (workers > 64) workers = 64;
    for (unsigned k = 0; k < workers; ++k) {
        workers_.push_back(std::make_unique<Worker>());
        workers_.back()->rows = RowSel{kRowShift, workers, k};
    }
    for (unsigned k = 0; k < workers; ++k) workers_[k]->th = std::thread([this, k] { worker_main(k); });
    front_ = std::thread([this] { front_main(); });
}

GsThread::~GsThread() {
    sync();
    {
        std::lock_guard<std::mutex> lk(q_mu_);
        stop_ = true;
    }
    q_cv_.notify_all();
    front_.join();
    for (auto& w : workers_) w->th.join();
    if (std::getenv("PS2EMU_GS_DIAG")) {
        std::fprintf(stderr, "gs_thread: workers %u jobs %" PRIu64 " serial %" PRIu64 " barriers %" PRIu64 " empty %" PRIu64 "\n",
                     workers(), diag_.jobs, diag_.serial, diag_.barriers, diag_.empty);
    }
}

// --- emulation side -----------------------------------------------------------------------

GsThread::Batch* GsThread::get_batch() {
    std::unique_lock<std::mutex> lk(q_mu_);
    if (free_.empty() && batches_.size() < kMaxBatches) {
        batches_.push_back(std::make_unique<Batch>());
        return batches_.back().get();
    }
    free_cv_.wait(lk, [&] { return !free_.empty(); });
    Batch* b = free_.back();
    free_.pop_back();
    return b;
}

GsThread::Cmd& GsThread::push(u8 kind) {
    if (!cur_) cur_ = get_batch();
    Cmd& c = cur_->cmds[cur_->n++];
    c.kind = kind;
    return c;
}

void GsThread::submit() {
    if (!cur_ || cur_->n == 0) return;
    {
        std::lock_guard<std::mutex> lk(q_mu_);
        queue_.push_back(cur_);
        cur_ = nullptr;
    }
    q_cv_.notify_one();
}

void GsThread::draw(const Prim& p, const GsRegs& regs, bool ok) {
    Cmd& c = push(kDraw);
    c.ok = ok;
    c.p = p;
    c.ctx = regs.ctx(p.ctx());
    for (unsigned i = 0; i < kNumGlobals; ++i) c.glob[i] = regs.r[kGlobals[i]];
    if (cur_->n == kBatchCmds) submit();
}

void GsThread::clut_load(u64 tex0, u64 texclut) {
    Cmd& c = push(kClut);
    c.a = tex0;
    c.b = texclut;
    if (cur_->n == kBatchCmds) submit();
}

void GsThread::copy_local(u64 bitbltbuf, u64 trxpos, u64 trxreg) {
    Cmd& c = push(kCopy);
    c.a = bitbltbuf;
    c.b = trxpos;
    c.c = trxreg;
    if (cur_->n == kBatchCmds) submit();
}

void GsThread::image(const GsMemory::Trx& before, std::span<const u8> bytes) {
    if (bytes.empty()) return;
    Cmd& c = push(kImage);
    c.trx = before;
    c.off = static_cast<u32>(cur_->bytes.size());
    c.len = static_cast<u32>(bytes.size());
    cur_->bytes.insert(cur_->bytes.end(), bytes.begin(), bytes.end());
    if (cur_->n == kBatchCmds || cur_->bytes.size() >= kBatchBytes) submit();
}

void GsThread::capture(const GsPriv& priv, bool odd_field, u64 index) {
    Cmd& c = push(kCapture);
    c.priv = priv;
    c.odd = odd_field;
    c.a = index;
    ++caps_issued_;
    submit();
}

void GsThread::sync() {
    const u64 t = ++sync_issued_;
    Cmd& c = push(kSync);
    c.a = t;
    submit();
    std::vector<GsMemory::CrossNote> notes;
    {
        std::unique_lock<std::mutex> lk(done_mu_);
        done_cv_.wait(lk, [&] { return sync_done_ >= t; });
        notes.swap(notes_);
    }
    for (const GsMemory::CrossNote& n : notes) GsMemory::log_cross(n);
}

bool GsThread::take_capture(Frame& out, u64& index) {
    std::lock_guard<std::mutex> lk(done_mu_);
    if (caps_.empty()) return false;
    out = std::move(caps_.front().frame);
    index = caps_.front().index;
    caps_.pop_front();
    ++caps_taken_;
    return true;
}

void GsThread::wait_capture() {
    if (captures_in_flight() == 0) return;
    std::unique_lock<std::mutex> lk(done_mu_);
    done_cv_.wait(lk, [&] { return !caps_.empty(); });
}

// --- front thread -------------------------------------------------------------------------

void GsThread::front_main() {
    for (;;) {
        Batch* b = nullptr;
        {
            std::unique_lock<std::mutex> lk(q_mu_);
            q_cv_.wait(lk, [&] { return !queue_.empty() || stop_; });
            if (queue_.empty()) break;
            b = queue_.front();
            queue_.pop_front();
        }
        for (unsigned i = 0; i < b->n; ++i) exec(b->cmds[i], *b);
        b->n = 0;
        b->bytes.clear();
        {
            std::lock_guard<std::mutex> lk(q_mu_);
            free_.push_back(b);
        }
        free_cv_.notify_one();
    }
    barrier();
    workers_stop_.store(true);
    work_.notify();
}

void GsThread::exec(const Cmd& c, const Batch& b) {
    switch (c.kind) {
        case kDraw: exec_draw(c); return;
        case kClut: {
            PageSet src;
            if (clut_src_pages(c.a, c.b, src)) clear_for(&src, nullptr);
            mem_.clut_maybe_load(c.a, c.b);
            return;
        }
        case kCopy: {
            const u32 sp = f::bitblt_spsm(c.a), dp = f::bitblt_dpsm(c.a);
            const u32 w = f::trxreg_rrw(c.c), h = f::trxreg_rrh(c.c);
            if (psm::valid(sp) && psm::valid(dp) && w != 0 && h != 0) {
                const u32 sbp = f::bitblt_sbp(c.a), dbp = f::bitblt_dbp(c.a);
                PageSet src, dst;
                add_rect_wrap(src, GsMemory::swz(sp, sbp, f::bitblt_sbw(c.a)), sbp, f::trxpos_ssax(c.b), w,
                              f::trxpos_ssay(c.b), h);
                add_rect_wrap(dst, GsMemory::swz(dp, dbp, f::bitblt_dbw(c.a)), dbp, f::trxpos_dsax(c.b), w,
                              f::trxpos_dsay(c.b), h);
                clear_for(&src, &dst);
            }
            mem_.copy_local(c.a, c.b, c.c);
            return;
        }
        case kImage: {
            GsMemory::Trx t = c.trx;
            if (t.active && t.dir == 0 && psm::valid(t.psm)) {
                PageSet dst;
                add_rect_wrap(dst, GsMemory::swz(t.psm, t.bp, t.bw), t.bp, t.x0, t.w, t.y0, t.h);
                clear_for(nullptr, &dst);
            }
            mem_.trx_write(t, std::span<const u8>(b.bytes.data() + c.off, c.len));
            return;
        }
        case kCapture: {
            barrier();
            Capture cap;
            crtc_.readback(c.priv, mem_, c.odd, cap.frame);
            cap.index = c.a;
            {
                std::lock_guard<std::mutex> lk(done_mu_);
                caps_.push_back(std::move(cap));
            }
            done_cv_.notify_all();
            return;
        }
        default: {  // kSync
            barrier();
            {
                std::lock_guard<std::mutex> lk(done_mu_);
                sync_done_ = c.a;
            }
            done_cv_.notify_all();
            return;
        }
    }
}

void GsThread::clear_for(const PageSet* pages_read, const PageSet* pages_written) {
    if (epoch_->idle) return;
    const Epoch& e = *epoch_;
    const bool hit = (pages_read && pages_read->meets(e.written)) ||
                     (pages_written && (pages_written->meets(e.written) || pages_written->meets(e.read)));
    if (hit) barrier();
}

void GsThread::barrier() {
    ++diag_.barriers;
    drain_.wait([&] {
        for (const auto& w : workers_)
            if (w->done.load() < seq_) return false;
        return true;
    });
    GsMemory::CrossLog* logs[64];
    unsigned n = 0;
    for (const auto& w : workers_) {
        raster_.stats.pixels += w->stats.pixels;
        raster_.stats.texels += w->stats.texels;
        w->stats = RasterStats{};
        if (n < 64) logs[n++] = &w->xlog;
    }
    mem_.merge_cross(logs, n, &front_notes_);
    if (!front_notes_.empty()) {
        std::lock_guard<std::mutex> lk(done_mu_);
        notes_.insert(notes_.end(), front_notes_.begin(), front_notes_.end());
        front_notes_.clear();
    }
    epoch_->clear();
}

const u32* GsThread::clut_slot(const detail::State& st) {
    const detail::ClutKey k = detail::clut_key(st);
    const u64 gen = mem_.clut_generation();
    if (clut_valid_ && gen == clut_gen_ && k.key == clut_key_ && k.texa == clut_texa_) {
        clut_use_[clut_cur_] = seq_ + 1;
        return clut_ring_.get() + clut_cur_ * 256u;
    }
    const unsigned slot = (clut_cur_ + 1u) % kClutSlots;
    const u64 used = clut_use_[slot];
    if (used != 0) {
        drain_.wait([&] {
            for (const auto& w : workers_)
                if (w->done.load() < used) return false;
            return true;
        });
    }
    u32* dst = clut_ring_.get() + slot * 256u;
    detail::decode_clut(st, k, mem_, dst);
    clut_cur_ = slot;
    clut_valid_ = true;
    clut_gen_ = gen;
    clut_key_ = k.key;
    clut_texa_ = k.texa;
    clut_use_[slot] = seq_ + 1;
    return dst;
}

void GsThread::publish(Job& j) {
    if (seq_ >= kRing) {
        const u64 need = seq_ - kRing + 1;  // the job that last used this slot is done
        drain_.wait([&] {
            for (const auto& w : workers_)
                if (w->done.load() < need) return false;
            return true;
        });
    }
    j.seq = seq_;
    ring_[seq_ % kRing] = j;
    ++seq_;
    pub_.store(seq_);
    work_.notify();
    epoch_->idle = false;
    ++diag_.jobs;
}

void GsThread::exec_draw(const Cmd& c) {
    const Prim& p = c.p;
    if (p.type < 7) ++raster_.stats.prims[p.type];
    if (!c.ok) return;

    // The registers decode_state reads, back in a GsRegs.
    GsRegs& g = *front_regs_;
    const u32 k = p.ctx();
    const GsRegs::Ctx& cx = c.ctx;
    g.r[R::XYOFFSET_1 + k] = cx.xyoffset;
    g.r[R::SCISSOR_1 + k] = cx.scissor;
    g.r[R::TEX0_1 + k] = cx.tex0;
    g.r[R::TEX1_1 + k] = cx.tex1;
    g.r[R::TEX2_1 + k] = cx.tex2;
    g.r[R::CLAMP_1 + k] = cx.clamp;
    g.r[R::MIPTBP1_1 + k] = cx.miptbp1;
    g.r[R::MIPTBP2_1 + k] = cx.miptbp2;
    g.r[R::ALPHA_1 + k] = cx.alpha;
    g.r[R::TEST_1 + k] = cx.test;
    g.r[R::FBA_1 + k] = cx.fba;
    g.r[R::FRAME_1 + k] = cx.frame;
    g.r[R::ZBUF_1 + k] = cx.zbuf;
    for (unsigned i = 0; i < kNumGlobals; ++i) g.r[kGlobals[i]] = c.glob[i];

    Job j;
    j.p = p;
    j.st = detail::decode_state(p, g);
    j.ofx = f::xyoffset_x(cx.xyoffset);
    j.ofy = f::xyoffset_y(cx.xyoffset);
    const detail::State& st = j.st;
    s64 bx0, bx1, by0, by1;
    if (!prim_box(p, st, j.ofx, j.ofy, bx0, bx1, by0, by1)) {
        ++diag_.empty;
        return;
    }
    const u32 x0 = static_cast<u32>(bx0), x1 = static_cast<u32>(bx1), y0 = static_cast<u32>(by0),
              y1 = static_cast<u32>(by1);
    j.y0 = static_cast<s32>(y0);
    j.y1 = static_cast<s32>(y1);

    // Footprint: the frame (always), the Z buffer when it is read or
    // written, the texture's reachable rectangle (Wrap bounds).
    PageSet fp, zp, tp;
    add_rect(fp, st.fsw, st.fbp, x0, x1, y0, y1);
    const bool zacc = st.zvalid && (!st.zmsk || (st.zte && st.ztst >= 2));
    if (zacc) add_rect(zp, st.zsw, st.zbp, x0, x1, y0, y1);
    const bool tex = st.tme && st.tkind != detail::TexKind::None;
    if (tex) add_rect(tp, st.tsw, st.tbp, st.wu.min_out(), st.wu.max_out(), st.wv.min_out(), st.wv.max_out());
    const u32 fpr0 = y0 >> st.fsw.ph_log, fpr1 = y1 >> st.fsw.ph_log;
    const u32 zpr0 = y0 >> st.zsw.ph_log, zpr1 = y1 >> st.zsw.ph_log;

    const bool self_conflict = !rows_disjoint(st.fsw, x1, fpr0, fpr1) ||
                               (zacc && !rows_disjoint(st.zsw, x1, zpr0, zpr1)) || fp.meets(zp) ||
                               (tex && (tp.meets(fp) || tp.meets(zp)));
    if (self_conflict) {
        // Drawn whole, in order, by the front.
        barrier();
        u32 clut[256];
        if (st.tme && st.tkind == detail::TexKind::Clut) detail::decode_clut(st, detail::clut_key(st), mem_, clut);
        front_xlog_.job = seq_;
        Rasterizer::draw_rows(p, st, j.ofx, j.ofy, clut, mem_, RowSel{}, front_stats_, &front_xlog_);
        raster_.stats.pixels += front_stats_.pixels;
        raster_.stats.texels += front_stats_.texels;
        front_stats_ = RasterStats{};
        GsMemory::CrossLog* l = &front_xlog_;
        mem_.merge_cross(&l, 1, &front_notes_);
        if (!front_notes_.empty()) {
            std::lock_guard<std::mutex> lk(done_mu_);
            notes_.insert(notes_.end(), front_notes_.begin(), front_notes_.end());
            front_notes_.clear();
        }
        ++diag_.serial;
        return;
    }

    // Against the jobs in flight.
    auto admits = [&]() {
        const Epoch& e = *epoch_;
        if (e.idle) return true;
        if (tex && tp.meets(e.written)) return false;
        if (fp.meets(e.read) || zp.meets(e.read)) return false;
        const int fi = e.find(st.fpsm, st.fbp, st.fbw);
        const int zi = zacc ? e.find(st.zpsm, st.zbp, st.fbw) : -1;
        const unsigned add = (fi < 0 ? 1u : 0u) + (zacc && zi < 0 ? 1u : 0u);
        if (e.nsurf + add > Epoch::kSurfs) return false;
        for (unsigned i = 0; i < e.nsurf; ++i) {
            if (static_cast<int>(i) != fi && fp.meets(e.surf[i].pages)) return false;
            if (zacc && static_cast<int>(i) != zi && zp.meets(e.surf[i].pages)) return false;
        }
        auto span_ok = [&](int si, const GsMemory::Swz& sw, u32 pr0, u32 pr1) {
            if (si < 0) return true;
            const Epoch::Surf& s = e.surf[si];
            return rows_disjoint(sw, x1, pr0 < s.pr_lo ? pr0 : s.pr_lo, pr1 > s.pr_hi ? pr1 : s.pr_hi);
        };
        return span_ok(fi, st.fsw, fpr0, fpr1) && (!zacc || span_ok(zi, st.zsw, zpr0, zpr1));
    };
    if (!admits()) barrier();

    Epoch& e = *epoch_;
    auto own = [&](u32 psm, u32 bp, u32 bw, u32 pr0, u32 pr1, const PageSet& pages) {
        int si = e.find(psm, bp, bw);
        if (si < 0) {
            si = static_cast<int>(e.nsurf++);
            Epoch::Surf& s = e.surf[si];
            s.psm = psm;
            s.bp = bp;
            s.bw = bw;
            s.pr_lo = pr0;
            s.pr_hi = pr1;
            s.pages.clear();
        }
        Epoch::Surf& s = e.surf[si];
        if (pr0 < s.pr_lo) s.pr_lo = pr0;
        if (pr1 > s.pr_hi) s.pr_hi = pr1;
        s.pages |= pages;
        e.written |= pages;
    };
    own(st.fpsm, st.fbp, st.fbw, fpr0, fpr1, fp);
    if (zacc) own(st.zpsm, st.zbp, st.fbw, zpr0, zpr1, zp);
    if (tex) e.read |= tp;

    j.clut = (st.tme && st.tkind == detail::TexKind::Clut) ? clut_slot(st) : clut_ring_.get();
    publish(j);
}

// --- workers ------------------------------------------------------------------------------

void GsThread::worker_main(unsigned k) {
    Worker& w = *workers_[k];
    u64 next = 0;
    for (;;) {
        work_.wait([&] { return pub_.load() > next || workers_stop_.load(); });
        const u64 end = pub_.load();
        if (end <= next) {
            if (workers_stop_.load()) return;
            continue;
        }
        for (; next < end; ++next) {
            const Job& j = ring_[next % kRing];
            if (w.rows.any(j.y0, j.y1)) {
                w.xlog.job = j.seq;
                Rasterizer::draw_rows(j.p, j.st, j.ofx, j.ofy, j.clut, mem_, w.rows, w.stats, &w.xlog);
            }
            w.done.store(next + 1);
            drain_.notify();
        }
    }
}

}  // namespace ps2::gs
