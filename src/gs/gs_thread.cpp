// GS threading (M7 lanes T and G): see gs_thread.h for the model and
// DECISIONS #67.
#include "gs/gs_thread.h"

#include <bit>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <type_traits>
#include <utility>

#include "common/log.h"
#include "common/phase.h"
#include "ee/ee_regs.h"

namespace ps2::gs {

namespace {

constexpr u64 kPublishCmds = 32;             ///< commands per publication (at most)
constexpr u64 kPublishBytes = 64u << 10;     ///< unpublished image bytes that force a publication
constexpr u64 kDoneEvery = 32;               ///< commands the front executes between progress stores
constexpr u64 kRing = 4096;                  ///< published jobs the workers may lag behind
constexpr unsigned kClutSlots = 1024;        ///< decoded CLUTs the jobs in flight may use
constexpr unsigned kSpin = 256;              ///< yields before a waiter blocks
constexpr u32 kPages = 512;
constexpr unsigned kSurfs = 8;               ///< frame / Z buffers tracked for rows in flight
constexpr unsigned kLanesPerWorker = 2;      ///< row lanes per raster worker (N > 1)
constexpr unsigned kMaxLanes = 128;
constexpr u64 kLaneChunk = 64;               ///< jobs a worker draws in a lane before looking again

enum Kind : u8 { kDraw, kState, kClut, kCopy, kImage, kCapture, kSync };

namespace R = ::ps2::ee::gs::reg;
namespace EG = ::ps2::ee::gs;
/// The global registers detail::decode_state reads (besides the prim's
/// context): a state command carries only these and one context.
constexpr u32 kGlobals[] = {R::PABE, R::COLCLAMP, R::DTHE, R::DIMX, R::SCANMSK, R::FOGCOL, R::TEXA};
constexpr unsigned kNumGlobals = sizeof kGlobals / sizeof kGlobals[0];
static_assert(kNumGlobals == GsThread::kGlobalRegs);

/// A state command's payload: one context and the globals.
struct StateBlk {
    GsRegs::Ctx ctx;
    u64 glob[kNumGlobals];
};

constexpr size_t cmax(size_t a, size_t b) { return a > b ? a : b; }
constexpr size_t kPayload = cmax(cmax(sizeof(Prim), sizeof(StateBlk)), cmax(sizeof(GsMemory::Trx), sizeof(GsPriv)));
static_assert(std::is_trivially_copyable_v<Prim> && std::is_trivially_copyable_v<StateBlk> &&
              std::is_trivially_copyable_v<GsMemory::Trx> && std::is_trivially_copyable_v<GsPriv>);

constexpr s64 floor_div(s64 a, s64 b) {  // b > 0
    const s64 q = a / b;
    return (a % b != 0 && a < 0) ? q - 1 : q;
}
constexpr s64 ceil_div(s64 a, s64 b) { return -floor_div(-a, b); }

bool same_trx(const GsMemory::Trx& a, const GsMemory::Trx& b) {
    return a.active == b.active && a.dir == b.dir && a.psm == b.psm && a.bp == b.bp && a.bw == b.bw && a.x0 == b.x0 &&
           a.y0 == b.y0 && a.w == b.w && a.h == b.h && a.x == b.x && a.y == b.y && a.carry_n == b.carry_n &&
           std::memcmp(a.carry, b.carry, sizeof a.carry) == 0;
}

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
    bool meets(const PageSet& o) const {
        for (unsigned i = 0; i < kPages / 64; ++i)
            if (w[i] & o.w[i]) return true;
        return false;
    }
    template <class F>
    void each(F fn) const {
        for (unsigned i = 0; i < kPages / 64; ++i)
            for (u64 x = w[i]; x != 0; x &= x - 1) fn(i * 64u + static_cast<u32>(std::countr_zero(x)));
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

/// True if the rows of buffer `sw` in page rows [pr_lo, pr_hi] can never
/// share a memory word: a non-zero width and a row span that does not wrap
/// the 512 pages (x inside the width is checked per prim). Then pixel ->
/// word is one to one over the rows, so workers drawing different rows
/// touch different words.
bool span_disjoint(const GsMemory::Swz& sw, u32 pr_lo, u32 pr_hi) {
    return sw.ppr >= 1 && u64{pr_hi - pr_lo + 1u} * sw.ppr <= kPages;
}
bool rows_disjoint(const GsMemory::Swz& sw, u32 x1, u32 pr_lo, u32 pr_hi) {
    return (x1 >> sw.pw_log) < sw.ppr && span_disjoint(sw, pr_lo, pr_hi);
}

/// A superset of the pixels a prim can draw (inclusive, inside the scissor
/// sx0..sx1 / sy0..sy1); false if there are none (then drawing it has no
/// effect).
bool prim_box(const Prim& p, s64 sx0, s64 sx1, s64 sy0, s64 sy1, s64 ofx, s64 ofy, s64& x0, s64& x1, s64& y0,
              s64& y1) {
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
    if (x0 < sx0) x0 = sx0;
    if (x1 > sx1) x1 = sx1;
    if (y0 < sy0) y0 = sy0;
    if (y1 > sy1) y1 = sy1;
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

/// A superset of the pages Crtc::readback reads for `priv`: each enabled
/// circuit's picture, (DBX, DBY) + (DW + 1) / (MAGH + 1) x (DH + 1) /
/// (MAGV + 1) pixels of DISPFB (gs_crtc.cpp).
template <class Set>
void capture_pages(const GsPriv& priv, Set& ps) {
    for (unsigned i = 0; i < 2; ++i) {
        if (!(priv.pmode & (i == 0 ? EG::pmode::EN1 : EG::pmode::EN2))) continue;
        const u64 fb = priv.dispfb[i], d = priv.display[i];
        const u32 w = (EG::display::dw(d) + 1u) / (EG::display::magh(d) + 1u);
        const u32 h = (EG::display::dh(d) + 1u) / (EG::display::magv(d) + 1u);
        if (w == 0 || h == 0) continue;
        const u32 bp = EG::dispfb::fbp(fb) * 32u, x = EG::dispfb::dbx(fb), y = EG::dispfb::dby(fb);
        add_rect(ps, GsMemory::swz(EG::dispfb::psm(fb), bp, EG::dispfb::fbw(fb)), bp, x, x + w - 1u, y, y + h - 1u);
    }
}

}  // namespace

struct GsThread::Cmd {
    u8 kind = kDraw;
    bool flag = false;  ///< capture: odd field
    u32 len = 0;        ///< image bytes
    u64 a = 0, b = 0, c = 0;
    alignas(8) unsigned char pay[kPayload];

    template <class T>
    void put(const T& v) {
        std::memcpy(pay, &v, sizeof v);
    }
    template <class T>
    T get() const {
        T v;
        std::memcpy(&v, pay, sizeof v);
        return v;
    }
};

struct GsThread::Job {
    u64 seq = 0;
    Prim p;
    detail::State st;
    s64 ofx = 0, ofy = 0;
    const u32* clut = nullptr;
    s32 y0 = 0, y1 = -1;  ///< the prim's rows (prim_box)
};

/// A set of rows (RowSel) drawn in job order by whichever worker holds it.
/// Stats and the cross-format log are only touched by the holder (and by the
/// front at a full barrier, when every lane is done and nobody holds one).
struct GsThread::Lane {
    RowSel rows;
    RasterStats stats;
    GsMemory::CrossLog xlog;
    alignas(64) std::atomic<u64> done{0};  ///< jobs finished (all of 0..done-1)
    std::atomic<bool> busy{false};         ///< a worker holds it
};

/// Per-page dependencies of the jobs published so far (sequence numbers + 1,
/// 0 = none; a job with seq < min_done_ is finished).
struct GsThread::Deps {
    u64 wseq[kPages]{};  ///< last job drawing into the page
    u32 wid[kPages]{};   ///< the Surf::id that job drew
    u64 rseq[kPages]{};  ///< last job reading the page as texture
    /// A frame or Z buffer drawn by recent jobs: the page rows they span
    /// (span_disjoint over the jobs in flight).
    struct Surf {
        u32 psm = 0, bp = 0, bw = 0;
        u32 pr_lo = 0, pr_hi = 0;
        u32 id = 0;    ///< unique per (re)use of the slot; 0 = unused
        u64 last = 0;  ///< last job drawing it (+1)
    };
    Surf surf[kSurfs];
    u32 next_id = 0;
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

GsThread::GsThread(GsMemory& mem, Rasterizer& raster, unsigned workers, u64 cmd_ring, u64 byte_ring)
    : mem_(mem),
      raster_(raster),
      cmd_cap_(cmd_ring < 64 ? 64 : cmd_ring),
      byte_cap_(byte_ring < 1024 ? 1024 : byte_ring),
      cmds_(new Cmd[cmd_cap_]),
      bytes_(new u8[byte_cap_]),
      ring_(new Job[kRing]),
      deps_(new Deps),
      front_regs_(new GsRegs),
      clut_ring_(new u32[kClutSlots * 256u]()),
      clut_use_(kClutSlots, 0) {
    if (workers == 0) workers = 1;
    if (workers > 64) workers = 64;
    const unsigned lanes = workers == 1 ? 1u : workers * kLanesPerWorker;
    for (unsigned k = 0; k < lanes; ++k) {
        lanes_.push_back(std::make_unique<Lane>());
        lanes_.back()->rows = RowSel{kRowShift, lanes, k};
    }
    for (unsigned k = 0; k < workers; ++k) threads_.emplace_back([this, k] { worker_main(k); });
    front_ = std::thread([this] { front_main(); });
}

GsThread::~GsThread() {
    sync();
    stop_.store(true);
    cmd_wait_.notify();
    front_.join();
    for (std::thread& t : threads_) t.join();
    if (std::getenv("PS2EMU_GS_DIAG")) {
        std::fprintf(stderr,
                     "gs_thread: workers %u cmds %" PRIu64 " states %" PRIu64 " jobs %" PRIu64 " empty %" PRIu64
                     " serial %" PRIu64 " barriers %" PRIu64 " waits %" PRIu64 "\n",
                     workers(), diag_.cmds, diag_.states, diag_.jobs, diag_.empty, diag_.serial, diag_.barriers,
                     diag_.waits);
    }
}

// --- emulation side -----------------------------------------------------------------------

void GsThread::publish_cmds() {
    open_img_ = nullptr;
    unpub_bytes_ = 0;
    if (pub_head_ == head_) return;
    pub_head_ = head_;
    cmd_pub_.store(head_);
    cmd_wait_.notify();
}

void GsThread::maybe_publish() {
    if (head_ - pub_head_ >= kPublishCmds || unpub_bytes_ >= kPublishBytes) publish_cmds();
}

GsThread::Cmd& GsThread::push(u8 kind) {
    if (head_ - cmd_done_.load(std::memory_order_acquire) >= cmd_cap_) {
        publish_cmds();
        {
            const phase::Scope ph(phase::GsWait);
            space_wait_.wait([&] { return head_ - cmd_done_.load() < cmd_cap_; });
        }
    }
    Cmd& c = cmds_[head_ % cmd_cap_];
    ++head_;
    ++diag_.cmds;
    c.kind = kind;
    open_img_ = nullptr;
    return c;
}

void GsThread::draw(const Prim& p, const GsRegs& regs, bool ok) {
    if (p.type < 7) ++raster_.stats.prims[p.type];
    if (!ok) return;
    // A prim with nothing inside the scissor draws nothing: it only counts.
    const unsigned k = p.ctx();
    const GsRegs::Ctx cx = regs.ctx(k);
    s64 bx0, bx1, by0, by1;
    if (!prim_box(p, f::scissor_x0(cx.scissor), f::scissor_x1(cx.scissor), f::scissor_y0(cx.scissor),
                  f::scissor_y1(cx.scissor), f::xyoffset_x(cx.xyoffset), f::xyoffset_y(cx.xyoffset), bx0, bx1, by0,
                  by1)) {
        ++diag_.empty;
        return;
    }
    u64 glob[kNumGlobals];
    for (unsigned i = 0; i < kNumGlobals; ++i) glob[i] = regs.r[kGlobals[i]];
    if (!sent_valid_[k] || std::memcmp(&cx, &sent_ctx_[k], sizeof cx) != 0 ||
        std::memcmp(glob, sent_glob_, sizeof glob) != 0) {
        StateBlk s;
        s.ctx = cx;
        std::memcpy(s.glob, glob, sizeof glob);
        Cmd& c = push(kState);
        c.a = k;
        c.put(s);
        sent_ctx_[k] = cx;
        std::memcpy(sent_glob_, glob, sizeof glob);
        sent_valid_[k] = true;
        // The globals are shared: the other context's copy is stale only in
        // them, and they were just sent.
        ++diag_.states;
    }
    Cmd& c = push(kDraw);
    c.put(p);
    maybe_publish();
}

void GsThread::clut_load(u64 tex0, u64 texclut) {
    Cmd& c = push(kClut);
    c.a = tex0;
    c.b = texclut;
    maybe_publish();
}

void GsThread::copy_local(u64 bitbltbuf, u64 trxpos, u64 trxreg) {
    Cmd& c = push(kCopy);
    c.a = bitbltbuf;
    c.b = trxpos;
    c.c = trxreg;
    maybe_publish();
}

void GsThread::image(const GsMemory::Trx& before, const GsMemory::Trx& after, std::span<const u8> bytes) {
    if (bytes.empty()) return;
    if (bytes.size() > byte_cap_ / 4) {
        // Only direct callers send this much at once: hand it over in parts.
        GsMemory::Trx t = before;
        while (!bytes.empty()) {
            const size_t n = bytes.size() < byte_cap_ / 4 ? bytes.size() : static_cast<size_t>(byte_cap_ / 4);
            const GsMemory::Trx b = t;
            mem_.trx_write(t, bytes.first(n), false);
            image(b, n == bytes.size() ? after : t, bytes.first(n));
            bytes = bytes.subspan(n);
        }
        return;
    }
    const u64 n = bytes.size();
    // Room for n contiguous bytes (skipping the ring's tail if they do not fit).
    const u64 at = bhead_ % byte_cap_;
    const bool contiguous = at + n <= byte_cap_;
    const u64 start = contiguous ? bhead_ : bhead_ + (byte_cap_ - at);
    if (start + n - bytes_done_.load(std::memory_order_acquire) > byte_cap_) {
        publish_cmds();
        {
            const phase::Scope ph(phase::GsWaitBytes);
            space_wait_.wait([&] { return start + n - bytes_done_.load() <= byte_cap_; });
        }
    }
    std::memcpy(bytes_.get() + start % byte_cap_, bytes.data(), n);
    // (Appending needs the bytes to follow the command's in the ring itself, not across its end.)
    if (open_img_ && open_img_->a % byte_cap_ + open_img_->len + n <= byte_cap_ &&
        same_trx(before, img_after_)) {
        // The same transfer continues: one command, one trx_write on the front.
        open_img_->len += static_cast<u32>(n);
    } else {
        Cmd& c = push(kImage);
        c.put(before);
        c.a = start;
        c.len = static_cast<u32>(n);
        open_img_ = &c;
    }
    bhead_ = start + n;
    img_after_ = after;
    unpub_bytes_ += n;
    if (head_ - pub_head_ >= kPublishCmds || unpub_bytes_ >= kPublishBytes) publish_cmds();
}

void GsThread::capture(const GsPriv& priv, bool odd_field, u64 index) {
    Cmd& c = push(kCapture);
    c.put(priv);
    c.flag = odd_field;
    c.a = index;
    ++caps_issued_;
    publish_cmds();
}

void GsThread::sync(u8 wait_tag) {
    const u64 t = ++sync_issued_;
    Cmd& c = push(kSync);
    c.a = t;
    publish_cmds();
    std::vector<GsMemory::CrossNote> notes;
    {
        std::unique_lock<std::mutex> lk(done_mu_);
        {
            const phase::Scope ph(wait_tag);
            done_cv_.wait(lk, [&] { return sync_done_ >= t; });
        }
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
    {
        const phase::Scope ph(phase::GsWaitCapture);
        done_cv_.wait(lk, [&] { return !caps_.empty(); });
    }
}

// --- front thread -------------------------------------------------------------------------

void GsThread::front_main() {
    u64 tail = 0;
    for (;;) {
        u64 head = cmd_pub_.load();
        if (head == tail) {
            cmd_wait_.wait([&] { return cmd_pub_.load() != tail || stop_.load(); });
            head = cmd_pub_.load();
            if (head == tail) {
                if (stop_.load()) break;
                continue;
            }
        }
        while (tail < head) {
            const phase::Scope fw(phase::FrontWork, phase::g_front);
            exec(cmds_[tail % cmd_cap_]);
            ++tail;
            if (tail % kDoneEvery == 0 || tail == head) {
                cmd_done_.store(tail);
                space_wait_.notify();
            }
        }
    }
    barrier();
    workers_stop_.store(true);
    work_.notify();
}

void GsThread::exec(const Cmd& c) {
    switch (c.kind) {
        case kDraw: exec_draw(c); return;
        case kState: {
            const StateBlk s = c.get<StateBlk>();
            GsRegs& g = *front_regs_;
            const u32 k = static_cast<u32>(c.a);
            g.r[R::XYOFFSET_1 + k] = s.ctx.xyoffset;
            g.r[R::SCISSOR_1 + k] = s.ctx.scissor;
            g.r[R::TEX0_1 + k] = s.ctx.tex0;
            g.r[R::TEX1_1 + k] = s.ctx.tex1;
            g.r[R::TEX2_1 + k] = s.ctx.tex2;
            g.r[R::CLAMP_1 + k] = s.ctx.clamp;
            g.r[R::MIPTBP1_1 + k] = s.ctx.miptbp1;
            g.r[R::MIPTBP2_1 + k] = s.ctx.miptbp2;
            g.r[R::ALPHA_1 + k] = s.ctx.alpha;
            g.r[R::TEST_1 + k] = s.ctx.test;
            g.r[R::FBA_1 + k] = s.ctx.fba;
            g.r[R::FRAME_1 + k] = s.ctx.frame;
            g.r[R::ZBUF_1 + k] = s.ctx.zbuf;
            for (unsigned i = 0; i < kNumGlobals; ++i) g.r[kGlobals[i]] = s.glob[i];
            return;
        }
        case kClut: {
            PageSet src;
            if (clut_src_pages(c.a, c.b, src)) clear_for(&src, nullptr, WaitClut);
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
                clear_for(&src, &dst, WaitCopy);
            }
            mem_.copy_local(c.a, c.b, c.c);
            return;
        }
        case kImage: {
            GsMemory::Trx t = c.get<GsMemory::Trx>();
            if (t.active && t.dir == 0 && psm::valid(t.psm)) {
                PageSet dst;
                add_rect_wrap(dst, GsMemory::swz(t.psm, t.bp, t.bw), t.bp, t.x0, t.w, t.y0, t.h);
                clear_for(nullptr, &dst, WaitImage);
            }
            mem_.trx_write(t, std::span<const u8>(bytes_.get() + c.a % byte_cap_, c.len));
            bytes_done_.store(c.a + c.len);
            return;
        }
        case kCapture: {
            // Only the jobs drawing into the pages shown need to be done;
            // nothing published later can write them before the readback.
            const GsPriv priv = c.get<GsPriv>();
            PageSet src;
            capture_pages(priv, src);
            clear_for(&src, nullptr, WaitCapture);
            Capture cap;
            crtc_.readback(priv, mem_, c.flag, cap.frame);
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

u64 GsThread::min_done() const {
    u64 m = seq_;
    for (const auto& w : lanes_) {
        const u64 d = w->done.load();
        if (d < m) m = d;
    }
    return m;
}

void GsThread::wait_done(u64 need, WaitWhy why) {
    if (need <= min_done_) return;
    min_done_ = min_done();
    if (need <= min_done_) return;
    ++diag_.waits;
    ++diag_.wait_why[why];
    phase::g_front_why.store(why, std::memory_order_relaxed);
    const phase::Scope fl(phase::FrontWaitLanes, phase::g_front);
    drain_.wait([&] {
        for (const auto& w : lanes_)
            if (w->done.load() < need) return false;
        return true;
    });
    min_done_ = min_done();
}

void GsThread::clear_for(const PageSet* pages_read, const PageSet* pages_written, WaitWhy why) {
    const Deps& d = *deps_;
    u64 need = 0;
    if (pages_read) pages_read->each([&](u32 p) { need = d.wseq[p] > need ? d.wseq[p] : need; });
    if (pages_written)
        pages_written->each([&](u32 p) {
            if (d.wseq[p] > need) need = d.wseq[p];
            if (d.rseq[p] > need) need = d.rseq[p];
        });
    wait_done(need, why);
}

void GsThread::barrier(WaitWhy why) {
    ++diag_.barriers;
    wait_done(seq_, why);
    GsMemory::CrossLog* logs[kMaxLanes];
    unsigned n = 0;
    for (const auto& w : lanes_) {
        raster_.stats.pixels += w->stats.pixels;
        raster_.stats.texels += w->stats.texels;
        w->stats = RasterStats{};
        if (n < kMaxLanes) logs[n++] = &w->xlog;
    }
    mem_.merge_cross(logs, n, &front_notes_);
    if (!front_notes_.empty()) {
        std::lock_guard<std::mutex> lk(done_mu_);
        notes_.insert(notes_.end(), front_notes_.begin(), front_notes_.end());
        front_notes_.clear();
    }
}

const u32* GsThread::clut_slot(const detail::State& st) {
    const detail::ClutKey k = detail::clut_key(st);
    const u64 gen = mem_.clut_generation();
    if (clut_valid_ && gen == clut_gen_ && k.key == clut_key_ && k.texa == clut_texa_) {
        clut_use_[clut_cur_] = seq_ + 1;
        return clut_ring_.get() + clut_cur_ * 256u;
    }
    const unsigned slot = (clut_cur_ + 1u) % kClutSlots;
    wait_done(clut_use_[slot], WaitClutSlot);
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
    if (seq_ >= kRing) wait_done(seq_ - kRing + 1, WaitRing);  // the job that last used this slot is done
    j.seq = seq_;
    ring_[seq_ % kRing] = j;
    ++seq_;
    pub_.store(seq_);
    work_.notify();
    ++diag_.jobs;
}

void GsThread::exec_draw(const Cmd& c) {
    Job j;
    j.p = c.get<Prim>();
    const Prim& p = j.p;
    const GsRegs& g = *front_regs_;
    const u32 k = p.ctx();
    j.st = detail::decode_state(p, g);
    const u64 xyoffset = g.r[R::XYOFFSET_1 + k];
    j.ofx = f::xyoffset_x(xyoffset);
    j.ofy = f::xyoffset_y(xyoffset);
    const detail::State& st = j.st;
    s64 bx0, bx1, by0, by1;
    if (!prim_box(p, st.sx0, st.sx1, st.sy0, st.sy1, j.ofx, j.ofy, bx0, bx1, by0, by1)) return;  // culled already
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
    if (tex) {
        // M9: a sprite's own UV box (a post-process pass copying one region
        // of a buffer into another no longer counts as reading its frame).
        u32 tu0 = st.wu.min_out(), tu1 = st.wu.max_out(), tv0 = st.wv.min_out(), tv1 = st.wv.max_out();
        Rasterizer::sprite_texels(p, st, tu0, tu1, tv0, tv1);
        add_rect(tp, st.tsw, st.tbp, tu0, tu1, tv0, tv1);
    }
    const u32 fpr0 = y0 >> st.fsw.ph_log, fpr1 = y1 >> st.fsw.ph_log;
    const u32 zpr0 = y0 >> st.zsw.ph_log, zpr1 = y1 >> st.zsw.ph_log;

    SerialWhy serial = SerialWhyCount;
    if (!rows_disjoint(st.fsw, x1, fpr0, fpr1))
        serial = SerialFrameRows;
    else if (zacc && !rows_disjoint(st.zsw, x1, zpr0, zpr1))
        serial = SerialZRows;
    else if (fp.meets(zp))
        serial = SerialFrameZ;
    else if (tex && tp.meets(fp))
        serial = SerialTexFrame;
    else if (tex && tp.meets(zp))
        serial = SerialTexZ;
    if (serial != SerialWhyCount) {
        // Drawn whole, in order, by the front.
        ++diag_.serial_why[serial];
        barrier(WaitSerial);
        const phase::Scope fs(phase::FrontSerial, phase::g_front);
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

    // Against the jobs in flight: the latest job this one must not overlap.
    Deps& d = *deps_;
    u64 need = 0;
    WaitWhy why = WaitTexture;  // the reason behind the largest `need` (diagnostics)
    auto at_least = [&](u64 v, WaitWhy w) {
        if (v > need) {
            need = v;
            why = w;
        }
    };
    // The buffer's slot: same (psm, bp, bw) as recent jobs, with the page
    // rows of all of them still apart; else a slot whose jobs are done.
    auto surface = [&](u32 psm, u32 bp, u32 bw, const GsMemory::Swz& sw, u32 pr0, u32 pr1,
                       u32 keep) -> Deps::Surf& {
        for (Deps::Surf& s : d.surf) {
            if (s.id == 0 || s.psm != psm || s.bp != bp || s.bw != bw) continue;
            const u32 lo = pr0 < s.pr_lo ? pr0 : s.pr_lo, hi = pr1 > s.pr_hi ? pr1 : s.pr_hi;
            if (span_disjoint(sw, lo, hi)) {
                s.pr_lo = lo;
                s.pr_hi = hi;
            } else {
                at_least(s.last, WaitRows);  // after those, only this job's rows are in flight
                s.pr_lo = pr0;
                s.pr_hi = pr1;
            }
            return s;
        }
        // A new buffer takes the slot with the oldest last job (never the
        // slot `keep`, the frame of this very prim).
        Deps::Surf* pick = nullptr;
        for (Deps::Surf& s : d.surf)
            if ((keep == 0 || s.id != keep) && (!pick || s.last < pick->last)) pick = &s;
        at_least(pick->last, WaitEvict);
        pick->psm = psm;
        pick->bp = bp;
        pick->bw = bw;
        pick->pr_lo = pr0;
        pick->pr_hi = pr1;
        pick->id = ++d.next_id;
        return *pick;
    };
    const u32 fid = surface(st.fpsm, st.fbp, st.fbw, st.fsw, fpr0, fpr1, 0).id;
    // (A Z buffer with the frame's own (psm, bp, bw) meets fp: drawn serially above.)
    const u32 zid = zacc ? surface(st.zpsm, st.zbp, st.fbw, st.zsw, zpr0, zpr1, fid).id : 0;
    if (tex) tp.each([&](u32 pg) { at_least(d.wseq[pg], WaitTexture); });
    auto writes = [&](const PageSet& ps, u32 id) {
        ps.each([&](u32 pg) {
            at_least(d.rseq[pg], WaitReadBy);
            if (d.wid[pg] != id) at_least(d.wseq[pg], WaitOtherBuf);
        });
    };
    writes(fp, fid);
    if (zacc) writes(zp, zid);
    wait_done(need, why);

    j.clut =(st.tme && st.tkind == detail::TexKind::Clut) ? clut_slot(st) : clut_ring_.get();
    const u64 mine = seq_ + 1;
    publish(j);
    fp.each([&](u32 pg) {
        d.wseq[pg] = mine;
        d.wid[pg] = fid;
    });
    if (zacc)
        zp.each([&](u32 pg) {
            d.wseq[pg] = mine;
            d.wid[pg] = zid;
        });
    if (tex) tp.each([&](u32 pg) { d.rseq[pg] = mine; });
    for (Deps::Surf& s : d.surf)
        if (s.id == fid || (zacc && s.id == zid)) s.last = mine;
}

// --- workers ------------------------------------------------------------------------------

void GsThread::worker_main(unsigned k) {
    const unsigned n = static_cast<unsigned>(lanes_.size());
    unsigned at = (k * kLanesPerWorker) % n;  // spread the workers over the lanes
    // A lane with jobs to draw that nobody holds.
    auto open = [&](const Lane& l) { return l.done.load() < pub_.load() && !l.busy.load(); };
    for (;;) {
        bool drew = false;
        for (unsigned i = 0; i < n && !drew; ++i) {
            const unsigned li = (at + i) % n;
            Lane& l = *lanes_[li];
            if (!open(l) || l.busy.exchange(true)) continue;
            const phase::Scope wb(1, phase::g_worker[k % phase::kWorkerTags]);
            // Held: draw the next jobs of this lane's rows, in order.
            u64 next = l.done.load();
            const u64 pub = pub_.load();
            const u64 end = pub - next > kLaneChunk ? next + kLaneChunk : pub;
            for (; next < end; ++next) {
                const Job& j = ring_[next % kRing];
                if (l.rows.any(j.y0, j.y1)) {
                    l.xlog.job = j.seq;
                    Rasterizer::draw_rows(j.p, j.st, j.ofx, j.ofy, j.clut, mem_, l.rows, l.stats, &l.xlog);
                }
                l.done.store(next + 1);
                drain_.notify();
            }
            l.busy.store(false);
            if (end < pub) work_.notify();  // more there: another worker may take it
            at = li;                        // stay with these rows (their cache lines)
            drew = true;
        }
        if (drew) continue;
        work_.wait([&] {
            if (workers_stop_.load()) return true;
            for (const auto& l : lanes_)
                if (open(*l)) return true;
            return false;
        });
        if (workers_stop_.load()) return;
    }
}

}  // namespace ps2::gs
