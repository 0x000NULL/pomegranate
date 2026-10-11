// The GPU GS backend (M12): see gpu_gs.h and DECISIONS #111.
#include "gs/gpu/gpu_gs.h"

#include <algorithm>
#include <cstring>
#include <vector>

#include <cstdio>
#include <cstdlib>

#include "gpu/shaders/draw_rec.h"
#include "gs/gs_raster_state.h"
#include "gs/gs_swizzle_tables.h"
#include "shaders/capture.spv.h"
#include "shaders/clut.spv.h"
#include "shaders/copy.spv.h"
#include "shaders/draw.spv.h"
#include "shaders/draw_wave.spv.h"
#include "shaders/upload.spv.h"

namespace ps2::gs {

using namespace pages;
namespace R = ::ps2::ee::gs::reg;

namespace {

constexpr u64 kPageBytes = 8192;
constexpr u64 kStagingBytes = u64{16} << 20;  ///< per slot (gpu::Context::kSlots)
constexpr u32 kMaxGroups = 4096;  ///< upload kernel workgroups (grid-stride beyond)
constexpr u32 kMaxRecs = 8192;    ///< draw records per submit (per slot)
constexpr u32 kBinWords = 4u << 20;  ///< tile list words per submit (per slot)
constexpr u32 kSlots = gpu::Context::kSlots;
/// GPU prims after which the open batch is submitted (G5): the GPU starts
/// on them while the emulation thread records the next ones.
constexpr u32 kSubmitPrims = 256;
constexpr u32 kTiles = 256 * 256;    ///< 8x8 tiles over the 2048 x 2048 address space
constexpr u32 kSnapNoWriter = 0x0FFFFFFFu;  ///< DR_SNAP_TAB: no pixel of the prim writes the page

/// A memo key's hash: every word mixed in (a multiply then a shift, so
/// high bits reach the low ones the set index uses).
u64 memo_hash(const std::vector<u64>& k) {
    u64 h = 0x9E3779B97F4A7C15ull;
    for (u64 x : k) {
        h ^= x;
        h *= 0xBF58476D1CE4E5B9ull;
        h ^= h >> 31;
    }
    return h ^ (h >> 29);
}

/// The entry of `memo` (sets of `ways`) holding `key`, with `hit`; else the
/// set's least recently used entry, to be refilled. Marks it used.
template <class E>
E& memo_entry(std::vector<E>& memo, u32 ways, const std::vector<u64>& key, u64& tick, bool& hit) {
    E* set = &memo[(memo_hash(key) % (memo.size() / ways)) * ways];
    E* lru = set;
    hit = false;
    for (u32 i = 0; i < ways; ++i) {
        if (set[i].key == key) {
            lru = &set[i];
            hit = true;
            break;
        }
        if (set[i].used < lru->used) lru = &set[i];
    }
    lru->used = ++tick;
    return *lru;
}
constexpr u32 kClutWords = 768;  ///< a CLUT in cluts_ (clut.comp's layout)
/// A slot's capture region (capture.comp's layout): 1M words holds a
/// 1024 x 1000 frame and its tables; a larger one is captured on the CPU.
constexpr u32 kCapWords = 1u << 20;
/// CLUT versions per submit (per slot): at most one per GPU prim.
constexpr u32 kMaxCluts = 2 * kSubmitPrims;
constexpr u64 kClutDown = GsMemory::kBytes + kGsPages * 4u;  ///< the CLUT's bytes in readback_

/// GsMemory::Swz as the kernels take it (gs_mem.glsl).
struct GSwz {
    u32 lut_off, pw_log, ph_log, ppr, base, mask, xshift, cls;
};

struct UploadPush {
    GSwz s;
    u32 x0, y0, w, start, count, nb, byte_off, has_first, first, groups;
};
static_assert(sizeof(UploadPush) <= 128);

struct CopyPush {
    GSwz src, dst;
    u32 sx, sy, dx, dy, w, h;
};
static_assert(sizeof(CopyPush) <= 128);

struct ClutPush {
    GSwz s;
    u32 csm2, t8, c16, base, x0, y0;
};
static_assert(sizeof(ClutPush) <= 128);

struct CapturePush {
    GSwz s0, s1;
    u32 psm0, psm1, dbx0, dby0, dbx1, dby1, width, height, bg, flags, alp, at;
};
static_assert(sizeof(CapturePush) <= 128);

struct WavePush {
    u32 n;         ///< members (#130)
    u32 a, b;      ///< level = a * dx + b * dy (draw_wave.comp)
    u32 base[16];  ///< their records, in CPU order
};
static_assert(sizeof(WavePush) <= 128);

struct DrawPush {
    u32 tiles;  ///< the batch's first tile header in bins
    u32 index;  ///< its index list
};

/// A Swz as the kernels take it (all zero for an invalid psm: mask 0).
GSwz gswz(const GsMemory::Swz& s, const u32* lut_off) {
    if (!s.valid()) return GSwz{};
    return GSwz{lut_off[swz::layout_index(s.psm)], s.pw_log, s.ph_log, s.ppr, s.base, s.mask, s.xshift, s.cls};
}

template <class T>
std::span<const u8> bytes_of(const T& v) {
    return {reinterpret_cast<const u8*>(&v), sizeof v};
}

/// The same transfer at the same point (GsThread's coalescing test).
bool same_trx(const GsMemory::Trx& a, const GsMemory::Trx& b) {
    return a.active == b.active && a.dir == b.dir && a.psm == b.psm && a.bp == b.bp && a.bw == b.bw && a.x0 == b.x0 &&
           a.y0 == b.y0 && a.w == b.w && a.h == b.h && a.x == b.x && a.y == b.y && a.carry_n == b.carry_n &&
           std::memcmp(a.carry, b.carry, sizeof a.carry) == 0;
}

/// A w x h region from (x0, y0) of buffer `sw` whose pixels all map to
/// distinct memory bits: no wrap at 2048, x inside the buffer width, and
/// page rows that do not wrap the 4 MB (the reasoning of rows_disjoint).
bool one_to_one(const GsMemory::Swz& sw, u32 x0, u32 y0, u32 w, u32 h) {
    if (!sw.valid() || w == 0 || h == 0 || x0 + w > 2048u || y0 + h > 2048u) return false;
    return ((x0 + w - 1u) >> sw.pw_log) < sw.ppr && span_disjoint(sw, y0 >> sw.ph_log, (y0 + h - 1u) >> sw.ph_log);
}

}  // namespace

std::unique_ptr<GpuGs> GpuGs::create(GsMemory& mem, Rasterizer& raster, std::string* err) {
    std::unique_ptr<GpuGs> g(new GpuGs(mem, raster));
    if (!g->init(err)) return nullptr;
    return g;
}

bool GpuGs::init(std::string* err) {
    vk_ = gpu::Context::create(err);
    if (!vk_) return false;
    const VkBufferUsageFlags dev = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
                                   VK_BUFFER_USAGE_TRANSFER_DST_BIT;
    // The swizzle tables of the eight layouts, one after another, a u32 per
    // entry (GsMemory::swz's tables at bp 0 - the in-page part only).
    static constexpr u32 kReps[8] = {psm::CT32, psm::Z32, psm::CT16, psm::CT16S,
                                     psm::Z16,  psm::Z16S, psm::T8,  psm::T4};
    std::vector<u32> lut;
    for (unsigned li = 0; li < 8; ++li) {
        const GsMemory::Swz s = GsMemory::swz(kReps[li], 0, 1);
        lut_off_[li] = static_cast<u32>(lut.size());
        const u32 n = 1u << (s.pw_log + s.ph_log);
        for (u32 k = 0; k < n; ++k) lut.push_back(s.lut[k]);
    }
    if (!vk_->create_buffer(GsMemory::kBytes, dev, false, vram_, err) ||
        !vk_->create_buffer(kGsPages * 4u, dev, false, classes_, err) ||
        !vk_->create_buffer(lut.size() * 4u, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, lut_, err, true) ||
        !vk_->create_buffer(kStagingBytes * kSlots, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                            true, staging_, err) ||
        !vk_->create_buffer(kClutDown + kClutWords * 4u, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true, readback_, err, false,
                            true) ||
        !vk_->create_buffer(u64{kClutWords} * (1u + kMaxCluts * kSlots) * 4u, dev, false, cluts_, err))
        return false;
    std::memcpy(lut_.map, lut.data(), lut.size() * 4u);
    if (!vk_->create_kernel(std::span<const u32>(upload_spv, sizeof upload_spv / 4), 4, sizeof(UploadPush), upload_k_,
                            err) ||
        !vk_->create_kernel(std::span<const u32>(copy_spv, sizeof copy_spv / 4), 3, sizeof(CopyPush), copy_k_, err) ||
        !vk_->create_kernel(std::span<const u32>(clut_spv, sizeof clut_spv / 4), 4, sizeof(ClutPush), clut_k_, err) ||
        !vk_->create_buffer(u64{kCapWords} * kSlots * 4u, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, cap_, err, false,
                            true) ||
        !vk_->create_kernel(std::span<const u32>(capture_spv, sizeof capture_spv / 4), 4, sizeof(CapturePush),
                            cap_k_, err))
        return false;
    const gpu::Buffer* ub[4] = {&vram_, &classes_, &lut_, &staging_};
    vk_->bind(upload_k_, ub);
    const gpu::Buffer* cb[3] = {&vram_, &classes_, &lut_};
    vk_->bind(copy_k_, cb);
    const gpu::Buffer* kb[4] = {&vram_, &classes_, &lut_, &cluts_};
    vk_->bind(clut_k_, kb);
    const gpu::Buffer* pb[4] = {&vram_, &classes_, &lut_, &cap_};
    vk_->bind(cap_k_, pb);
    // G3: draws need 64-bit shader integers; without them every draw runs
    // on the CPU.
    if (vk_->int64()) {
        if (!vk_->create_buffer(u64{kMaxRecs} * kSlots * DR_WORDS * 4u, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, recs_,
                                err, true) ||
            !vk_->create_buffer(ST_WORDS * 4u, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, stats_, err, true) ||
            !vk_->create_buffer(u64{kBinWords} * kSlots * 4u, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, bins_, err,
                                true) ||
            !vk_->create_buffer(GsMemory::kBytes + kGsPages * 4u, dev, false, snap_, err) ||
            !vk_->create_kernel(std::span<const u32>(draw_spv, sizeof draw_spv / 4), 8, sizeof(DrawPush), draw_k_,
                                err))
            return false;
        const gpu::Buffer* db[8] = {&vram_, &classes_, &lut_, &recs_, &stats_, &bins_, &snap_, &cluts_};
        vk_->bind(draw_k_, db);
        // #124: self-sampling prims drawn in levels need 256 invocations a
        // workgroup (Vulkan guarantees 128); without them they stay on the CPU.
        if (vk_->max_group() >= 256) {
            if (!vk_->create_kernel(std::span<const u32>(draw_wave_spv, sizeof draw_wave_spv / 4), 8,
                                    sizeof(WavePush), wave_k_, err))
                return false;
            vk_->bind(wave_k_, db);
        }
#if defined(PS2EMU_CHECK)
        gcls_ref_.assign(kGsPages, 0);
#endif
        rec_host_.assign(u64{kMaxRecs} * DR_WORDS, 0);
        tile_count_.assign(kTiles, 0);
        tile_pos_.assign(kTiles, 0);
        stats_dirty_ = true;
        take_stats();  // clears the block
    }
    cpu_only_.all();  // nothing uploaded yet
    if (std::getenv("PS2EMU_GS_GPU_POISON")) {
        // Diagnostic (M12 G4): device memory starts as garbage on real GPUs
        // and zeroed on lavapipe; a pattern makes a read of a page that was
        // never uploaded show everywhere.
        record();
        vk_->fn().CmdFillBuffer(vk_->cmd(), vram_.buf, 0, GsMemory::kBytes, 0xA5C3E1F7u);
        if (snap_.buf) vk_->fn().CmdFillBuffer(vk_->cmd(), snap_.buf, 0, GsMemory::kBytes, 0x5A3C1E7Fu);
        vk_->fn().CmdFillBuffer(vk_->cmd(), cluts_.buf, 0, VK_WHOLE_SIZE, 0x7E1F3C5Au);
        vk_->barrier_all();
    }
    return true;
}

void GpuGs::lose(const std::string& err) {
    if (!lost_) std::fprintf(stderr, "ps2emu: --gs gpu: %s; the graphics card was lost\n", err.c_str());
    lost_ = true;
    recording_ = false;
    caps_.clear();
}

GpuGs::~GpuGs() {
    if (!vk_) return;
    if (!lost_) flush();
    vk_->destroy(upload_k_);
    vk_->destroy(copy_k_);
    vk_->destroy(clut_k_);
    vk_->destroy(cap_k_);
    if (draw_k_.valid()) vk_->destroy(draw_k_);
    if (wave_k_.valid()) vk_->destroy(wave_k_);
    for (gpu::Buffer* b :
         {&vram_, &classes_, &lut_, &staging_, &readback_, &recs_, &stats_, &bins_, &snap_, &cluts_, &cap_})
        if (b->valid()) vk_->destroy(*b);
}

// --- recording ---------------------------------------------------------------------------

void GpuGs::copy_pages(const PageSet& ps, const gpu::Buffer& src, const gpu::Buffer& dst) {
    copy_regions_.clear();
    ps.each([&](u32 p) {
        if (!copy_regions_.empty() && copy_regions_.back().srcOffset + copy_regions_.back().size == u64{p} * kPageBytes)
            copy_regions_.back().size += kPageBytes;
        else
            copy_regions_.push_back({u64{p} * kPageBytes, u64{p} * kPageBytes, kPageBytes});
    });
    if (!copy_regions_.empty())
        vk_->fn().CmdCopyBuffer(vk_->cmd(), src.buf, dst.buf, static_cast<u32>(copy_regions_.size()),
                                copy_regions_.data());
}

void GpuGs::record() {
    if (recording_) return;
    vk_->begin();
    recording_ = true;
}

void GpuGs::submit() {
    if (lost_) return;
    flush_image();
    flush_draws();
    if (recording_) {
        // The slot's records, built in host memory (draw_gpu), in one copy.
        const u32 first = kMaxRecs * vk_->slot();
        if (recs_used_ > first)
            std::memcpy(static_cast<u32*>(recs_.map) + u64{first} * DR_WORDS, rec_host_.data(),
                        u64{recs_used_ - first} * DR_WORDS * 4u);
        std::string err;
        const phase::Scope ph(phase::GpuWaitRing);  // waits only for the slot two submits back
        if (!vk_->submit(&err)) {
            lose(err);  // the GS's memory is gone: nothing can continue exactly
            return;
        }
        ++diag_.submits;
        ++diag_.submit_why[cause_];
        recording_ = false;
    }
    reset_slot();
}

void GpuGs::flush() {
    if (lost_) return;
    submit();
    std::string err;
    const phase::Scope ph(phase::GpuWait);
    if (!vk_->wait_all(&err)) {
        lose(err);
        return;
    }
    take_stats();
}

void GpuGs::reset_slot() {
    const u32 s = vk_->slot();
    retire_slot_captures(s);  // done: submit() waited for the slot
    staged_ = kStagingBytes * s;
    recs_used_ = kMaxRecs * s;
    bins_used_ = kBinWords * s;
    slot_prims_ = 0;
    clut_vers_used_ = kMaxCluts * s;
    clut_ver_ = 0;  // a draw in this slot copies the CLUT into the slot's region
}

void GpuGs::flush_draws() {
    close_wave_group();  // #130: before anything recorded after it
    if (batch_.empty()) return;
    const phase::Scope ph(phase::GpuBin);
    // Counting sort by tile, kick order kept within each tile; triangles
    // skip the tiles of their box they cannot cover (TriCull): tile (tx,
    // ty) when every edge's best corner of it, clipped to the box, passes.
    // In one tile row that corner's x is monotone in tx (min(x1, 8 tx + 7)
    // for a > 0, max(x0, 8 tx) for a < 0), so each edge passes on a prefix
    // or suffix of the row and all three on one run of tiles (#122): the
    // tiles tested before, exactly. Each edge's end of the run is solved
    // for directly (#133; a binary search per edge before): with a > 0 the
    // corner passes when x >= ceil((bias - ym) / a), so from the first tx
    // with 8 tx + 7 reaching that x, if x1 does; with a < 0 when x <=
    // floor((ym - bias) / -a), so up to the last tx with 8 tx not past it,
    // if x0 is not. The terms are the per-tile test's (bias is small), so
    // they fit as its do.
    auto run = [&](const BatchPrim& b, u32 ty, u32& lo, u32& hi) {
        lo = b.tx0;
        hi = b.tx1;
        if (b.tri < 0) return true;
        const TriCull& t = batch_tri_[static_cast<u32>(b.tri)];
        const s64 y0 = std::max<s64>(t.y0, s64{ty} * 8), y1 = std::min<s64>(t.y1, s64{ty} * 8 + 7);
        s64 l = lo, h = hi;
        for (unsigned i = 0; i < 3; ++i) {
            const s64 a = t.a[i], ym = t.b[i] * (t.b[i] > 0 ? y1 : y0) + t.c[i];
            if (a > 0) {  // passes from some tx on
                const s64 xm = ceil_div(t.bias[i] - ym, a);
                if (t.x1 < xm) return false;
                l = std::max(l, ceil_div(xm - 7, 8));
            } else if (a < 0) {  // passes up to some tx
                const s64 xm = floor_div(ym - t.bias[i], -a);
                if (t.x0 > xm) return false;
                h = std::min(h, floor_div(xm, 8));
            } else if (ym < t.bias[i]) {
                return false;
            }
            if (l > h) return false;
        }
        lo = static_cast<u32>(l);
        hi = static_cast<u32>(h);
        return true;
    };
    tile_list_.clear();
    bin_hits_.clear();
    for (const BatchPrim& b : batch_) {
        diag_.bin_tested += static_cast<u64>(b.ty1 - b.ty0 + 1) * static_cast<u64>(b.tx1 - b.tx0 + 1);
        for (u32 ty = b.ty0; ty <= b.ty1; ++ty) {
            u32 lo, hi;
            if (!run(b, ty, lo, hi)) continue;
            for (u32 tx = lo; tx <= hi; ++tx) {
                const u32 tile = ty * 256u + tx;
                if (tile_count_[tile]++ == 0) tile_list_.push_back(tile);
                bin_hits_.push_back(u64{tile} << 32 | b.base);
            }
        }
    }
    const u32 ntiles = static_cast<u32>(tile_list_.size());
    const u32 tiles_at = bins_used_, index_at = bins_used_ + 4u * ntiles;
    // Built in host memory and copied once: bins_ is write-combined device
    // memory (#120), where scattered word stores are slow.
    bin_words_.resize(4u * ntiles + bin_hits_.size());
    u32* const hw = bin_words_.data();
    u32* const iw = hw + 4u * ntiles;
    u32 pos = 0, longest = 0;
    for (u32 i = 0; i < ntiles; ++i) {
        const u32 t = tile_list_[i];
        u32* h = hw + 4u * i;
        h[0] = t % 256u;
        h[1] = t / 256u;
        h[2] = pos;
        h[3] = tile_count_[t];
        longest = std::max(longest, tile_count_[t]);
        tile_pos_[t] = pos;
        pos += tile_count_[t];
    }
    for (u64 e : bin_hits_) iw[tile_pos_[e >> 32]++] = static_cast<u32>(e);
    for (u32 t : tile_list_) tile_count_[t] = 0;
#if defined(PS2EMU_CHECK)
    {
        // The runs bin exactly the tiles the per-tile test passes.
        u32 n = 0;
        for (const BatchPrim& b : batch_)
            for (u32 ty = b.ty0; ty <= b.ty1; ++ty) {
                u32 lo, hi;
                const bool any = run(b, ty, lo, hi);
                for (u32 tx = b.tx0; tx <= b.tx1; ++tx) {
                    bool in = true;
                    if (b.tri >= 0) {
                        const TriCull& t = batch_tri_[static_cast<u32>(b.tri)];
                        const s64 x0 = std::max<s64>(t.x0, s64{tx} * 8), x1 = std::min<s64>(t.x1, s64{tx} * 8 + 7);
                        const s64 y0 = std::max<s64>(t.y0, s64{ty} * 8), y1 = std::min<s64>(t.y1, s64{ty} * 8 + 7);
                        for (unsigned i = 0; i < 3; ++i)
                            if (t.a[i] * (t.a[i] > 0 ? x1 : x0) + t.b[i] * (t.b[i] > 0 ? y1 : y0) + t.c[i] < t.bias[i])
                                in = false;
                    }
                    PS2_ASSERT(in == (any && tx >= lo && tx <= hi));
                    n += in;
                }
            }
        PS2_ASSERT(n == pos);
    }
#endif
    std::memcpy(static_cast<u32*>(bins_.map) + tiles_at, hw, bin_words_.size() * 4u);
    bins_used_ = index_at + pos;
    record();
    if (!batch_snap_.empty()) {
        // The snapshot: the pages self-sampling prims read, and every page
        // class, as the batch finds them (earlier batches are complete:
        // barrier_all after each).
        copy_pages(batch_snap_, vram_, snap_);
        const VkBufferCopy cls{0, GsMemory::kBytes, kGsPages * 4u};
        vk_->fn().CmdCopyBuffer(vk_->cmd(), classes_.buf, snap_.buf, 1, &cls);
        vk_->barrier_all();
        vk_->mark(TSnap);
        batch_snap_.clear();
    }
    for (u32 done = 0; done < ntiles;) {  // at most 65535 workgroups a dispatch
        const u32 n = std::min<u32>(ntiles - done, 65535u);
        const DrawPush push{tiles_at + 4u * done, index_at};
        vk_->dispatch(draw_k_, bytes_of(push), n);
        done += n;
    }
    vk_->barrier_all();
    vk_->mark(TDraw);
    stats_dirty_ = true;
    batch_surf_.clear();
    batch_.clear();
    batch_tri_.clear();
    batch_w_.clear();
    batch_r_.clear();
    batch_entries_ = 0;
    ++diag_.batches;
    diag_.tiles += ntiles;
    diag_.tile_prims += pos;
    diag_.chain += longest;
}

void GpuGs::take_stats() {
    if (!stats_dirty_) return;
    stats_dirty_ = false;
    u32* s = static_cast<u32*>(stats_.map);
    auto w64 = [&](u32 i) { return u64{s[i]} | (u64{s[i + 1]} << 32); };
    raster_.stats.pixels += w64(ST_PIXELS);
    raster_.stats.texels += w64(ST_TEXELS);
    GsMemory::CrossLog log{};
    log.reads = w64(ST_CROSS);
    log.seen = w64(ST_SEEN);
    for (unsigned b = 0; b < GsMemory::kCrossPairs; ++b) {
        if (!(log.seen & (u64{1} << b))) continue;
        // The page of the log line is the lowest one that had the pair (the
        // CPU logs the first in drawing order); the counts are the same.
        log.first[b].page = s[ST_PAGE + b];
        log.first[b].was = static_cast<u8>(b / 8u + 1u);
    }
    if (log.reads || log.seen) {
        GsMemory::CrossLog* l = &log;
        mem_.merge_cross(&l, 1, nullptr);
    }
    std::memset(s, 0, ST_PAGE * 4u);
    std::memset(s + ST_PAGE, 0xFF, (ST_WORDS - ST_PAGE) * 4u);
}

u64 GpuGs::stage(u64 n) {
    n = (n + 15u) & ~u64{15};
    staged_ = (staged_ + 15u) & ~u64{15};  // an open image may have left it unaligned
    if (staged_ + n > kStagingBytes * (vk_->slot() + 1u)) {
        cause_ = 6;
        submit();
    }
    const u64 off = staged_;
    staged_ += n;
    return off;
}

void GpuGs::to_gpu(const PageSet& ps) {
    const PageSet need = ps & cpu_only_;
    if (need.empty()) return;
    need.each([&](u32 p) {
        const u64 off = stage(kPageBytes);  // may flush: record() after it
        record();
        std::memcpy(static_cast<u8*>(staging_.map) + off, mem_.words() + u64{p} * (kPageBytes / 4u), kPageBytes);
        const VkBufferCopy c{off, u64{p} * kPageBytes, kPageBytes};
        vk_->fn().CmdCopyBuffer(vk_->cmd(), staging_.buf, vram_.buf, 1, &c);
        vk_->fn().CmdFillBuffer(vk_->cmd(), classes_.buf, u64{p} * 4u, 4, mem_.page_classes()[p]);
        ++diag_.pages_up;
    });
    vk_->barrier_all();
    vk_->mark(TUpload);
    cpu_only_.remove(need);
}

void GpuGs::to_cpu() {
    PageSet all;
    all.all();
    to_cpu(all, true);
}

void GpuGs::to_cpu(const PageSet& need, bool clut) {
    flush_image();
    // A CPU op on pages the open batch touches: the batch is recorded first
    // (the downloads, and any later upload of what the op writes, come after
    // it in the command buffer).
    if (need.meets(batch_w_) || need.meets(batch_r_)) flush_draws();
    const PageSet down = gpu_newer_ & need;
    const bool cl = clut && clut_at_ == ClutAt::Gpu;
    if (down.empty() && !cl) return;
    record();
    if (cl) {
        const VkBufferCopy c{0, kClutDown, GsMemory::kClutHalfwords * 4u};
        vk_->fn().CmdCopyBuffer(vk_->cmd(), cluts_.buf, readback_.buf, 1, &c);
    }
    copy_pages(down, vram_, readback_);
    const VkBufferCopy cls{0, GsMemory::kBytes, kGsPages * 4u};
    vk_->fn().CmdCopyBuffer(vk_->cmd(), classes_.buf, readback_.buf, 1, &cls);
    vk_->barrier_all();
    vk_->mark(TDownload);
    flush();
    const u8* rb = static_cast<const u8*>(readback_.map);
    const u32* rcls = reinterpret_cast<const u32*>(rb + GsMemory::kBytes);
    down.each([&](u32 p) {
        std::memcpy(mem_.words() + u64{p} * (kPageBytes / 4u), rb + u64{p} * kPageBytes, kPageBytes);
        mem_.set_page_class(p, static_cast<u8>(rcls[p]));
        ++diag_.pages_down;
        ++diag_.pages_down_why[cause_ < 6 ? cause_ : 5];
    });
    gpu_newer_.remove(down);
    if (cl) {
        const u32* w = reinterpret_cast<const u32*>(rb + kClutDown);
        u16 h[GsMemory::kClutHalfwords];
        for (u32 i = 0; i < GsMemory::kClutHalfwords; ++i) h[i] = static_cast<u16>(w[i]);
        mem_.set_clut(h);
        clut_at_ = ClutAt::Both;
        ++diag_.clut_downs;
    }
}

void GpuGs::clut_to_gpu() {
    if (clut_at_ != ClutAt::Cpu) return;
    const u64 off = stage(kClutWords * 4u);  // may flush: record() after it
    record();
    u32* w = reinterpret_cast<u32*>(static_cast<u8*>(staging_.map) + off);
    const u16* h = mem_.clut_halfwords();
    for (u32 i = 0; i < 512u; ++i) w[i] = h[i];
    for (u32 i = 0; i < 256u; ++i) w[512u + i] = u32{h[i]} | (u32{h[256u + i]} << 16);
    const VkBufferCopy c{off, 0, kClutWords * 4u};
    vk_->fn().CmdCopyBuffer(vk_->cmd(), staging_.buf, cluts_.buf, 1, &c);
    vk_->barrier_all();
    vk_->mark(TUpload);
    clut_at_ = ClutAt::Both;
    ++diag_.clut_ups;
}

u32 GpuGs::clut_version() {
    if (clut_ver_ != 0) return clut_ver_ - 1u;
    const u32 at = (1u + clut_vers_used_++) * kClutWords;
    record();
    const VkBufferCopy c{0, u64{at} * 4u, kClutWords * 4u};
    vk_->fn().CmdCopyBuffer(vk_->cmd(), cluts_.buf, cluts_.buf, 1, &c);
    vk_->barrier_all();
    vk_->mark(TClut);
    clut_ver_ = at + 1u;
    ++diag_.clut_vers;
    return at;
}

// --- commands ----------------------------------------------------------------------------

void GpuGs::draw(const Prim& p, const GsRegs& regs, bool ok) {
    if (lost_) return;
    if (p.type < 7) ++raster_.stats.prims[p.type];
    if (!ok) return;
    PageSet written, touched;
    bool clut = false;
    {
        const phase::Scope ph(phase::GpuRecord);
        if (draw_gpu(p, regs, written, touched, clut)) return;
    }
    const phase::Scope ph(phase::GpuCpu);
    // On the CPU mirror: the pages it may touch (and the CLUT it reads)
    // downloaded, the ones it may write then newer there.
    cause_ = clut && clut_at_ == ClutAt::Gpu ? 1 : 0;
    to_cpu(touched, clut);
    raster_.draw_checked(p, regs, mem_);
    cpu_only_ |= written;
    ++diag_.cpu_draws;
}

bool GpuGs::draw_gpu(const Prim& p, const GsRegs& regs, PageSet& written, PageSet& touched, bool& clut) {
    const detail::State st = detail::decode_state(p, regs);
    clut = st.tme && st.tkind == detail::TexKind::Clut;
    const u64 xyoffset = regs.r[R::XYOFFSET_1 + p.ctx()];
    const s64 ofx = f::xyoffset_x(xyoffset), ofy = f::xyoffset_y(xyoffset);
    s64 bx0, bx1, by0, by1;
    if (!prim_box(p, st.sx0, st.sx1, st.sy0, st.sy1, ofx, ofy, bx0, bx1, by0, by1)) return true;  // draws nothing
    const u32 x0 = static_cast<u32>(bx0), x1 = static_cast<u32>(bx1), y0 = static_cast<u32>(by0),
              y1 = static_cast<u32>(by1);
    // The footprint and the serial conditions of GsThread::exec_draw.
    PageSet fp, zp, tp;
    add_rect(fp, st.fsw, st.fbp, x0, x1, y0, y1);
    const bool zacc = st.zvalid && (!st.zmsk || (st.zte && st.ztst >= 2));
    if (zacc) add_rect(zp, st.zsw, st.zbp, x0, x1, y0, y1);
    written = fp;
    written |= zp;
    const bool tex = st.tme && st.tkind != detail::TexKind::None;
    if (tex) {
        u32 tu0 = st.wu.min_out(), tu1 = st.wu.max_out(), tv0 = st.wv.min_out(), tv1 = st.wv.max_out();
        Rasterizer::sprite_texels(p, st, tu0, tu1, tv0, tv1);
        add_rect(tp, st.tsw, st.tbp, tu0, tu1, tv0, tv1);
    }
    touched = written;
    touched |= tp;
    if (!vk_->int64()) {
        ++diag_.cpu_draw_why[2];
        return false;
    }
    if (p.type != prim_type::SPRITE && p.type != prim_type::TRIANGLE && p.type != prim_type::LINE &&
        p.type != prim_type::POINT) {
        ++diag_.cpu_draw_why[0];
        return false;
    }
    const bool rows = !rows_disjoint(st.fsw, x1, y0 >> st.fsw.ph_log, y1 >> st.fsw.ph_log) ||
                      (zacc && !rows_disjoint(st.zsw, x1, y0 >> st.zsw.ph_log, y1 >> st.zsw.ph_log));
    const bool fz = fp.meets(zp), self = tex && (tp.meets(fp) || tp.meets(zp));
    // A prim sampling pages it writes: a snapshot can stand in for the
    // texture when the pixel order allows (checked below; sprites and UV
    // triangles) and the cross-format notes come out the same. A read sees
    // its page's class as the prim's earlier pixels left it. When no test
    // can stop a pixel's writes (`sure`), the kernel gets each page's first
    // writer and class (snap_tab) and picks the class a read sees on the
    // CPU; otherwise every class the read could see must give the
    // snapshot's notes - the writers' class is the texture's and the pages
    // read hold no other (0 is none). The pages read are the ones the
    // prim's taps exactly read (self_order_ok, #124), not its footprint.
    bool snap = false;
    // `sure`: no test stops a covered pixel's frame write (when there is a
    // frame) or Z write (when Z is written) - Pipe::tail: an alpha failure
    // still writes the frame with AFAIL FB_ONLY / RGB_ONLY and Z with
    // ZB_ONLY (#124).
    const bool apass = !st.ate || st.atst == 1;
    const bool sure = (st.fbits == 0 || apass || st.afail == 1 || st.afail == 3) &&
                      (!(st.zvalid && !st.zmsk) || apass || st.afail == 2) && (!st.date || st.fbits == 24) &&
                      (!(st.zvalid && st.zte) || st.ztst == 1);
    const bool own = self && !rows && !fz && (p.type == prim_type::SPRITE || p.type == prim_type::TRIANGLE);
    if (rows || fz || (self && !own)) {
        ++diag_.cpu_draw_why[1];
        ++diag_.serial_why[rows ? 0 : fz ? 1 : 2];
        return false;
    }
    Rasterizer::SpriteSetup sp{};
    Rasterizer::TriSetup tr{};
    Rasterizer::LineSetup ln;
    s64 ptu = 0, ptv = 0;    // a point's u, v
    s64 cx0, cx1, cy0, cy1;  // the clipped box (a line's: the scissor)
    if (p.type == prim_type::POINT) {
        if (!Rasterizer::point_setup(p, st, ofx, ofy, cx0, cy0, ptu, ptv)) return true;
        cx1 = cx0;
        cy1 = cy0;
    } else if (p.type == prim_type::LINE) {
        if (!Rasterizer::line_setup(p, st, ofx, ofy, ln)) return true;
        cx0 = st.sx0;
        cx1 = st.sx1;
        cy0 = st.sy0;
        cy1 = st.sy1;
    } else if (p.type == prim_type::SPRITE) {
        if (!Rasterizer::sprite_setup(p, st, ofx, ofy, sp)) return true;  // nothing inside the scissor
        cx0 = sp.x0;
        cx1 = sp.x1;
        cy0 = sp.y0;
        cy1 = sp.y1;
    } else {
        if (!Rasterizer::triangle_setup(p, st, ofx, ofy, tr)) return true;
        // The kernel's rebased interpolants: |sum w_i * (a_i - a_0)| <=
        // area * max |a_i - a_0| (0 <= w_i, sum w_i = area) must fit 63 bits.
        auto fits = [&](s64 a0, s64 a1, s64 a2) {
            const u64 d = static_cast<u64>(std::max({std::abs(a1 - a0), std::abs(a2 - a0)}));
            return d == 0 || static_cast<u64>(tr.area) <= (u64{1} << 62) / d;
        };
        const bool ok = (!st.zvalid || fits(p.v[0].z, p.v[1].z, p.v[2].z)) &&
                        (!st.tme || tr.stq || (fits(tr.s[0], tr.s[1], tr.s[2]) && fits(tr.t[0], tr.t[1], tr.t[2])));
        if (!ok) {
            ++diag_.cpu_draw_why[3];
            return false;
        }
        cx0 = tr.x0;
        cx1 = tr.x1;
        cy0 = tr.y0;
        cy1 = tr.y1;
    }
    u8 waves = 0;
    PageSet reads;      // the pages its texel taps read (self_order_ok)
    bool wave = false;  // #124: drawn alone by draw_wave.comp, in levels
    bool group = false;  // #130: drawn in a group's dispatch, without the first-writer table
    if (own) {
        const bool tri = p.type == prim_type::TRIANGLE;
        const bool ordered = !(tri && tr.stq) && self_order_ok(st, zacc, tri, sp, tr, sure ? &snap_tab_ : nullptr,
                                                               waves, reads);
        // Classes the reads can see, against `ok`: the writers' class must
        // be ok where the reads meet the written buffer, and the pages read
        // (all of them, or the written ones) may hold no other.
        const u16 ok = static_cast<u16>(1u | (1u << st.tsw.cls));
        auto quiet = [&](bool all) {
            bool q = (!reads.meets(fp) || st.fsw.cls == st.tsw.cls) && (!reads.meets(zp) || st.zsw.cls == st.tsw.cls);
            return q && classes_within(all ? reads : reads & written, ok);
        };
        snap = ordered && (sure || quiet(false));
        // Otherwise drawn in levels, its texels live from vram. With
        // `sure` its reads see their classes as the snapshot path's do (the
        // pre-prim classes and the first-writer table: DR_SNAP 2);
        // otherwise no read may note a cross-format class at all.
        const bool still = !snap && (sure || quiet(true));
        wave = !snap && waves != 0 && wave_k_.valid() && still && !(tri && tr.stq);
        group = wave && (sure || quiet(true));
        if (!snap && !wave) {
            ++diag_.cpu_draw_why[1];
            ++diag_.serial_why[2];
            return false;
        }
    }

    // The pixels it may draw, for binning (a line: its box in the scissor).
    const s64 kx0 = p.type == prim_type::LINE ? std::max<s64>(bx0, st.sx0) : cx0;
    const s64 kx1 = p.type == prim_type::LINE ? std::min<s64>(bx1, st.sx1) : cx1;
    const s64 ky0 = p.type == prim_type::LINE ? std::max<s64>(by0, st.sy0) : cy0;
    const s64 ky1 = p.type == prim_type::LINE ? std::min<s64>(by1, st.sy1) : cy1;
    if (kx0 > kx1 || ky0 > ky1) return true;  // nothing inside the scissor
    const u64 tiles = static_cast<u64>((kx1 >> 3) - (kx0 >> 3) + 1) * static_cast<u64>((ky1 >> 3) - (ky0 >> 3) + 1);

    // #130: a group prim joins the open group when they share their
    // buffers, its box meets none of theirs and the schedules still stand
    // for all of them in CPU order; anything else dispatches the group.
    WaveMember mem;
    bool join = false;
    u8 gw = 0;
    if (group) {
        mem.st = st;
        mem.zacc = zacc;
        mem.tri = p.type == prim_type::TRIANGLE;
        mem.sp = sp;
        mem.tr = tr;
        mem.x0 = cx0;
        mem.y0 = cy0;
        mem.x1 = cx1;
        mem.y1 = cy1;
        const u64 px = static_cast<u64>(cx1 - cx0 + 1) * static_cast<u64>(cy1 - cy0 + 1);
        if (!group_.empty() && group_.size() < kWaveGroup && group_pixels_ + px <= kWaveGroupPixels) {
            const WaveMember& g0 = group_[0];
            auto same_swz = [](const GsMemory::Swz& a, const GsMemory::Swz& b) {
                return a.lut == b.lut && a.base == b.base && a.mask == b.mask && a.psm == b.psm &&
                       a.pw_log == b.pw_log && a.ph_log == b.ph_log && a.ppr == b.ppr && a.xshift == b.xshift;
            };
            join = group_mode_ == (sure ? 2 : 1) && mem.zacc == g0.zacc && same_swz(st.fsw, g0.st.fsw) &&
                   same_swz(st.tsw, g0.st.tsw) &&
                   (!zacc || same_swz(st.zsw, g0.st.zsw));
            for (const WaveMember& o : group_)
                join = join && (cx1 < o.x0 || cx0 > o.x1 || cy1 < o.y0 || cy0 > o.y1);
            if (join) gw = group_order(mem);
            join = join && gw != 0;
        }
    }
    if (!join) close_wave_group();

    flush_image();
    // The open batch takes this prim unless it reads a page the batch
    // writes, writes one the batch reads, or writes one another buffer of
    // the batch writes (draw.comp's header); and while records and tile
    // lists fit this submit (5 words per entry bounds a batch's lists).
    const u64 fkey = u64{st.fpsm} | (u64{st.fbp} << 8) | (u64{st.fbw} << 40);
    const u64 zkey = u64{st.zpsm} | (u64{st.zbp} << 8) | (u64{st.fbw} << 40) | (u64{1} << 63);
    bool clash = tp.meets(batch_w_) || written.meets(batch_r_);
    // Same buffer: one-to-one pixel -> word only while the batch's rows
    // together do not wrap the 4 MB - else two tiles' workgroups write one
    // word in no fixed order (y 0 and y 1024 of a 16-page-wide buffer).
    auto wraps = [&](const SurfPages& s, const GsMemory::Swz& sw) {
        return !span_disjoint(sw, std::min(s.pr_lo, y0 >> sw.ph_log), std::max(s.pr_hi, y1 >> sw.ph_log));
    };
    for (const SurfPages& s : batch_surf_)
        clash = clash || (s.key != fkey && fp.meets(s.ps)) || (s.key != zkey && zp.meets(s.ps)) ||
                (s.key == fkey && !fp.empty() && wraps(s, st.fsw)) || (s.key == zkey && !zp.empty() && wraps(s, st.zsw));
    if (!join && (clash || wave)) flush_draws();  // a wave prim runs alone (or in its group), after the batch
    if (slot_prims_ >= kSubmitPrims) {  // closes the batch too
        cause_ = 8;
        submit();
    }
    const u32 tab_words = (snap || wave) && sure ? kGsPages : 0u;
    if (recs_used_ == kMaxRecs * (vk_->slot() + 1u) ||
        bins_used_ + tab_words + 5u * (batch_entries_ + tiles) > kBinWords * (vk_->slot() + 1u) ||
        (clut && clut_ver_ == 0 && clut_vers_used_ == kMaxCluts * (vk_->slot() + 1u))) {
        cause_ = 7;
        submit();
    }
    // Uploads first: they may submit (staging full), which starts the
    // slot's regions afresh - nothing of this prim is in them yet.
    PageSet all = written;
    all |= tp;
    to_gpu(all);
    if (clut) clut_to_gpu();
    const u32 clut_at = clut ? clut_version() : 0u;
    u32 tab_at = 0;  // the first-writer table's word in bins_, plus one; 0: none
    u32 kb = 0;      // #130: a group member's first order
    if (group && !group_.empty()) {  // joins (a submit since the decision would have closed it)
        tab_at = group_tab_at_;
        kb = static_cast<u32>(group_pixels_);
    } else if (tab_words != 0) {
        // A group's table is written when it closes (close_wave_group).
        if (!group) std::memcpy(static_cast<u32*>(bins_.map) + bins_used_, snap_tab_.data(), kGsPages * 4u);
        tab_at = bins_used_ + 1u;
        bins_used_ += kGsPages;
    }
    const u32 base = recs_used_++ * DR_WORDS;
    ++slot_prims_;
    // Built in host memory, which submit() copies to recs_ in one piece:
    // recs_ is write-combined device memory (#120), where scattered field
    // stores are slow (#122) and even one record's copy stalled the thread
    // behind it (#133). Only the words the kernels read for this prim are
    // written - the common ones, its type's, the CLUT's when it has one
    // (draw_px.glsl reads nothing else); the rest keep an earlier record's.
    u32* const r = rec_host_.data() + (base - kMaxRecs * vk_->slot() * DR_WORDS);
#if defined(PS2EMU_CHECK)
    std::fill(r, r + DR_WORDS, 0xA5A5A5A5u);  // a read of an unwritten word shows in the GPU tests
#endif
    auto put_swz = [&](u32 at, const GsMemory::Swz& s) {
        const GSwz g = gswz(s, lut_off_);
        std::memcpy(r + at, &g, sizeof g);
    };
    auto put64 = [&](u32 at, s64 v) {
        r[at] = static_cast<u32>(static_cast<u64>(v));
        r[at + 1] = static_cast<u32>(static_cast<u64>(v) >> 32);
    };
    auto put_wrap = [&](u32 at, const detail::Wrap& w) {
        r[at] = static_cast<u32>(static_cast<s32>(w.andm));
        r[at + 1] = static_cast<u32>(static_cast<s32>(w.orm));
        r[at + 2] = static_cast<u32>(static_cast<s32>(w.lo));
        r[at + 3] = static_cast<u32>(static_cast<s32>(w.hi));
    };
    put_swz(DR_FSW, st.fsw);
    put_swz(DR_ZSW, st.zsw);
    put_swz(DR_TSW, st.tsw);
    r[DR_FBITS] = st.fbits;
    r[DR_FBMSK] = st.fbmsk;
    r[DR_ZVALID] = st.zvalid;
    r[DR_ZMSK] = st.zmsk;
    r[DR_ZMAX] = st.zmax;
    r[DR_ZTE] = st.zte;
    r[DR_ZTST] = st.ztst;
    r[DR_ATE] = st.ate;
    r[DR_ATST] = st.atst;
    r[DR_AREF] = st.aref;
    r[DR_AFAIL] = st.afail;
    r[DR_DATE] = st.date;
    r[DR_DATM] = st.datm;
    r[DR_BLEND] = st.blend;
    r[DR_BA] = st.ba;
    r[DR_BB] = st.bb;
    r[DR_BC] = st.bc;
    r[DR_BD] = st.bd;
    r[DR_BFIX] = st.bfix;
    r[DR_PABE] = st.pabe;
    r[DR_COLCLAMP] = st.colclamp;
    r[DR_FBA] = st.fba;
    r[DR_DTHE] = st.dthe;
    put64(DR_DIMX, static_cast<s64>(st.dimx));
    r[DR_SCANMSK] = st.scanmsk;
    r[DR_FGE] = st.fge;
    r[DR_FOGR] = st.fogr;
    r[DR_FOGG] = st.fogg;
    r[DR_FOGB] = st.fogb;
    r[DR_TME] = st.tme;
    r[DR_TKIND] = static_cast<u32>(st.tkind);
    r[DR_BILINEAR] = st.bilinear;
    r[DR_TCC] = st.tcc;
    r[DR_TFX] = st.tfx;
    r[DR_TA0] = st.ta0;
    r[DR_TA1] = st.ta1;
    r[DR_AEM] = st.aem;
    r[DR_NEED_OLD] = st.need_old;
    r[DR_SNAP] = snap ? 1u : wave && tab_at != 0 ? 2u : 0u;
    r[DR_SNAP_TAB] = tab_at;
    r[DR_KBASE] = kb;
    r[DR_NOCROSS] = 0;
    if (tex && tab_at == 0) {
        const u16 quiet = static_cast<u16>(1u | (1u << st.tsw.cls));
        bool nocross = classes_within(tp, quiet);
        // A wave prim without the table: draw_gpu proved it on the pages
        // its taps read (the footprint is a superset), and the live classes
        // must not be consulted - another level may be writing them.
        if (wave) nocross = true;
        r[DR_NOCROSS] = nocross;
        ++diag_.tex_prims;
        diag_.nocross_prims += nocross;
    }
    put_wrap(DR_WU, st.wu);
    put_wrap(DR_WV, st.wv);
    r[DR_TYPE] = p.type;
    r[DR_X0] = static_cast<u32>(cx0);
    r[DR_Y0] = static_cast<u32>(cy0);
    r[DR_X1] = static_cast<u32>(cx1);
    r[DR_Y1] = static_cast<u32>(cy1);
    // Flat colour: the last vertex's (Drawer::flat_colour).
    const Vertex& last = p.v[p.nverts - 1];
    r[DR_R] = last.r;
    r[DR_G] = last.g;
    r[DR_B] = last.b;
    r[DR_A] = last.a;
    // The per-vertex arrays of triangles (and lines: vertices 0 and 1).
    auto put_verts = [&](unsigned n, const s64* s, const s64* t, const s64* q, bool stq) {
        for (unsigned i = 0; i < n; ++i) {
            r[DR_TR_R + i] = p.v[i].r;
            r[DR_TR_G + i] = p.v[i].g;
            r[DR_TR_B + i] = p.v[i].b;
            r[DR_TR_A + i] = p.v[i].a;
            r[DR_TR_F + i] = p.v[i].fog;
            r[DR_TR_Z + i] = p.v[i].z;
            put64(DR_TR_S + 2 * i, s[i]);
            put64(DR_TR_T + 2 * i, t[i]);
            put64(DR_TR_Q + 2 * i, q[i]);
        }
        r[DR_TR_STQ] = stq;
        r[DR_TR_USH] = st.tw + 8;
        r[DR_TR_VSH] = st.th + 8;
        r[DR_TR_IIP] = st.iip;
    };
    if (p.type == prim_type::POINT) {
        r[DR_Z] = p.v[0].z;
        r[DR_FOG] = p.v[0].fog;
        put64(DR_SP_U0, ptu);
        put64(DR_SP_V0, ptv);
    } else if (p.type == prim_type::LINE) {
        put_verts(2, ln.s, ln.t, ln.q, ln.stq);
        r[DR_LN_XMAJOR] = ln.xmajor;
        put64(DR_LN_MA, ln.ma);
        put64(DR_LN_NA, ln.na);
        put64(DR_LN_DMAJ, ln.dmaj);
        put64(DR_LN_DMIN, ln.dmin);
        put64(DR_LN_M0, ln.m0);
        r[DR_LN_STEP] = static_cast<u32>(static_cast<s32>(ln.step));
        r[DR_LN_COUNT] = ln.count;
        put64(DR_LN_DEN, ln.den);
    } else if (p.type == prim_type::SPRITE) {
        r[DR_Z] = sp.z;
        r[DR_FOG] = sp.fog;
        put64(DR_SP_U0, sp.u0);
        put64(DR_SP_AX, sp.ax);
        put64(DR_SP_DU, sp.du);
        put64(DR_SP_DEN, sp.den);
        put64(DR_SP_V0, sp.v0);
        put64(DR_SP_AY, sp.ay);
        put64(DR_SP_DV, sp.dv);
        put64(DR_SP_DY, sp.dy);
    } else {
        for (unsigned i = 0; i < 3; ++i) {
            r[DR_TR_X + i] = static_cast<u32>(static_cast<s32>(tr.vx[i]));
            r[DR_TR_Y + i] = static_cast<u32>(static_cast<s32>(tr.vy[i]));
            r[DR_TR_BIAS + i] = static_cast<u32>(tr.bias[i]);
        }
        put_verts(3, tr.s, tr.t, tr.q, tr.stq);
        r[DR_TR_SIGN] = static_cast<u32>(static_cast<s32>(tr.sign));
        put64(DR_TR_AREA, tr.area);
    }
    if (clut) {
        // detail::clut_key / decode_clut's entries, from the prim's version.
        const bool c16 = st.cpsm == psm::CT16 || st.cpsm == psm::CT16S;
        const detail::ClutKey k = detail::clut_key(st);
        r[DR_CLUT_AT] = clut_at + (c16 ? 0u : 512u);
        r[DR_CLUT_IDX] = k.csa * 16u;
        r[DR_CLUT_MASK] = c16 ? 511u : 255u;
        r[DR_CLUT_C16] = c16;
    }
    if (group) {
        // #130: into the open group (a submit since the decision closed
        // it: then this prim starts the next one), dispatched later.
        mem.base = base;
        if (sure) mem.tab = snap_tab_;
        if (group_.empty()) {
            group_waves_ = waves;
            group_mode_ = sure ? 2 : 1;
            group_tab_at_ = tab_at;
            group_pixels_ = 0;
            group_key_ = memo_key_;
            group_key_.push_back(memo_key_.size());
        } else {
            group_waves_ = gw;
            group_key_ = gkey_;
            ++diag_.wave_joined;
        }
        group_pixels_ += static_cast<u64>(cx1 - cx0 + 1) * static_cast<u64>(cy1 - cy0 + 1);
        group_.push_back(mem);
        batch_w_ |= written;
        batch_r_ |= tp;
        stats_dirty_ = true;
        newer_on_gpu(fp, st.fsw.cls);
        newer_on_gpu(zp, st.zsw.cls);
        ++diag_.gpu_draws;
        return true;
    }
    if (wave) {
        // The standing schedule with the fewest steps of 256 pixels.
        const u64 w = static_cast<u64>(cx1 - cx0 + 1), h = static_cast<u64>(cy1 - cy0 + 1);
        auto groups = [](u64 n) { return (n + 255u) / 256u; };
        const u64 steps[3] = {h * groups(w), w * groups(h), (w + h - 1u) * groups(std::min(w, h))};
        unsigned s = 3;
        for (unsigned i = 0; i < 3; ++i)
            if ((waves & (1u << i)) && (s == 3 || steps[i] < steps[s])) s = i;
        WavePush push{1u, s == 0 ? 0u : 1u, s == 1 ? 0u : 1u, {}};
        push.base[0] = base;
        record();
        if (tab_words != 0) {
            // DR_SNAP 2: the classes before the prim.
            const VkBufferCopy cls{0, GsMemory::kBytes, kGsPages * 4u};
            vk_->fn().CmdCopyBuffer(vk_->cmd(), classes_.buf, snap_.buf, 1, &cls);
            vk_->barrier_all();
        }
        vk_->dispatch(wave_k_, bytes_of(push), 1);
        vk_->barrier_all();
        vk_->mark(TWave);
        stats_dirty_ = true;
        newer_on_gpu(fp, st.fsw.cls);
        newer_on_gpu(zp, st.zsw.cls);
        ++diag_.gpu_draws;
        ++diag_.wave_draws[s];
        diag_.wave_steps += steps[s];
        return true;
    }

    s32 tri = -1;
    if (p.type == prim_type::TRIANGLE) {
        TriCull t{};
        for (unsigned i = 0; i < 3; ++i) {
            const unsigned e0 = (i + 1) % 3, e1 = (i + 2) % 3;  // as draw.comp: edges b-c, c-a, a-b
            const s64 dx = tr.vx[e1] - tr.vx[e0], dy = tr.vy[e1] - tr.vy[e0];
            t.a[i] = -dy * 16 * tr.sign;
            t.b[i] = dx * 16 * tr.sign;
            t.c[i] = (dy * tr.vx[e0] - dx * tr.vy[e0]) * tr.sign;
            t.bias[i] = tr.bias[i];
        }
        t.x0 = kx0;
        t.x1 = kx1;
        t.y0 = ky0;
        t.y1 = ky1;
        tri = static_cast<s32>(batch_tri_.size());
        batch_tri_.push_back(t);
    }
    batch_.push_back(BatchPrim{base, static_cast<u16>(kx0 >> 3), static_cast<u16>(ky0 >> 3),
                               static_cast<u16>(kx1 >> 3), static_cast<u16>(ky1 >> 3), tri});
    batch_entries_ += tiles;
    batch_w_ |= written;
    batch_r_ |= tp;
    if (snap) {
        batch_snap_ |= tp;
        ++diag_.snap_draws;
    }
    auto note = [&](u64 key, const PageSet& ps, const GsMemory::Swz& sw) {
        if (ps.empty()) return;
        const u32 pr0 = y0 >> sw.ph_log, pr1 = y1 >> sw.ph_log;
        for (SurfPages& s : batch_surf_)
            if (s.key == key) {
                s.ps |= ps;
                s.pr_lo = std::min(s.pr_lo, pr0);
                s.pr_hi = std::max(s.pr_hi, pr1);
                return;
            }
        batch_surf_.push_back({key, ps, pr0, pr1});
    };
    note(fkey, fp, st.fsw);
    note(zkey, zp, st.zsw);
    newer_on_gpu(fp, st.fsw.cls);
    newer_on_gpu(zp, st.zsw.cls);
    ++diag_.gpu_draws;
    return true;
}

void GpuGs::close_wave_group() {
    if (group_.empty()) return;
    s64 x0 = group_[0].x0, y0 = group_[0].y0, x1 = group_[0].x1, y1 = group_[0].y1;
    for (const WaveMember& m : group_) {
        x0 = std::min(x0, m.x0);
        y0 = std::min(y0, m.y0);
        x1 = std::max(x1, m.x1);
        y1 = std::max(y1, m.y1);
    }
    // The standing schedule with the fewest steps of 256 pixels, over the union box.
    const u64 w = static_cast<u64>(x1 - x0 + 1), h = static_cast<u64>(y1 - y0 + 1);
    auto groups = [](u64 n) { return (n + 255u) / 256u; };
    const u64 steps[3] = {h * groups(w), w * groups(h), (w + h - 1u) * groups(std::min(w, h))};
    unsigned s = 3;
    for (unsigned i = 0; i < 3; ++i)
        if ((group_waves_ & (1u << i)) && (s == 3 || steps[i] < steps[s])) s = i;
    PS2_ASSERT(s < 3);
    WavePush push{static_cast<u32>(group_.size()), s == 0 ? 0u : 1u, s == 1 ? 0u : 1u, {}};
    for (size_t i = 0; i < group_.size(); ++i) push.base[i] = group_[i].base;
    record();
    if (group_tab_at_ != 0) {
        // The group's first-writer table: by page, the first member writing
        // it (members are in CPU order) with its class and its order run on
        // past the members before it; then the classes before the group.
        std::vector<u32>& t = gtab_;
        t.assign(kGsPages, kSnapNoWriter);
        u64 kb = 0;
        for (const WaveMember& m : group_) {
            for (u32 pg = 0; pg < kGsPages; ++pg) {
                const u32 e = m.tab[pg];
                if ((e & kSnapNoWriter) != kSnapNoWriter && t[pg] == kSnapNoWriter)
                    t[pg] = (e & ~kSnapNoWriter) | static_cast<u32>(kb + (e & kSnapNoWriter));
            }
            kb += static_cast<u64>(m.x1 - m.x0 + 1) * static_cast<u64>(m.y1 - m.y0 + 1);
        }
        std::memcpy(static_cast<u32*>(bins_.map) + group_tab_at_ - 1u, t.data(), kGsPages * 4u);
        const VkBufferCopy cls{0, GsMemory::kBytes, kGsPages * 4u};
        vk_->fn().CmdCopyBuffer(vk_->cmd(), classes_.buf, snap_.buf, 1, &cls);
        vk_->barrier_all();
    }
    vk_->dispatch(wave_k_, bytes_of(push), 1);
    vk_->barrier_all();
    vk_->mark(TWave);
    ++diag_.wave_draws[s];
    diag_.wave_steps += steps[s];
    group_.clear();
    // The batch is empty while a group is open: these were the group's pages.
    batch_w_.clear();
    batch_r_.clear();
}

u8 GpuGs::group_order(const WaveMember& m) {
    const phase::Scope ph(phase::GpuSelfOrder);
    // The key: the members' self_order_ok keys in order (each holds every
    // input self_order_walk reads), then m's (memo_key_, its last call).
    gkey_ = group_key_;
    gkey_.insert(gkey_.end(), memo_key_.begin(), memo_key_.end());
    gkey_.push_back(memo_key_.size());
    if (gmemo_.empty()) gmemo_.resize(kGroupMemo);
    bool hit = false;
    GroupMemo& g = memo_entry(gmemo_, kMemoWays, gkey_, memo_tick_, hit);
    if (hit) {
        ++diag_.selfo_hits;
#if defined(PS2EMU_CHECK)
        PS2_ASSERT(group_walk(m) == g.waves);
#endif
        return g.waves;
    }
    g.waves = group_walk(m);
    g.key = gkey_;
    return g.waves;
}

u8 GpuGs::group_walk(const WaveMember& extra) {
    // self_order_walk's schedule conditions over the members and `extra`
    // in CPU order as one sequence: orders k run on from member to member,
    // and a pixel's level is y, x or x + y on the buffer - each member's
    // own levels shifted by one constant, so one member gives its own
    // answer. Each frame / Z word's writers need strictly rising levels in
    // CPU order, and a texel word read at order k, level d with first and
    // last writers f <= l needs level(f) > d when k < f, level(l) < d when
    // k > l, is its own word when k = f or l, and fails when f < k < l.
    if (ord_.empty()) {
        ord_.assign(GsMemory::kWords, 0);
        ordl_.assign(GsMemory::kWords, 0);
    }
    if (posf_.empty()) {
        posf_.assign(GsMemory::kWords, 0);
        posl_.assign(GsMemory::kWords, 0);
    }
    if (++ord_gen_ == 0) {
        std::fill(ord_.begin(), ord_.end(), 0);
        ord_gen_ = 1;
    }
    const u64 gen = u64{ord_gen_} << 32;
    const size_t n = group_.size() + 1u;
    auto member = [&](size_t i) -> const WaveMember& { return i < group_.size() ? group_[i] : extra; };
    auto lv = [](u32 pos, unsigned s) -> u64 {
        const u64 x = pos & 0xFFFFu, y = pos >> 16;
        return s == 0 ? y : s == 1 ? x : x + y;
    };
    u8 wv = 7;
    for (unsigned pass = 0; pass < 2 && wv != 0; ++pass) {
        u64 kb = 0;  // orders before this member
        for (size_t i = 0; i < n && wv != 0; ++i) {
            const WaveMember& m = member(i);
            const detail::State& st = m.st;
            const Rasterizer::SpriteSetup& sp = m.sp;
            const Rasterizer::TriSetup& tr = m.tr;
            const u64 w = static_cast<u64>(m.x1 - m.x0 + 1);
            diag_.selfo_pixels += w * static_cast<u64>(m.y1 - m.y0 + 1);
            s64 wt[3]{};
            auto covered = [&](s64 x, s64 y) {
                if ((st.scanmsk == 2 && (y & 1) == 0) || (st.scanmsk == 3 && (y & 1) == 1)) return false;
                if (!m.tri) return true;
                const s64 px = x * 16, py = y * 16;
                for (unsigned e = 0; e < 3; ++e) {
                    const unsigned e0 = (e + 1) % 3, e1 = (e + 2) % 3;
                    wt[e] = ((tr.vx[e1] - tr.vx[e0]) * (py - tr.vy[e0]) - (tr.vy[e1] - tr.vy[e0]) * (px - tr.vx[e0])) *
                            tr.sign;
                    if (wt[e] < tr.bias[e]) return false;
                }
                return true;
            };
            for (s64 y = m.y0; y <= m.y1; ++y)
                for (s64 x = m.x0; x <= m.x1; ++x) {
                    if (!covered(x, y)) continue;
                    const u64 k = kb + static_cast<u64>(y - m.y0) * w + static_cast<u64>(x - m.x0) + 1;
                    const u32 pos = static_cast<u32>(x) | (static_cast<u32>(y) << 16);
                    if (pass == 0) {
                        auto mark = [&](u32 word) {
                            u64& e = ord_[word];
                            if ((e >> 32) != ord_gen_) {
                                e = gen | k;
                                ordl_[word] = static_cast<u32>(k);
                                posf_[word] = posl_[word] = pos;
                            } else if (ordl_[word] != k) {
                                for (unsigned s = 0; s < 3; ++s)
                                    if (lv(pos, s) <= lv(posl_[word], s)) wv = static_cast<u8>(wv & ~(1u << s));
                                ordl_[word] = static_cast<u32>(k);
                                posl_[word] = pos;
                            }
                        };
                        mark(st.fsw.at(static_cast<u32>(x), static_cast<u32>(y)).word);
                        if (m.zacc) mark(st.zsw.at(static_cast<u32>(x), static_cast<u32>(y)).word);
                        continue;
                    }
                    s64 u, v;
                    if (m.tri) {
                        u = tr.s[0] + floor_div(wt[1] * (tr.s[1] - tr.s[0]) + wt[2] * (tr.s[2] - tr.s[0]), tr.area);
                        v = tr.t[0] + floor_div(wt[1] * (tr.t[1] - tr.t[0]) + wt[2] * (tr.t[2] - tr.t[0]), tr.area);
                    } else {
                        u = sp.u0 + (x * 16 - sp.ax) * sp.du / sp.den;
                        v = sp.v0 + (y * 16 - sp.ay) * sp.dv / sp.dy;
                    }
                    auto read = [&](u32 tx, u32 ty, bool counts) {
                        if (!counts) return;
                        const u32 word = st.tsw.at(tx, ty).word;
                        const u64 e = ord_[word];
                        if ((e >> 32) != ord_gen_) return;  // no member writes it
                        const u64 f = e & 0xFFFFFFFFu, l = ordl_[word];
                        for (unsigned s = 0; s < 3; ++s) {
                            if (!(wv & (1u << s))) continue;
                            const u64 d = lv(pos, s);
                            const bool ok = k < f   ? lv(posf_[word], s) > d
                                            : k > l ? lv(posl_[word], s) < d
                                                    : (k == f || k == l);
                            if (!ok) wv = static_cast<u8>(wv & ~(1u << s));
                        }
                    };
                    if (!st.bilinear) {
                        read(st.wu(u >> 8), st.wv(v >> 8), true);
                    } else {
                        const s64 i0 = (u - 128) >> 8, j0 = (v - 128) >> 8;
                        const bool fu = ((u - 128) & 255) != 0, fv = ((v - 128) & 255) != 0;
                        const u32 xa = st.wu(i0), xb = st.wu(i0 + 1), ya = st.wv(j0), yb = st.wv(j0 + 1);
                        read(xa, ya, true);
                        read(xb, ya, fu);
                        read(xa, yb, fv);
                        read(xb, yb, fu && fv);
                    }
                }
            kb += w * static_cast<u64>(m.y1 - m.y0 + 1);
        }
    }
    return wv;
}

u16 GpuGs::classes_of(u32 p) const {
    if (!gpu_newer_.has(p)) return static_cast<u16>(1u << mem_.page_classes()[p]);
    u16 m = 0;
    for (u32 c = 0; c < kClassBits; ++c)
        if (gcls_[c].has(p)) m = static_cast<u16>(m | (1u << c));
    return m;
}

bool GpuGs::classes_within(const PageSet& ps, u16 ok) const {
    bool r = true;
    const PageSet on = ps & gpu_newer_;
    for (u32 c = 0; c < kClassBits && r; ++c)
        if (!((ok >> c) & 1u) && on.meets(gcls_[c])) r = false;
    PageSet off = ps;
    off.remove(gpu_newer_);
    off.each([&](u32 p) { r = r && ((ok >> mem_.page_classes()[p]) & 1u); });
#if defined(PS2EMU_CHECK)
    bool ref = true;
    ps.each([&](u32 p) { ref = ref && (classes_ref(p) & ~ok) == 0; });
    PS2_ASSERT(r == ref);
#endif
    return r;
}

#if defined(PS2EMU_CHECK)
u16 GpuGs::classes_ref(u32 p) const {
    return gpu_newer_.has(p) ? gcls_ref_[p] : static_cast<u16>(1u << mem_.page_classes()[p]);
}
#endif

void GpuGs::newer_on_gpu(const PageSet& ps, u8 cls) {
#if defined(PS2EMU_CHECK)
    ps.each([&](u32 p) { gcls_ref_[p] = static_cast<u16>(classes_ref(p) | (1u << cls)); });
#endif
    // A page new to the GPU starts from the mirror's class.
    PageSet fresh = ps;
    fresh.remove(gpu_newer_);
    if (!fresh.empty()) {
        for (PageSet& g : gcls_) g.remove(fresh);
        fresh.each([&](u32 p) { gcls_[mem_.page_classes()[p]].set(p); });
    }
    gcls_[cls] |= ps;
    gpu_newer_ |= ps;
#if defined(PS2EMU_CHECK)
    ps.each([&](u32 p) { PS2_ASSERT(classes_of(p) == gcls_ref_[p]); });
#endif
}

bool GpuGs::self_order_ok(const detail::State& st, bool zacc, bool tri, const Rasterizer::SpriteSetup& sp,
                          const Rasterizer::TriSetup& tr, std::vector<u32>* tab, u8& waves, PageSet& reads) {
    const phase::Scope ph(phase::GpuSelfOrder);
    // The key: every value self_order_walk reads. A Swz is its scalars
    // (GsMemory::swz of psm, bp, bw; its table follows from psm, and a
    // pointer would make the key differ from run to run, #132), a Wrap its
    // four terms; Z addressing only counts when the prim accesses Z.
    std::vector<u64>& k = memo_key_;
    k.clear();
    auto swz = [&](const GsMemory::Swz& s) {
        k.insert(k.end(), {s.pw_log, s.ph_log, s.ppr, s.base, s.mask, s.xshift, s.psm, s.cls});
    };
    auto wrap = [&](const detail::Wrap& w) {
        k.insert(k.end(), {static_cast<u64>(w.andm), static_cast<u64>(w.orm), static_cast<u64>(w.lo),
                           static_cast<u64>(w.hi)});
    };
    k.insert(k.end(), {u64{tri}, u64{zacc}, u64{tab != nullptr}, st.scanmsk, u64{st.fbits != 0},
                       u64{st.zvalid && !st.zmsk}, u64{st.bilinear}});
    swz(st.fsw);
    if (zacc) swz(st.zsw);
    swz(st.tsw);
    wrap(st.wu);
    wrap(st.wv);
    auto add = [&](std::initializer_list<s64> v) {
        for (s64 x : v) k.push_back(static_cast<u64>(x));
    };
    if (tri) {
        add({tr.x0, tr.x1, tr.y0, tr.y1, tr.sign, tr.area});
        for (unsigned i = 0; i < 3; ++i) add({tr.vx[i], tr.vy[i], tr.bias[i], tr.s[i], tr.t[i]});
    } else {
        add({sp.x0, sp.x1, sp.y0, sp.y1, sp.u0, sp.ax, sp.du, sp.den, sp.v0, sp.ay, sp.dv, sp.dy});
    }
    if (memo_.empty()) memo_.resize(kOrderMemo);
    bool hit = false;
    OrderMemo& m = memo_entry(memo_, kMemoWays, k, memo_tick_, hit);
    if (hit) {
        ++diag_.selfo_hits;
#if defined(PS2EMU_CHECK)
        std::vector<u32> t2;
        u8 w2 = 0;
        PageSet r2;
        PS2_ASSERT(self_order_walk(st, zacc, tri, sp, tr, tab ? &t2 : nullptr, &w2, &r2) == m.ok);
        PS2_ASSERT(!tab || t2 == m.tab);
        PS2_ASSERT(m.ok || (w2 == m.waves && std::memcmp(r2.w, m.reads.w, sizeof r2.w) == 0));
#endif
        if (tab) *tab = m.tab;
        waves = m.waves;
        reads = m.reads;
        return m.ok;
    }
    m.reads.clear();
    m.ok = self_order_walk(st, zacc, tri, sp, tr, tab, &m.waves, &m.reads);
    m.key = k;
    if (tab) m.tab = *tab;
    waves = m.waves;
    reads = m.reads;
    return m.ok;
}

bool GpuGs::self_order_walk(const detail::State& st, bool zacc, bool tri, const Rasterizer::SpriteSetup& sp,
                            const Rasterizer::TriSetup& tr, std::vector<u32>* tab, u8* waves, PageSet* reads) {
    // Two passes over the pixels in the CPU's order (rows top down, each
    // left to right; Drawer::sprite / triangle), numbered k = 1, 2, ...:
    // every frame and Z word gets the first k that may write it, then no
    // texel word read at k may carry a smaller one. A word read only by
    // its own pixel or before its writer then reads the same before the
    // prim as at its turn on the CPU. Coverage, u and v are draw.comp's
    // (proven equal to the CPU's); assuming every covered pixel writes
    // only adds writers, so a false pass is impossible. A bilinear tap
    // whose weight is 0 (fu or fv 0) adds 0 whatever it reads, so only the
    // others count (#124; its class note comes from the snapshot and the
    // first-writer table, never from the word).
    //
    // `waves` (#124): the schedules draw_wave.comp may draw the prim in -
    // bit 0 rows (level dy), bit 1 columns (dx), bit 2 anti-diagonals
    // (dx + dy). A schedule stands when each frame / Z word's writers have
    // strictly rising levels in CPU order, and every texel word a pixel at
    // order k and level d reads is written only before k on lower levels
    // or after k on higher ones (its own word aside): with first and last
    // writers f <= l, k < f needs level(f) > d, k > l needs level(l) < d,
    // k = f or l is its own word, and f < k < l fails. `reads`: every page
    // a texel tap reads, zero-weight taps too (each notes its page's class),
    // for draw_gpu's class proof of a wave prim.
    if (ord_.empty()) {
        ord_.assign(GsMemory::kWords, 0);
        ordl_.assign(GsMemory::kWords, 0);
    }
    if (++ord_gen_ == 0) {
        std::fill(ord_.begin(), ord_.end(), 0);
        ord_gen_ = 1;
    }
    const u64 gen = u64{ord_gen_} << 32;
    const s64 x0 = tri ? tr.x0 : sp.x0, x1 = tri ? tr.x1 : sp.x1, y0 = tri ? tr.y0 : sp.y0, y1 = tri ? tr.y1 : sp.y1;
    const u64 w = static_cast<u64>(x1 - x0 + 1);
    diag_.selfo_pixels += w * static_cast<u64>(y1 - y0 + 1);
    s64 wt[3]{};
    auto covered = [&](s64 x, s64 y) {
        if ((st.scanmsk == 2 && (y & 1) == 0) || (st.scanmsk == 3 && (y & 1) == 1)) return false;
        if (!tri) return true;
        const s64 px = x * 16, py = y * 16;
        for (unsigned i = 0; i < 3; ++i) {
            const unsigned e0 = (i + 1) % 3, e1 = (i + 2) % 3;
            wt[i] = ((tr.vx[e1] - tr.vx[e0]) * (py - tr.vy[e0]) - (tr.vy[e1] - tr.vy[e0]) * (px - tr.vx[e0])) * tr.sign;
            if (wt[i] < tr.bias[i]) return false;
        }
        return true;
    };
    // `tab` (draw_rec.h DR_SNAP_TAB): by page, the class << 28 and order of
    // the first pixel writing it; every covered pixel does (the caller's
    // `sure`): frame words when there is a frame, Z words with ZMSK clear.
    if (tab) tab->assign(kGsPages, kSnapNoWriter);
    const bool fw = st.fbits != 0, zw = st.zvalid && !st.zmsk;
    u8 wv = 7;  // the schedules still standing
    auto level = [&](u64 k, unsigned s) {
        const u64 dx = (k - 1) % w, dy = (k - 1) / w;
        return s == 0 ? dy : s == 1 ? dx : dx + dy;
    };
    for (s64 y = y0; y <= y1; ++y)
        for (s64 x = x0; x <= x1; ++x) {
            if (!covered(x, y)) continue;
            const u64 k = static_cast<u64>(y - y0) * w + static_cast<u64>(x - x0) + 1;
            auto mark = [&](u32 word, bool writes, u8 cls) {
                u64& e = ord_[word];
                if ((e >> 32) != ord_gen_) {
                    e = gen | k;
                    ordl_[word] = static_cast<u32>(k);
                } else if (ordl_[word] != k) {
                    for (unsigned s = 0; s < 3; ++s)
                        if (level(k, s) <= level(ordl_[word], s)) wv = static_cast<u8>(wv & ~(1u << s));
                    ordl_[word] = static_cast<u32>(k);
                }
                if (tab && writes) {
                    u32& t = (*tab)[word >> 11];
                    if ((t & kSnapNoWriter) > k) t = (u32{cls} << 28) | static_cast<u32>(k);
                }
            };
            mark(st.fsw.at(static_cast<u32>(x), static_cast<u32>(y)).word, fw, st.fsw.cls);
            if (zacc) mark(st.zsw.at(static_cast<u32>(x), static_cast<u32>(y)).word, zw, st.zsw.cls);
        }
    bool snap_ok = true;
    for (s64 y = y0; y <= y1; ++y)
        for (s64 x = x0; x <= x1; ++x) {
            if (!covered(x, y)) continue;
            const u64 k = static_cast<u64>(y - y0) * w + static_cast<u64>(x - x0) + 1;
            s64 u, v;
            if (tri) {
                u = tr.s[0] + floor_div(wt[1] * (tr.s[1] - tr.s[0]) + wt[2] * (tr.s[2] - tr.s[0]), tr.area);
                v = tr.t[0] + floor_div(wt[1] * (tr.t[1] - tr.t[0]) + wt[2] * (tr.t[2] - tr.t[0]), tr.area);
            } else {
                u = sp.u0 + (x * 16 - sp.ax) * sp.du / sp.den;
                v = sp.v0 + (y * 16 - sp.ay) * sp.dv / sp.dy;
            }
            auto read = [&](u32 tx, u32 ty, bool counts) {
                const u32 word = st.tsw.at(tx, ty).word;
                if (reads) reads->set(word >> 11);
                if (!counts) return;
                const u64 e = ord_[word];
                if ((e >> 32) != ord_gen_) return;  // the prim never writes it
                const u64 f = e & 0xFFFFFFFFu, l = ordl_[word];
                if (f < k) snap_ok = false;
                for (unsigned s = 0; s < 3; ++s) {
                    if (!(wv & (1u << s))) continue;
                    const u64 d = level(k, s);
                    const bool ok = k < f ? level(f, s) > d : k > l ? level(l, s) < d : (k == f || k == l);
                    if (!ok) wv = static_cast<u8>(wv & ~(1u << s));
                }
            };
            if (!st.bilinear) {
                read(st.wu(u >> 8), st.wv(v >> 8), true);
            } else {
                const s64 i0 = (u - 128) >> 8, j0 = (v - 128) >> 8;
                const bool fu = ((u - 128) & 255) != 0, fv = ((v - 128) & 255) != 0;
                const u32 xa = st.wu(i0), xb = st.wu(i0 + 1), ya = st.wv(j0), yb = st.wv(j0 + 1);
                read(xa, ya, true);
                read(xb, ya, fu);
                read(xa, yb, fv);
                read(xb, yb, fu && fv);
            }
            if (!snap_ok && wv == 0) {
                if (waves) *waves = 0;
                return false;
            }
        }
    if (waves) *waves = wv;
    return snap_ok;
}

void GpuGs::clut_load(u64 tex0, u64 texclut) {
    if (lost_) return;
    const phase::Scope ph(phase::GpuClut);
    if (!mem_.clut_decide(tex0)) return;  // CBP0/CBP1 updated either way
    PageSet src;
    clut_src_pages(tex0, texclut, src);  // true: a load happens
    // An open transfer's pages are newer on the GPU once it is recorded.
    if (img_open_ && src.meets(img_dst_)) flush_image();
    if (clut_at_ != ClutAt::Gpu && !src.meets(gpu_newer_)) {
        // The mirror holds the source and the CLUT: load there.
        mem_.clut_fill(tex0, texclut);
        clut_at_ = ClutAt::Cpu;
        clut_ver_ = 0;
        ++diag_.cpu_cluts;
        return;
    }
    // On the GPU, in program order: after the open batch when it writes the
    // source (draws it has not recorded yet that write other pages cannot
    // change what this reads).
    if (src.meets(batch_w_)) flush_draws();
    to_gpu(src);
    clut_to_gpu();
    record();
    const u32 tp = f::tex0_psm(tex0), cpsm = f::tex0_cpsm(tex0), cbp = f::tex0_cbp(tex0);
    const bool t8 = tp == psm::T8 || tp == psm::T8H;
    const bool c16 = cpsm == psm::CT16 || cpsm == psm::CT16S;
    ClutPush push{};
    push.csm2 = f::tex0_csm(tex0) != 0;
    push.t8 = t8;
    push.c16 = c16;
    if (push.csm2) {
        push.s = gswz(GsMemory::swz(psm::CT16, cbp, f::texclut_cbw(texclut)), lut_off_);
        push.x0 = f::texclut_cou(texclut) * 16u;
        push.y0 = f::texclut_cov(texclut);
    } else {
        push.s = gswz(GsMemory::swz(c16 ? cpsm : psm::CT32, cbp, 1), lut_off_);
        push.base = t8 ? 0u : f::tex0_csa(tex0) * 16u;
    }
    vk_->dispatch(clut_k_, bytes_of(push), 1);
    vk_->barrier_all();
    vk_->mark(TClut);
    clut_at_ = ClutAt::Gpu;
    clut_ver_ = 0;
    ++diag_.gpu_cluts;
}

void GpuGs::copy_local(u64 bitbltbuf, u64 trxpos, u64 trxreg) {
    if (lost_) return;
    flush_image();  // program order: the transfer before it lands first
    const u32 sp = f::bitblt_spsm(bitbltbuf), dp = f::bitblt_dpsm(bitbltbuf);
    const u32 w = f::trxreg_rrw(trxreg), h = f::trxreg_rrh(trxreg);
    if (!psm::valid(sp) || !psm::valid(dp) || w == 0 || h == 0) return;  // GsMemory::copy_local: nothing
    const u32 sbp = f::bitblt_sbp(bitbltbuf), dbp = f::bitblt_dbp(bitbltbuf);
    const GsMemory::Swz ss = GsMemory::swz(sp, sbp, f::bitblt_sbw(bitbltbuf));
    const GsMemory::Swz ds = GsMemory::swz(dp, dbp, f::bitblt_dbw(bitbltbuf));
    const u32 sx = f::trxpos_ssax(trxpos), sy = f::trxpos_ssay(trxpos);
    const u32 dx = f::trxpos_dsax(trxpos), dy = f::trxpos_dsay(trxpos);
    PageSet src, dst;
    add_rect_wrap(src, ss, sbp, sx, w, sy, h);
    add_rect_wrap(dst, ds, dbp, dx, w, dy, h);
    if (!one_to_one(ds, dx, dy, w, h) || src.meets(dst)) {
        PageSet both = src;
        both |= dst;
        cause_ = 2;
        to_cpu(both);
        mem_.copy_local(bitbltbuf, trxpos, trxreg);
        cpu_only_ |= dst;
        ++diag_.cpu_copies;
        return;
    }
    PageSet both = src;
    both |= dst;
    flush_draws();  // program order: the draws before it land first
    to_gpu(both);
    record();
    auto g = [&](const GsMemory::Swz& s) {
        return GSwz{lut_off_[swz::layout_index(s.psm)], s.pw_log, s.ph_log, s.ppr, s.base, s.mask, s.xshift, s.cls};
    };
    const CopyPush push{g(ss), g(ds), sx, sy, dx, dy, w, h};
    vk_->dispatch(copy_k_, bytes_of(push), (w + 7u) / 8u, (h + 7u) / 8u);
    vk_->barrier_all();
    vk_->mark(TCopy);
    newer_on_gpu(dst, ds.cls);
    ++diag_.gpu_copies;
}

void GpuGs::image(const GsMemory::Trx& before, const GsMemory::Trx& after, std::span<const u8> bytes) {
    if (lost_) return;
    if (bytes.empty() || !before.active || !psm::valid(before.psm)) return;
    // The next chunk of the open transfer: append its bytes (GsThread
    // coalesces chunks the same way); one dispatch takes them all.
    if (img_open_ && same_trx(img_after_, before) && staged_ == img_off_ + img_len_ &&
        staged_ + bytes.size() <= kStagingBytes * (vk_->slot() + 1u)) {
        std::memcpy(static_cast<u8*>(staging_.map) + staged_, bytes.data(), bytes.size());
        staged_ += bytes.size();
        img_len_ += bytes.size();
        img_after_ = after;
        return;
    }
    flush_image();
    const GsMemory::Swz sw = GsMemory::swz(before.psm, before.bp, before.bw);
    PageSet dst;
    add_rect_wrap(dst, sw, before.bp, before.x0, before.w, before.y0, before.h);
    if (!one_to_one(sw, before.x0, before.y0, before.w, before.h) || bytes.size() + 16u > kStagingBytes) {
        cause_ = 3;
        to_cpu(dst);
        GsMemory::Trx t = before;
        mem_.trx_write(t, bytes);
        cpu_only_ |= dst;
        ++diag_.cpu_images;
        return;
    }
    to_gpu(dst);
    img_off_ = stage(bytes.size());
    staged_ = img_off_ + bytes.size();  // unaligned: the next chunk appends right here
    std::memcpy(static_cast<u8*>(staging_.map) + img_off_, bytes.data(), bytes.size());
    img_len_ = bytes.size();
    img_before_ = before;
    img_after_ = after;
    img_dst_ = dst;
    img_open_ = true;
}

void GpuGs::flush_image() {
    if (!img_open_) return;
    flush_draws();  // the draws before the transfer land first
    img_open_ = false;
    const GsMemory::Trx& before = img_before_;
    const GsMemory::Trx& after = img_after_;
    const u64 i0 = u64{before.y} * before.w + before.x, i1 = u64{after.y} * after.w + after.x;
    if (i1 <= i0) return;  // only the start of a split pixel: no store
    const GsMemory::Swz sw = GsMemory::swz(before.psm, before.bp, before.bw);
    const u32 nb = psm::bpp(before.psm) / 8u;
    const u8* bytes = static_cast<const u8*>(staging_.map) + img_off_;
    record();
    UploadPush push{};
    push.s = GSwz{lut_off_[swz::layout_index(sw.psm)], sw.pw_log, sw.ph_log, sw.ppr, sw.base, sw.mask, sw.xshift,
                  sw.cls};
    push.x0 = before.x0;
    push.y0 = before.y0;
    push.w = before.w;
    push.start = static_cast<u32>(i0);
    push.count = static_cast<u32>(i1 - i0);
    push.nb = nb;
    if (nb != 0 && before.carry_n != 0) {
        // The pixel split across chunks: its carried bytes, then the first
        // ones of these (GsMemory::trx_write's carry).
        u32 v = 0;
        for (u32 k = 0; k < nb; ++k)
            v |= static_cast<u32>(k < before.carry_n ? before.carry[k] : bytes[k - before.carry_n]) << (8u * k);
        push.has_first = 1;
        push.first = v;
        push.byte_off = static_cast<u32>(img_off_) + (nb - before.carry_n);
    } else {
        push.byte_off = static_cast<u32>(img_off_);
    }
    push.groups = std::min<u32>((push.count + 63u) / 64u, kMaxGroups);
    vk_->dispatch(upload_k_, bytes_of(push), push.groups);
    vk_->barrier_all();
    vk_->mark(TImage);
    newer_on_gpu(img_dst_, GsMemory::swz(img_before_.psm, img_before_.bp, img_before_.bw).cls);
    ++diag_.gpu_images;
}

void GpuGs::capture(const GsPriv& priv, bool odd_field, u64 index) {
    if (lost_) return;
    const phase::Scope ph(phase::GpuCapture);
    PageSet shown;
    capture_pages(priv, shown);
    Capture c;
    c.index = index;
    CrtcLayout& l = cap_layout_;
    Crtc::layout(priv, odd_field, l);
    const u64 tables = 2u * (u64{l.width} + l.height), words = tables + u64{l.width} * l.height;
    if (words > kCapWords) {
        // Too large for a slot's region: the reference code on the mirror.
        cause_ = 4;
        to_cpu(shown);
        crtc_.readback(priv, mem_, odd_field, c.frame);
        caps_.push_back(std::move(c));
        ++diag_.cpu_captures;
        return;
    }
    // #123: on the GPU, after everything recorded before it (the open
    // transfer and batch: submit() below would record them after it) and
    // over the mirror's newer pages.
    flush_image();
    flush_draws();
    to_gpu(shown);
    record();
    const u32 s = vk_->slot();
    u32* w = static_cast<u32*>(cap_.map) + u64{kCapWords} * s;
    for (unsigned i = 0; i < 2; ++i) {
        std::memcpy(w + i * l.width, l.col[i].data(), l.width * 4u);
        std::memcpy(w + 2u * l.width + i * l.height, l.row[i].data(), l.height * 4u);
    }
    CapturePush push{};
    push.s0 = gswz(l.c[0].sw, lut_off_);
    push.s1 = gswz(l.c[1].sw, lut_off_);
    push.psm0 = l.c[0].psm;
    push.psm1 = l.c[1].psm;
    push.dbx0 = l.c[0].dbx;
    push.dby0 = l.c[0].dby;
    push.dbx1 = l.c[1].dbx;
    push.dby1 = l.c[1].dby;
    push.width = l.width;
    push.height = l.height;
    push.bg = l.bg;
    push.flags = (l.slbg ? 1u : 0u) | (l.mmod ? 2u : 0u);
    push.alp = l.alp;
    push.at = kCapWords * s;
    vk_->dispatch(cap_k_, bytes_of(push), (l.width + 7u) / 8u, (l.height + 7u) / 8u);
    vk_->barrier_all();
    vk_->mark(TCapture);
    c.pending = true;
    c.slot = s;
    c.frame.width = l.width;
    c.frame.height = l.height;
    caps_.push_back(std::move(c));
    ++diag_.gpu_captures;
    cause_ = 4;
    submit();  // queued, not waited for
}

void GpuGs::retire_slot_captures(u32 s) {
    for (Capture& c : caps_) {
        if (!c.pending || c.slot != s) continue;
        const u32* w = static_cast<const u32*>(cap_.map) + u64{kCapWords} * s +
                       2u * (u64{c.frame.width} + c.frame.height);
        c.frame.rgba.assign(w, w + u64{c.frame.width} * c.frame.height);
        c.pending = false;
    }
}

void GpuGs::wait_capture() {
    if (lost_) return;
    if (caps_.empty() || !caps_.front().pending) return;
    std::string err;
    const phase::Scope ph(phase::GpuWait);
    if (!vk_->wait_slot(caps_.front().slot, &err)) {
        lose(err);
        return;
    }
    retire_slot_captures(caps_.front().slot);
}

void GpuGs::sync(u8) {
    if (lost_) return;
    cause_ = 5;
    to_cpu();
    flush();
    cpu_only_.all();  // the emulator may now change the mirror (state load, reset)
    clut_at_ = ClutAt::Cpu;
    clut_ver_ = 0;
}

void GpuGs::sync_read(const PageSet& pages, u8) {
    if (lost_) return;
    // Only the pages read come down; the mirror stays current where it was
    // (a read changes nothing), so no page moves back up afterwards.
    cause_ = 5;
    to_cpu(pages);
}

bool GpuGs::take_capture(Frame& out, u64& index) {
    if (lost_) return false;
    if (caps_.empty()) return false;
    Capture& c = caps_.front();
    if (c.pending) {
        std::string err;
        if (!vk_->slot_done(c.slot, &err)) {
            if (!err.empty()) lose(err);
            return false;
        }
        retire_slot_captures(c.slot);
    }
    out = std::move(c.frame);
    index = c.index;
    caps_.pop_front();
    return true;
}

}  // namespace ps2::gs
