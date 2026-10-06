// The GPU GS backend (M12): see gpu_gs.h and DECISIONS #111.
#include "gs/gpu/gpu_gs.h"

#include <algorithm>
#include <cstring>
#include <vector>

#include <cstdio>
#include <cstdlib>

#include "gs/gs_swizzle_tables.h"
#include "shaders/copy.spv.h"
#include "shaders/upload.spv.h"

namespace ps2::gs {

using namespace pages;

namespace {

constexpr u64 kPageBytes = 8192;
constexpr u64 kStagingBytes = u64{16} << 20;
constexpr u32 kMaxGroups = 4096;  ///< upload kernel workgroups (grid-stride beyond)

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
        !vk_->create_buffer(lut.size() * 4u, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, lut_, err) ||
        !vk_->create_buffer(kStagingBytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true,
                            staging_, err) ||
        !vk_->create_buffer(GsMemory::kBytes + kGsPages * 4u, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true, readback_, err))
        return false;
    std::memcpy(lut_.map, lut.data(), lut.size() * 4u);
    if (!vk_->create_kernel(std::span<const u32>(upload_spv, sizeof upload_spv / 4), 4, sizeof(UploadPush), upload_k_,
                            err) ||
        !vk_->create_kernel(std::span<const u32>(copy_spv, sizeof copy_spv / 4), 3, sizeof(CopyPush), copy_k_, err))
        return false;
    const gpu::Buffer* ub[4] = {&vram_, &classes_, &lut_, &staging_};
    vk_->bind(upload_k_, ub);
    const gpu::Buffer* cb[3] = {&vram_, &classes_, &lut_};
    vk_->bind(copy_k_, cb);
    cpu_only_.all();  // nothing uploaded yet
    return true;
}

GpuGs::~GpuGs() {
    if (!vk_) return;
    flush();
    vk_->destroy(upload_k_);
    vk_->destroy(copy_k_);
    for (gpu::Buffer* b : {&vram_, &classes_, &lut_, &staging_, &readback_}) vk_->destroy(*b);
}

// --- recording ---------------------------------------------------------------------------

void GpuGs::record() {
    if (recording_) return;
    vk_->begin();
    recording_ = true;
}

void GpuGs::flush() {
    flush_image();
    if (recording_) {
        std::string err;
        if (!vk_->submit_wait(&err)) {
            std::fprintf(stderr, "ps2emu: --gs gpu: %s\n", err.c_str());
            std::abort();  // the GS's memory is gone: nothing can continue exactly
        }
        ++diag_.submits;
        recording_ = false;
    }
    staged_ = 0;
}

u64 GpuGs::stage(u64 n) {
    n = (n + 15u) & ~u64{15};
    staged_ = (staged_ + 15u) & ~u64{15};  // an open image may have left it unaligned
    if (staged_ + n > kStagingBytes) flush();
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
    cpu_only_.remove(need);
}

void GpuGs::to_cpu() {
    flush_image();
    if (gpu_newer_.empty()) return;
    record();
    gpu_newer_.each([&](u32 p) {
        const VkBufferCopy c{u64{p} * kPageBytes, u64{p} * kPageBytes, kPageBytes};
        vk_->fn().CmdCopyBuffer(vk_->cmd(), vram_.buf, readback_.buf, 1, &c);
    });
    const VkBufferCopy cls{0, GsMemory::kBytes, kGsPages * 4u};
    vk_->fn().CmdCopyBuffer(vk_->cmd(), classes_.buf, readback_.buf, 1, &cls);
    vk_->barrier_all();
    flush();
    const u8* rb = static_cast<const u8*>(readback_.map);
    const u32* rcls = reinterpret_cast<const u32*>(rb + GsMemory::kBytes);
    gpu_newer_.each([&](u32 p) {
        std::memcpy(mem_.words() + u64{p} * (kPageBytes / 4u), rb + u64{p} * kPageBytes, kPageBytes);
        mem_.set_page_class(p, static_cast<u8>(rcls[p]));
        ++diag_.pages_down;
    });
    gpu_newer_.clear();
}

// --- commands ----------------------------------------------------------------------------

void GpuGs::draw(const Prim& p, const GsRegs& regs, bool ok) {
    if (p.type < 7) ++raster_.stats.prims[p.type];
    if (!ok) return;
    // G2: on the CPU mirror, every page then newer there.
    to_cpu();
    raster_.draw_checked(p, regs, mem_);
    cpu_only_.all();
}

void GpuGs::clut_load(u64 tex0, u64 texclut) {
    to_cpu();
    mem_.clut_maybe_load(tex0, texclut);
}

void GpuGs::copy_local(u64 bitbltbuf, u64 trxpos, u64 trxreg) {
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
        to_cpu();
        mem_.copy_local(bitbltbuf, trxpos, trxreg);
        cpu_only_ |= dst;
        ++diag_.cpu_copies;
        return;
    }
    PageSet both = src;
    both |= dst;
    to_gpu(both);
    record();
    auto g = [&](const GsMemory::Swz& s) {
        return GSwz{lut_off_[swz::layout_index(s.psm)], s.pw_log, s.ph_log, s.ppr, s.base, s.mask, s.xshift, s.cls};
    };
    const CopyPush push{g(ss), g(ds), sx, sy, dx, dy, w, h};
    vk_->dispatch(copy_k_, bytes_of(push), (w + 7u) / 8u, (h + 7u) / 8u);
    vk_->barrier_all();
    gpu_newer_ |= dst;
    ++diag_.gpu_copies;
}

void GpuGs::image(const GsMemory::Trx& before, const GsMemory::Trx& after, std::span<const u8> bytes) {
    if (bytes.empty() || !before.active || !psm::valid(before.psm)) return;
    // The next chunk of the open transfer: append its bytes (GsThread
    // coalesces chunks the same way); one dispatch takes them all.
    if (img_open_ && same_trx(img_after_, before) && staged_ == img_off_ + img_len_ &&
        staged_ + bytes.size() <= kStagingBytes) {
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
        to_cpu();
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
    gpu_newer_ |= img_dst_;
    ++diag_.gpu_images;
}

void GpuGs::capture(const GsPriv& priv, bool odd_field, u64 index) {
    to_cpu();
    Capture c;
    crtc_.readback(priv, mem_, odd_field, c.frame);
    c.index = index;
    caps_.push_back(std::move(c));
}

void GpuGs::sync(u8) {
    to_cpu();
    flush();
    cpu_only_.all();  // the emulator may now change the mirror (state load, reset)
}

bool GpuGs::take_capture(Frame& out, u64& index) {
    if (caps_.empty()) return false;
    out = std::move(caps_.front().frame);
    index = caps_.front().index;
    caps_.pop_front();
    return true;
}

}  // namespace ps2::gs
