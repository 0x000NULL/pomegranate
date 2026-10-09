#include "gs/gs_verify.h"

#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <vector>

#include "common/savestate.h"
#include "gs/gs_thread.h"

namespace ps2::gs {

namespace {

std::vector<u8> saved(GsMemory& m) {
    MemoryStream s;
    m.serialize(s);
    return std::move(s.data());
}

/// Mismatches printed as they happen; the rest are only counted.
constexpr u64 kPrinted = 8;

}  // namespace

VerifyGs::VerifyGs(std::unique_ptr<GsBackend> test, GsMemory& mem, Rasterizer& raster, unsigned workers, u64 every)
    : test_(std::move(test)),
      mem_(mem),
      raster_(raster),
      ref_mem_(std::make_unique<GsMemory>()),
      ref_raster_(std::make_unique<Rasterizer>()),
      ref_(std::make_unique<GsThread>(*ref_mem_, *ref_raster_, workers ? workers : 1u)),
      every_(every ? every : 1u) {}

VerifyGs::~VerifyGs() = default;

void VerifyGs::draw(const Prim& p, const GsRegs& regs, bool ok) {
    ++draws_;
    test_->draw(p, regs, ok);
    ref_->draw(p, regs, ok);
}

void VerifyGs::clut_load(u64 tex0, u64 texclut) {
    test_->clut_load(tex0, texclut);
    ref_->clut_load(tex0, texclut);
}

void VerifyGs::copy_local(u64 bitbltbuf, u64 trxpos, u64 trxreg) {
    test_->copy_local(bitbltbuf, trxpos, trxreg);
    ref_->copy_local(bitbltbuf, trxpos, trxreg);
}

void VerifyGs::image(const GsMemory::Trx& before, const GsMemory::Trx& after, std::span<const u8> bytes) {
    test_->image(before, after, bytes);
    ref_->image(before, after, bytes);
}

void VerifyGs::capture(const GsPriv& priv, bool odd_field, u64 index) {
    if (++captures_ % every_ == 0) check_state(index);
    test_->capture(priv, odd_field, index);
    ref_->capture(priv, odd_field, index);
}

void VerifyGs::sync(u8 wait_tag) {
    test_->sync(wait_tag);
    ref_->sync(wait_tag);
}

void VerifyGs::sync_read(const PageSet& pages, u8 wait_tag) {
    // Only the machine's memory is read; the reference catches up at the
    // next check.
    test_->sync_read(pages, wait_tag);
}

bool VerifyGs::take_capture(Frame& out, u64& index) {
    if (!test_->take_capture(out, index)) return false;
    Frame rf;
    u64 ri = 0;
    while (!ref_->take_capture(rf, ri)) ref_->wait_capture();
    ++frames_;
    if (ri != index || rf.width != out.width || rf.height != out.height) {
        char b[160];
        std::snprintf(b, sizeof b, "frame %" PRIu64 ": capture %ux%u, reference frame %" PRIu64 " %ux%u", index,
                      out.width, out.height, ri, rf.width, rf.height);
        fail(b);
    } else if (rf.rgba != out.rgba) {
        size_t i = 0;
        while (i < out.rgba.size() && out.rgba[i] == rf.rgba[i]) ++i;
        char b[200];
        std::snprintf(b, sizeof b,
                      "frame %" PRIu64 ": capture pixel (%zu,%zu) %08x, reference %08x (crc %08x vs %08x)", index,
                      i % out.width, i / out.width, out.rgba[i], rf.rgba[i], out.crc(), rf.crc());
        fail(b);
    }
    return true;
}

u64 VerifyGs::captures_in_flight() const { return test_->captures_in_flight(); }

void VerifyGs::wait_capture() { test_->wait_capture(); }

void VerifyGs::adopt() {
    ref_->sync();
    MemoryStream load(saved(mem_));
    ref_mem_->serialize(load);
    ref_raster_->stats = raster_.stats;
    draws_ = 0;
}

void VerifyGs::check_state(u64 frame) {
    test_->sync();
    ref_->sync();
    ++checks_;
    char b[240];
    const u32* a = mem_.words();
    const u32* r = ref_mem_->words();
    if (std::memcmp(a, r, GsMemory::kBytes) != 0) {
        u32 w = 0;
        while (a[w] == r[w]) ++w;
        const u32 byte = w * 4u;
        std::snprintf(b, sizeof b,
                      "frame %" PRIu64 ": GS memory page %u (byte 0x%06x) %08x, reference %08x; %" PRIu64
                      " draws since frame %" PRIu64,
                      frame, byte / 8192u, byte, a[w], r[w], draws_, last_check_);
        fail(b);
        adopt();
    } else if (saved(mem_) != saved(*ref_mem_)) {
        std::snprintf(b, sizeof b,
                      "frame %" PRIu64 ": GS state (CLUT, CBP, page classes or cross-format tracking) differs; %" PRIu64
                      " draws since frame %" PRIu64,
                      frame, draws_, last_check_);
        fail(b);
        adopt();
    } else if (raster_.stats.pixels != ref_raster_->stats.pixels ||
               raster_.stats.texels != ref_raster_->stats.texels ||
               std::memcmp(raster_.stats.prims, ref_raster_->stats.prims, sizeof raster_.stats.prims) != 0) {
        std::snprintf(b, sizeof b,
                      "frame %" PRIu64 ": raster stats pixels %" PRIu64 " texels %" PRIu64 ", reference %" PRIu64
                      " / %" PRIu64,
                      frame, raster_.stats.pixels, raster_.stats.texels, ref_raster_->stats.pixels,
                      ref_raster_->stats.texels);
        fail(b);
        adopt();
    }
    draws_ = 0;
    last_check_ = frame;
}

void VerifyGs::fail(std::string what) {
    if (++mismatches_ <= kPrinted) std::fprintf(stderr, "GS-VERIFY MISMATCH %s\n", what.c_str());
    if (first_.empty()) first_ = std::move(what);
}

void VerifyGs::corrupt_reference(u32 byte) {
    ref_->sync();
    byte %= GsMemory::kBytes;
    ref_mem_->words()[byte / 4u] ^= 1u << (8u * (byte % 4u));
}

}  // namespace ps2::gs
