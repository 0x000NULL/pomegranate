#include "gs/gs_verify.h"

#include <algorithm>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "common/savestate.h"
#include "gs/gpu/gpu_gs.h"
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
      every_(every ? every : 1u) {
    if (const char* e = std::getenv("PS2EMU_GS_VERIFY_FRAME")) draw_frame_ = std::strtoull(e, nullptr, 10);
}

VerifyGs::~VerifyGs() = default;

void VerifyGs::draw(const Prim& p, const GsRegs& regs, bool ok) {
    ++draws_;
    if (draw_frame_ && frame_ == draw_frame_ && !draw_found_ && pre_.empty()) {
        ref_->sync();
        pre_ = saved(*ref_mem_);
    }
    test_->draw(p, regs, ok);
    ref_->draw(p, regs, ok);
    if (draw_frame_ && frame_ == draw_frame_ && !draw_found_) check_draw(p, regs);
}

bool DrawDump::write(const char* path) const {
    FILE* f = std::fopen(path, "wb");
    if (!f) return false;
    const u32 head[2] = {0x44565347u, 1u};  // "GSVD", v1
    const u64 n = mem.size();
    bool ok = std::fwrite(head, sizeof head, 1, f) == 1 && std::fwrite(&prim, sizeof prim, 1, f) == 1 &&
              std::fwrite(regs.r, sizeof regs.r, 1, f) == 1 && std::fwrite(&regs.q, sizeof regs.q, 1, f) == 1 &&
              std::fwrite(&n, sizeof n, 1, f) == 1 && std::fwrite(mem.data(), 1, n, f) == n;
    ok = std::fclose(f) == 0 && ok;
    return ok;
}

u32 replay_draw(const DrawDump& d, unsigned max_lines, std::string* report, std::string* err) {
    auto load = [&](GsMemory& m) {
        MemoryStream st(d.mem);
        m.serialize(st);
    };
    auto cm = std::make_unique<GsMemory>(), gm = std::make_unique<GsMemory>(), pre = std::make_unique<GsMemory>();
    Rasterizer cr, gr;
    load(*cm);
    load(*gm);
    load(*pre);
    auto g = GpuGs::create(*gm, gr, err);
    if (!g) return ~0u;
    cr.draw(d.prim, d.regs, *cm);
    g->draw(d.prim, d.regs, Rasterizer::precheck(d.prim, d.regs));
    g->sync();
    const GsRegs::Ctx c = d.regs.ctx(d.prim.ctx());
    const u32 psm = f::frame_psm(c.frame), bp = f::frame_fbp(c.frame) * 32u, bw = f::frame_fbw(c.frame);
    const u32 x0 = static_cast<u32>(c.scissor & 0x7FF), x1 = static_cast<u32>((c.scissor >> 16) & 0x7FF);
    const u32 y0 = static_cast<u32>((c.scissor >> 32) & 0x7FF), y1 = static_cast<u32>((c.scissor >> 48) & 0x7FF);
    u32 n = 0;
    char b[160];
    for (u32 y = y0; y <= y1; ++y)
        for (u32 x = x0; x <= x1; ++x) {
            const u32 a = cm->read(psm, bp, bw, x, y), v = gm->read(psm, bp, bw, x, y);
            if (a == v) continue;
            if (n++ < max_lines && report) {
                std::snprintf(b, sizeof b, "pixel (%u,%u) before %08x cpu %08x gpu %08x\n", x, y,
                              pre->read(psm, bp, bw, x, y), a, v);
                *report += b;
            }
        }
    if (report) {
        std::snprintf(b, sizeof b,
                      "%u frame pixels differ, memory %s; pixels cpu %" PRIu64 " gpu %" PRIu64 "; on the GPU %" PRIu64
                      ", on the CPU %" PRIu64 " (%s)\n",
                      n, std::memcmp(cm->words(), gm->words(), GsMemory::kBytes) ? "differs" : "equal", cr.stats.pixels,
                      gr.stats.pixels, g->diag().gpu_draws, g->diag().cpu_draws, g->device_name().c_str());
        *report += b;
    }
    return n;
}

bool DrawDump::read(const char* path) {
    FILE* f = std::fopen(path, "rb");
    if (!f) return false;
    u32 head[2] = {};
    u64 n = 0;
    bool ok = std::fread(head, sizeof head, 1, f) == 1 && head[0] == 0x44565347u && head[1] == 1u &&
              std::fread(&prim, sizeof prim, 1, f) == 1 && prim.nverts >= 1 && prim.nverts <= 3 &&
              std::fread(regs.r, sizeof regs.r, 1, f) == 1 &&
              std::fread(&regs.q, sizeof regs.q, 1, f) == 1 && std::fread(&n, sizeof n, 1, f) == 1 &&
              n <= (u64{64} << 20);
    if (ok) {
        mem.resize(n);
        ok = std::fread(mem.data(), 1, n, f) == n;
    }
    std::fclose(f);
    return ok;
}

void VerifyGs::check_draw(const Prim& p, const GsRegs& regs) {
    ++frame_draws_;
    const GpuGs::Diag before = gpu_ ? gpu_->diag() : GpuGs::Diag{};
    test_->sync();
    ref_->sync();
    const u32* a = mem_.words();
    const u32* r = ref_mem_->words();
    if (std::memcmp(a, r, GsMemory::kBytes) == 0) {
        pre_ = saved(*ref_mem_);
        return;
    }
    draw_found_ = true;
    {
        DrawDump d;
        d.prim = p;
        d.regs = regs;
        d.mem = std::move(pre_);
        const char* e = std::getenv("PS2EMU_GS_VERIFY_DUMP");
        const char* path = e && *e ? e : "gs-verify-draw.bin";
        std::fprintf(stderr, "GS-VERIFY DRAW dump %s: %s\n", path, d.write(path) ? "written" : "NOT written");
    }
    u32 first = 0, n = 0, lo = ~0u, hi = 0;
    for (u32 w = 0; w < GsMemory::kWords; ++w) {
        if (a[w] == r[w]) continue;
        if (!n++) first = w;
        lo = std::min(lo, w * 4u / 8192u);
        hi = std::max(hi, w * 4u / 8192u);
    }
    std::fprintf(stderr,
                 "GS-VERIFY DRAW frame %" PRIu64 " draw %" PRIu64 ": %u words differ on pages %u..%u, first byte 0x%06x"
                 " %08x vs reference %08x\n",
                 frame_, frame_draws_, n, lo, hi, first * 4u, a[first], r[first]);
    std::fprintf(stderr, "  prim type %u attr %03x nverts %u ctx %u ok-path:", p.type, p.attr, p.nverts, p.ctx());
    if (gpu_) {
        const GpuGs::Diag& d = gpu_->diag();
        // The draw was recorded before the sync above: its counters moved
        // when it was handed over, so compare with the totals before it.
        std::fprintf(stderr, " gpu_draws %" PRIu64 " cpu_draws %" PRIu64 " snap %" PRIu64 " wave %" PRIu64
                             " (totals; before sync gpu %" PRIu64 " cpu %" PRIu64 ")",
                     d.gpu_draws, d.cpu_draws, d.snap_draws, d.wave_draws[0] + d.wave_draws[1] + d.wave_draws[2],
                     before.gpu_draws, before.cpu_draws);
    }
    std::fprintf(stderr, "\n");
    for (unsigned i = 0; i < p.nverts && i < 3; ++i) {
        const Vertex& v = p.v[i];
        std::fprintf(stderr,
                     "  v%u x %04x y %04x z %08x rgba %02x%02x%02x%02x q %08x s %08x t %08x u %04x v %04x fog %02x\n",
                     i, v.x, v.y, v.z, v.r, v.g, v.b, v.a, v.q, v.s, v.t, v.u, v.v, v.fog);
    }
    const GsRegs::Ctx c = regs.ctx(p.ctx());
    std::fprintf(stderr,
                 "  frame %016" PRIx64 " zbuf %016" PRIx64 " test %016" PRIx64 " alpha %016" PRIx64 "\n"
                 "  tex0 %016" PRIx64 " tex1 %016" PRIx64 " clamp %016" PRIx64 " fba %016" PRIx64 "\n"
                 "  scissor %016" PRIx64 " xyoffset %016" PRIx64 "\n",
                 c.frame, c.zbuf, c.test, c.alpha, c.tex0, c.tex1, c.clamp, c.fba, c.scissor, c.xyoffset);
    std::fprintf(stderr,
                 "  texa %016" PRIx64 " texclut %016" PRIx64 " fogcol %016" PRIx64 " dimx %016" PRIx64 " dthe %" PRIx64
                 " colclamp %" PRIx64 " pabe %" PRIx64 "\n",
                 regs.get(0x3B), regs.get(0x1C), regs.get(0x3D), regs.get(0x44), regs.get(0x45), regs.get(0x46),
                 regs.get(0x49));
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
    frame_ = index + 1;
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
