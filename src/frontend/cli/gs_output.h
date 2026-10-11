// M4 frame output shared by `run` and `elf`: --dump-frames DIR
// [--dump-every N] and the GS lines of the --summary. Header-only,
// frontend-only.
#pragma once
#include <cinttypes>
#include <cstring>
#include <cstdio>
#include <string>
#include <vector>

#include "cli_util.h"
#include "gs/gs_crtc.h"
#include "gs/gs_raster.h"
#include "machine/machine.h"

namespace ps2::cli {

/// A Machine frame sink writing DIR/frame_NNNNN.png (NNNNN = the vblank
/// index) for every N-th capture.
/// `<dir>/frame_<index>.png`; false (and a line on stderr, `who` naming the
/// command) when it cannot be written.
inline bool write_frame_png(const std::string& dir, const gs::Frame& f, u64 index, const char* who) {
    std::vector<u8> png;
    if (!gs::encode_png(f, png)) return true;  // nothing to write
    char name[32];
    std::snprintf(name, sizeof name, "/frame_%05llu.png", static_cast<unsigned long long>(index));
    if (write_whole_file(dir + name, png.data(), png.size())) return true;
    std::fprintf(stderr, "%s: cannot write %s%s (frame dumping stopped)\n", who, dir.c_str(), name);
    return false;
}

struct FrameDumper {
    std::string dir;
    unsigned long long every = 1;
    unsigned long long written = 0;
    bool failed = false;

    static void sink(void* self, const gs::Frame& f, u64 index) {
        FrameDumper* d = static_cast<FrameDumper*>(self);
        if (d->dir.empty() || d->failed || d->every == 0 || index % d->every != 0) return;
        if (!write_frame_png(d->dir, f, index, "ps2emu")) {
            d->failed = true;
            return;
        }
        ++d->written;
    }
};

/// gs_prims (point/line/tri/sprite totals), gs_pixels, frames_nonblack,
/// first_nonblack_frame, last_frame (index, size, CRC), frames_dumped.
inline void print_gs_summary(FILE* f, Machine& m, const FrameDumper& d) {
    const gs::RasterStats& st = m.raster().stats;
    const gs::Frame& fr = m.last_frame();
    std::fprintf(f,
                 "gs_prims: point %" PRIu64 " line %" PRIu64 " triangle %" PRIu64 " sprite %" PRIu64
                 "\ngs_pixels: %" PRIu64 "\ngs_texels: %" PRIu64 "\nframes_nonblack: %" PRIu64
                 "\nfirst_nonblack_frame: %" PRId64 "\nlast_frame: %" PRIu64 " %ux%u crc %08x\nframes_dumped: %llu\n",
                 st.prims[gs::prim_type::POINT], st.prims[gs::prim_type::LINE], st.prims[gs::prim_type::TRIANGLE],
                 st.prims[gs::prim_type::SPRITE], st.pixels, st.texels, m.frames_nonblack(), m.first_nonblack_frame(),
                 m.last_frame_index(), fr.width, fr.height, fr.crc(), d.written);
    std::fprintf(f,
                 "gs_prims_by_path: path1 %" PRIu64 " path2 %" PRIu64 " path3 %" PRIu64
                 "\nvu_pairs: vu0 %" PRIu64 " vu1 %" PRIu64 "\nxgkicks: %" PRIu64 "\ngs_cross_format_reads: %" PRIu64 "\n",
                 m.gif().prims_by_path(1), m.gif().prims_by_path(2), m.gif().prims_by_path(3), m.vu(0).pairs(),
                 m.vu(1).pairs(), m.vu(1).xgkicks(), m.gs_mem().cross_format_reads());
    if (gs::GpuGs* g = m.gpu_gs()) {
        // M12: where the GPU GS ran the work (host-side, not state).
        const gs::GpuGs::Diag& gd = g->diag();
        std::fprintf(f,
                     "gpu_gs: %s\ngpu_gs_ops: images gpu %" PRIu64 " cpu %" PRIu64 " copies gpu %" PRIu64
                     " cpu %" PRIu64 " submits %" PRIu64 " pages up %" PRIu64 " down %" PRIu64 "\n",
                     g->device_name().c_str(), gd.gpu_images, gd.cpu_images, gd.gpu_copies, gd.cpu_copies, gd.submits,
                     gd.pages_up, gd.pages_down);
    }
    // Hot PCs (diagnostic): top EE / IOP slice-end PCs, and the 8 words
    // around each of the top 3 EE ones (for offline disassembly).
    u32 pcs[8];
    u64 cnt[8];
    unsigned k = m.ee_pc_hist().top(8, pcs, cnt);
    std::fprintf(f, "ee_hot_pcs:");
    for (unsigned i = 0; i < k; ++i) std::fprintf(f, " %08x:%" PRIu64, pcs[i], cnt[i]);
    std::fprintf(f, "\n");
    for (unsigned i = 0; i < k && i < 3; ++i) {
        const u32 base = (pcs[i] & ~3u) - 16u;
        std::fprintf(f, "ee_code_%08x:", base);
        for (u32 a = base; a < base + 32u; a += 4) {
            const std::span<u8> sp = m.bus().host_span(a, 4);
            u32 w = 0;
            if (sp.size() == 4) std::memcpy(&w, sp.data(), 4);
            std::fprintf(f, " %08x", w);
        }
        std::fprintf(f, "\n");
    }
    k = m.ee_ra_hist().top(8, pcs, cnt);
    std::fprintf(f, "ee_hot_ra:");
    for (unsigned i = 0; i < k; ++i) std::fprintf(f, " %08x:%" PRIu64, pcs[i], cnt[i]);
    std::fprintf(f, "\n");
    k = m.iop_pc_hist().top(8, pcs, cnt);
    std::fprintf(f, "iop_hot_pcs:");
    for (unsigned i = 0; i < k; ++i) std::fprintf(f, " %08x:%" PRIu64, pcs[i], cnt[i]);
    std::fprintf(f, "\n");
}

}  // namespace ps2::cli
