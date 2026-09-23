// M4 frame output shared by `run` and `elf`: --dump-frames DIR
// [--dump-every N] and the GS lines of the --summary. Header-only,
// frontend-only.
#pragma once
#include <cinttypes>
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
struct FrameDumper {
    std::string dir;
    unsigned long long every = 1;
    unsigned long long written = 0;
    bool failed = false;

    static void sink(void* self, const gs::Frame& f, u64 index) {
        FrameDumper* d = static_cast<FrameDumper*>(self);
        if (d->dir.empty() || d->failed || d->every == 0 || index % d->every != 0) return;
        std::vector<u8> png;
        if (!gs::encode_png(f, png)) return;
        char name[32];
        std::snprintf(name, sizeof name, "/frame_%05llu.png", static_cast<unsigned long long>(index));
        if (!write_whole_file(d->dir + name, png.data(), png.size())) {
            std::fprintf(stderr, "ps2emu: cannot write %s%s (frame dumping stopped)\n", d->dir.c_str(), name);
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
}

}  // namespace ps2::cli
