// `ps2emu ui-render <screen> [--size WxH] [--scale S] --out F.png`: one GUI
// screen with its sample models (src/ui/samples.h) as a PNG, for comparing
// against docs/gui/mockups and for recording the screen goldens. --crop
// blows one region up by --zoom (nearest) for checking edges.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "cli_util.h"
#include "commands.h"
#include "gs/gs_crtc.h"
#include "ui/samples.h"

namespace {

int usage() {
    std::fputs("usage: ps2emu ui-render <screen> [--size WxH] [--scale S] [--crop X,Y,W,H [--zoom K]] --out F.png\n  screens:", stderr);
    for (std::string_view n : ps2::ui::sample_screens()) std::fprintf(stderr, " %.*s", int(n.size()), n.data());
    std::fputs("\n", stderr);
    return 2;
}

}  // namespace

int cmd_ui_render(int argc, char** argv) {
    if (argc < 1) return usage();
    const std::string screen = argv[0];
    int w = 1280, h = 800;
    float scale = 1;
    int cx = 0, cy = 0, cw = 0, ch = 0, zoom = 4;
    std::string out;
    for (int i = 1; i < argc; ++i) {
        const char* a = argv[i];
        const bool more = i + 1 < argc;
        if (!std::strcmp(a, "--size") && more) {
            if (std::sscanf(argv[++i], "%dx%d", &w, &h) != 2 || w <= 0 || h <= 0) return usage();
        } else if (!std::strcmp(a, "--scale") && more) {
            scale = std::strtof(argv[++i], nullptr);
            if (scale <= 0) return usage();
        } else if (!std::strcmp(a, "--crop") && more) {
            if (std::sscanf(argv[++i], "%d,%d,%d,%d", &cx, &cy, &cw, &ch) != 4 || cw <= 0 || ch <= 0) return usage();
        } else if (!std::strcmp(a, "--zoom") && more) {
            zoom = std::atoi(argv[++i]);
            if (zoom < 1 || zoom > 16) return usage();
        } else if (!std::strcmp(a, "--out") && more) {
            out = argv[++i];
        } else {
            return usage();
        }
    }
    if (out.empty()) return usage();
    ps2::ui::Canvas c;
    if (!ps2::ui::render_sample(screen, w, h, scale, c)) {
        std::fprintf(stderr, "ui-render: unknown screen '%s'\n", screen.c_str());
        return usage();
    }
    ps2::gs::Frame f;
    f.width = ps2::u32(w), f.height = ps2::u32(h);
    f.rgba = c.pixels();
    if (cw > 0) {
        // A nearest-neighbour blow-up of one region, for checking edges.
        ps2::gs::Frame z;
        z.width = ps2::u32(cw * zoom), z.height = ps2::u32(ch * zoom);
        z.rgba.resize(size_t(z.width) * z.height);
        for (ps2::u32 y = 0; y < z.height; ++y)
            for (ps2::u32 x = 0; x < z.width; ++x) {
                const int sx = std::clamp(cx + int(x) / zoom, 0, w - 1), sy = std::clamp(cy + int(y) / zoom, 0, h - 1);
                z.rgba[size_t(y) * z.width + x] = f.rgba[size_t(sy) * size_t(w) + size_t(sx)];
            }
        f = std::move(z);
        w = int(f.width), h = int(f.height);
    }
    std::vector<ps2::u8> png;
    if (!ps2::gs::encode_png(f, png) || !ps2::cli::write_whole_file(out, png.data(), png.size())) {
        std::fprintf(stderr, "ui-render: cannot write %s\n", out.c_str());
        return 1;
    }
    std::printf("%s %dx%d crc %08x\n", out.c_str(), w, h, f.crc());
    return 0;
}
