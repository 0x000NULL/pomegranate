#include "ui/image_io.h"

#include <cstring>

#include "gs/gs_crtc.h"
#include "stb_image.h"

namespace ps2::ui {

bool decode_png(std::span<const u8> png, Image& out) {
    out = {};
    if (png.empty() || png.size() > 0x7FFFFFFF) return false;
    int w = 0, h = 0, n = 0;
    u8* px = stbi_load_from_memory(png.data(), int(png.size()), &w, &h, &n, 4);
    if (!px) return false;
    out.w = w, out.h = h;
    out.px.resize(size_t(w) * size_t(h));
    std::memcpy(out.px.data(), px, out.px.size() * 4);  // RGBA bytes = R | G << 8 | ... little-endian
    stbi_image_free(px);
    return true;
}

bool encode_png(const Image& img, std::vector<u8>& out) {
    gs::Frame f;
    f.width = u32(img.w), f.height = u32(img.h);
    f.rgba = img.px;
    return gs::encode_png(f, out);
}

}  // namespace ps2::ui
