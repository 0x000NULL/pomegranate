// CRTC readback + PNG encoding (lane C). Step 0: a 1x1 BGCOLOR frame.
#include "gs/gs_crtc.h"

#include "common/crc32.h"
#include "gs/gs_mem.h"

namespace ps2::gs {

u32 Frame::crc() const {
    if (rgba.empty()) return 0;
    return crc32(rgba.data(), rgba.size() * sizeof(u32), 0);
}

bool Frame::nonblack() const {
    for (u32 p : rgba)
        if (p & 0x00FFFFFFu) return true;
    return false;
}

void Crtc::readback(const GsPriv& priv, const GsMemory&, bool, Frame& out) const {
    out.width = 1;
    out.height = 1;
    const u32 bg = static_cast<u32>(priv.bgcolor & 0xFFFFFFu);
    out.rgba.assign(1, bg | 0xFF000000u);
}

bool encode_png(const Frame&, std::vector<u8>&) { return false; }

}  // namespace ps2::gs
