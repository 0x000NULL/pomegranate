// CRTC readback + PNG encoding (lane C).
//
// Sources: register layouts from ee_regs.h (ee::gs); ps2tek's GS section
// lists the privileged registers but documents none of the PCRTC's merge or
// magnification rules, so every rule below is our own convention and the
// ones that are not self-evident carry TODO(verify).
//
// Coordinate model. Each enabled read circuit c covers, on the video
// raster, the rectangle
//     VCK  [DX_c, DX_c + w_c * (MAGH_c + 1))     w_c = (DW_c + 1) / (MAGH_c + 1)
//     line [DY_c, DY_c + h_c * (MAGV_c + 1))     h_c = (DH_c + 1) / (MAGV_c + 1)
// where w_c x h_c is the circuit's picture in framebuffer pixels (integer
// division: a partial magnified pixel at the right/bottom edge is dropped).
// The frame is the union of those rectangles sampled on a grid whose step
// is the smallest magnification among the enabled circuits (MAGH+1
// horizontally, MAGV+1 vertically) and whose origin is (min DX, min DY). So
// with one circuit (or two with equal magnification) the frame is exactly
// w x h pixels, and a circuit whose DX/DY is larger is placed
// (DX - minDX) / step pixels right/down. Output pixel (x, y) samples VCK
// minDX + x * hstep, line minDY + y * vstep; circuit c shows its source
// pixel ((vck - DX_c) / (MAGH_c + 1), (line - DY_c) / (MAGV_c + 1)) when
// that lies inside its rectangle.
//
// Bounds: the frame is clamped to kMaxDim x kMaxDim (2048). Register
// fields are at most 12 bits, so no intermediate exceeds 2^14 before the
// clamp; source coordinates are u32 and GsMemory wraps them inside its 4 MB.
//
// Interlace: SMODE2.INT=1 && FFMD=0 (FIELD mode) - a vblank shows one field,
// every other line of a full-height picture. We produce the full-height
// frame anyway: source picture row r is replaced by row (r & ~1) | odd_field
// (clamped to the circuit's last row), i.e. the current field's lines are
// line-doubled, so the frame size does not change between fields.
// Interlaced FRAME mode (INT=1, FFMD=1): every field scans the same
// consecutive framebuffer rows, so the (DH + 1)-line picture comes from
// (DH + 1) / 2 buffer rows, each shown on two lines (M5: Fantavision's
// 640x224 double buffers with DH 447 and SMODE2 3; reading 448 rows showed
// the other buffer below the first. TODO(verify)). Non-interlaced output
// reads every row.
//
// Pixel formats (DISPFB.PSM, 5 bits): CT32 (alpha = bits 31..24), CT24
// (alpha taken as 0x80 = 1.0, TODO(verify)), CT16/CT16S (5:5:5:1 expanded
// by x << 3 - the low three bits are zero, TODO(verify) whether hardware
// replicates the high bits into them; alpha bit 1 -> 0x80, 0 -> 0). Any
// other PSM (T8/T4/T8H or an undefined code) reads as black with alpha 0
// (TODO(verify): hardware behaviour for non-colour display formats).
//
// Merge (PMODE): circuit 1 is the top layer. Where circuit 1 covers a
// pixel it is blended over the layer beneath, which is circuit 2's pixel
// if EN2 is set, SLBG=0 and circuit 2 covers the pixel, else BGCOLOR (this
// includes EN1-only output: circuit 1 is always blended over the
// background, TODO(verify)). Blend factor a in 0..255: MMOD=1 uses ALP with
// 0xFF = 1.0 (ee_regs.h); MMOD=0 uses circuit 1's pixel alpha with 0x80 =
// 1.0, a = min(A * 2, 255) (TODO(verify) the scale of both). Per channel
//     out = (c1 * a + c2 * (255 - a) + 127) / 255
// so a = 255 gives c1 exactly and a = 0 gives c2 exactly. AMOD only selects
// the output alpha of the merge circuit, which we force to 0xFF anyway.
// Where only circuit 2 covers, its pixel is shown unblended; where no
// circuit covers, BGCOLOR.
#include "gs/gs_crtc.h"

#include <vector>

#include "common/crc32.h"
#include "ee/ee_regs.h"
#include "gs/gs_mem.h"
#include "stb_image_write.h"

namespace ps2::gs {

namespace {

namespace R = ::ps2::ee::gs;

constexpr u32 kMaxDim = 2048;

struct Circuit {
    bool on = false;
    u32 bp = 0, bw = 0, psm = 0, dbx = 0, dby = 0;
    u32 dx = 0, dy = 0;        // VCK / raster line
    u32 hmag = 1, vmag = 1;    // MAGH + 1, MAGV + 1
    u32 w = 0, h = 0;          // picture size in framebuffer pixels
    u32 x_end = 0, y_end = 0;  // exclusive VCK / line end
    GsMemory::Swz sw;          // addressing of (psm, bp, bw)
};

Circuit decode(u64 dispfb, u64 display) {
    Circuit c;
    c.bp = R::dispfb::fbp(dispfb) * 32u;
    c.bw = R::dispfb::fbw(dispfb);
    c.psm = R::dispfb::psm(dispfb);
    c.dbx = R::dispfb::dbx(dispfb);
    c.dby = R::dispfb::dby(dispfb);
    c.dx = R::display::dx(display);
    c.dy = R::display::dy(display);
    c.hmag = R::display::magh(display) + 1u;
    c.vmag = R::display::magv(display) + 1u;
    c.w = (R::display::dw(display) + 1u) / c.hmag;
    c.h = (R::display::dh(display) + 1u) / c.vmag;
    c.x_end = c.dx + c.w * c.hmag;
    c.y_end = c.dy + c.h * c.vmag;
    c.sw = GsMemory::swz(c.psm, c.bp, c.bw);
    c.on = c.w != 0 && c.h != 0;
    return c;
}

/// One source pixel as R | G << 8 | B << 16 | A << 24 (A on the 0x80 = 1.0
/// scale). gpu/shaders/capture.comp is the same function.
u32 fetch(const GsMemory& mem, const CrtcLayout::Circuit& c, u32 px, u32 py) {
    const u32 x = c.dbx + px, y = c.dby + py;
    switch (c.psm) {
        case psm::CT32: return mem.read(c.sw, x, y);
        case psm::CT24: return (mem.read(c.sw, x, y) & 0xFFFFFFu) | 0x80000000u;
        case psm::CT16:
        case psm::CT16S: {
            const u32 v = mem.read(c.sw, x, y);
            const u32 r = (v & 0x1Fu) << 3, g = ((v >> 5) & 0x1Fu) << 3, b = ((v >> 10) & 0x1Fu) << 3;
            const u32 a = (v & 0x8000u) ? 0x80u : 0u;
            return r | (g << 8) | (b << 16) | (a << 24);
        }
        default: return 0;
    }
}

u32 blend(u32 top, u32 under, u32 a) {
    u32 out = 0;
    for (unsigned s = 0; s < 24; s += 8) {
        const u32 c1 = (top >> s) & 0xFFu, c2 = (under >> s) & 0xFFu;
        out |= ((c1 * a + c2 * (255u - a) + 127u) / 255u) << s;
    }
    return out;
}

}  // namespace

u32 Frame::crc() const {
    if (rgba.empty()) return 0;
    return crc32(rgba.data(), rgba.size() * sizeof(u32), 0);
}

bool Frame::nonblack() const {
    for (u32 p : rgba)
        if (p & 0x00FFFFFFu) return true;
    return false;
}

void Crtc::layout(const GsPriv& priv, bool odd_field, CrtcLayout& out) {
    constexpr u32 kOff = CrtcLayout::kOff;
    out.bg = static_cast<u32>(priv.bgcolor & 0xFFFFFFu);
    out.slbg = (priv.pmode & R::pmode::SLBG) != 0;
    out.mmod = (priv.pmode & R::pmode::MMOD) != 0;
    out.alp = static_cast<u32>((priv.pmode & R::pmode::ALP_MASK) >> R::pmode::ALP_SHIFT);
    Circuit c[2];
    if (priv.pmode & R::pmode::EN1) c[0] = decode(priv.dispfb[0], priv.display[0]);
    if (priv.pmode & R::pmode::EN2) c[1] = decode(priv.dispfb[1], priv.display[1]);
    for (unsigned i = 0; i < 2; ++i) out.c[i] = CrtcLayout::Circuit{c[i].on, c[i].psm, c[i].dbx, c[i].dby, c[i].sw};

    if (!c[0].on && !c[1].on) {
        // No circuit: a 1x1 frame of BGCOLOR (every table entry off).
        out.width = 1;
        out.height = 1;
        for (unsigned i = 0; i < 2; ++i) {
            out.col[i].assign(1, kOff);
            out.row[i].assign(1, kOff);
        }
        return;
    }

    // Union rectangle and sampling grid.
    u32 x0 = 0xFFFFFFFFu, y0 = 0xFFFFFFFFu, x1 = 0, y1 = 0, hstep = 16, vstep = 4;
    for (const Circuit& k : c) {
        if (!k.on) continue;
        if (k.dx < x0) x0 = k.dx;
        if (k.dy < y0) y0 = k.dy;
        if (k.x_end > x1) x1 = k.x_end;
        if (k.y_end > y1) y1 = k.y_end;
        if (k.hmag < hstep) hstep = k.hmag;
        if (k.vmag < vstep) vstep = k.vmag;
    }
    u32 width = (x1 - x0 + hstep - 1) / hstep;
    u32 height = (y1 - y0 + vstep - 1) / vstep;
    if (width > kMaxDim) width = kMaxDim;
    if (height > kMaxDim) height = kMaxDim;
    out.width = width;
    out.height = height;

    const bool field_mode = (priv.smode2 & R::smode2::INT) && !(priv.smode2 & R::smode2::FFMD);
    const bool frame_il = (priv.smode2 & R::smode2::INT) && (priv.smode2 & R::smode2::FFMD);
    const u32 odd = odd_field ? 1u : 0u;

    // Per output column and circuit: the source column, or kOff where the
    // circuit does not cover that VCK (the same for every line); per
    // output line and circuit: the source row, or kOff.
    for (unsigned i = 0; i < 2; ++i) {
        const Circuit& k = c[i];
        out.col[i].assign(width, kOff);
        out.row[i].assign(height, kOff);
        if (!k.on) continue;
        for (u32 x = 0; x < width; ++x) {
            const u32 vck = x0 + x * hstep;
            if (vck >= k.dx && vck < k.x_end) out.col[i][x] = (vck - k.dx) / k.hmag;
        }
        for (u32 y = 0; y < height; ++y) {
            const u32 line = y0 + y * vstep;
            if (line < k.dy || line >= k.y_end) continue;
            u32 r = (line - k.dy) / k.vmag;
            if (field_mode) {
                r = (r & ~1u) | odd;
                if (r >= k.h) r = k.h - 1;
            } else if (frame_il) {
                r >>= 1;
            }
            out.row[i][y] = r;
        }
    }
}

void Crtc::readback(const GsPriv& priv, const GsMemory& mem, bool odd_field, Frame& out) const {
    constexpr u32 kOff = CrtcLayout::kOff;
    CrtcLayout& l = layout_;
    layout(priv, odd_field, l);
    out.width = l.width;
    out.height = l.height;
    out.rgba.assign(static_cast<size_t>(l.width) * l.height, 0);
    for (u32 y = 0; y < l.height; ++y) {
        const u32 row0 = l.row[0][y], row1 = l.row[1][y];
        u32* dst = &out.rgba[static_cast<size_t>(y) * l.width];
        for (u32 x = 0; x < l.width; ++x) {
            const bool in1 = row0 != kOff && l.col[0][x] != kOff;
            const bool in2 = row1 != kOff && l.col[1][x] != kOff;
            u32 under = l.bg;
            if (in2) under = fetch(mem, l.c[1], l.col[1][x], row1);
            u32 pix = under;
            if (in1) {
                const u32 top = fetch(mem, l.c[0], l.col[0][x], row0);
                if (l.slbg) under = l.bg;
                u32 a = l.alp;
                if (!l.mmod) {
                    const u32 pa = top >> 24;
                    a = pa >= 0x80u ? 255u : pa * 2u;
                }
                pix = blend(top, under, a);
            }
            dst[x] = (pix & 0xFFFFFFu) | 0xFF000000u;
        }
    }
}

namespace {
void png_sink(void* ctx, void* data, int size) {
    auto* v = static_cast<std::vector<u8>*>(ctx);
    const u8* p = static_cast<const u8*>(data);
    if (size > 0) v->insert(v->end(), p, p + size);
}
}  // namespace

bool encode_png(const Frame& f, std::vector<u8>& out) {
    out.clear();
    if (f.width == 0 || f.height == 0) return false;
    const size_t n = static_cast<size_t>(f.width) * f.height;
    if (f.rgba.size() < n || f.width > 0x7FFFFFFFu / 4u || f.height > 0x7FFFFFFFu) return false;
    // Explicit byte order so the PNG does not depend on host endianness.
    std::vector<u8> bytes(n * 4);
    for (size_t i = 0; i < n; ++i) {
        const u32 p = f.rgba[i];
        bytes[i * 4 + 0] = static_cast<u8>(p);
        bytes[i * 4 + 1] = static_cast<u8>(p >> 8);
        bytes[i * 4 + 2] = static_cast<u8>(p >> 16);
        bytes[i * 4 + 3] = static_cast<u8>(p >> 24);
    }
    const int ok = stbi_write_png_to_func(png_sink, &out, static_cast<int>(f.width), static_cast<int>(f.height), 4,
                                          bytes.data(), static_cast<int>(f.width * 4u));
    if (!ok) {
        out.clear();
        return false;
    }
    return true;
}

}  // namespace ps2::gs
