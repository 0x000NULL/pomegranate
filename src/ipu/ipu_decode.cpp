#include "ipu/ipu_decode.h"

namespace ps2::ipu::dec {

// H.262 figure 7-2 (scan[0][v][u]) inverted: n -> v*8+u.
const u8 kZigzag[64] = {0,  1,  8,  16, 9,  2,  3,  10, 17, 24, 32, 25, 18, 11, 4,  5,  12, 19, 26, 33, 40, 48,
                        41, 34, 27, 20, 13, 6,  7,  14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23,
                        30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63};
// H.262 figure 7-3 (scan[1][v][u]) inverted.
const u8 kAlternate[64] = {0,  8,  16, 24, 1,  9,  2,  10, 17, 25, 32, 40, 48, 56, 57, 49, 41, 33, 26, 18, 3,  11,
                           4,  12, 19, 27, 34, 42, 50, 58, 35, 43, 51, 59, 20, 28, 5,  13, 6,  14, 21, 29, 36, 44,
                           52, 60, 37, 45, 53, 61, 22, 30, 7,  15, 23, 31, 38, 46, 54, 62, 39, 47, 55, 63};

namespace {

// H.262 table 7-6, q_scale_type = 1, codes 1..31.
constexpr u8 kNonLinear[32] = {0,  1,  2,  3,  4,  5,  6,  7,  8,  10, 12, 14, 16, 18,  20,  22,
                               24, 28, 32, 36, 40, 44, 48, 52, 56, 64, 72, 80, 88, 96, 104, 112};

// kCos[u][x] = round(2^20 * C(u)/2 * cos((2x+1) u pi / 16)), C(0) = 1/sqrt(2),
// C(u) = 1 otherwise: H.262 annex A's real-number IDCT factorised as two 1-D
// passes (2/N = 1/2 * 1/2). Computed offline once; no host float at run time.
constexpr int kCosBits = 20;
constexpr s32 kCos[8][8] = {
    {370728, 370728, 370728, 370728, 370728, 370728, 370728, 370728},
    {514214, 435930, 291279, 102284, -102284, -291279, -435930, -514214},
    {484379, 200636, -200636, -484379, -484379, -200636, 200636, 484379},
    {435930, -102284, -514214, -291279, 291279, 514214, 102284, -435930},
    {370728, -370728, -370728, 370728, 370728, -370728, -370728, 370728},
    {291279, -514214, 102284, 435930, -435930, -102284, 514214, -291279},
    {200636, -484379, 484379, -200636, -200636, 484379, -484379, 200636},
    {102284, -291279, 435930, -514214, 514214, -435930, 291279, -102284},
};

constexpr s32 clamp(s32 v, s32 lo, s32 hi) { return v < lo ? lo : (v > hi ? hi : v); }

}  // namespace

u32 quantiser_scale(u32 code, bool q_scale_type) {
    if (code == 0 || code > 31) return 0;
    return q_scale_type ? kNonLinear[code] : 2 * code;
}

void dequantise(Block& c, const QuantParams& q) {
    const s32 qs = static_cast<s32>(q.quantiser_scale);
    s32 sum = 0;
    for (unsigned i = 0; i < 64; ++i) {
        const s32 qf = c[i];
        s32 f = 0;
        if (i == 0 && q.intra) {
            f = qf * (8 >> (q.intra_dc_precision & 3u));  // intra_dc_mult (table 7-4)
        } else if (qf != 0) {
            const s32 w = q.matrix ? q.matrix[i] : 16;
            const s32 k = q.intra ? 0 : (qf > 0 ? 1 : -1);
            // C "/" truncates toward zero, as H.262 4.1 defines it.
            f = ((2 * qf + k) * w * qs) / 32;
            if (q.mpeg1 && (f & 1) == 0 && f != 0) f -= f > 0 ? 1 : -1;  // oddification (MPEG-1)
        }
        f = clamp(f, -2048, 2047);
        c[i] = static_cast<s16>(f);
        sum += f;
    }
    // Mismatch control (7.4.4): an even sum toggles the LSB of F[7][7].
    if (!q.mpeg1 && (sum & 1) == 0) c[63] = static_cast<s16>(c[63] ^ 1);
}

void idct(Block& b) {
    s64 tmp[64];
    // Rows: tmp[v][x] = sum_u F[v][u] * kCos[u][x]   (scale 2^20)
    for (unsigned v = 0; v < 8; ++v) {
        const s16* row = &b[v * 8];
        for (unsigned x = 0; x < 8; ++x) {
            s64 acc = 0;
            for (unsigned u = 0; u < 8; ++u) acc += static_cast<s64>(row[u]) * kCos[u][x];
            tmp[v * 8 + x] = acc;
        }
    }
    // Columns: f[y][x] = sum_v tmp[v][x] * kCos[v][y]  (scale 2^40)
    constexpr int kShift = 2 * kCosBits;
    constexpr s64 kHalf = s64{1} << (kShift - 1);
    for (unsigned x = 0; x < 8; ++x) {
        for (unsigned y = 0; y < 8; ++y) {
            s64 acc = 0;
            for (unsigned v = 0; v < 8; ++v) acc += tmp[v * 8 + x] * kCos[v][y];
            // Round half away from zero (annex A's round()).
            const s64 r = acc >= 0 ? (acc + kHalf) >> kShift : -((-acc + kHalf) >> kShift);
            b[y * 8 + x] = static_cast<s16>(r < -256 ? -256 : (r > 255 ? 255 : r));
        }
    }
}

void ycbcr_to_rgb(u8 y, u8 cb, u8 cr, u8& r, u8& g, u8& b) {
    const s32 yy = 76309 * (static_cast<s32>(y) - 16);
    const s32 u = static_cast<s32>(cb) - 128;
    const s32 v = static_cast<s32>(cr) - 128;
    constexpr s32 kRound = 1 << 15;
    // Arithmetic right shift of a negative sum rounds toward -inf; the sums
    // are clamped to 0 below anyway where that matters.
    r = static_cast<u8>(clamp((yy + 104597 * v + kRound) >> 16, 0, 255));
    g = static_cast<u8>(clamp((yy - 25675 * u - 53279 * v + kRound) >> 16, 0, 255));
    b = static_cast<u8>(clamp((yy + 132201 * u + kRound) >> 16, 0, 255));
}

u8 csc_alpha(u8 r, u8 g, u8 b, u32 th0, u32 th1) {
    if (r < th0 && g < th0 && b < th0) return 0;
    if (r < th1 && g < th1 && b < th1) return 0x40;
    return 0x80;
}

const s8 kDither[4][4] = {{-4, 2, -3, 3}, {0, -2, 1, -1}, {-3, 3, -4, 2}, {1, -1, 0, -2}};

u16 rgb32_to_rgb16(u32 rgba, bool dither, unsigned x, unsigned y) {
    const s32 d = dither ? kDither[y & 3u][x & 3u] : 0;
    auto c5 = [&](unsigned shift) {
        return static_cast<u32>(clamp(static_cast<s32>((rgba >> shift) & 0xFFu) + d, 0, 255)) >> 3;
    };
    const u32 a = (rgba >> 24) != 0 ? 1u : 0u;
    return static_cast<u16>(c5(0) | (c5(8) << 5) | (c5(16) << 10) | (a << 15));
}

namespace {

u32 pixel(const Macroblock8& mb, u32 th0, u32 th1, unsigned x, unsigned y) {
    const unsigned c = (y >> 1) * 8 + (x >> 1);
    u8 r, g, b;
    ycbcr_to_rgb(mb.y[y * 16 + x], mb.cb[c], mb.cr[c], r, g, b);
    const u8 a = csc_alpha(r, g, b, th0, th1);
    return static_cast<u32>(r) | (static_cast<u32>(g) << 8) | (static_cast<u32>(b) << 16) |
           (static_cast<u32>(a) << 24);
}

}  // namespace

void csc_rgb32(const Macroblock8& mb, u32 th0, u32 th1, u32* out256) {
    for (unsigned y = 0; y < 16; ++y)
        for (unsigned x = 0; x < 16; ++x) out256[y * 16 + x] = pixel(mb, th0, th1, x, y);
}

void csc_rgb16(const Macroblock8& mb, u32 th0, u32 th1, bool dither, u16* out256) {
    for (unsigned y = 0; y < 16; ++y)
        for (unsigned x = 0; x < 16; ++x) out256[y * 16 + x] = rgb32_to_rgb16(pixel(mb, th0, th1, x, y), dither, x, y);
}

u8 vq_index(u32 rgba, const u16* clut16) {
    const s32 r = static_cast<s32>((rgba >> 3) & 31u);
    const s32 g = static_cast<s32>((rgba >> 11) & 31u);
    const s32 b = static_cast<s32>((rgba >> 19) & 31u);
    u8 best = 0;
    s32 best_d = 0x7FFFFFFF;
    for (unsigned i = 0; i < 16; ++i) {
        const u16 e = clut16[i];
        const s32 dr = r - (e & 31), dg = g - ((e >> 5) & 31), db = b - ((e >> 10) & 31);
        const s32 d = dr * dr + dg * dg + db * db;
        if (d < best_d) {
            best_d = d;
            best = static_cast<u8>(i);
        }
    }
    return best;
}

}  // namespace ps2::ipu::dec
