// IPU pixel reconstruction (lane I, M6): scan tables, quantiser_scale,
// dequantisation (intra/non-intra, saturation, mismatch control, MPEG-1
// oddification), the IDCT against the IEEE 1180-1990 procedure and H.262
// annex A item 4, colour conversion, alpha thresholds, RGB16 dither and VQ -
// all against hand-computed values.
//
// The IEEE 1180 harness uses host doubles for its reference DCT/IDCT: test
// code only, the emulated path (dec::idct) is integer.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cmath>
#include <cstdlib>

#include "ipu/ipu_decode.h"

using namespace ps2;
namespace dec = ps2::ipu::dec;

TEST_CASE("IPU decode: scan tables are permutations matching H.262 figures 7-2/7-3") {
    bool seen_z[64] = {}, seen_a[64] = {};
    for (unsigned n = 0; n < 64; ++n) {
        REQUIRE(dec::kZigzag[n] < 64);
        REQUIRE(dec::kAlternate[n] < 64);
        seen_z[dec::kZigzag[n]] = true;
        seen_a[dec::kAlternate[n]] = true;
    }
    for (unsigned i = 0; i < 64; ++i) CHECK((seen_z[i] && seen_a[i]));
    // Figure 7-2 row v=0: scan positions 0 1 5 6 14 15 27 28; v=7 u=0: 35.
    CHECK(dec::kZigzag[5] == 2);
    CHECK(dec::kZigzag[28] == 7);
    CHECK(dec::kZigzag[35] == 56);
    CHECK(dec::kZigzag[63] == 63);
    // Figure 7-3: column u=0 is 0 1 2 3 10 11 12 13; row 0 is 0 4 6 20 22 36 38 52.
    CHECK(dec::kAlternate[1] == 8);
    CHECK(dec::kAlternate[10] == 32);
    CHECK(dec::kAlternate[4] == 1);
    CHECK(dec::kAlternate[52] == 7);
    CHECK(dec::kAlternate[63] == 63);
}

TEST_CASE("IPU decode: quantiser_scale (table 7-6)") {
    CHECK(dec::quantiser_scale(0, false) == 0);
    CHECK(dec::quantiser_scale(1, false) == 2);
    CHECK(dec::quantiser_scale(31, false) == 62);
    CHECK(dec::quantiser_scale(1, true) == 1);
    CHECK(dec::quantiser_scale(8, true) == 8);
    CHECK(dec::quantiser_scale(9, true) == 10);
    CHECK(dec::quantiser_scale(17, true) == 28);
    CHECK(dec::quantiser_scale(25, true) == 64);
    CHECK(dec::quantiser_scale(31, true) == 112);
    CHECK(dec::quantiser_scale(32, true) == 0);
    CHECK(dec::dc_reset_value(0) == 128);
    CHECK(dec::dc_reset_value(3) == 1024);
}

TEST_CASE("IPU decode: dequantise intra/non-intra, saturation, mismatch control, MPEG-1") {
    u8 w16[64];
    for (u8& w : w16) w = 16;
    dec::QuantParams q;
    q.matrix = w16;
    q.quantiser_scale = 4;
    q.intra = true;

    dec::Block b{};
    b[0] = 131;  // intra DC: x intra_dc_mult 8
    b[1] = 3;    // (2*3*16*4)/32 = 12
    b[8] = -3;   // -12
    dec::dequantise(b, q);
    CHECK(b[0] == 1048);
    CHECK(b[1] == 12);
    CHECK(b[8] == -12);
    CHECK(b[63] == 1);  // sum 1048 even -> F[7][7] LSB toggled

    b = {};
    b[0] = 131;
    q.intra_dc_precision = 2;  // intra_dc_mult 2
    b[2] = 1;                  // (2*16*4)/32 = 4 -> sum 262 + 4 even -> toggle
    dec::dequantise(b, q);
    CHECK(b[0] == 262);
    CHECK(b[2] == 4);
    CHECK(b[63] == 1);

    // Non-intra: k = sign(QF), truncation toward zero.
    q.intra = false;
    q.intra_dc_precision = 0;
    b = {};
    b[0] = -3;  // ((-6 - 1) * 16 * 4) / 32 = -14
    b[5] = 1;   // (3 * 16 * 4) / 32 = 6
    b[9] = 2;   // (5 * 16 * 4) / 32 = 10
    b[63] = 1;  // 6; sum -14 + 6 + 10 + 6 = 8 even -> 6 ^ 1 = 7
    dec::dequantise(b, q);
    CHECK(b[0] == -14);
    CHECK(b[5] == 6);
    CHECK(b[9] == 10);
    CHECK(b[63] == 7);
    // An odd sum leaves F[7][7] alone; truncation: (3 * 5 * 1) / 32 = 0 for W 5.
    u8 w5[64];
    for (u8& w : w5) w = 5;
    q.matrix = w5;
    q.quantiser_scale = 1;
    b = {};
    b[1] = 1;   // (3*5*1)/32 = 0
    b[2] = 7;   // (15*5)/32 = 2
    b[3] = -7;  // (-15*5)/32 = -2 (toward zero)
    b[4] = 9;   // (19*5)/32 = 2
    b[6] = 11;  // (23*5)/32 = 3 -> sum 3 odd
    dec::dequantise(b, q);
    CHECK(b[1] == 0);
    CHECK(b[2] == 2);
    CHECK(b[3] == -2);
    CHECK(b[4] == 2);
    CHECK(b[6] == 3);
    CHECK(b[63] == 0);

    // Saturation to [-2048, 2047].
    u8 w255[64];
    for (u8& w : w255) w = 255;
    q.matrix = w255;
    q.quantiser_scale = 112;
    q.intra = true;
    b = {};
    b[0] = 255;  // 2040
    b[1] = 2047;
    b[2] = -2047;
    dec::dequantise(b, q);
    CHECK(b[0] == 2040);
    CHECK(b[1] == 2047);
    CHECK(b[2] == -2048);
    CHECK(b[63] == 0);  // 2040 + 2047 - 2048 = 2039 odd

    // MPEG-1: even values move one step toward zero, no mismatch control.
    q.matrix = w16;
    q.quantiser_scale = 4;
    q.mpeg1 = true;
    b = {};
    b[0] = 16;  // DC 128, untouched
    b[1] = 2;   // 8 -> 7
    b[2] = -2;  // -8 -> -7
    b[3] = 3;   // 12 -> 11
    dec::dequantise(b, q);
    CHECK(b[0] == 128);
    CHECK(b[1] == 7);
    CHECK(b[2] == -7);
    CHECK(b[3] == 11);
    CHECK(b[63] == 0);
}

TEST_CASE("IPU decode: idct hand-computed blocks") {
    dec::Block b{};
    b[0] = 1048;
    dec::idct(b);
    for (s16 v : b) CHECK(v == 131);

    b = {};
    b[0] = -2048;
    dec::idct(b);
    for (s16 v : b) CHECK(v == -256);

    b = {};
    b[0] = 2047;  // 255.875 -> 256 -> saturates at 255
    dec::idct(b);
    for (s16 v : b) CHECK(v == 255);

    // F[0][1] = 100: f(x, y) = 1/4 * C(0) * 100 * cos((2x+1) pi / 16)
    //   = 17.678 * {0.98079, 0.83147, 0.55557, 0.19509, ...}
    b = {};
    b[1] = 100;
    dec::idct(b);
    const s16 row[8] = {17, 15, 10, 3, -3, -10, -15, -17};
    for (unsigned y = 0; y < 8; ++y)
        for (unsigned x = 0; x < 8; ++x) CHECK(b[y * 8 + x] == row[x]);

    // Vertical: F[1][0] = -100 gives the same profile down the columns, negated.
    b = {};
    b[8] = -100;
    dec::idct(b);
    for (unsigned y = 0; y < 8; ++y)
        for (unsigned x = 0; x < 8; ++x) CHECK(b[y * 8 + x] == -row[y]);

    b = {};
    dec::idct(b);
    for (s16 v : b) CHECK(v == 0);
}

namespace {

// IEEE 1180-1990 test harness: its pseudo-random generator, a double-precision
// forward DCT, and the reference IDCT (the real-number IDCT of H.262 annex A,
// rounded and saturated).
struct Ieee1180Rand {
    u32 randx = 1;
    s32 next(s32 L, s32 H) {
        randx = randx * 1103515245u + 12345u;
        const u32 i = randx & 0x7FFFFFFEu;
        double x = static_cast<double>(i) / static_cast<double>(0x7FFFFFFF);
        x *= static_cast<double>(L + H + 1);
        return static_cast<s32>(x) - L;
    }
};

struct Cosines {
    double c[8][8];  // c[k][n] = C(k)/2 * cos((2n+1) k pi / 16)
    Cosines() {
        const double pi = std::acos(-1.0);
        for (int k = 0; k < 8; ++k)
            for (int n = 0; n < 8; ++n)
                c[k][n] = (k == 0 ? std::sqrt(0.125) : 0.5) * std::cos((2 * n + 1) * k * pi / 16.0);
    }
};
const Cosines& cosines() {
    static const Cosines c;
    return c;
}

double round_away(double v) { return v >= 0 ? std::floor(v + 0.5) : -std::floor(-v + 0.5); }

// Forward DCT, rounded, clipped to [-2048, 2047] (IEEE 1180 step 2).
void fdct(const s32 in[64], dec::Block& out) {
    const auto& c = cosines().c;
    double tmp[64];
    for (int y = 0; y < 8; ++y)
        for (int u = 0; u < 8; ++u) {
            double s = 0;
            for (int x = 0; x < 8; ++x) s += c[u][x] * in[y * 8 + x];
            tmp[y * 8 + u] = s;
        }
    for (int v = 0; v < 8; ++v)
        for (int u = 0; u < 8; ++u) {
            double s = 0;
            for (int y = 0; y < 8; ++y) s += c[v][y] * tmp[y * 8 + u];
            const double r = round_away(s);
            out[v * 8 + u] = static_cast<s16>(r < -2048 ? -2048 : (r > 2047 ? 2047 : r));
        }
}

// Reference IDCT: real-number, rounded, saturated to [-256, 255].
void ref_idct(const dec::Block& in, s32 out[64]) {
    const auto& c = cosines().c;
    double tmp[64];
    for (int v = 0; v < 8; ++v)
        for (int x = 0; x < 8; ++x) {
            double s = 0;
            for (int u = 0; u < 8; ++u) s += c[u][x] * in[v * 8 + u];
            tmp[v * 8 + x] = s;
        }
    for (int y = 0; y < 8; ++y)
        for (int x = 0; x < 8; ++x) {
            double s = 0;
            for (int v = 0; v < 8; ++v) s += c[v][y] * tmp[v * 8 + x];
            const double r = round_away(s);
            out[y * 8 + x] = static_cast<s32>(r < -256 ? -256 : (r > 255 ? 255 : r));
        }
}

void ieee1180_run(s32 L, s32 H, int sign) {
    constexpr int kBlocks = 10000;
    Ieee1180Rand rng;
    s64 err_sum[64] = {}, err_sq[64] = {};
    int peak = 0;
    for (int n = 0; n < kBlocks; ++n) {
        s32 px[64];
        for (s32& p : px) p = rng.next(L, H) * sign;
        dec::Block coeffs;
        fdct(px, coeffs);
        s32 ref[64];
        ref_idct(coeffs, ref);
        dec::Block test = coeffs;
        dec::idct(test);
        for (int i = 0; i < 64; ++i) {
            const int e = test[i] - ref[i];
            err_sum[i] += e;
            err_sq[i] += e * e;
            peak = std::max(peak, std::abs(e));
        }
    }
    INFO("L=" << L << " H=" << H << " sign=" << sign);
    CHECK(peak <= 1);
    double omse = 0, ome = 0, worst_pmse = 0, worst_pme = 0;
    for (int i = 0; i < 64; ++i) {
        const double pmse = static_cast<double>(err_sq[i]) / kBlocks;
        const double pme = std::fabs(static_cast<double>(err_sum[i]) / kBlocks);
        worst_pmse = std::max(worst_pmse, pmse);
        worst_pme = std::max(worst_pme, pme);
        omse += static_cast<double>(err_sq[i]);
        ome += static_cast<double>(err_sum[i]);
    }
    omse /= 64.0 * kBlocks;
    ome = std::fabs(ome / (64.0 * kBlocks));
    INFO("pmse " << worst_pmse << " omse " << omse << " pme " << worst_pme << " ome " << ome);
    CHECK(worst_pmse <= 0.06);
    CHECK(omse <= 0.02);
    CHECK(worst_pme <= 0.015);
    CHECK(ome <= 0.0015);
}

}  // namespace

TEST_CASE("IPU decode: idct meets IEEE 1180-1990 (6 runs x 10000 blocks)") {
    for (int sign : {1, -1}) {
        ieee1180_run(256, 255, sign);
        ieee1180_run(5, 5, sign);
        ieee1180_run(300, 300, sign);
    }
}

TEST_CASE("IPU decode: idct H.262 annex A item 4 (DC + F[7][7] parity set) within 1") {
    int peak = 0;
    for (int i = 0; i < 4096; ++i) {
        dec::Block b{};
        b[0] = static_cast<s16>(i - 2048);
        b[63] = static_cast<s16>((b[0] & 1) == 0 ? 1 : 0);
        s32 ref[64];
        ref_idct(b, ref);
        dec::idct(b);
        for (int k = 0; k < 64; ++k) peak = std::max(peak, std::abs(b[k] - ref[k]));
    }
    CHECK(peak <= 1);
}

TEST_CASE("IPU decode: BT.601 colour conversion, alpha thresholds") {
    u8 r, g, b;
    dec::ycbcr_to_rgb(235, 128, 128, r, g, b);  // 255.49 -> 255
    CHECK((r == 255 && g == 255 && b == 255));
    dec::ycbcr_to_rgb(16, 128, 128, r, g, b);
    CHECK((r == 0 && g == 0 && b == 0));
    dec::ycbcr_to_rgb(126, 128, 128, r, g, b);  // 1.164383 * 110 = 128.08
    CHECK((r == 128 && g == 128 && b == 128));
    // BT.601 red (Y 81, Cb 90, Cr 240): R = 75.68 + 178.76 = 254.4, G -0.5, B -1.0.
    dec::ycbcr_to_rgb(81, 90, 240, r, g, b);
    CHECK(r == 254);
    CHECK(g == 0);
    CHECK(b == 0);
    // Y 145, Cb 54, Cr 34 (BT.601 green): R = 150.2 - 150.0 = 0.2 -> 0,
    // G = 150.2 + 29.0 + 76.4 = 255.6 -> 255 (clamped), B = 150.2 - 149.3 = 0.9 -> 1.
    dec::ycbcr_to_rgb(145, 54, 34, r, g, b);
    CHECK(r == 0);
    CHECK(g == 255);
    CHECK(b == 1);

    CHECK(dec::csc_alpha(0, 0, 0, 0, 0) == 0x80);
    CHECK(dec::csc_alpha(0, 0, 0, 0x10, 0x80) == 0);
    CHECK(dec::csc_alpha(0x20, 0x20, 0x20, 0x10, 0x80) == 0x40);
    CHECK(dec::csc_alpha(0x20, 0x90, 0x20, 0x10, 0x80) == 0x80);

    dec::Macroblock8 mb;
    mb.y.fill(81);
    mb.cb.fill(90);
    mb.cr.fill(240);
    mb.y[17] = 235;  // pixel (1,1) white
    u32 out[256];
    dec::csc_rgb32(mb, 0, 0, out);
    CHECK(out[0] == 0x800000FEu);
    // Y 235 with red chroma: R 433 -> 255, G 255 + 14.9 - 91.1 = 178.8 -> 179, B 255 - 76.7 = 178.3 -> 178.
    CHECK(out[17] == 0x80B2B3FFu);
    CHECK(out[255] == 0x800000FEu);
    u16 o16[256];
    dec::csc_rgb16(mb, 0, 0, false, o16);
    CHECK(o16[0] == 0x801Fu);  // 254 >> 3 = 31, A bit set
}

TEST_CASE("IPU decode: RGB16 conversion and dither, VQ nearest entry") {
    CHECK(dec::rgb32_to_rgb16(0x80FFFFFFu, false, 0, 0) == 0xFFFFu);
    CHECK(dec::rgb32_to_rgb16(0x00FFFFFFu, false, 0, 0) == 0x7FFFu);  // alpha 0 -> A bit 0
    CHECK(dec::rgb32_to_rgb16(0x80FFFFFFu, true, 0, 0) == 0xFFFFu);   // 255 - 4 = 251 -> 31
    // Component 6: dither -4 at (0,0) -> 2 >> 3 = 0; +2 at (1,0) -> 8 >> 3 = 1;
    // +3 at (3,0) -> 9 >> 3 = 1; -2 at (1,1) -> 0.
    const u32 px = 0x80060606u;
    CHECK(dec::rgb32_to_rgb16(px, false, 1, 0) == 0x8000u);
    CHECK(dec::rgb32_to_rgb16(px, true, 0, 0) == 0x8000u);
    CHECK(dec::rgb32_to_rgb16(px, true, 1, 0) == 0x8421u);
    CHECK(dec::rgb32_to_rgb16(px, true, 3, 0) == 0x8421u);
    CHECK(dec::rgb32_to_rgb16(px, true, 1, 1) == 0x8000u);
    CHECK(dec::rgb32_to_rgb16(px, true, 5, 4) == 0x8421u);  // wraps to (1,0)
    // Dither saturates at 0 and 255 before truncation.
    CHECK(dec::rgb32_to_rgb16(0x80000000u, true, 0, 0) == 0x8000u);

    u16 clut[16] = {};
    clut[1] = 0x7FFF;           // white
    clut[2] = 31;               // red
    clut[3] = 31 << 5;          // green
    clut[4] = 31 << 10;         // blue
    clut[5] = 16 | (16 << 5) | (16 << 10);  // grey
    CHECK(dec::vq_index(0x800A0AFAu, clut) == 2);  // (250,10,10)
    CHECK(dec::vq_index(0x80F00A0Au, clut) == 4);  // (10,10,240)
    CHECK(dec::vq_index(0x80808080u, clut) == 5);
    CHECK(dec::vq_index(0x80000000u, clut) == 0);  // black; entries 6..15 are black too: lowest wins
    CHECK(dec::vq_index(0x80F0F0F0u, clut) == 1);
}
