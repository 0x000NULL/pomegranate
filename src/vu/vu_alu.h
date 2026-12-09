// Shared VU arithmetic on a VuRegs: the ONE implementation of every V*
// operation, called by the COP2 macro path (ee_cop2.cpp, M1) and the VU
// micro interpreters (M5). Also home of the small scalar helpers the EE
// FPU (ee_cop1.cpp) shares with the VU FMAC, so COP1 and COP2 never carry
// two copies of a rule (the original spec 4.3 "Implement macro ops by
// calling the shared VU ALU code, not a second copy").
//
// All arithmetic goes through common/ps2float.h; there is no host FP type
// anywhere in this library (determinism rule, a unit test greps for them).
//
// Conventions:
//   - Vec4::c[0..3] = x, y, z, w; lane c of a dest mask is bit (3 - c)
//     (vu::Dest: x = 8, y = 4, z = 2, w = 1).
//   - `fd == vu::kAcc` writes the accumulator; fd == 0 is ignored (vf0 is
//     the constant (0, 0, 0, 1.0)); the dest mask only touches the selected
//     lanes of the destination.
//   - Every FMAC op (add/sub/mul/madd/msub, the A forms via kAcc, opmula,
//     opmsub) updates the MAC and status flags for the lanes it writes
//     (update_mac_status). MAX/MINI/ABS/MOVE/MR32/FTOI/ITOF/RGET/MFIR do
//     not touch the flags.
//   - FDIV ops (div/sqrt/rsqrt) write Q and the status I/D bits (current
//     replaced, sticky OR'd); they never touch the MAC flags.
//
// Hardware rules pinned by ps2autotests (cpu/ee_fpu/*.expected) that the
// plain ps2float contract does not cover, all implemented here so COP1 and
// COP2 agree:
//   - MADD/MSUB: the product is truncated first (two truncations, never a
//     fused multiply-add), and when the *product* overflows the result is
//     +-MAX with the product's sign regardless of the accumulator
//     (muldiv.expected: madd(-MAX, MAX, MAX) = +MAX, msub(MAX, MAX, MAX) =
//     -MAX). Modelled as "an overflowing product dominates the sum".
//     TODO(verify): the wider-internal-range model (product kept beyond
//     2^128 and only the sum clamped) gives the same rows; they differ only
//     for acc ~ -MAX with a product in [2^128, 2^129), which nothing pins.
//   - MAX/MIN order raw sign-magnitude bit patterns with -0 below +0 and
//     return the winning operand's bits unsanitized (arithmetic.expected:
//     min(+0, -0) = -0, max(-0, +0) = +0, min(0x00000001, 1.0) =
//     0x00000001, max(0x7F800001, 1.0) = 0x7F800001).
//   - C.EQ/C.LT/C.LE (and VU CLIP) compare sign-magnitude values with
//     denormals flushed to zero (+0 == -0 == 0x00000001) but with an
//     exponent-0xFF pattern ordered by its raw mantissa (compare.expected:
//     0x7F800000 < 0x7F800001, 0x7F800000 != 0x7F800001), so ps2f::lt/eq,
//     which clamp exponent 0xFF to MAX, are not used for compares.
//   - SQRT computes on |x|: sqrt(-0) = +0 with no flag, sqrt(-x) = sqrt(x)
//     with I (sqrt.expected). RSQRT(a, b) = a / sqrt(|b|): b == +-0 gives
//     +-MAX with the sign of a alone (rsqrt(+0, -0) = +MAX), b < 0 sets I.
#pragma once
#include "common/ps2float.h"
#include "common/ps2float_simd.h"
#include "common/types.h"
#include "vu/vu_regs.h"

namespace ps2::vu {

struct Vec4 {
    ps2float c[4];
};

/// Lane c (0 = x .. 3 = w) of a dest mask.
constexpr bool dest_has(unsigned dest, unsigned c) { return ((dest >> (3u - c)) & 1u) != 0; }

// --- register access ----------------------------------------------------------

// (Inline: these run around every FMAC op of the COP2 macro path and the VU
// interpreters, M7.)

/// vf[n]; vf0 reads the constant (0, 0, 0, 1.0) whatever the array holds.
inline Vec4 read_vf(const VuRegs& r, unsigned n) {
    if (n == 0) return Vec4{{ps2float{0}, ps2float{0}, ps2float{0}, ps2float{kVf0W}}};
    const u128& v = r.vf[n & 31u];
    return Vec4{{ps2float{v.w[0]}, ps2float{v.w[1]}, ps2float{v.w[2]}, ps2float{v.w[3]}}};
}
inline Vec4 read_acc(const VuRegs& r) {
    return Vec4{{ps2float{r.acc.w[0]}, ps2float{r.acc.w[1]}, ps2float{r.acc.w[2]}, ps2float{r.acc.w[3]}}};
}
/// Writes the lanes selected by `dest` of vf[fd] (fd == kAcc: the
/// accumulator). fd == 0 is ignored.
inline void write_vf(VuRegs& r, unsigned fd, const Vec4& v, unsigned dest) {
    if (fd == 0) return;
    u128& dst = (fd == kAcc) ? r.acc : r.vf[fd & 31u];
    for (unsigned c = 0; c < 4; ++c)
        if (dest_has(dest, c)) dst.w[c] = v.c[c].bits;
}
/// All four lanes = v.c[bc] (the "bc" instruction forms).
inline Vec4 broadcast(const Vec4& v, unsigned bc) {
    const ps2float s = v.c[bc & 3u];
    return Vec4{{s, s, s, s}};
}
inline Vec4 broadcast(const Vec4& v, Bc bc) { return broadcast(v, static_cast<unsigned>(bc)); }
/// All four lanes = the same bit pattern (the Q / I forms).
inline Vec4 splat(u32 bits) {
    const ps2float s{bits};
    return Vec4{{s, s, s, s}};
}

// --- scalar rules shared with the EE FPU ------------------------------------

/// acc + a * b with the product truncated first; an overflowing product
/// dominates (see the header comment). Z and S describe the final sum; U
/// is carried over from the product (a flushed product is an underflow
/// the MAC flags should report even when the sum is not); a product's Z/S
/// never leak into the sum's flags.
inline ps2f::Result fmadd(ps2float acc, ps2float a, ps2float b) {
    const ps2f::Result m = ps2f::mul(a, b);
    if (m.flags & ps2f::O) return m;
    const ps2f::Result s = ps2f::add(acc, m.v);
    return ps2f::Result{s.v, static_cast<u8>(s.flags | (m.flags & ps2f::U))};
}
/// acc - a * b, same rules (an overflowing product gives -product).
inline ps2f::Result fmsub(ps2float acc, ps2float a, ps2float b) {
    const ps2f::Result m = ps2f::mul(a, b);
    if (m.flags & ps2f::O) {
        const u32 neg = m.v.bits ^ ps2f::kSignBit;
        return ps2f::Result{ps2float{neg}, static_cast<u8>(ps2f::O | ((neg & ps2f::kSignBit) ? ps2f::S : 0))};
    }
    const ps2f::Result s = ps2f::sub(acc, m.v);
    return ps2f::Result{s.v, static_cast<u8>(s.flags | (m.flags & ps2f::U))};
}
/// MAX/MIN on raw bits: sign-magnitude order, -0 < +0, result unsanitized.
u32 fmax_bits(u32 a, u32 b);
u32 fmin_bits(u32 a, u32 b);
/// Compares with denormals flushed to zero and no exponent-0xFF clamp.
bool feq_bits(u32 a, u32 b);
bool flt_bits(u32 a, u32 b);
bool fle_bits(u32 a, u32 b);
/// sqrt(|x|); I flag iff x is negative and nonzero (after denormal flush).
ps2f::Result fsqrt(ps2float x);
/// a / sqrt(|b|); D iff b == +-0 (result +-MAX with a's sign), I iff b < 0.
ps2f::Result frsqrt(ps2float a, ps2float b);

// --- FMAC ------------------------------------------------------------------------

/// M9: writes a four-lane FMAC result (common/ps2float_simd.h R4) to fd
/// (0: none, kAcc, vfN) in the dest lanes and sets MAC and status from the
/// dest lanes' flags, exactly as the pre-M9 per-lane loop did.
/// Bit c of rev4[m] = bit 3 - c of m: lane order (x = lane 0) <-> dest /
/// MAC order (x = the high bit of each nibble).
inline constexpr u8 kRev4[16] = {0x0, 0x8, 0x4, 0xC, 0x2, 0xA, 0x6, 0xE, 0x1, 0x9, 0x5, 0xD, 0x3, 0xB, 0x7, 0xF};

inline void fmac_store4(VuRegs& r, unsigned fd, unsigned dest, const ps2f::simd::R4& res) {
    const u32 lanes = kRev4[dest & 15u];  // bit c = lane c written
    auto flag_lanes = [&](u32 flag) {
        const __m128i m = _mm_cmpeq_epi32(_mm_and_si128(res.f, _mm_set1_epi32(static_cast<int>(flag))),
                                          _mm_set1_epi32(static_cast<int>(flag)));
        return static_cast<u32>(_mm_movemask_ps(_mm_castsi128_ps(m))) & lanes;
    };
    const u32 mz = flag_lanes(ps2f::Flag::Z), ms = flag_lanes(ps2f::Flag::S), mu = flag_lanes(ps2f::Flag::U), mo = flag_lanes(ps2f::Flag::O);
    const u32 mac = u32{kRev4[mz]} | (u32{kRev4[ms]} << 4) | (u32{kRev4[mu]} << 8) | (u32{kRev4[mo]} << 12);
    const u32 cur = (mz ? u32{stat::Z} : 0u) | (ms ? u32{stat::S} : 0u) | (mu ? u32{stat::U} : 0u) |
                    (mo ? u32{stat::O} : 0u);
    if (fd != 0) {
        u128& dst = (fd == kAcc) ? r.acc : r.vf[fd & 31u];
        const __m128i bit = _mm_set_epi32(8, 4, 2, 1);
        const __m128i keep = _mm_cmpeq_epi32(_mm_and_si128(_mm_set1_epi32(static_cast<int>(lanes)), bit), bit);
        const __m128i old = _mm_loadu_si128(reinterpret_cast<const __m128i*>(dst.w));
        const __m128i v = _mm_or_si128(_mm_and_si128(keep, res.v), _mm_andnot_si128(keep, old));
        _mm_storeu_si128(reinterpret_cast<__m128i*>(dst.w), v);
    }
    r.mac = mac;
    r.status = (r.status & ~(stat::Z | stat::S | stat::U | stat::O)) | cur | (cur << 6);
}

void fmac_add(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest);
void fmac_sub(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest);
void fmac_mul(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest);
/// fd = acc + a * b (reads r.acc; fd == kAcc is the MADDA form).
void fmac_madd(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest);
/// fd = acc - a * b.
void fmac_msub(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest);
/// No flags.
void fmac_max(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest);
void fmac_mini(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest);
/// fd = |a| (bit op, no flags).
void fmac_abs(VuRegs& r, unsigned fd, const Vec4& a, unsigned dest);
/// acc.xyz = a.yzx * b.zxy (outer product step 1; w untouched).
void fmac_opmula(VuRegs& r, const Vec4& a, const Vec4& b);
/// fd.xyz = acc.xyz - a.yzx * b.zxy (outer product step 2).
void fmac_opmsub(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b);

// --- conversions / moves (no flags) ----------------------------------------------

/// fd = ftoi(a, shift) per lane, shift in {0, 4, 12, 15}; saturating.
void conv_ftoi(VuRegs& r, unsigned fd, const Vec4& a, unsigned dest, unsigned shift);
/// fd = itof(a as s32, shift) per lane.
void conv_itof(VuRegs& r, unsigned fd, const Vec4& a, unsigned dest, unsigned shift);
void move(VuRegs& r, unsigned fd, const Vec4& a, unsigned dest);
/// fd = (a.y, a.z, a.w, a.x).
void mr32(VuRegs& r, unsigned fd, const Vec4& a, unsigned dest);

// --- FDIV (Q + status I/D) ----------------------------------------------------------

void fdiv_div(VuRegs& r, ps2float a, ps2float b);
void fdiv_sqrt(VuRegs& r, ps2float b);
void fdiv_rsqrt(VuRegs& r, ps2float a, ps2float b);

/// M12 S5: an FDIV op's result without a register file: Q and its current
/// status I / D bits (the sticky copies are cur << 6).
struct FdivValue {
    u32 q = 0;
    u32 cur = 0;
};
FdivValue fdiv_div_value(ps2float a, ps2float b);
FdivValue fdiv_sqrt_value(ps2float b);
FdivValue fdiv_rsqrt_value(ps2float a, ps2float b);

// --- CLIP -------------------------------------------------------------------------

/// clip = ((clip << 6) | flags) & 0xFFFFFF with flags: +x bit 0 (fs.x >
/// |w|), -x bit 1 (fs.x < -|w|), +y 2, -y 3, +z 4, -z 5; w = |ftw|.
void clip(VuRegs& r, const Vec4& fs, ps2float ftw);

// --- R register ---------------------------------------------------------------------

/// Advances the 23-bit R LFSR (VRNEXT before its RGET).
void rnext(VuRegs& r);
/// fd.dest = 0x3F800000 | R (a value in [1.0, 2.0)).
void rget(VuRegs& r, unsigned fd, unsigned dest);
/// R = mantissa bits of x.
void rinit(VuRegs& r, ps2float x);
/// R ^= mantissa bits of x.
void rxor(VuRegs& r, ps2float x);
/// M12 S5: rnext's new R from the old one, and the lane value rget writes.
u32 rnext_value(u32 r);
u32 rget_value(u32 r);
u32 rinit_value(ps2float x);
u32 rxor_value(u32 r, ps2float x);

// --- flags -----------------------------------------------------------------------------

/// Per-lane ps2f flag bytes -> MAC (unwritten lanes cleared; Z/S/U/O of
/// lane c at vu::mac::*_bit(c)) and status (bits 0..3 replaced by the OR
/// over the written lanes, bits 6..9 sticky-OR'd).
void update_mac_status(VuRegs& r, const u8 lane_flags[4], unsigned dest);

}  // namespace ps2::vu
