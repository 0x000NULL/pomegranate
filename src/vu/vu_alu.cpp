#include "vu/vu_alu.h"

#include "common/log.h"
#include "common/ps2float_avx512.h"
#include "common/ps2float_simd.h"

namespace ps2::vu {

namespace {

using ps2f::Flag;
using ps2f::Result;

constexpr u32 kMantMask = 0x7FFFFFu;
constexpr u32 kMagMask = 0x7FFFFFFFu;

/// MAX/MIN ordering key: sign-magnitude on the raw bits, -0 strictly
/// below +0 (arithmetic.expected), no sanitizing.
constexpr s64 minmax_key(u32 x) {
    const s64 mag = static_cast<s64>(x & kMagMask);
    return (x & ps2f::kSignBit) ? (-mag - 1) : mag;
}

/// Compare key: denormals (exponent field 0) flush to a zero that is
/// equal for both signs; exponent 0xFF patterns keep their raw mantissa
/// (compare.expected orders 0x7F800000 < 0x7F800001).
constexpr s64 cmp_key(u32 x) {
    const u32 exp = (x >> 23) & 0xFFu;
    const s64 mag = (exp == 0u) ? 0 : static_cast<s64>(x & kMagMask);
    return (x & ps2f::kSignBit) ? -mag : mag;
}

constexpr bool is_zero_after_flush(u32 x) { return ((x >> 23) & 0xFFu) == 0u; }

Vec4 rot_yzx(const Vec4& v) { return Vec4{{v.c[1], v.c[2], v.c[0], v.c[3]}}; }
Vec4 rot_zxy(const Vec4& v) { return Vec4{{v.c[2], v.c[0], v.c[1], v.c[3]}}; }

/// ps2f Z/S/U/O (bits 0..3) of one lane -> its MAC bits for lane x (Z at
/// 3, S at 7, U at 11, O at 15); shift right by c for lane c.
constexpr u32 mac_bits_x(u32 f) {
    return ((f & 1u) << 3) | ((f & 2u) << 6) | ((f & 4u) << 9) | ((f & 8u) << 12);
}
static_assert(mac_bits_x(Flag::Z) == mac::z_bit(0) && mac_bits_x(Flag::S) == mac::s_bit(0) &&
              mac_bits_x(Flag::U) == mac::u_bit(0) && mac_bits_x(Flag::O) == mac::o_bit(0));
// The ps2f Z/S/U/O bits are the status register's current bits 0..3.
static_assert(u32{Flag::Z} == stat::Z && u32{Flag::S} == stat::S && u32{Flag::U} == stat::U &&
              u32{Flag::O} == stat::O);

/// FDIV status update: current I/D (bits 4..5) replaced, sticky IS/DS
/// (bits 10..11) OR'd. Q takes the value.
FdivValue fdiv_value(const Result& res) {
    u32 cur = 0;
    if (res.flags & Flag::I) cur |= stat::I;
    if (res.flags & Flag::D) cur |= stat::D;
    return {res.v.bits, cur};
}
void fdiv_commit(VuRegs& r, const Result& res) {
    const FdivValue v = fdiv_value(res);
    r.q = v.q;
    r.status = (r.status & ~(stat::I | stat::D)) | v.cur | (v.cur << 6);
}

}  // namespace

// --- scalar rules shared with the EE FPU ------------------------------------
// (read_vf / write_vf / broadcast / splat and fmadd / fmsub are inline in
// the header.)

u32 fmax_bits(u32 a, u32 b) { return minmax_key(a) >= minmax_key(b) ? a : b; }
u32 fmin_bits(u32 a, u32 b) { return minmax_key(a) <= minmax_key(b) ? a : b; }

bool feq_bits(u32 a, u32 b) { return cmp_key(a) == cmp_key(b); }
bool flt_bits(u32 a, u32 b) { return cmp_key(a) < cmp_key(b); }
bool fle_bits(u32 a, u32 b) { return cmp_key(a) <= cmp_key(b); }

Result fsqrt(ps2float x) {
    const bool invalid = (x.bits & ps2f::kSignBit) != 0 && !is_zero_after_flush(x.bits);
    Result r = ps2f::sqrt(ps2float{x.bits & kMagMask});
    if (invalid) r.flags = static_cast<u8>(r.flags | Flag::I);
    return r;
}

Result frsqrt(ps2float a, ps2float b) {
    const bool invalid = (b.bits & ps2f::kSignBit) != 0 && !is_zero_after_flush(b.bits);
    Result r = ps2f::rsqrt(a, ps2float{b.bits & kMagMask});
    if (invalid) r.flags = static_cast<u8>(r.flags | Flag::I);
    return r;
}

// --- FMAC ----------------------------------------------------------------------

// M9 (DECISIONS #86): ADD/SUB/MUL/MADD/MSUB compute all four lanes at once,
// on the host float unit where ps2f::avx512 is enabled (exact truncating
// AVX-512 with integer fix-ups), else with the exact SSE2 integer kernels
// (common/ps2float_simd.h); both equal the scalar ps2f ops lane for lane.
// fmac_store4 keeps the dest lanes and gathers the flags as the pre-M9 per-lane
// fmac_apply did (frozen in tests/unit/ps2float_simd_test.cpp).

inline __m128i load4(const Vec4& v) { return _mm_loadu_si128(reinterpret_cast<const __m128i*>(v.c)); }
inline __m128i load_acc(const VuRegs& r) { return _mm_loadu_si128(reinterpret_cast<const __m128i*>(r.acc.w)); }

void fmac_add(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest) {
    const __m128i x = load4(a), y = load4(b);
    fmac_store4(r, fd, dest, ps2f::avx512::enabled() ? ps2f::avx512::add4(x, y) : ps2f::simd::add4(x, y));
}

void fmac_sub(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest) {
    const __m128i x = load4(a), y = load4(b);
    fmac_store4(r, fd, dest, ps2f::avx512::enabled() ? ps2f::avx512::sub4(x, y) : ps2f::simd::sub4(x, y));
}

void fmac_mul(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest) {
    const __m128i x = load4(a), y = load4(b);
    fmac_store4(r, fd, dest, ps2f::avx512::enabled() ? ps2f::avx512::mul4(x, y) : ps2f::simd::mul4(x, y));
}

void fmac_madd(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest) {
    const __m128i c = load_acc(r), x = load4(a), y = load4(b);
    fmac_store4(r, fd, dest,
                ps2f::avx512::enabled() ? ps2f::avx512::madd4(c, x, y) : ps2f::simd::madd4(c, x, y));
}

void fmac_msub(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest) {
    const __m128i c = load_acc(r), x = load4(a), y = load4(b);
    fmac_store4(r, fd, dest,
                ps2f::avx512::enabled() ? ps2f::avx512::msub4(c, x, y) : ps2f::simd::msub4(c, x, y));
}

void fmac_max(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest) {
    Vec4 out{};
    for (unsigned c = 0; c < 4; ++c) out.c[c] = ps2float{fmax_bits(a.c[c].bits, b.c[c].bits)};
    write_vf(r, fd, out, dest);
}

void fmac_mini(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest) {
    Vec4 out{};
    for (unsigned c = 0; c < 4; ++c) out.c[c] = ps2float{fmin_bits(a.c[c].bits, b.c[c].bits)};
    write_vf(r, fd, out, dest);
}

void fmac_abs(VuRegs& r, unsigned fd, const Vec4& a, unsigned dest) {
    Vec4 out{};
    for (unsigned c = 0; c < 4; ++c) out.c[c] = ps2float{a.c[c].bits & kMagMask};
    write_vf(r, fd, out, dest);
}

void fmac_opmula(VuRegs& r, const Vec4& a, const Vec4& b) {
    fmac_mul(r, kAcc, rot_yzx(a), rot_zxy(b), DXYZ);
}

void fmac_opmsub(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b) {
    fmac_msub(r, fd, rot_yzx(a), rot_zxy(b), DXYZ);
}

// --- conversions / moves -------------------------------------------------------------

void conv_ftoi(VuRegs& r, unsigned fd, const Vec4& a, unsigned dest, unsigned shift) {
    Vec4 out{};
    for (unsigned c = 0; c < 4; ++c) out.c[c] = ps2float{static_cast<u32>(ps2f::ftoi(a.c[c], shift))};
    write_vf(r, fd, out, dest);
}

void conv_itof(VuRegs& r, unsigned fd, const Vec4& a, unsigned dest, unsigned shift) {
    Vec4 out{};
    for (unsigned c = 0; c < 4; ++c) out.c[c] = ps2f::itof(static_cast<s32>(a.c[c].bits), shift);
    write_vf(r, fd, out, dest);
}

void move(VuRegs& r, unsigned fd, const Vec4& a, unsigned dest) { write_vf(r, fd, a, dest); }

void mr32(VuRegs& r, unsigned fd, const Vec4& a, unsigned dest) {
    write_vf(r, fd, Vec4{{a.c[1], a.c[2], a.c[3], a.c[0]}}, dest);
}

// --- FDIV ---------------------------------------------------------------------------------

void fdiv_div(VuRegs& r, ps2float a, ps2float b) { fdiv_commit(r, ps2f::div(a, b)); }
void fdiv_sqrt(VuRegs& r, ps2float b) { fdiv_commit(r, fsqrt(b)); }
void fdiv_rsqrt(VuRegs& r, ps2float a, ps2float b) { fdiv_commit(r, frsqrt(a, b)); }
FdivValue fdiv_div_value(ps2float a, ps2float b) { return fdiv_value(ps2f::div(a, b)); }
FdivValue fdiv_sqrt_value(ps2float b) { return fdiv_value(fsqrt(b)); }
FdivValue fdiv_rsqrt_value(ps2float a, ps2float b) { return fdiv_value(frsqrt(a, b)); }

// --- CLIP ----------------------------------------------------------------------------------

void clip(VuRegs& r, const Vec4& fs, ps2float ftw) {
    const u32 wpos = ftw.bits & kMagMask;
    const u32 wneg = wpos | ps2f::kSignBit;
    u32 f = 0;
    for (unsigned c = 0; c < 3; ++c) {
        const u32 v = fs.c[c].bits;
        if (flt_bits(wpos, v)) f |= 1u << (2u * c);        // +axis: v > |w|
        if (flt_bits(v, wneg)) f |= 1u << (2u * c + 1u);   // -axis: v < -|w|
    }
    r.clip = ((r.clip << 6) | f) & 0xFFFFFFu;
}

// --- R register ------------------------------------------------------------------------------

void rnext(VuRegs& r) {
    // 23-bit LFSR: the new low bit is bit 4 xor bit 22 of the old value,
    // everything shifts up one. ps2tek documents VRNEXT but not the
    // polynomial; this is the widely documented update.
    // TODO(verify): pin against a hardware-recorded VRNEXT sequence at M5.
    r.r = rnext_value(r.r);
}

u32 rnext_value(u32 r) {
    LOG_ONCE(vu, "VRNEXT uses the documented-but-unverified 23-bit LFSR (taps 4 and 22)");
    const u32 x = r & kMantMask;
    const u32 bit = ((x >> 4) ^ (x >> 22)) & 1u;
    return ((x << 1) | bit) & kMantMask;
}

u32 rget_value(u32 r) { return ps2f::kOne | (r & kMantMask); }

void rget(VuRegs& r, unsigned fd, unsigned dest) { write_vf(r, fd, splat(rget_value(r.r)), dest); }

void rinit(VuRegs& r, ps2float x) { r.r = rinit_value(x); }

void rxor(VuRegs& r, ps2float x) { r.r = rxor_value(r.r, x); }

u32 rinit_value(ps2float x) { return x.bits & kMantMask; }

u32 rxor_value(u32 r, ps2float x) { return (r ^ x.bits) & kMantMask; }

// --- flags -------------------------------------------------------------------------------------

void update_mac_status(VuRegs& r, const u8 lane_flags[4], unsigned dest) {
    u32 mac = 0;
    u32 cur = 0;
    for (unsigned c = 0; c < 4; ++c) {
        if (!dest_has(dest, c)) continue;
        const u32 f = lane_flags[c] & 0xFu;  // Z/S/U/O
        cur |= f;
        mac |= mac_bits_x(f) >> c;
    }
    r.mac = mac;
    r.status = (r.status & ~(stat::Z | stat::S | stat::U | stat::O)) | cur | (cur << 6);
}

}  // namespace ps2::vu
