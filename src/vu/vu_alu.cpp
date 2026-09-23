#include "vu/vu_alu.h"

#include "common/log.h"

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

/// Applies a per-lane ps2f op to the selected lanes, writes fd and the flags.
template <class Op>
void fmac_apply(VuRegs& r, unsigned fd, unsigned dest, Op op) {
    Vec4 out{};
    u8 flags[4] = {0, 0, 0, 0};
    for (unsigned c = 0; c < 4; ++c) {
        if (!dest_has(dest, c)) continue;
        const Result res = op(c);
        out.c[c] = res.v;
        flags[c] = res.flags;
    }
    write_vf(r, fd, out, dest);
    update_mac_status(r, flags, dest);
}

/// FDIV status update: current I/D (bits 4..5) replaced, sticky IS/DS
/// (bits 10..11) OR'd. Q takes the value.
void fdiv_commit(VuRegs& r, const Result& res) {
    r.q = res.v.bits;
    u32 cur = 0;
    if (res.flags & Flag::I) cur |= stat::I;
    if (res.flags & Flag::D) cur |= stat::D;
    r.status = (r.status & ~(stat::I | stat::D)) | cur | (cur << 6);
}

}  // namespace

// --- register access -----------------------------------------------------------

Vec4 read_vf(const VuRegs& r, unsigned n) {
    if (n == 0) return Vec4{{ps2float{0}, ps2float{0}, ps2float{0}, ps2float{kVf0W}}};
    const u128& v = r.vf[n & 31u];
    return Vec4{{ps2float{v.w[0]}, ps2float{v.w[1]}, ps2float{v.w[2]}, ps2float{v.w[3]}}};
}

Vec4 read_acc(const VuRegs& r) {
    return Vec4{{ps2float{r.acc.w[0]}, ps2float{r.acc.w[1]}, ps2float{r.acc.w[2]}, ps2float{r.acc.w[3]}}};
}

void write_vf(VuRegs& r, unsigned fd, const Vec4& v, unsigned dest) {
    if (fd == 0) return;
    u128& dst = (fd == kAcc) ? r.acc : r.vf[fd & 31u];
    for (unsigned c = 0; c < 4; ++c)
        if (dest_has(dest, c)) dst.w[c] = v.c[c].bits;
}

Vec4 broadcast(const Vec4& v, unsigned bc) {
    const ps2float s = v.c[bc & 3u];
    return Vec4{{s, s, s, s}};
}

Vec4 broadcast(const Vec4& v, Bc bc) { return broadcast(v, static_cast<unsigned>(bc)); }

Vec4 splat(u32 bits) {
    const ps2float s{bits};
    return Vec4{{s, s, s, s}};
}

// --- scalar rules shared with the EE FPU ------------------------------------

/// Z and S describe the final sum; U is carried over from the product (a
/// flushed product is an underflow the MAC flags should report even when
/// the sum is not); a product's Z/S never leak into the sum's flags.
Result fmadd(ps2float acc, ps2float a, ps2float b) {
    const Result m = ps2f::mul(a, b);
    if (m.flags & Flag::O) return m;
    const Result s = ps2f::add(acc, m.v);
    return Result{s.v, static_cast<u8>(s.flags | (m.flags & Flag::U))};
}

Result fmsub(ps2float acc, ps2float a, ps2float b) {
    const Result m = ps2f::mul(a, b);
    if (m.flags & Flag::O) {
        const ps2float neg{m.v.bits ^ ps2f::kSignBit};
        const u8 flags = static_cast<u8>(Flag::O | ((neg.bits & ps2f::kSignBit) ? Flag::S : 0));
        return Result{neg, flags};
    }
    const Result s = ps2f::sub(acc, m.v);
    return Result{s.v, static_cast<u8>(s.flags | (m.flags & Flag::U))};
}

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

void fmac_add(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest) {
    fmac_apply(r, fd, dest, [&](unsigned c) { return ps2f::add(a.c[c], b.c[c]); });
}

void fmac_sub(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest) {
    fmac_apply(r, fd, dest, [&](unsigned c) { return ps2f::sub(a.c[c], b.c[c]); });
}

void fmac_mul(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest) {
    fmac_apply(r, fd, dest, [&](unsigned c) { return ps2f::mul(a.c[c], b.c[c]); });
}

void fmac_madd(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest) {
    const Vec4 acc = read_acc(r);
    fmac_apply(r, fd, dest, [&](unsigned c) { return fmadd(acc.c[c], a.c[c], b.c[c]); });
}

void fmac_msub(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest) {
    const Vec4 acc = read_acc(r);
    fmac_apply(r, fd, dest, [&](unsigned c) { return fmsub(acc.c[c], a.c[c], b.c[c]); });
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
    LOG_ONCE(vu, "VRNEXT uses the documented-but-unverified 23-bit LFSR (taps 4 and 22)");
    const u32 x = r.r & kMantMask;
    const u32 bit = ((x >> 4) ^ (x >> 22)) & 1u;
    r.r = ((x << 1) | bit) & kMantMask;
}

void rget(VuRegs& r, unsigned fd, unsigned dest) {
    write_vf(r, fd, splat(ps2f::kOne | (r.r & kMantMask)), dest);
}

void rinit(VuRegs& r, ps2float x) { r.r = x.bits & kMantMask; }

void rxor(VuRegs& r, ps2float x) { r.r = (r.r ^ x.bits) & kMantMask; }

// --- flags -------------------------------------------------------------------------------------

void update_mac_status(VuRegs& r, const u8 lane_flags[4], unsigned dest) {
    u32 mac = 0;
    u32 cur = 0;
    for (unsigned c = 0; c < 4; ++c) {
        if (!dest_has(dest, c)) continue;
        const u8 f = lane_flags[c];
        if (f & Flag::Z) { mac |= mac::z_bit(c); cur |= stat::Z; }
        if (f & Flag::S) { mac |= mac::s_bit(c); cur |= stat::S; }
        if (f & Flag::U) { mac |= mac::u_bit(c); cur |= stat::U; }
        if (f & Flag::O) { mac |= mac::o_bit(c); cur |= stat::O; }
    }
    r.mac = mac;
    r.status = (r.status & ~(stat::Z | stat::S | stat::U | stat::O)) | cur | (cur << 6);
}

}  // namespace ps2::vu
