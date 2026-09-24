// Differential test of the M7 soft-float fast paths (lane F): the M6
// implementations of ps2float add/sub/mul/div/madd/msub and of the VU FMAC
// helpers (fmadd/fmsub, the per-lane apply + update_mac_status), kept
// verbatim below as the reference, against the current ps2f:: / vu::
// functions. Every result bit pattern and every flag (ps2f flags, MAC,
// status, the written register lanes) must match exactly.
//
// Operands come from edge-case classes (zeros, denormal encodings,
// exponent 1 / 0xFF, all-ones / single-bit mantissas, exponent gaps around
// the fast path's 39 limit and the 64-guard-bit limit, near cancellation,
// products at the overflow / underflow boundaries, sums that cancel a
// product) mixed with uniformly random bits. The default count keeps the
// ASan run short; PS2EMU_FLOAT_DIFF_ITERS=<n> runs n iterations per class
// (the M7 lane-F proof ran it at several hundred million, release build).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "common/ps2float.h"
#include "vu/vu_alu.h"

using namespace ps2;

namespace refr {

// ======== reference: src/common/ps2float.cpp as of 7a68768 (M6 / pre lane F) ========
namespace detail {

using ps2f::Flag;
using ps2f::kMaxNeg;
using ps2f::kMaxPos;
using ps2f::kSignBit;
using ps2f::Result;
using ps2f::sanitize;
using u128i = unsigned __int128;

struct Unpacked {
    bool neg;
    u32 exp;
    u32 mant;
};

constexpr Unpacked unpack(ps2float x) {
    Unpacked u{};
    u.neg = (x.bits & kSignBit) != 0;
    u.exp = (x.bits >> 23) & 0xFFu;
    u.mant = (u.exp == 0u) ? 0u : ((x.bits & 0x7FFFFFu) | 0x800000u);
    return u;
}

constexpr bool is_zero(const Unpacked& u) { return u.exp == 0u; }

constexpr ps2float signed_zero(bool neg) { return ps2float{neg ? kSignBit : 0u}; }

constexpr Result zero_result(bool neg, u8 extra) {
    return Result{signed_zero(neg), static_cast<u8>(Flag::Z | (neg ? Flag::S : 0) | extra)};
}

constexpr Result max_result(bool neg) {
    return Result{ps2float{neg ? kMaxNeg : kMaxPos}, static_cast<u8>(Flag::O | (neg ? Flag::S : 0))};
}

constexpr int top_bit(u128i v) {
    const u64 hi = static_cast<u64>(v >> 64);
    const u64 lo = static_cast<u64>(v);
    if (hi) return 127 - __builtin_clzll(hi);
    return 63 - __builtin_clzll(lo);
}

constexpr Result normalize(bool neg, u128i mag, s64 scale) {
    if (mag == 0) return zero_result(neg, 0);
    const int p = top_bit(mag);
    const s64 unbiased = static_cast<s64>(p) + scale - 23;
    const s64 biased = unbiased + 127;
    if (biased >= 256) return max_result(neg);
    if (biased <= 0) return Result{signed_zero(neg), static_cast<u8>(Flag::U | Flag::Z | (neg ? Flag::S : 0))};
    u32 m24;
    if (p >= 23)
        m24 = static_cast<u32>(mag >> (p - 23));
    else
        m24 = static_cast<u32>(mag << (23 - p));
    const u32 bits = (neg ? kSignBit : 0u) | (static_cast<u32>(biased) << 23) | (m24 & 0x7FFFFFu);
    return Result{ps2float{bits}, static_cast<u8>(neg ? Flag::S : 0)};
}

constexpr Result add_core(Unpacked a, Unpacked b, bool negate_b) {
    b.neg ^= negate_b;
    if (is_zero(a) && is_zero(b)) return zero_result(a.neg && b.neg, 0);
    if (is_zero(a)) return normalize(b.neg, b.mant, static_cast<s64>(b.exp) - 127);
    if (is_zero(b)) return normalize(a.neg, a.mant, static_cast<s64>(a.exp) - 127);
    if (a.exp < b.exp) {
        const Unpacked t = a;
        a = b;
        b = t;
    }
    const u32 diff = a.exp - b.exp;
    const u128i A = u128i{a.mant} << 64;
    const u128i B = (diff < 64) ? (u128i{b.mant} << (64 - diff)) : u128i{0};
    bool neg;
    u128i R;
    if (a.neg == b.neg) {
        R = A + B;
        neg = a.neg;
    } else if (A >= B) {
        R = A - B;
        neg = a.neg;
    } else {
        R = B - A;
        neg = b.neg;
    }
    if (R == 0) return zero_result(false, 0);
    return normalize(neg, R, static_cast<s64>(a.exp) - 127 - 64);
}

}  // namespace detail

using ps2f::Flag;
using ps2f::Result;
using ps2f::sanitize;

Result add(ps2float a, ps2float b) {
    return detail::add_core(detail::unpack(sanitize(a)), detail::unpack(sanitize(b)), false);
}

Result sub(ps2float a, ps2float b) {
    return detail::add_core(detail::unpack(sanitize(a)), detail::unpack(sanitize(b)), true);
}

Result mul(ps2float a, ps2float b) {
    const auto ua = detail::unpack(sanitize(a));
    const auto ub = detail::unpack(sanitize(b));
    const bool neg = ua.neg != ub.neg;
    if (detail::is_zero(ua) || detail::is_zero(ub)) return detail::zero_result(neg, 0);
    const detail::u128i R = detail::u128i{ua.mant} * ub.mant;
    return detail::normalize(neg, R, static_cast<s64>(ua.exp) + ub.exp - 254 - 23);
}

Result div(ps2float a, ps2float b) {
    const auto ua = detail::unpack(sanitize(a));
    const auto ub = detail::unpack(sanitize(b));
    const bool neg = ua.neg != ub.neg;
    if (detail::is_zero(ub)) {
        const u8 f = static_cast<u8>((detail::is_zero(ua) ? Flag::I : Flag::D) | (neg ? Flag::S : 0));
        return Result{ps2float{neg ? ps2f::kMaxNeg : ps2f::kMaxPos}, f};
    }
    if (detail::is_zero(ua)) return detail::zero_result(neg, 0);
    const detail::u128i R = (detail::u128i{ua.mant} << 64) / ub.mant;
    return detail::normalize(neg, R, static_cast<s64>(ua.exp) - ub.exp - 64 + 23);
}

Result madd(ps2float acc, ps2float a, ps2float b) {
    const Result m = mul(a, b);
    const Result s = add(acc, m.v);
    return Result{s.v, static_cast<u8>(m.flags | s.flags)};
}

Result msub(ps2float acc, ps2float a, ps2float b) {
    const Result m = mul(a, b);
    const Result s = sub(acc, m.v);
    return Result{s.v, static_cast<u8>(m.flags | s.flags)};
}

// ======== reference: src/vu/vu_alu.cpp FMAC core as of 7a68768 ========
namespace vref {

using namespace ::ps2::vu;

Result fmadd(ps2float acc, ps2float a, ps2float b) {
    const Result m = refr::mul(a, b);
    if (m.flags & Flag::O) return m;
    const Result s = refr::add(acc, m.v);
    return Result{s.v, static_cast<u8>(s.flags | (m.flags & Flag::U))};
}

Result fmsub(ps2float acc, ps2float a, ps2float b) {
    const Result m = refr::mul(a, b);
    if (m.flags & Flag::O) {
        const ps2float neg{m.v.bits ^ ps2f::kSignBit};
        const u8 flags = static_cast<u8>(Flag::O | ((neg.bits & ps2f::kSignBit) ? Flag::S : 0));
        return Result{neg, flags};
    }
    const Result s = refr::sub(acc, m.v);
    return Result{s.v, static_cast<u8>(s.flags | (m.flags & Flag::U))};
}

void write_vf(VuRegs& r, unsigned fd, const Vec4& v, unsigned dest) {
    if (fd == 0) return;
    u128& dst = (fd == kAcc) ? r.acc : r.vf[fd & 31u];
    for (unsigned c = 0; c < 4; ++c)
        if (dest_has(dest, c)) dst.w[c] = v.c[c].bits;
}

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
    vref::write_vf(r, fd, out, dest);
    vref::update_mac_status(r, flags, dest);
}

Vec4 read_acc(const VuRegs& r) {
    return Vec4{{ps2float{r.acc.w[0]}, ps2float{r.acc.w[1]}, ps2float{r.acc.w[2]}, ps2float{r.acc.w[3]}}};
}
Vec4 rot_yzx(const Vec4& v) { return Vec4{{v.c[1], v.c[2], v.c[0], v.c[3]}}; }
Vec4 rot_zxy(const Vec4& v) { return Vec4{{v.c[2], v.c[0], v.c[1], v.c[3]}}; }

void fmac_add(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest) {
    vref::fmac_apply(r, fd, dest, [&](unsigned c) { return refr::add(a.c[c], b.c[c]); });
}
void fmac_sub(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest) {
    vref::fmac_apply(r, fd, dest, [&](unsigned c) { return refr::sub(a.c[c], b.c[c]); });
}
void fmac_mul(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest) {
    vref::fmac_apply(r, fd, dest, [&](unsigned c) { return refr::mul(a.c[c], b.c[c]); });
}
void fmac_madd(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest) {
    const Vec4 acc = vref::read_acc(r);
    vref::fmac_apply(r, fd, dest, [&](unsigned c) { return vref::fmadd(acc.c[c], a.c[c], b.c[c]); });
}
void fmac_msub(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b, unsigned dest) {
    const Vec4 acc = vref::read_acc(r);
    vref::fmac_apply(r, fd, dest, [&](unsigned c) { return vref::fmsub(acc.c[c], a.c[c], b.c[c]); });
}
void fmac_opmula(VuRegs& r, const Vec4& a, const Vec4& b) { vref::fmac_mul(r, kAcc, rot_yzx(a), rot_zxy(b), DXYZ); }
void fmac_opmsub(VuRegs& r, unsigned fd, const Vec4& a, const Vec4& b) {
    vref::fmac_msub(r, fd, rot_yzx(a), rot_zxy(b), DXYZ);
}

}  // namespace vref
}  // namespace refr

namespace {

struct Rng {
    u64 s;
    u64 next() {
        u64 z = (s += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31);
    }
    u32 u32v() { return static_cast<u32>(next() >> 32); }
    u32 below(u32 n) { return static_cast<u32>((next() >> 32) % n); }
};

constexpr u32 kSpecialExp[] = {0,   1,   2,   3,   22,  23,  24,  25,  38,  39,  40,  41,  62,  63,  64,
                               65,  66,  100, 125, 126, 127, 128, 129, 150, 190, 230, 252, 253, 254, 255};
constexpr u32 kSpecialMant[] = {0x000000, 0x000001, 0x000002, 0x7FFFFF, 0x7FFFFE, 0x400000,
                                0x3FFFFF, 0x400001, 0x000100, 0x7FFF00, 0x555555, 0x2AAAAA};

u32 gen_exp(Rng& g) {
    if (g.below(3) == 0) return kSpecialExp[g.below(sizeof(kSpecialExp) / sizeof(kSpecialExp[0]))];
    return g.below(256);
}

u32 gen_mant(Rng& g) {
    if (g.below(3) == 0) return kSpecialMant[g.below(sizeof(kSpecialMant) / sizeof(kSpecialMant[0]))];
    return g.u32v() & 0x7FFFFFu;
}

u32 pack(u32 sign, u32 exp, u32 mant) { return (sign ? ps2f::kSignBit : 0u) | ((exp & 0xFFu) << 23) | (mant & 0x7FFFFFu); }

u32 gen_one(Rng& g) { return pack(g.below(2), gen_exp(g), gen_mant(g)); }

u32 clamp_exp(s32 e) { return static_cast<u32>(e < 0 ? 0 : (e > 255 ? 255 : e)); }

/// `b` relative to `a` in one of several ways that stress add/sub.
u32 gen_rel(Rng& g, u32 a) {
    const u32 ea = (a >> 23) & 0xFFu;
    switch (g.below(6)) {
        case 0: return g.u32v();
        case 1: return gen_one(g);
        case 2: {  // exponent gap around the 39 / 64 limits, any sign
            const s32 gap = static_cast<s32>(g.below(141)) - 70;
            return pack(g.below(2), clamp_exp(static_cast<s32>(ea) + gap), gen_mant(g));
        }
        case 3: {  // near cancellation: -a +- a few ulps (magnitude bits)
            const s32 d = static_cast<s32>(g.below(129)) - 64;
            const u32 mag = (a & 0x7FFFFFFFu) + static_cast<u32>(d);
            return (a & ps2f::kSignBit) ^ ps2f::kSignBit ^ (mag & 0x7FFFFFFFu) ^ (g.below(8) == 0 ? ps2f::kSignBit : 0u);
        }
        case 4: {  // carry: both mantissas all-ones-ish, small gap
            const s32 gap = static_cast<s32>(g.below(5)) - 2;
            return pack(g.below(2), clamp_exp(static_cast<s32>(ea) + gap), 0x7FFFFFu - g.below(4));
        }
        default: {  // exponent near 0 / 0xFF edges
            return pack(g.below(2), g.below(2) ? g.below(4) : 252 + g.below(4), gen_mant(g));
        }
    }
}

/// `b` for a product with `a`: exponent sums at the underflow (~127) and
/// overflow (~382) boundaries, or unrelated.
u32 gen_mul_partner(Rng& g, u32 a) {
    const s32 ea = static_cast<s32>((a >> 23) & 0xFFu);
    const s32 d = static_cast<s32>(g.below(7)) - 3;
    switch (g.below(4)) {
        case 0: return pack(g.below(2), clamp_exp(127 - ea + d), gen_mant(g));
        case 1: return pack(g.below(2), clamp_exp(382 - ea + d), gen_mant(g));
        case 2: return g.u32v();
        default: return gen_one(g);
    }
}

u64 iters(u64 dflt) {
    if (const char* e = std::getenv("PS2EMU_FLOAT_DIFF_ITERS")) {
        const u64 n = std::strtoull(e, nullptr, 10);
        if (n) return n;
    }
    return dflt;
}

bool same(const ps2f::Result& x, const ps2f::Result& y) { return x.v.bits == y.v.bits && x.flags == y.flags; }

std::string hx(u32 v) {
    char buf[16];
    std::snprintf(buf, sizeof buf, "%08X", v);
    return buf;
}

#define DIFF_CHECK(what, fast, ref, a, b, c)                                                              \
    do {                                                                                                 \
        const ps2f::Result rx_ = (fast);                                                                 \
        const ps2f::Result ry_ = (ref);                                                                  \
        if (!same(rx_, ry_)) {                                                                           \
            ++bad;                                                                                       \
            if (bad <= 8)                                                                                \
                FAIL_CHECK(what << " a=" << hx(a) << " b=" << hx(b) << " c=" << hx(c) << " new="         \
                                << hx(rx_.v.bits) << "/" << unsigned{rx_.flags} << " ref=" << hx(ry_.v.bits) \
                                << "/" << unsigned{ry_.flags});                                         \
        }                                                                                                \
    } while (0)

}  // namespace

TEST_CASE("ps2float diff: fast add/sub/mul/div/madd/msub match the M6 reference bit for bit") {
    Rng g{0x5053325F464C4F41ull};
    const u64 n = iters(400000);
    u64 bad = 0;
    for (u64 i = 0; i < n; ++i) {
        const u32 a = (i & 1) ? gen_one(g) : g.u32v();
        const u32 b = gen_rel(g, a);
        const ps2float fa{a}, fb{b};
        DIFF_CHECK("add", ps2f::add(fa, fb), refr::add(fa, fb), a, b, 0u);
        DIFF_CHECK("add'", ps2f::add(fb, fa), refr::add(fb, fa), b, a, 0u);
        DIFF_CHECK("sub", ps2f::sub(fa, fb), refr::sub(fa, fb), a, b, 0u);
        DIFF_CHECK("sub'", ps2f::sub(fb, fa), refr::sub(fb, fa), b, a, 0u);
        const u32 m = gen_mul_partner(g, a);
        const ps2float fm{m};
        DIFF_CHECK("mul", ps2f::mul(fa, fm), refr::mul(fa, fm), a, m, 0u);
        DIFF_CHECK("mul b", ps2f::mul(fa, fb), refr::mul(fa, fb), a, b, 0u);
        DIFF_CHECK("div", ps2f::div(fa, fm), refr::div(fa, fm), a, m, 0u);
        DIFF_CHECK("div b", ps2f::div(fb, fa), refr::div(fb, fa), b, a, 0u);
        // Three operands: acc related to the product (cancellation, gaps) or random.
        const u32 p = refr::mul(fa, fm).v.bits;
        const u32 acc = gen_rel(g, (i & 2) ? p : p ^ ps2f::kSignBit);
        const ps2float fc{acc};
        DIFF_CHECK("madd", ps2f::madd(fc, fa, fm), refr::madd(fc, fa, fm), acc, a, m);
        DIFF_CHECK("msub", ps2f::msub(fc, fa, fm), refr::msub(fc, fa, fm), acc, a, m);
        DIFF_CHECK("fmadd", vu::fmadd(fc, fa, fm), refr::vref::fmadd(fc, fa, fm), acc, a, m);
        DIFF_CHECK("fmsub", vu::fmsub(fc, fa, fm), refr::vref::fmsub(fc, fa, fm), acc, a, m);
    }
    CHECK(bad == 0);
}

TEST_CASE("ps2float diff: exhaustive exponent pairs and edge mantissas") {
    // Every (exponent a, exponent b, sign a, sign b) with a handful of
    // mantissa pairs: covers every gap, every zero / 0xFF combination and
    // every overflow / underflow exponent sum.
    constexpr u32 kM[] = {0x000000, 0x000001, 0x7FFFFF, 0x2AAAAB};
    u64 bad = 0;
    for (u32 ea = 0; ea < 256; ++ea)
        for (u32 eb = 0; eb < 256; ++eb)
            for (u32 s = 0; s < 4; ++s)
                for (u32 ma : kM)
                    for (u32 mb : kM) {
                        const u32 a = pack(s & 1u, ea, ma), b = pack(s >> 1, eb, mb);
                        const ps2float fa{a}, fb{b};
                        DIFF_CHECK("add", ps2f::add(fa, fb), refr::add(fa, fb), a, b, 0u);
                        DIFF_CHECK("sub", ps2f::sub(fa, fb), refr::sub(fa, fb), a, b, 0u);
                        DIFF_CHECK("mul", ps2f::mul(fa, fb), refr::mul(fa, fb), a, b, 0u);
                        DIFF_CHECK("div", ps2f::div(fa, fb), refr::div(fa, fb), a, b, 0u);
                    }
    CHECK(bad == 0);
}

TEST_CASE("ps2float diff: FMAC ops (lanes, MAC, status, ACC) match the M6 reference") {
    Rng g{0x564D41435F444946ull};
    const u64 n = iters(400000) / 4;
    u64 bad = 0;
    for (u64 i = 0; i < n; ++i) {
        vu::VuRegs r0{};
        for (auto& v : r0.vf)
            for (u32& w : v.w) w = gen_one(g);
        for (u32& w : r0.acc.w) w = gen_one(g);
        r0.status = g.u32v() & 0xFFFu;
        r0.mac = g.u32v() & 0xFFFFu;
        vu::Vec4 a, b;
        for (unsigned c = 0; c < 4; ++c) {
            a.c[c] = ps2float{(i & 1) ? g.u32v() : gen_one(g)};
            b.c[c] = ps2float{gen_rel(g, (c & 1) ? a.c[c].bits : gen_mul_partner(g, a.c[c].bits))};
            // acc related to a * b for madd/msub cancellation
            if (g.below(2)) r0.acc.w[c] = gen_rel(g, refr::mul(a.c[c], b.c[c]).v.bits);
        }
        const unsigned fd = g.below(8) == 0 ? vu::kAcc : g.below(32);
        const unsigned dest = g.below(16);
        const unsigned op = static_cast<unsigned>(i % 7);
        vu::VuRegs x = r0, y = r0;
        switch (op) {
            case 0: vu::fmac_add(x, fd, a, b, dest); refr::vref::fmac_add(y, fd, a, b, dest); break;
            case 1: vu::fmac_sub(x, fd, a, b, dest); refr::vref::fmac_sub(y, fd, a, b, dest); break;
            case 2: vu::fmac_mul(x, fd, a, b, dest); refr::vref::fmac_mul(y, fd, a, b, dest); break;
            case 3: vu::fmac_madd(x, fd, a, b, dest); refr::vref::fmac_madd(y, fd, a, b, dest); break;
            case 4: vu::fmac_msub(x, fd, a, b, dest); refr::vref::fmac_msub(y, fd, a, b, dest); break;
            case 5: vu::fmac_opmula(x, a, b); refr::vref::fmac_opmula(y, a, b); break;
            default: vu::fmac_opmsub(x, fd, a, b); refr::vref::fmac_opmsub(y, fd, a, b); break;
        }
        const auto regs_eq = [](const vu::VuRegs& p, const vu::VuRegs& q) {
            return std::memcmp(p.vf, q.vf, sizeof(p.vf)) == 0 && std::memcmp(&p.acc, &q.acc, sizeof(p.acc)) == 0 &&
                   p.mac == q.mac && p.status == q.status && p.clip == q.clip && p.q == q.q;
        };
        if (!regs_eq(x, y)) {
            ++bad;
            if (bad <= 8) FAIL_CHECK("fmac op " << op << " fd " << fd << " dest " << dest << " iter " << i);
        }
        // update_mac_status on its own, with arbitrary flag bytes.
        u8 lf[4];
        for (u8& f : lf) f = static_cast<u8>(g.u32v());
        const unsigned d2 = g.below(16);
        vu::update_mac_status(x, lf, d2);
        refr::vref::update_mac_status(y, lf, d2);
        if (!regs_eq(x, y)) {
            ++bad;
            if (bad <= 8) FAIL_CHECK("update_mac_status dest " << d2 << " iter " << i);
        }
    }
    CHECK(bad == 0);
}
