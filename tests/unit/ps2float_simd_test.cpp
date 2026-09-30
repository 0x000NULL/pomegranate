// Four-lane ps2float kernels (M9, DECISIONS #86): every lane of add4 / sub4
// / mul4 / madd4 / msub4 must equal the scalar ps2f::add / sub / mul and
// vu_alu.h fmadd / fmsub, value and Z/S/U/O flags, over the edge classes
// (signed zeros, denormal encodings, exponents 1 / 254 / 255 with and
// without mantissa, every exponent gap 0..70 with near-cancelling
// mantissas, products that overflow or underflow) and random operands; and
// the vu_alu FMAC ops built on them must leave VuRegs exactly as the
// pre-M9 scalar fmac_apply (frozen below) does, for every dest and for fd =
// vf0 / ACC / vfN.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <ios>

#include "common/ps2float.h"
#include "common/ps2float_avx512.h"
#include "common/ps2float_simd.h"
#include "vu/vu_alu.h"
#include "vu/vu_regs.h"

using namespace ps2;

namespace {

struct Rng {
    u64 s;
    u32 next() {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        return static_cast<u32>(s >> 33);
    }
    u32 below(u32 n) { return next() % n; }
};

u32 mant(Rng& r) {
    switch (r.below(6)) {
        case 0: return 0;
        case 1: return 0x7FFFFFu;
        case 2: return 1;
        case 3: return 0x7FFFFFu - r.below(4);
        default: return r.next() & 0x7FFFFFu;
    }
}

/// One operand from a class; `near` (if not ~0) pulls the exponent near it.
u32 operand(Rng& r, u32 near = ~0u) {
    const u32 sign = r.below(2) ? 0x80000000u : 0u;
    u32 e;
    if (near != ~0u) {
        const s32 g = static_cast<s32>(r.below(71)) * (r.below(2) ? 1 : -1);
        const s32 v = static_cast<s32>(near) + g;
        e = static_cast<u32>(v < 0 ? 0 : v > 255 ? 255 : v);
    } else {
        switch (r.below(8)) {
            case 0: e = 0; break;
            case 1: e = 1 + r.below(2); break;
            case 2: e = 253 + r.below(3); break;
            case 3: e = 127; break;
            default: e = 64 + r.below(128); break;
        }
    }
    return sign | (e << 23) | mant(r);
}

void pair(Rng& r, u32& a, u32& b) {
    a = operand(r);
    switch (r.below(4)) {
        case 0: b = operand(r); break;
        case 1: b = operand(r, (a >> 23) & 0xFFu); break;
        case 2: b = (a ^ 0x80000000u) + (r.below(9) - 4u); break;  // near cancellation
        default: b = a + (r.below(9) - 4u); break;
    }
}

struct Lanes {
    u32 v[4], f[4];
};
Lanes lanes(const ps2f::simd::R4& x) {
    Lanes l;
    std::memcpy(l.v, &x.v, 16);
    std::memcpy(l.f, &x.f, 16);
    return l;
}
__m128i vec(const u32 (&x)[4]) {
    __m128i v;
    std::memcpy(&v, x, 16);
    return v;
}

bool same(const Lanes& l, unsigned c, const ps2f::Result& s) {
    return l.v[c] == s.v.bits && l.f[c] == (s.flags & 0xFu);
}

// --- the pre-M9 scalar FMAC (vu_alu.cpp fmac_apply), frozen as the oracle ---
constexpr u32 mac_bits_x(u32 f) {
    return ((f & 1u) << 3) | ((f & 2u) << 6) | ((f & 4u) << 9) | ((f & 8u) << 12);
}
template <class Op>
void ref_apply(vu::VuRegs& r, unsigned fd, unsigned dest, Op op) {
    u32 out[4] = {0, 0, 0, 0};
    u32 mac = 0, cur = 0;
    for (unsigned c = 0; c < 4; ++c) {
        if (!vu::dest_has(dest, c)) continue;
        const ps2f::Result res = op(c);
        out[c] = res.v.bits;
        const u32 f = res.flags & 0xFu;
        cur |= f;
        mac |= mac_bits_x(f) >> c;
    }
    if (fd != 0) {
        u128& dst = (fd == vu::kAcc) ? r.acc : r.vf[fd & 31u];
        for (unsigned c = 0; c < 4; ++c)
            if (vu::dest_has(dest, c)) dst.w[c] = out[c];
    }
    r.mac = mac;
    r.status = (r.status & ~(vu::stat::Z | vu::stat::S | vu::stat::U | vu::stat::O)) | cur | (cur << 6);
}

}  // namespace

TEST_CASE("ps2float simd: add4 / sub4 / mul4 / madd4 / msub4 equal the scalar ops lane by lane") {
    Rng r{0x5151DEADBEEFull};
    u64 bad = 0;
    for (unsigned it = 0; it < 400000; ++it) {
        u32 a[4], b[4], acc[4];
        for (unsigned c = 0; c < 4; ++c) {
            pair(r, a[c], b[c]);
            acc[c] = operand(r);
        }
        // madd/msub: often an acc near the product so the add cancels.
        if (r.below(2))
            for (unsigned c = 0; c < 4; ++c) {
                const u32 p = ps2f::mul(ps2float{a[c]}, ps2float{b[c]}).v.bits;
                acc[c] = (r.below(2) ? p : p ^ 0x80000000u) + (r.below(9) - 4u);
            }
        const Lanes la = lanes(ps2f::simd::add4(vec(a), vec(b)));
        const Lanes ls = lanes(ps2f::simd::sub4(vec(a), vec(b)));
        const Lanes lm = lanes(ps2f::simd::mul4(vec(a), vec(b)));
        const Lanes lma = lanes(ps2f::simd::madd4(vec(acc), vec(a), vec(b)));
        const Lanes lms = lanes(ps2f::simd::msub4(vec(acc), vec(a), vec(b)));
        for (unsigned c = 0; c < 4; ++c) {
            const ps2float A{a[c]}, B{b[c]}, C{acc[c]};
            const bool ok = same(la, c, ps2f::add(A, B)) && same(ls, c, ps2f::sub(A, B)) &&
                            same(lm, c, ps2f::mul(A, B)) && same(lma, c, vu::fmadd(C, A, B)) &&
                            same(lms, c, vu::fmsub(C, A, B));
            if (!ok && bad++ < 8) {
                INFO("a " << std::hex << a[c] << " b " << b[c] << " acc " << acc[c]);
                CHECK(same(la, c, ps2f::add(A, B)));
                CHECK(same(ls, c, ps2f::sub(A, B)));
                CHECK(same(lm, c, ps2f::mul(A, B)));
                CHECK(same(lma, c, vu::fmadd(C, A, B)));
                CHECK(same(lms, c, vu::fmsub(C, A, B)));
            }
        }
    }
    CHECK(bad == 0);
}

TEST_CASE("ps2float simd: every exponent gap 0..255 with every mantissa class, both signs") {
    Rng r{77};
    u64 bad = 0;
    for (u32 ea = 1; ea < 256; ea += 1)
        for (u32 gap = 0; gap <= ea; ++gap) {
            u32 a[4], b[4];
            for (unsigned c = 0; c < 4; ++c) {
                a[c] = (r.below(2) ? 0x80000000u : 0u) | (ea << 23) | mant(r);
                b[c] = (r.below(2) ? 0x80000000u : 0u) | ((ea - gap) << 23) | mant(r);
            }
            const Lanes la = lanes(ps2f::simd::add4(vec(a), vec(b)));
            const Lanes lb = lanes(ps2f::simd::add4(vec(b), vec(a)));
            for (unsigned c = 0; c < 4; ++c) {
                const ps2f::Result s = ps2f::add(ps2float{a[c]}, ps2float{b[c]});
                const ps2f::Result t = ps2f::add(ps2float{b[c]}, ps2float{a[c]});
                if ((!same(la, c, s) || !same(lb, c, t)) && bad++ < 8) {
                    INFO("a " << std::hex << a[c] << " b " << b[c]);
                    CHECK(same(la, c, s));
                    CHECK(same(lb, c, t));
                }
            }
        }
    CHECK(bad == 0);
}

TEST_CASE("ps2float simd: the vu_alu FMAC ops leave VuRegs as the pre-M9 scalar fmac_apply does") {
  const bool was = ps2f::avx512::enabled();
  for (unsigned pass = 0; pass < 2; ++pass) {
    ps2f::avx512::set_enabled(pass == 0 && was);  // the host-float path (if any), then the integer kernels
    Rng r{0xFACADEull + pass};
    for (unsigned it = 0; it < 60000; ++it) {
        vu::VuRegs base;
        for (unsigned v = 0; v < 32; ++v)
            for (unsigned c = 0; c < 4; ++c) base.vf[v].w[c] = operand(r);
        for (unsigned c = 0; c < 4; ++c) base.acc.w[c] = operand(r);
        base.status = r.next() & 0xFFFu;
        base.mac = r.next() & 0xFFFFu;
        vu::Vec4 a, b;
        for (unsigned c = 0; c < 4; ++c) {
            u32 x, y;
            pair(r, x, y);
            a.c[c] = ps2float{x};
            b.c[c] = ps2float{y};
        }
        const unsigned dest = r.below(16);
        const unsigned fds[] = {0u, vu::kAcc, 1u + r.below(31)};
        const unsigned fd = fds[r.below(3)];
        const unsigned op = r.below(5);
        vu::VuRegs got = base, want = base;
        const vu::Vec4 acc = vu::read_acc(base);
        switch (op) {
            case 0:
                vu::fmac_add(got, fd, a, b, dest);
                ref_apply(want, fd, dest, [&](unsigned c) { return ps2f::add(a.c[c], b.c[c]); });
                break;
            case 1:
                vu::fmac_sub(got, fd, a, b, dest);
                ref_apply(want, fd, dest, [&](unsigned c) { return ps2f::sub(a.c[c], b.c[c]); });
                break;
            case 2:
                vu::fmac_mul(got, fd, a, b, dest);
                ref_apply(want, fd, dest, [&](unsigned c) { return ps2f::mul(a.c[c], b.c[c]); });
                break;
            case 3:
                vu::fmac_madd(got, fd, a, b, dest);
                ref_apply(want, fd, dest, [&](unsigned c) { return vu::fmadd(acc.c[c], a.c[c], b.c[c]); });
                break;
            default:
                vu::fmac_msub(got, fd, a, b, dest);
                ref_apply(want, fd, dest, [&](unsigned c) { return vu::fmsub(acc.c[c], a.c[c], b.c[c]); });
                break;
        }
        const bool eq = std::memcmp(&got, &want, sizeof got) == 0;
        if (!eq) {
            INFO("op " << op << " fd " << fd << " dest " << dest << " avx512 " << ps2f::avx512::enabled());
            CHECK(eq);
            break;
        }
    }
  }
  ps2f::avx512::set_enabled(was);
}

#include "common/ps2float_avx512.h"

namespace {

/// Operands around the host path's boundaries: exponents that make a
/// product land near exponent 1 or 254, sums near 254/255, gaps near 64,
/// differences that fall below 2^-126.
void boundary_pair(Rng& r, u32& a, u32& b) {
    const u32 sa = r.below(2) ? 0x80000000u : 0u, sb = r.below(2) ? 0x80000000u : 0u;
    u32 ea, eb;
    switch (r.below(5)) {
        case 0: ea = 1 + r.below(127); eb = 126 + r.below(4) - ea + 1; break;           // ea + eb near 128
        case 1: ea = 126 + r.below(129); eb = 378 + r.below(5) - ea; break;              // ea + eb near 380
        case 2: ea = 250 + r.below(6); eb = 250 + r.below(6); break;                     // near 254 / 255
        case 3: ea = 64 + r.below(128); eb = ea - 62 + r.below(5) - 2u; break;           // gap near 64
        default: ea = 1 + r.below(3); eb = ea; break;                                     // tiny differences
    }
    ea = ea > 255 ? 255 : ea;
    eb = eb > 255 ? 255 : eb;
    a = sa | (ea << 23) | mant(r);
    b = sb | (eb << 23) | mant(r);
}

}  // namespace

TEST_CASE("ps2float avx512: add4 / sub4 / mul4 / madd4 / msub4 equal the scalar ops lane by lane") {
    if (!ps2f::avx512::available()) {
        MESSAGE("host has no AVX-512 (or MXCSR FTZ/DAZ set): the host-float kernels are not used here");
        return;
    }
    Rng r{0xA5A5F00Dull};
    u64 bad = 0;
    for (unsigned it = 0; it < 1500000; ++it) {
        u32 a[4], b[4], acc[4];
        for (unsigned c = 0; c < 4; ++c) {
            if (r.below(3) == 0)
                boundary_pair(r, a[c], b[c]);
            else
                pair(r, a[c], b[c]);
            acc[c] = operand(r);
        }
        if (r.below(2))
            for (unsigned c = 0; c < 4; ++c) {
                const u32 p = ps2f::mul(ps2float{a[c]}, ps2float{b[c]}).v.bits;
                acc[c] = (r.below(2) ? p : p ^ 0x80000000u) + (r.below(9) - 4u);
            }
        // Mostly vectors whose lanes are all "safe" so the host path runs.
        if (r.below(4) != 0)
            for (unsigned c = 0; c < 4; ++c) {
                auto tame = [&](u32& x) {
                    const u32 e = (x >> 23) & 0xFFu;
                    if (e >= 250) x = (x & 0x807FFFFFu) | ((100u + r.below(50)) << 23);
                };
                tame(a[c]);
                tame(b[c]);
                tame(acc[c]);
            }
        const Lanes la = lanes(ps2f::avx512::add4(vec(a), vec(b)));
        const Lanes ls = lanes(ps2f::avx512::sub4(vec(a), vec(b)));
        const Lanes lm = lanes(ps2f::avx512::mul4(vec(a), vec(b)));
        const Lanes lma = lanes(ps2f::avx512::madd4(vec(acc), vec(a), vec(b)));
        const Lanes lms = lanes(ps2f::avx512::msub4(vec(acc), vec(a), vec(b)));
        for (unsigned c = 0; c < 4; ++c) {
            const ps2float A{a[c]}, B{b[c]}, C{acc[c]};
            const bool ok = same(la, c, ps2f::add(A, B)) && same(ls, c, ps2f::sub(A, B)) &&
                            same(lm, c, ps2f::mul(A, B)) && same(lma, c, vu::fmadd(C, A, B)) &&
                            same(lms, c, vu::fmsub(C, A, B));
            if (!ok && bad++ < 8) {
                INFO("a " << std::hex << a[c] << " b " << b[c] << " acc " << acc[c]);
                CHECK(same(la, c, ps2f::add(A, B)));
                CHECK(same(ls, c, ps2f::sub(A, B)));
                CHECK(same(lm, c, ps2f::mul(A, B)));
                CHECK(same(lma, c, vu::fmadd(C, A, B)));
                CHECK(same(lms, c, vu::fmsub(C, A, B)));
            }
        }
    }
    CHECK(bad == 0);
}

TEST_CASE("ps2float avx512: every exponent pair for add and mul, both signs") {
    if (!ps2f::avx512::available()) return;
    Rng r{4242};
    u64 bad = 0;
    for (u32 ea = 0; ea < 256; ++ea)
        for (u32 eb = 0; eb < 256; ++eb) {
            u32 a[4], b[4];
            for (unsigned c = 0; c < 4; ++c) {
                a[c] = (r.below(2) ? 0x80000000u : 0u) | (ea << 23) | mant(r);
                b[c] = (r.below(2) ? 0x80000000u : 0u) | (eb << 23) | mant(r);
            }
            const Lanes la = lanes(ps2f::avx512::add4(vec(a), vec(b)));
            const Lanes lm = lanes(ps2f::avx512::mul4(vec(a), vec(b)));
            for (unsigned c = 0; c < 4; ++c) {
                const ps2f::Result s = ps2f::add(ps2float{a[c]}, ps2float{b[c]});
                const ps2f::Result m = ps2f::mul(ps2float{a[c]}, ps2float{b[c]});
                if ((!same(la, c, s) || !same(lm, c, m)) && bad++ < 8) {
                    INFO("a " << std::hex << a[c] << " b " << b[c]);
                    CHECK(same(la, c, s));
                    CHECK(same(lm, c, m));
                }
            }
        }
    CHECK(bad == 0);
}
