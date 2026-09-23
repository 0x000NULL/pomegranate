// Shared VU ALU (vu/vu_alu.h) on a bare VuRegs: register access, dest
// masks, broadcast, ACC forms, MAC/status bit layout, sticky accumulation,
// OPMULA/OPMSUB rotation, FTOI/ITOF, CLIP, FDIV flags, the R register,
// vf0 immutability and the scalar rules shared with COP1.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include "vu/vu_alu.h"

using namespace ps2;
using namespace ps2::vu;

namespace {

constexpr u32 ZERO = 0x00000000u, NEGZERO = 0x80000000u;
constexpr u32 ONE = 0x3F800000u, NEGONE = 0xBF800000u, TWO = 0x40000000u, THREE = 0x40400000u;
constexpr u32 FOUR = 0x40800000u, FIVE = 0x40A00000u, SIX = 0x40C00000u, EIGHT = 0x41000000u;
constexpr u32 TEN = 0x41200000u, TWELVE = 0x41400000u, EIGHTEEN = 0x41900000u, TWENTY = 0x41A00000u;
constexpr u32 THIRTY = 0x41F00000u, THIRTYFIVE = 0x420C0000u, FORTY = 0x42200000u;
constexpr u32 HALF = 0x3F000000u, MAX = 0x7FFFFFFFu, MIN = 0xFFFFFFFFu;
constexpr u32 TINY = 0x0D800000u;  // 2^-100

Vec4 v4(u32 x, u32 y, u32 z, u32 w) { return Vec4{{ps2float{x}, ps2float{y}, ps2float{z}, ps2float{w}}}; }

void set_vf(VuRegs& r, unsigned n, u32 x, u32 y, u32 z, u32 w) {
    r.vf[n].w[0] = x;
    r.vf[n].w[1] = y;
    r.vf[n].w[2] = z;
    r.vf[n].w[3] = w;
}

bool vf_is(const VuRegs& r, unsigned n, u32 x, u32 y, u32 z, u32 w) {
    return r.vf[n].w[0] == x && r.vf[n].w[1] == y && r.vf[n].w[2] == z && r.vf[n].w[3] == w;
}

VuRegs fresh() {
    VuRegs r;
    r.reset();
    return r;
}

}  // namespace

TEST_CASE("VU alu: read_vf(0) is the constant, write_vf ignores fd 0 and honours dest masks and kAcc") {
    VuRegs r = fresh();
    r.vf[0].w[0] = 0xBADu;  // even if the array is corrupted the read is constant
    const Vec4 z = read_vf(r, 0);
    CHECK(z.c[0].bits == 0);
    CHECK(z.c[1].bits == 0);
    CHECK(z.c[2].bits == 0);
    CHECK(z.c[3].bits == kVf0W);
    r.vf[0].w[0] = 0;

    write_vf(r, 0, v4(ONE, ONE, ONE, ONE), DXYZW);
    CHECK(vf_is(r, 0, 0, 0, 0, kVf0W));

    set_vf(r, 5, 1, 2, 3, 4);
    write_vf(r, 5, v4(ONE, TWO, THREE, FOUR), DX | DZ);
    CHECK(vf_is(r, 5, ONE, 2, THREE, 4));
    write_vf(r, 5, v4(TEN, TEN, TEN, TEN), DW);
    CHECK(vf_is(r, 5, ONE, 2, THREE, TEN));
    write_vf(r, 5, v4(SIX, SIX, SIX, SIX), 0);
    CHECK(vf_is(r, 5, ONE, 2, THREE, TEN));

    write_vf(r, kAcc, v4(ONE, TWO, THREE, FOUR), DXYZW);
    CHECK(r.acc.w[0] == ONE);
    CHECK(r.acc.w[3] == FOUR);
    const Vec4 a = read_acc(r);
    CHECK(a.c[1].bits == TWO);
    write_vf(r, kAcc, v4(TEN, TEN, TEN, TEN), DY);
    CHECK(r.acc.w[0] == ONE);
    CHECK(r.acc.w[1] == TEN);
}

TEST_CASE("VU alu: broadcast and splat") {
    const Vec4 v = v4(ONE, TWO, THREE, FOUR);
    for (unsigned bc = 0; bc < 4; ++bc) {
        const Vec4 b = broadcast(v, bc);
        for (unsigned c = 0; c < 4; ++c) CHECK(b.c[c].bits == v.c[bc].bits);
    }
    const Vec4 w = broadcast(v, Bc::W);
    CHECK(w.c[0].bits == FOUR);
    const Vec4 s = splat(0x12345678u);
    for (unsigned c = 0; c < 4; ++c) CHECK(s.c[c].bits == 0x12345678u);
}

TEST_CASE("VU alu: fmac_add writes only dest lanes and sets MAC Z/S/O per lane with the status OR") {
    VuRegs r = fresh();
    set_vf(r, 3, 0xAAAAu, 0xBBBBu, 0xCCCCu, 0xDDDDu);
    // x: 1 + -1 = 0 (Z); y: -1 + -1 = -2 (S); z: 0 + 0 = 0 (Z); w: MAX + MAX -> overflow (O)
    fmac_add(r, 3, v4(ONE, NEGONE, ZERO, MAX), v4(NEGONE, NEGONE, ZERO, MAX), DXYZW);
    CHECK(vf_is(r, 3, ZERO, 0xC0000000u, ZERO, MAX));
    CHECK(r.mac == (mac::z_bit(0) | mac::s_bit(1) | mac::z_bit(2) | mac::o_bit(3)));
    CHECK(r.mac == 0x104Au);
    CHECK((r.status & stat::CURRENT_MASK) == (stat::Z | stat::S | stat::O));
    CHECK((r.status & stat::STICKY_MASK) == (stat::ZS | stat::SS | stat::OS));

    // Only x written: unwritten lanes' MAC bits are cleared, current status
    // bits replaced, sticky bits kept.
    fmac_add(r, 3, v4(ONE, ONE, ONE, ONE), v4(ONE, ONE, ONE, ONE), DX);
    CHECK(vf_is(r, 3, TWO, 0xC0000000u, ZERO, MAX));
    CHECK(r.mac == 0);
    CHECK((r.status & stat::CURRENT_MASK) == 0);
    CHECK((r.status & stat::STICKY_MASK) == (stat::ZS | stat::SS | stat::OS));

    // A negative zero result: Z and S together.
    fmac_add(r, 3, v4(NEGZERO, ONE, ONE, ONE), v4(NEGZERO, ONE, ONE, ONE), DX);
    CHECK(r.vf[3].w[0] == NEGZERO);
    CHECK(r.mac == (mac::z_bit(0) | mac::s_bit(0)));
    CHECK((r.status & stat::CURRENT_MASK) == (stat::Z | stat::S));
    // dest = 0 writes nothing and clears the current flags.
    fmac_add(r, 3, v4(ONE, ONE, ONE, ONE), v4(ONE, ONE, ONE, ONE), 0);
    CHECK(vf_is(r, 3, NEGZERO, 0xC0000000u, ZERO, MAX));
    CHECK(r.mac == 0);
    CHECK((r.status & stat::CURRENT_MASK) == 0);
}

TEST_CASE("VU alu: fmac_mul underflow flushes to zero and reports U in MAC and status") {
    VuRegs r = fresh();
    fmac_mul(r, 1, v4(TINY, TWO, TINY, ONE), v4(TINY, THREE, 0x8D800000u, ONE), DXYZW);
    CHECK(r.vf[1].w[0] == ZERO);
    CHECK(r.vf[1].w[1] == SIX);
    CHECK(r.vf[1].w[2] == NEGZERO);
    CHECK(r.vf[1].w[3] == ONE);
    CHECK((r.mac & mac::u_bit(0)) != 0);
    CHECK((r.mac & mac::u_bit(2)) != 0);
    CHECK((r.mac & mac::s_bit(2)) != 0);
    CHECK((r.mac & mac::u_bit(1)) == 0);
    CHECK((r.mac & mac::u_bit(3)) == 0);
    CHECK((r.status & stat::U) != 0);
    CHECK((r.status & stat::US) != 0);
    CHECK((r.status & stat::O) == 0);
}

TEST_CASE("VU alu: sub/mul/madd/msub and the ACC forms") {
    VuRegs r = fresh();
    fmac_sub(r, 1, v4(THREE, ONE, ONE, ONE), v4(ONE, ONE, ONE, ONE), DXYZW);
    CHECK(vf_is(r, 1, TWO, ZERO, ZERO, ZERO));
    fmac_mul(r, 2, v4(TWO, THREE, ONE, FIVE), v4(THREE, THREE, ZERO, TWO), DXYZW);
    CHECK(vf_is(r, 2, SIX, 0x41100000u, ZERO, TEN));
    // ADDA: acc = a + b (all lanes); MADD: fd = acc + a*b; MSUB: fd = acc - a*b.
    fmac_add(r, kAcc, v4(ONE, TWO, THREE, FOUR), v4(ONE, ZERO, ONE, ZERO), DXYZW);
    CHECK(r.acc.w[0] == TWO);
    CHECK(r.acc.w[1] == TWO);
    CHECK(r.acc.w[2] == FOUR);
    CHECK(r.acc.w[3] == FOUR);
    fmac_madd(r, 3, v4(TWO, TWO, TWO, TWO), v4(TWO, THREE, ONE, ZERO), DXYZW);
    CHECK(vf_is(r, 3, SIX, EIGHT, SIX, FOUR));
    fmac_msub(r, 3, v4(TWO, TWO, TWO, TWO), v4(ONE, ONE, ONE, TWO), DXYZW);
    CHECK(vf_is(r, 3, ZERO, ZERO, TWO, ZERO));
    CHECK(r.mac == (mac::z_bit(0) | mac::z_bit(1) | mac::z_bit(3)));
    // MADDA writes ACC lane-wise and leaves the rest.
    fmac_madd(r, kAcc, v4(ONE, ONE, ONE, ONE), v4(ONE, ONE, ONE, ONE), DX);
    CHECK(r.acc.w[0] == THREE);
    CHECK(r.acc.w[1] == TWO);
}

TEST_CASE("VU alu: fmadd/fmsub scalar rule: two truncations, an overflowing product dominates [hw muldiv.expected]") {
    // Non-overflow: literally add(acc, mul(a, b)) - the ps2float non-fused pair.
    const ps2float a{0x3FFFF447u}, acc{0x34000000u};
    const ps2f::Result m = ps2f::mul(a, a);
    const ps2f::Result expected = ps2f::add(acc, m.v);
    const ps2f::Result got = fmadd(acc, a, a);
    CHECK(got.v.bits == expected.v.bits);
    CHECK(got.flags == static_cast<u8>(expected.flags | (m.flags & ps2f::U)));
    CHECK(fmsub(ps2float{TEN}, ps2float{THREE}, ps2float{FOUR}).v.bits == 0xC0000000u);
    // Overflow: madd(-MAX, MAX, MAX) = +MAX, msub(+MAX, MAX, MAX) = -MAX.
    const ps2f::Result o1 = fmadd(ps2float{MIN}, ps2float{MAX}, ps2float{MAX});
    CHECK(o1.v.bits == MAX);
    CHECK((o1.flags & ps2f::O) != 0);
    const ps2f::Result o2 = fmsub(ps2float{MAX}, ps2float{MAX}, ps2float{MAX});
    CHECK(o2.v.bits == MIN);
    CHECK((o2.flags & ps2f::O) != 0);
    CHECK((o2.flags & ps2f::S) != 0);
    CHECK(fmadd(ps2float{ZERO}, ps2float{MAX}, ps2float{MIN}).v.bits == MIN);
    CHECK(fmsub(ps2float{ZERO}, ps2float{MAX}, ps2float{MIN}).v.bits == MAX);
}

TEST_CASE("VU alu: max/mini order -0 below +0, return raw bits and leave the flags alone [hw arithmetic.expected]") {
    VuRegs r = fresh();
    r.mac = 0x1234u;
    r.status = 0x5A5u;
    fmac_max(r, 1, v4(NEGZERO, ZERO, MIN, 0x00000001u), v4(ZERO, NEGZERO, ONE, ONE), DXYZW);
    CHECK(vf_is(r, 1, ZERO, ZERO, ONE, ONE));
    fmac_mini(r, 2, v4(NEGZERO, ZERO, MIN, 0x00000001u), v4(ZERO, NEGZERO, ONE, ONE), DXYZW);
    CHECK(vf_is(r, 2, NEGZERO, NEGZERO, MIN, 0x00000001u));
    CHECK(r.mac == 0x1234u);
    CHECK(r.status == 0x5A5u);
    CHECK(fmax_bits(0x7F800001u, ONE) == 0x7F800001u);
    CHECK(fmin_bits(0x7F800001u, ONE) == ONE);
    CHECK(fmax_bits(0x00001337u, 0xDEADBEEFu) == 0x00001337u);
    CHECK(fmin_bits(0x00001337u, 0xDEADBEEFu) == 0xDEADBEEFu);
    CHECK(fmax_bits(NEGONE, 0xC0000000u) == NEGONE);  // -1 > -2 (sign-magnitude, not integer order)
    CHECK(fmin_bits(NEGONE, 0xC0000000u) == 0xC0000000u);
}

TEST_CASE("VU alu: compares flush denormals and keep exponent-0xFF mantissas [hw compare.expected]") {
    CHECK(feq_bits(ZERO, NEGZERO));
    CHECK(feq_bits(ZERO, 0x00000001u));
    CHECK_FALSE(flt_bits(NEGZERO, ZERO));
    CHECK(fle_bits(NEGZERO, ZERO));
    CHECK_FALSE(feq_bits(0x7F800000u, 0x7F800001u));
    CHECK(flt_bits(0x7F800000u, 0x7F800001u));
    CHECK(flt_bits(0xFF800000u, 0x7F800000u));
    CHECK(flt_bits(MIN, ONE));
    CHECK_FALSE(flt_bits(0x00001337u, 0xDEADBEEFu));
    CHECK(flt_bits(0xC0000000u, NEGONE));  // -2 < -1
}

TEST_CASE("VU alu: fsqrt/frsqrt use |x| [hw sqrt.expected]") {
    CHECK(fsqrt(ps2float{NEGZERO}).v.bits == ZERO);
    CHECK(fsqrt(ps2float{NEGZERO}).flags == static_cast<u8>(ps2f::Z));
    const ps2f::Result s = fsqrt(ps2float{0xC1C80000u});  // sqrt(-25) = 5, I
    CHECK(s.v.bits == FIVE);
    CHECK((s.flags & ps2f::I) != 0);
    CHECK(fsqrt(ps2float{0x80000001u}).v.bits == ZERO);  // negative denormal: zero, no I
    CHECK((fsqrt(ps2float{0x80000001u}).flags & ps2f::I) == 0);
    CHECK(frsqrt(ps2float{ZERO}, ps2float{NEGZERO}).v.bits == MAX);  // sign of a alone
    CHECK((frsqrt(ps2float{ZERO}, ps2float{NEGZERO}).flags & ps2f::D) != 0);
    CHECK(frsqrt(ps2float{NEGZERO}, ps2float{ZERO}).v.bits == MIN);
    const ps2f::Result q = frsqrt(ps2float{ONE}, ps2float{0xC0800000u});  // 1/sqrt(|-4|) = 0.5, I
    CHECK(q.v.bits == HALF);
    CHECK((q.flags & ps2f::I) != 0);
    CHECK((q.flags & ps2f::D) == 0);
    CHECK(frsqrt(ps2float{FIVE}, ps2float{0x41C80000u}).v.bits == ONE);
}

TEST_CASE("VU alu: fmac_abs, move, mr32 (no flags)") {
    VuRegs r = fresh();
    r.mac = 0xFFFFu;
    fmac_abs(r, 1, v4(NEGONE, MIN, 0x80000001u, ZERO), DXYZW);
    CHECK(vf_is(r, 1, ONE, MAX, 0x00000001u, ZERO));
    move(r, 2, v4(ONE, TWO, THREE, FOUR), DXYZW);
    CHECK(vf_is(r, 2, ONE, TWO, THREE, FOUR));
    mr32(r, 3, v4(ONE, TWO, THREE, FOUR), DXYZW);
    CHECK(vf_is(r, 3, TWO, THREE, FOUR, ONE));
    set_vf(r, 4, 9, 9, 9, 9);
    mr32(r, 4, v4(ONE, TWO, THREE, FOUR), DX | DW);
    CHECK(vf_is(r, 4, TWO, 9, 9, ONE));
    CHECK(r.mac == 0xFFFFu);
}

TEST_CASE("VU alu: OPMULA/OPMSUB rotate lanes (a.yzx * b.zxy) and leave w alone") {
    VuRegs r = fresh();
    r.acc.w[3] = 0x77777777u;
    fmac_opmula(r, v4(ONE, TWO, THREE, 0xDEADu), v4(FOUR, FIVE, SIX, 0xBEEFu));
    // x = a.y*b.z = 2*6, y = a.z*b.x = 3*4, z = a.x*b.y = 1*5
    CHECK(r.acc.w[0] == TWELVE);
    CHECK(r.acc.w[1] == TWELVE);
    CHECK(r.acc.w[2] == FIVE);
    CHECK(r.acc.w[3] == 0x77777777u);
    CHECK(r.mac == 0);
    r.acc.w[0] = TWENTY;
    r.acc.w[1] = THIRTY;
    r.acc.w[2] = FORTY;
    set_vf(r, 7, 1, 1, 1, 0x4444u);
    fmac_opmsub(r, 7, v4(ONE, TWO, THREE, 0xDEADu), v4(FOUR, FIVE, SIX, 0xBEEFu));
    CHECK(vf_is(r, 7, EIGHT, EIGHTEEN, THIRTYFIVE, 0x4444u));
    // Cross product of (1,0,0) and (0,1,0) via OPMULA then OPMSUB = (0,0,1).
    fmac_opmula(r, v4(ONE, ZERO, ZERO, ZERO), v4(ZERO, ONE, ZERO, ZERO));
    fmac_opmsub(r, 8, v4(ZERO, ONE, ZERO, ZERO), v4(ONE, ZERO, ZERO, ZERO));
    CHECK(vf_is(r, 8, ZERO, ZERO, ONE, 0));
    CHECK(r.mac == (mac::z_bit(0) | mac::z_bit(1)));
}

TEST_CASE("VU alu: FTOI0/4/12/15 saturate, ITOF0/4/12/15 truncate") {
    VuRegs r = fresh();
    conv_ftoi(r, 1, v4(ONE, ONE, ONE, ONE), DXYZW, 0);
    CHECK(vf_is(r, 1, 1, 1, 1, 1));
    conv_ftoi(r, 1, v4(ONE, 0xBFC00000u, MAX, MIN), DXYZW, 4);  // 1.0, -1.5, MAX, -MAX
    CHECK(vf_is(r, 1, 16, 0xFFFFFFE8u, 0x7FFFFFFFu, 0x80000000u));
    conv_ftoi(r, 1, v4(ONE, HALF, ZERO, NEGZERO), DXYZW, 12);
    CHECK(vf_is(r, 1, 4096, 2048, 0, 0));
    conv_ftoi(r, 1, v4(ONE, TWO, 0x47000000u, 0xC7000000u), DXYZW, 15);  // 32768.0 * 2^15 = 2^30
    CHECK(vf_is(r, 1, 32768, 65536, 0x40000000u, 0xC0000000u));
    set_vf(r, 1, 7, 7, 7, 7);
    conv_ftoi(r, 1, v4(ONE, ONE, ONE, ONE), DY, 0);
    CHECK(vf_is(r, 1, 7, 1, 7, 7));

    conv_itof(r, 2, v4(0, 1, 0xFFFFFFFFu, 16), DXYZW, 0);
    CHECK(vf_is(r, 2, ZERO, ONE, NEGONE, 0x41800000u));
    conv_itof(r, 2, v4(16, 8, 0xFFFFFFF0u, 1), DXYZW, 4);
    CHECK(vf_is(r, 2, ONE, HALF, NEGONE, 0x3D800000u));
    conv_itof(r, 2, v4(4096, 0x7FFFFFFFu, 0x80000000u, 0), DXYZW, 12);
    CHECK(vf_is(r, 2, ONE, 0x48FFFFFFu, 0xC9000000u, ZERO));
    conv_itof(r, 2, v4(32768, 0x7FFFFFFFu, 0x80000000u, 0xFFFF8000u), DXYZW, 15);
    CHECK(vf_is(r, 2, ONE, 0x477FFFFFu, 0xC7800000u, NEGONE));
    CHECK(r.mac == 0);
}

TEST_CASE("VU alu: fdiv div/sqrt/rsqrt write Q and replace status I/D, sticky IS/DS accumulate") {
    VuRegs r = fresh();
    r.mac = 0x0F0Fu;
    fdiv_div(r, ps2float{ONE}, ps2float{ZERO});
    CHECK(r.q == MAX);
    CHECK(r.status == (stat::D | stat::DS));
    fdiv_div(r, ps2float{ZERO}, ps2float{ZERO});
    CHECK(r.q == MAX);
    CHECK(r.status == (stat::I | stat::DS | stat::IS));
    fdiv_div(r, ps2float{SIX}, ps2float{TWO});
    CHECK(r.q == THREE);
    CHECK(r.status == (stat::DS | stat::IS));  // current replaced, sticky kept
    r.status = 0;
    fdiv_sqrt(r, ps2float{0xC0800000u});  // sqrt(-4) = 2 with I
    CHECK(r.q == TWO);
    CHECK(r.status == (stat::I | stat::IS));
    fdiv_sqrt(r, ps2float{NEGZERO});
    CHECK(r.q == ZERO);
    CHECK(r.status == stat::IS);
    fdiv_rsqrt(r, ps2float{ONE}, ps2float{ZERO});
    CHECK(r.q == MAX);
    CHECK(r.status == (stat::D | stat::IS | stat::DS));
    fdiv_rsqrt(r, ps2float{ONE}, ps2float{0xC0800000u});  // 1/sqrt(|-4|)
    CHECK(r.q == HALF);
    CHECK(r.status == (stat::I | stat::IS | stat::DS));
    fdiv_rsqrt(r, ps2float{TWO}, ps2float{FOUR});
    CHECK(r.q == ONE);
    CHECK(r.status == (stat::IS | stat::DS));
    CHECK(r.mac == 0x0F0Fu);  // FDIV never touches MAC
    // FDIV leaves the FMAC status bits alone.
    r.status = stat::Z | stat::ZS;
    fdiv_div(r, ps2float{ONE}, ps2float{ZERO});
    CHECK(r.status == (stat::Z | stat::ZS | stat::D | stat::DS));
}

TEST_CASE("VU alu: CLIP shifts six new flags in and keeps 24 bits") {
    VuRegs r = fresh();
    // w = -1 -> |w| = 1: x = 2 > 1 (+x), y = -2 < -1 (-y), z = 0.5 inside.
    clip(r, v4(TWO, 0xC0000000u, HALF, 0), ps2float{NEGONE});
    CHECK(r.clip == 0x09u);
    // x = -2 (-x), y = 2 (+y), z = 3 (+z): bits 1, 2, 4.
    clip(r, v4(0xC0000000u, TWO, THREE, 0), ps2float{ONE});
    CHECK(r.clip == ((0x09u << 6) | 0x16u));
    // On the boundary (== |w|) nothing is set; -0 counts as inside.
    clip(r, v4(ONE, NEGONE, NEGZERO, 0), ps2float{ONE});
    CHECK(r.clip == ((0x09u << 12) | (0x16u << 6)));
    clip(r, v4(MAX, MIN, ZERO, 0), ps2float{ZERO});
    CHECK(r.clip == ((0x09u << 18) | (0x16u << 12) | 0x09u));
    clip(r, v4(ZERO, ZERO, ZERO, 0), ps2float{ZERO});
    CHECK(r.clip == ((0x16u << 18) | (0x09u << 6)));  // oldest shifted out
    CHECK((r.clip & ~0xFFFFFFu) == 0);
}

TEST_CASE("VU alu: R register: rinit/rxor keep 23 bits, rget builds [1.0, 2.0), rnext advances the LFSR") {
    VuRegs r = fresh();
    rinit(r, ps2float{0x3F8ABCDEu});
    CHECK(r.r == 0x0ABCDEu);
    rget(r, 1, DXYZW);
    CHECK(vf_is(r, 1, 0x3F8ABCDEu, 0x3F8ABCDEu, 0x3F8ABCDEu, 0x3F8ABCDEu));
    rxor(r, ps2float{0x3F800001u});
    CHECK(r.r == 0x0ABCDFu);
    rxor(r, ps2float{0xFFFFFFFFu});
    CHECK(r.r == (0x0ABCDFu ^ 0x7FFFFFu));
    set_vf(r, 2, 5, 5, 5, 5);
    rget(r, 2, DZ);
    CHECK(vf_is(r, 2, 5, 5, 0x3F800000u | (0x0ABCDFu ^ 0x7FFFFFu), 5));

    r.r = 1;
    rnext(r);
    CHECK(r.r == 2);
    r.r = 0x10;
    rnext(r);
    CHECK(r.r == 0x21);
    r.r = 0x400000;
    rnext(r);
    CHECK(r.r == 1);  // bit 22 feeds back, the shifted-out bit is dropped
    r.r = 0x400010;
    rnext(r);
    CHECK(r.r == 0x20);  // taps 4 and 22 both set cancel
    // The sequence never leaves 23 bits and (from a nonzero seed) never hits 0.
    r.r = 1;
    for (int i = 0; i < 10000; ++i) {
        rnext(r);
        REQUIRE((r.r & ~0x7FFFFFu) == 0);
        REQUIRE(r.r != 0);
    }
}

TEST_CASE("VU alu: update_mac_status bit layout and sticky accumulation") {
    VuRegs r = fresh();
    const u8 flags[4] = {static_cast<u8>(ps2f::Z), static_cast<u8>(ps2f::S), static_cast<u8>(ps2f::U | ps2f::Z),
                         static_cast<u8>(ps2f::O)};
    update_mac_status(r, flags, DXYZW);
    CHECK(r.mac == ((1u << 3) | (1u << 6) | ((1u << 9) | (1u << 1)) | (1u << 12)));
    CHECK(r.status == 0x3CFu);
    const u8 none[4] = {0, 0, 0, 0};
    update_mac_status(r, none, DXYZW);
    CHECK(r.mac == 0);
    CHECK(r.status == 0x3C0u);
    update_mac_status(r, flags, DW);
    CHECK(r.mac == (1u << 12));
    CHECK(r.status == (0x3C0u | stat::O));
    // FDIV bits (4, 5, 10, 11) are not touched by the FMAC update.
    r.status |= stat::I | stat::IS;
    update_mac_status(r, none, DXYZW);
    CHECK(r.status == (0x3C0u | stat::I | stat::IS));
}

TEST_CASE("VU alu: vf0 is immutable through every writer") {
    VuRegs r = fresh();
    fmac_add(r, 0, v4(ONE, ONE, ONE, ONE), v4(ONE, ONE, ONE, ONE), DXYZW);
    fmac_max(r, 0, v4(ONE, ONE, ONE, ONE), v4(ONE, ONE, ONE, ONE), DXYZW);
    conv_ftoi(r, 0, v4(ONE, ONE, ONE, ONE), DXYZW, 0);
    conv_itof(r, 0, v4(1, 1, 1, 1), DXYZW, 0);
    move(r, 0, v4(ONE, ONE, ONE, ONE), DXYZW);
    mr32(r, 0, v4(ONE, ONE, ONE, ONE), DXYZW);
    rget(r, 0, DXYZW);
    fmac_abs(r, 0, v4(NEGONE, NEGONE, NEGONE, NEGONE), DXYZW);
    fmac_opmsub(r, 0, v4(ONE, ONE, ONE, ONE), v4(ONE, ONE, ONE, ONE));
    CHECK(vf_is(r, 0, 0, 0, 0, kVf0W));
    // The flags are still updated by an FMAC op targeting vf0 (0 - 1*1 = -1 in x, y, z).
    CHECK(r.mac == (mac::s_bit(0) | mac::s_bit(1) | mac::s_bit(2)));
}
