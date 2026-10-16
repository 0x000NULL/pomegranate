// VU lower micro instructions (M5, lane O; contract in vu_ops.h).
//
// exec_lower never writes the register file: it reads the registers as the
// pair sees them and describes its effects in a LowerOut that the core
// commits after the upper op (stores go straight to vu.store_q).
//
// Conventions (ps2tek "VU Instruction Format and Decoding", ps2autotests
// tests/vu/assemble; TODO(verify) where marked):
//   - VI registers are 16 bits; arithmetic wraps; writes to vi0 are dropped
//     (no vi_write is reported).
//   - Addresses are quadword indices: LQ/SQ/ILW/ISW use vi[is] + imm11,
//     LQI/SQI/ILWR/ISWR vi, LQD/SQD vi - 1 (the decremented value is also
//     the register result). The 16-bit sum is handed to vu.load_q/store_q,
//     which apply the unit's wrap and the VU0 -> VU1 register window.
//   - ILW/ILWR read the low 16 bits of the first lane selected by dest (x
//     first); ISW/ISWR write vi zero-extended to every selected lane.
//   - Branch targets and link values are pair indices: B/BAL/IB* jump to
//     pc + 1 + imm11, JR/JALR to vi[is]; BAL/JALR link = pc + 2 (the pair
//     after the delay slot). JALR reads its target before the link is
//     written (branch.expected: "JALR same regs" jumps to the old value).
//     The core masks the target to the micro memory size.
//   - Conditional branches (IBEQ/IBNE/IBLTZ/IBGTZ/IBLEZ/IBGEZ) read their
//     VI operands through vu.branch_vi(): a register written by an integer
//     calculation op (IADD/ISUB/IADDI/IADDIU/ISUBIU/IAND/IOR) or MTIR in
//     the pair issued just before still reads its old value. JR/JALR read vi
//     directly (branch.expected "JALR diff regs": IADDI vi1, 6 then JALR vi1
//     jumps to 6). Rule and scope in vu.cpp's header.
//   - Flag readers see vu.flags_visible(): FSAND/FSOR vi = status op imm12,
//     FSEQ vi = (status == imm12); FMAND/FMOR vi = mac op vi[is], FMEQ vi =
//     (mac == vi[is]); FCAND vi1 = (clip & imm24) != 0, FCEQ vi1 = (clip ==
//     imm24), FCOR vi1 = ((clip | imm24) == 0xFFFFFF); FCGET vi = clip &
//     0xFFF. FSSET: status_value = imm12 & 0xFC0 (the core replaces the
//     sticky bits and keeps the current ones). FCSET: clip_value = imm24.
//   - FDIV (DIV/SQRT/RSQRT) is computed at issue through vu_alu on a
//     scratch VuRegs; q_status carries the op's current I/D bits (stat::I /
//     stat::D, bits 4..5 only): the core replaces status I/D with them and
//     ORs them into IS/DS when Q lands.
//   - XGKICK and the EFU ops exist only on VU1; on VU0 they are reported
//     invalid (TODO(verify): the hardware behaviour is undocumented).
//   - XTOP / XITOP read the VIF's TOP / ITOP (10 bits, ps2tek VIF ITOP).
#include <bit>
#include <cmath>
#include <cstdio>

#include "common/ps2float.h"
#include "vu/vu.h"
#include "vu/vu_alu.h"
#include "vu/vu_ops.h"
#include "vu/vu_ops_decode.h"

namespace ps2::vu {

// --- EFU (VU1) ----------------------------------------------------------------------------
//
// P results of the elementary function unit. Latencies: ps2tek "EFU
// Pipeline" table. ps2tek documents no EFU algorithm, so every model below
// was DERIVED from the hardware-recorded ps2autotests vu/lower/efu.expected
// (208 rows; the scalar forms read the z lane there) and is TODO(verify)
// beyond those rows. Everything is integer arithmetic on ps2float bit
// patterns (ps2f::add/mul/div plus two private helpers below):
//   - ESUM  = ((x + y) + z) + w, ESADD = (x*x + y*y) + z*z, both plain
//     truncating ps2float ops (16/16 rows each).
//   - The reciprocal and square-root units are NOT truncating: the rows are
//     reproduced by "exact result + a fixed fraction of an ulp, then
//     truncate", with a per-op fraction (in 1/256 ulp): ERCPR 1/x +212,
//     ERSADD 1/ESADD +128, ESQRT sqrt|x| +48, ELENG sqrt(ESADD) +96,
//     ERSQRT = 1/ESQRT +64, ERLENG = 1/ELENG +64. These are fitted
//     intervals, not a known algorithm (the hardware units are iterative
//     approximations); 1/x of +-0 is +-MAX, of a result below 2^-126 is 0.
//     ERLENG 3pi/2 is one ulp low (15/16); the others are 16/16.
//   - ESIN(x) = c1*x + c3*x^3 + c5*x^5 + c7*x^7 + c9*x^9, powers by x^2
//     steps, terms summed in order, all truncating (the same structure
//     reproduces the MAX / 2^128 / -6.3e18 rows, where the powers clamp to
//     MAX). Coefficients: a fit to the rows; 10/16 exact.
//   - EATAN(x) = pi/4 + sum a_k t^(2k+1) (k = 0..7), t = (x - 1) / (x + 1)
//     (a truncating ps2f::div); EATANxy / EATANxz use t = (y - x) / (y + x)
//     and (z - x) / (z + x). Same summation order as ESIN. Coefficients: a
//     least-squares fit of atan on [-1, 1], then tuned to the rows. EATANxy
//     and EATANxz 16/16 (including the 0/0 rows), EATAN 11/16: x = 0 gives
//     2^-23 where the hardware has 0x33E60000 (not a multiple of the ulp of
//     pi/4, so the hardware's last add is wider than a ps2float add), and
//     x = 3pi/2 is one ulp high.
//   - EEXP(x) = exp(-x) = 1 / p(x)^4 with p = 1 + x*(e1 + x*(e2 + ... e6))
//     (Horner, truncating), p^4 = (p*p)*(p*p), and a round-to-nearest
//     reciprocal (+128). 15/16: pi/2 is 8 ulps high.
namespace efu {

struct Result {
    u32 value = 0;
    unsigned latency = 0;
};

inline constexpr unsigned kLatAtan = 54, kLatExp = 44, kLatEleng = 18, kLatErcpr = 12, kLatErleng = 24,
                          kLatErsadd = 18, kLatErsqrt = 18, kLatEsadd = 11, kLatEsin = 29, kLatEsqrt = 12,
                          kLatEsum = 12;

namespace {

using u128i = unsigned __int128;

constexpr u32 kOne = ps2f::kOne;
constexpr u32 kMag = 0x7FFFFFFFu;
/// Rounding fractions, in 1/256 ulp (see the section comment).
constexpr u32 kBiasErcpr = 212, kBiasErsadd = 128, kBiasEsqrt = 48, kBiasEleng = 96, kBiasRcp2 = 64,
              kBiasEexp = 128;

constexpr u32 kSin[5] = {0x3F7FFFFCu, 0xBE2AAA90u, 0x3C0886E3u, 0xB94FAFFDu, 0x362E9843u};
constexpr u32 kAtan[8] = {0x3F7FFFF8u, 0xBEAAA61Fu, 0x3E4C40B4u, 0xBE0E6CB3u,
                          0x3DC57945u, 0xBD65056Bu, 0x3CB31B83u, 0xBB84DE33u};
constexpr u32 kPiOver4 = 0x3F490FDAu;
constexpr u32 kExp[6] = {0x3E7FFF9Du, 0x3D0007B5u, 0x3B29D59Eu, 0x39340344u, 0x36B41DE1u, 0x353B7AF6u};

u32 fadd(u32 a, u32 b) { return ps2f::add(ps2float{a}, ps2float{b}).v.bits; }
u32 fmul(u32 a, u32 b) { return ps2f::mul(ps2float{a}, ps2float{b}).v.bits; }
u32 fdiv(u32 a, u32 b) { return ps2f::div(ps2float{a}, ps2float{b}).v.bits; }

/// The index of v's highest set bit, -1 for 0.
int top_bit(u128i v) {
    const u64 hi = static_cast<u64>(v >> 64), lo = static_cast<u64>(v);
    if (hi) return 127 - std::countl_zero(hi);
    return lo ? 63 - std::countl_zero(lo) : -1;
}

/// floor(sqrt(n)) for n < 2^126 (M12 S5: the bit-pair loop it replaces is
/// kept in vu_ops_test as the oracle). The host double only seeds it: its
/// error is under one, and the two loops make the integer result exact.
u128i isqrt(u128i n) {
    u128i x = static_cast<u128i>(std::sqrt(static_cast<double>(n)));
    while (x * x > n) --x;
    while ((x + 1) * (x + 1) <= n) ++x;
    return x;
}

/// mag * 2^scale (mag > 0) plus bias/256 ulp, truncated to a ps2float
/// (>= 2^129 clamps to signed MAX, < 2^-126 flushes to signed zero).
u32 make_biased(bool neg, u128i mag, s64 scale, u32 bias) {
    constexpr int kGuard = 16;
    const int p = top_bit(mag);
    u128i m = (p >= 23 + kGuard) ? (mag >> (p - 23 - kGuard)) : (mag << (23 + kGuard - p));
    s64 unbiased = static_cast<s64>(p) + scale;
    m += u128i{bias} << (kGuard - 8);
    if (m >> (24 + kGuard)) {
        m >>= 1;
        ++unbiased;
    }
    const u32 sign = neg ? ps2f::kSignBit : 0u;
    const s64 biased = unbiased + 127;
    if (biased >= 256) return sign | kMag;
    if (biased <= 0) return sign;
    return sign | (static_cast<u32>(biased) << 23) | (static_cast<u32>(m >> kGuard) & 0x7FFFFFu);
}

/// 1/x with the EFU rounding; 1/(+-0) = +-MAX.
u32 rcp(u32 x, u32 bias) {
    const bool neg = (x & ps2f::kSignBit) != 0;
    const u32 e = (x >> 23) & 0xFFu;
    if (e == 0) return (neg ? ps2f::kSignBit : 0u) | kMag;
    const u32 m = (x & 0x7FFFFFu) | 0x800000u;
    // 1/(m * 2^(e-150)) = (2^64 / m) * 2^(150 - e - 64)
    const u128i q = (u128i{1} << 64) / m;
    return make_biased(neg, q, 150 - static_cast<s64>(e) - 64, bias);
}

/// sqrt(|x|) with the EFU rounding.
u32 sqrt_abs(u32 x, u32 bias) {
    const u32 e = (x >> 23) & 0xFFu;
    if (e == 0) return 0;
    u128i m = (x & 0x7FFFFFu) | 0x800000u;
    s64 E = static_cast<s64>(e) - 150;
    if (E & 1) {
        m <<= 1;
        E -= 1;
    }
    return make_biased(false, isqrt(m << 64), (E - 64) / 2, bias);
}

u32 sum_sq(const Vec4& v) {
    return fadd(fadd(fmul(v.c[0].bits, v.c[0].bits), fmul(v.c[1].bits, v.c[1].bits)),
                fmul(v.c[2].bits, v.c[2].bits));
}

/// c[0]*t + c[1]*t^3 + ... (powers by t^2 steps, summed in order).
template <unsigned N>
u32 odd_series(const u32 (&c)[N], u32 t) {
    const u32 t2 = fmul(t, t);
    u32 p = t;
    u32 s = fmul(c[0], t);
    for (unsigned k = 1; k < N; ++k) {
        p = fmul(p, t2);
        s = fadd(s, fmul(c[k], p));
    }
    return s;
}

u32 atan_of_t(u32 t) { return fadd(odd_series(kAtan, t), kPiOver4); }

}  // namespace

Result esum(const Vec4& v) {
    return {fadd(fadd(fadd(v.c[0].bits, v.c[1].bits), v.c[2].bits), v.c[3].bits), kLatEsum};
}
Result esadd(const Vec4& v) { return {sum_sq(v), kLatEsadd}; }
Result ersadd(const Vec4& v) { return {rcp(sum_sq(v), kBiasErsadd), kLatErsadd}; }
Result eleng(const Vec4& v) { return {sqrt_abs(sum_sq(v), kBiasEleng), kLatEleng}; }
Result erleng(const Vec4& v) { return {rcp(sqrt_abs(sum_sq(v), kBiasEleng), kBiasRcp2), kLatErleng}; }
Result esqrt(ps2float x) { return {sqrt_abs(x.bits, kBiasEsqrt), kLatEsqrt}; }
Result ersqrt(ps2float x) { return {rcp(sqrt_abs(x.bits, kBiasEsqrt), kBiasRcp2), kLatErsqrt}; }
Result ercpr(ps2float x) { return {rcp(x.bits, kBiasErcpr), kLatErcpr}; }
Result esin(ps2float x) { return {odd_series(kSin, x.bits), kLatEsin}; }
Result eatan(ps2float x) {
    const u32 t = fdiv(fadd(x.bits, kOne | ps2f::kSignBit), fadd(x.bits, kOne));
    return {atan_of_t(t), kLatAtan};
}
/// atan(y / x) for EATANxy (y, x) and EATANxz (z, x).
Result eatan2(ps2float y, ps2float x) {
    const u32 t = fdiv(fadd(y.bits, x.bits ^ ps2f::kSignBit), fadd(y.bits, x.bits));
    return {atan_of_t(t), kLatAtan};
}
Result eexp(ps2float x) {
    u32 s = kExp[5];
    for (unsigned k = 5; k-- > 0;) s = fadd(kExp[k], fmul(s, x.bits));
    const u32 p = fadd(kOne, fmul(s, x.bits));
    const u32 p2 = fmul(p, p);
    return {rcp(fmul(p2, p2), kBiasEexp), kLatExp};
}

}  // namespace efu

namespace {

namespace lo = dec::lo;

constexpr u32 vf_bit(unsigned n) { return n ? (1u << (n & 31u)) : 0u; }

u128 to_u128(const Vec4& v) {
    u128 q{};
    for (unsigned c = 0; c < 4; ++c) q.w[c] = v.c[c].bits;
    return q;
}

void set_vi(LowerOut& out, unsigned vi, u32 value) {
    vi &= 15u;
    if (vi == 0) return;
    out.vi_write = true;
    out.vi = vi;
    out.vi_value = static_cast<u16>(value & 0xFFFFu);
}

/// An integer calculation result (see LowerOut::int_alu).
void set_vi_alu(LowerOut& out, unsigned vi, u32 value) {
    set_vi(out, vi, value);
    out.int_alu = out.vi_write;
}

void set_vf(LowerOut& out, unsigned vf, const u128& value, unsigned dest) {
    vf &= 31u;
    if (vf == 0 || dest == 0) return;
    out.vf_write = true;
    out.vf = vf;
    out.dest = dest;
    out.vf_value = value;
}

void branch_to(LowerOut& out, u32 target) {
    out.branch = true;
    out.target = target;
}

/// The lane ILW/ILWR read: the first set dest bit from x.
unsigned first_lane(unsigned dest) {
    for (unsigned c = 0; c < 4; ++c)
        if (dest_has(dest, c)) return c;
    return 0;
}

u128 splat_u128(u32 v) {
    u128 q{};
    for (unsigned c = 0; c < 4; ++c) q.w[c] = v;
    return q;
}

u32 qaddr(u32 base, s32 off) { return (base + static_cast<u32>(off)) & 0xFFFFu; }

/// Which VF registers a lower word reads (for the hazard stall).
u32 lower_vf_reads(u32 w) {
    const u32 op7 = dec::op7(w);
    if (op7 == lo::SQ) return vf_bit(dec::fs(w));
    if (op7 != lo::SPECIAL) return 0;
    const u32 o6 = dec::op6(w);
    if (o6 < 0x3Cu) return 0;
    switch (dec::op11(w)) {
        case lo::MOVE:
        case lo::MR32:
        case lo::SQI:
        case lo::SQD:
        case lo::MTIR:
        case lo::RINIT:
        case lo::RXOR:
        case lo::ESADD:
        case lo::ERSADD:
        case lo::ELENG:
        case lo::ERLENG:
        case lo::EATANxy:
        case lo::EATANxz:
        case lo::ESUM:
        case lo::ESQRT:
        case lo::ERSQRT:
        case lo::ERCPR:
        case lo::ESIN:
        case lo::EATAN:
        case lo::EEXP: return vf_bit(dec::fs(w));
        case lo::DIV:
        case lo::RSQRT: return vf_bit(dec::fs(w)) | vf_bit(dec::ft(w));
        case lo::SQRT: return vf_bit(dec::ft(w));
        default: return 0;
    }
}

void exec_fdiv(Vu& vu, u32 w, LowerOut& out, u32 op) {
    // M12 S5: computed without a copy of the register file.
    const VuRegs& r = vu.regs();
    const ps2float a = read_vf(r, dec::fs(w)).c[dec::fsf(w)];
    const ps2float b = read_vf(r, dec::ft(w)).c[dec::ftf(w)];
    unsigned lat = kDivLatency;
    FdivValue v;
    switch (op) {
        case lo::DIV: v = fdiv_div_value(a, b); break;
        case lo::SQRT:
            v = fdiv_sqrt_value(b);
            lat = kSqrtLatency;
            break;
        default:
            v = fdiv_rsqrt_value(a, b);
            lat = kRsqrtLatency;
            break;
    }
    out.q_start = true;
    out.q_value = v.q;
    out.q_status = v.cur;
    out.q_latency = lat;
}

void exec_efu(Vu& vu, u32 w, LowerOut& out, u32 op) {
    if (vu.index() != 1) {
        out.invalid = true;
        return;
    }
    const Vec4 fs = read_vf(vu.regs(), dec::fs(w));
    const ps2float s = fs.c[dec::fsf(w)];
    efu::Result res{};
    switch (op) {
        case lo::ESADD: res = efu::esadd(fs); break;
        case lo::ERSADD: res = efu::ersadd(fs); break;
        case lo::ELENG: res = efu::eleng(fs); break;
        case lo::ERLENG: res = efu::erleng(fs); break;
        case lo::ESUM: res = efu::esum(fs); break;
        case lo::EATANxy: res = efu::eatan2(fs.c[1], fs.c[0]); break;
        case lo::EATANxz: res = efu::eatan2(fs.c[2], fs.c[0]); break;
        case lo::ESQRT: res = efu::esqrt(s); break;
        case lo::ERSQRT: res = efu::ersqrt(s); break;
        case lo::ERCPR: res = efu::ercpr(s); break;
        case lo::ESIN: res = efu::esin(s); break;
        case lo::EATAN: res = efu::eatan(s); break;
        default: res = efu::eexp(s); break;
    }
    out.p_start = true;
    out.p_value = res.value;
    out.p_latency = res.latency;
}

void exec_special(Vu& vu, u32 w, LowerOut& out) {
    const VuRegs& r = vu.regs();
    const u32 o6 = dec::op6(w);
    const unsigned it = dec::it(w), is = dec::is(w), id = dec::id(w);
    switch (o6) {
        case lo::IADD: set_vi_alu(out, id, static_cast<u32>(r.vi[is]) + r.vi[it]); return;
        case lo::ISUB: set_vi_alu(out, id, static_cast<u32>(r.vi[is]) - r.vi[it]); return;
        case lo::IADDI: set_vi_alu(out, it, static_cast<u32>(r.vi[is]) + static_cast<u32>(dec::imm5(w))); return;
        case lo::IAND: set_vi_alu(out, id, static_cast<u32>(r.vi[is] & r.vi[it])); return;
        case lo::IOR: set_vi_alu(out, id, static_cast<u32>(r.vi[is] | r.vi[it])); return;
        default: break;
    }
    if (o6 < 0x3Cu) {
        out.invalid = true;
        return;
    }
    const u32 op = dec::op11(w);
    const unsigned dest = dec::dest(w);
    const unsigned ftn = dec::ft(w), fsn = dec::fs(w);
    switch (op) {
        case lo::MOVE: set_vf(out, ftn, to_u128(read_vf(r, fsn)), dest); return;
        case lo::MR32: {
            const Vec4 a = read_vf(r, fsn);
            set_vf(out, ftn, to_u128(Vec4{{a.c[1], a.c[2], a.c[3], a.c[0]}}), dest);
            return;
        }
        case lo::LQI:
            set_vf(out, ftn, vu.load_q(r.vi[is]), dest);
            set_vi(out, is, r.vi[is] + 1u);
            return;
        case lo::LQD: {
            const u32 a = (r.vi[is] - 1u) & 0xFFFFu;
            set_vf(out, ftn, vu.load_q(a), dest);
            set_vi(out, is, a);
            return;
        }
        case lo::SQI:
            vu.store_q(r.vi[it], to_u128(read_vf(r, fsn)), dest);
            set_vi(out, it, r.vi[it] + 1u);
            return;
        case lo::SQD: {
            const u32 a = (r.vi[it] - 1u) & 0xFFFFu;
            vu.store_q(a, to_u128(read_vf(r, fsn)), dest);
            set_vi(out, it, a);
            return;
        }
        case lo::DIV:
        case lo::SQRT:
        case lo::RSQRT: exec_fdiv(vu, w, out, op); return;
        case lo::WAITQ: out.wait_q = true; return;
        case lo::WAITP: out.wait_p = true; return;
        case lo::MTIR: set_vi_alu(out, it, read_vf(r, fsn).c[dec::fsf(w)].bits); return;
        case lo::MFIR: {
            const u32 v = static_cast<u32>(static_cast<s32>(static_cast<s16>(r.vi[is])));
            set_vf(out, ftn, to_u128(splat(v)), dest);
            return;
        }
        case lo::ILWR: set_vi(out, it, vu.load_q(r.vi[is]).w[first_lane(dest)]); return;
        case lo::ISWR: {
            const u32 v = r.vi[it];
            vu.store_q(r.vi[is], splat_u128(v), dest);
            return;
        }
        case lo::RNEXT: {
            const u32 nr = rnext_value(r.r);
            out.r_write = true;
            out.r_value = nr;
            set_vf(out, ftn, splat_u128(rget_value(nr)), dest);
            return;
        }
        case lo::RGET: set_vf(out, ftn, splat_u128(rget_value(r.r)), dest); return;
        case lo::RINIT:
        case lo::RXOR: {
            const ps2float x = read_vf(r, fsn).c[dec::fsf(w)];
            out.r_write = true;
            out.r_value = op == lo::RINIT ? rinit_value(x) : rxor_value(r.r, x);
            return;
        }
        case lo::MFP: set_vf(out, ftn, to_u128(splat(vu.p_visible())), dest); return;
        case lo::XTOP: set_vi(out, it, vu.vif_top() & 0x3FFu); return;
        case lo::XITOP: set_vi(out, it, vu.vif_itop() & 0x3FFu); return;
        case lo::XGKICK:
            if (vu.index() != 1) {
                out.invalid = true;
                return;
            }
            out.xgkick = true;
            out.xgkick_qaddr = r.vi[is];
            return;
        case lo::ESADD:
        case lo::ERSADD:
        case lo::ELENG:
        case lo::ERLENG:
        case lo::EATANxy:
        case lo::EATANxz:
        case lo::ESUM:
        case lo::ESQRT:
        case lo::ERSQRT:
        case lo::ERCPR:
        case lo::ESIN:
        case lo::EATAN:
        case lo::EEXP: exec_efu(vu, w, out, op); return;
        default: out.invalid = true; return;
    }
}

bool branch_cond(u32 op7, s16 s, s16 t) {
    switch (op7) {
        case lo::IBEQ: return s == t;
        case lo::IBNE: return s != t;
        case lo::IBLTZ: return s < 0;
        case lo::IBGTZ: return s > 0;
        case lo::IBLEZ: return s <= 0;
        default: return s >= 0;  // IBGEZ
    }
}

}  // namespace

OpRegs lower_regs(u32 w) {
    OpRegs o{};
    o.vf_read = lower_vf_reads(w);
    return o;
}

bool lower_is_nop(u32 w) {
    if (dec::op7(w) != lo::SPECIAL || dec::op6(w) < 0x3Cu) return false;
    const u32 op = dec::op11(w);
    // MOVE / MR32 only write ft's dest lanes (set_vf drops vf0 and dest 0).
    return (op == lo::MOVE || op == lo::MR32) && (dec::ft(w) == 0 || dec::dest(w) == 0);
}

void exec_lower(Vu& vu, u32 w, LowerOut& out) {
    const VuRegs& r = vu.regs();
    const u32 op7 = dec::op7(w);
    const unsigned it = dec::it(w), is = dec::is(w);
    const unsigned dest = dec::dest(w);
    const FlagSnapshot f = (op7 >= lo::FCEQ && op7 <= lo::FCGET) ? vu.flags_visible() : FlagSnapshot{};
    switch (op7) {
        case lo::SPECIAL: exec_special(vu, w, out); return;
        case lo::LQ: set_vf(out, dec::ft(w), vu.load_q(qaddr(r.vi[is], dec::imm11(w))), dest); return;
        case lo::SQ:
            vu.store_q(qaddr(r.vi[it], dec::imm11(w)), to_u128(read_vf(r, dec::fs(w))), dest);
            return;
        case lo::ILW:
            set_vi(out, it, vu.load_q(qaddr(r.vi[is], dec::imm11(w))).w[first_lane(dest)]);
            return;
        case lo::ISW: {
            const u32 v = r.vi[it];
            vu.store_q(qaddr(r.vi[is], dec::imm11(w)), splat_u128(v), dest);
            return;
        }
        case lo::IADDIU: set_vi_alu(out, it, r.vi[is] + dec::imm15(w)); return;
        case lo::ISUBIU: set_vi_alu(out, it, r.vi[is] - dec::imm15(w)); return;
        case lo::FCEQ: set_vi(out, 1, (f.clip & 0xFFFFFFu) == dec::imm24(w) ? 1u : 0u); return;
        case lo::FCSET:
            out.clip_write = true;
            out.clip_value = dec::imm24(w);
            return;
        case lo::FCAND: set_vi(out, 1, (f.clip & dec::imm24(w)) != 0 ? 1u : 0u); return;
        case lo::FCOR: set_vi(out, 1, ((f.clip | dec::imm24(w)) & 0xFFFFFFu) == 0xFFFFFFu ? 1u : 0u); return;
        case lo::FSEQ: set_vi(out, it, (f.status & 0xFFFu) == dec::imm12(w) ? 1u : 0u); return;
        case lo::FSSET:
            out.status_write = true;
            out.status_value = dec::imm12(w) & stat::STICKY_MASK;
            return;
        case lo::FSAND: set_vi(out, it, f.status & dec::imm12(w)); return;
        case lo::FSOR: set_vi(out, it, (f.status & 0xFFFu) | dec::imm12(w)); return;
        case lo::FMEQ: set_vi(out, it, (f.mac & 0xFFFFu) == r.vi[is] ? 1u : 0u); return;
        case lo::FMAND: set_vi(out, it, f.mac & r.vi[is]); return;
        case lo::FMOR: set_vi(out, it, (f.mac & 0xFFFFu) | r.vi[is]); return;
        case lo::FCGET: set_vi(out, it, f.clip & 0xFFFu); return;
        case lo::B: branch_to(out, vu.pc() + 1u + static_cast<u32>(dec::imm11(w))); return;
        case lo::BAL:
            branch_to(out, vu.pc() + 1u + static_cast<u32>(dec::imm11(w)));
            set_vi(out, it, vu.pc() + 2u);
            return;
        case lo::JR: branch_to(out, r.vi[is]); return;
        case lo::JALR:
            branch_to(out, r.vi[is]);
            set_vi(out, it, vu.pc() + 2u);
            return;
        case lo::IBEQ:
        case lo::IBNE:
        case lo::IBLTZ:
        case lo::IBGTZ:
        case lo::IBLEZ:
        case lo::IBGEZ:
            if (branch_cond(op7, static_cast<s16>(vu.branch_vi(is)), static_cast<s16>(vu.branch_vi(it))))
                branch_to(out, vu.pc() + 1u + static_cast<u32>(dec::imm11(w)));
            return;
        default: out.invalid = true; return;
    }
}

// --- disassembly -------------------------------------------------------------------------

namespace {

void dest_str(unsigned dest, char out[5]) {
    unsigned n = 0;
    for (unsigned c = 0; c < 4; ++c)
        if (dest_has(dest, c)) out[n++] = "xyzw"[c];
    out[n] = 0;
}

const char* special_name(u32 op) {
    switch (op) {
        case lo::MOVE: return "move";
        case lo::MR32: return "mr32";
        case lo::LQI: return "lqi";
        case lo::SQI: return "sqi";
        case lo::LQD: return "lqd";
        case lo::SQD: return "sqd";
        case lo::DIV: return "div";
        case lo::SQRT: return "sqrt";
        case lo::RSQRT: return "rsqrt";
        case lo::WAITQ: return "waitq";
        case lo::MTIR: return "mtir";
        case lo::MFIR: return "mfir";
        case lo::ILWR: return "ilwr";
        case lo::ISWR: return "iswr";
        case lo::RNEXT: return "rnext";
        case lo::RGET: return "rget";
        case lo::RINIT: return "rinit";
        case lo::RXOR: return "rxor";
        case lo::MFP: return "mfp";
        case lo::XTOP: return "xtop";
        case lo::XITOP: return "xitop";
        case lo::XGKICK: return "xgkick";
        case lo::ESADD: return "esadd";
        case lo::ERSADD: return "ersadd";
        case lo::ELENG: return "eleng";
        case lo::ERLENG: return "erleng";
        case lo::EATANxy: return "eatanxy";
        case lo::EATANxz: return "eatanxz";
        case lo::ESUM: return "esum";
        case lo::ESQRT: return "esqrt";
        case lo::ERSQRT: return "ersqrt";
        case lo::ERCPR: return "ercpr";
        case lo::WAITP: return "waitp";
        case lo::ESIN: return "esin";
        case lo::EATAN: return "eatan";
        case lo::EEXP: return "eexp";
        default: return nullptr;
    }
}

void disasm_special(u32 w, char* buf, unsigned n) {
    const u32 o6 = dec::op6(w);
    const unsigned it = dec::it(w), is = dec::is(w), id = dec::id(w);
    const unsigned ft = dec::ft(w), fs = dec::fs(w);
    switch (o6) {
        case lo::IADD: std::snprintf(buf, n, "iadd vi%u, vi%u, vi%u", id, is, it); return;
        case lo::ISUB: std::snprintf(buf, n, "isub vi%u, vi%u, vi%u", id, is, it); return;
        case lo::IADDI: std::snprintf(buf, n, "iaddi vi%u, vi%u, %d", it, is, dec::imm5(w)); return;
        case lo::IAND: std::snprintf(buf, n, "iand vi%u, vi%u, vi%u", id, is, it); return;
        case lo::IOR: std::snprintf(buf, n, "ior vi%u, vi%u, vi%u", id, is, it); return;
        default: break;
    }
    const u32 op = dec::op11(w);
    const char* name = (o6 >= 0x3Cu) ? special_name(op) : nullptr;
    if (!name) {
        std::snprintf(buf, n, "lower? %08x", w);
        return;
    }
    char d[5];
    dest_str(dec::dest(w), d);
    const char fsf = "xyzw"[dec::fsf(w)], ftf = "xyzw"[dec::ftf(w)];
    switch (op) {
        case lo::MOVE:
        case lo::MR32: std::snprintf(buf, n, "%s.%s vf%u, vf%u", name, d, ft, fs); return;
        case lo::LQI: std::snprintf(buf, n, "lqi.%s vf%u, (vi%u++)", d, ft, is); return;
        case lo::LQD: std::snprintf(buf, n, "lqd.%s vf%u, (--vi%u)", d, ft, is); return;
        case lo::SQI: std::snprintf(buf, n, "sqi.%s vf%u, (vi%u++)", d, fs, it); return;
        case lo::SQD: std::snprintf(buf, n, "sqd.%s vf%u, (--vi%u)", d, fs, it); return;
        case lo::DIV:
        case lo::RSQRT: std::snprintf(buf, n, "%s q, vf%u%c, vf%u%c", name, fs, fsf, ft, ftf); return;
        case lo::SQRT: std::snprintf(buf, n, "sqrt q, vf%u%c", ft, ftf); return;
        case lo::MTIR: std::snprintf(buf, n, "mtir vi%u, vf%u%c", it, fs, fsf); return;
        case lo::MFIR: std::snprintf(buf, n, "mfir.%s vf%u, vi%u", d, ft, is); return;
        case lo::ILWR: std::snprintf(buf, n, "ilwr.%s vi%u, (vi%u)", d, it, is); return;
        case lo::ISWR: std::snprintf(buf, n, "iswr.%s vi%u, (vi%u)", d, it, is); return;
        case lo::RNEXT:
        case lo::RGET: std::snprintf(buf, n, "%s.%s vf%u, r", name, d, ft); return;
        case lo::RINIT:
        case lo::RXOR: std::snprintf(buf, n, "%s r, vf%u%c", name, fs, fsf); return;
        case lo::MFP: std::snprintf(buf, n, "mfp.%s vf%u, p", d, ft); return;
        case lo::XTOP:
        case lo::XITOP: std::snprintf(buf, n, "%s vi%u", name, it); return;
        case lo::XGKICK: std::snprintf(buf, n, "xgkick vi%u", is); return;
        case lo::WAITQ:
        case lo::WAITP: std::snprintf(buf, n, "%s", name); return;
        case lo::ESQRT:
        case lo::ERSQRT:
        case lo::ERCPR:
        case lo::ESIN:
        case lo::EATAN:
        case lo::EEXP: std::snprintf(buf, n, "%s p, vf%u%c", name, fs, fsf); return;
        default: std::snprintf(buf, n, "%s p, vf%u", name, fs); return;
    }
}

}  // namespace

void disasm_lower(u32 w, char* buf, unsigned n) {
    if (!buf || n == 0) return;
    const u32 op7 = dec::op7(w);
    const unsigned it = dec::it(w), is = dec::is(w), ft = dec::ft(w), fs = dec::fs(w);
    char d[5];
    dest_str(dec::dest(w), d);
    const s32 off = dec::imm11(w);
    switch (op7) {
        case lo::SPECIAL: disasm_special(w, buf, n); return;
        case lo::LQ: std::snprintf(buf, n, "lq.%s vf%u, %d(vi%u)", d, ft, off, is); return;
        case lo::SQ: std::snprintf(buf, n, "sq.%s vf%u, %d(vi%u)", d, fs, off, it); return;
        case lo::ILW: std::snprintf(buf, n, "ilw.%s vi%u, %d(vi%u)", d, it, off, is); return;
        case lo::ISW: std::snprintf(buf, n, "isw.%s vi%u, %d(vi%u)", d, it, off, is); return;
        case lo::IADDIU: std::snprintf(buf, n, "iaddiu vi%u, vi%u, 0x%x", it, is, dec::imm15(w)); return;
        case lo::ISUBIU: std::snprintf(buf, n, "isubiu vi%u, vi%u, 0x%x", it, is, dec::imm15(w)); return;
        case lo::FCEQ: std::snprintf(buf, n, "fceq vi1, 0x%06x", dec::imm24(w)); return;
        case lo::FCSET: std::snprintf(buf, n, "fcset 0x%06x", dec::imm24(w)); return;
        case lo::FCAND: std::snprintf(buf, n, "fcand vi1, 0x%06x", dec::imm24(w)); return;
        case lo::FCOR: std::snprintf(buf, n, "fcor vi1, 0x%06x", dec::imm24(w)); return;
        case lo::FSEQ: std::snprintf(buf, n, "fseq vi%u, 0x%03x", it, dec::imm12(w)); return;
        case lo::FSSET: std::snprintf(buf, n, "fsset 0x%03x", dec::imm12(w)); return;
        case lo::FSAND: std::snprintf(buf, n, "fsand vi%u, 0x%03x", it, dec::imm12(w)); return;
        case lo::FSOR: std::snprintf(buf, n, "fsor vi%u, 0x%03x", it, dec::imm12(w)); return;
        case lo::FMEQ: std::snprintf(buf, n, "fmeq vi%u, vi%u", it, is); return;
        case lo::FMAND: std::snprintf(buf, n, "fmand vi%u, vi%u", it, is); return;
        case lo::FMOR: std::snprintf(buf, n, "fmor vi%u, vi%u", it, is); return;
        case lo::FCGET: std::snprintf(buf, n, "fcget vi%u", it); return;
        case lo::B: std::snprintf(buf, n, "b %+d", off); return;
        case lo::BAL: std::snprintf(buf, n, "bal vi%u, %+d", it, off); return;
        case lo::JR: std::snprintf(buf, n, "jr vi%u", is); return;
        case lo::JALR: std::snprintf(buf, n, "jalr vi%u, vi%u", it, is); return;
        case lo::IBEQ: std::snprintf(buf, n, "ibeq vi%u, vi%u, %+d", it, is, off); return;
        case lo::IBNE: std::snprintf(buf, n, "ibne vi%u, vi%u, %+d", it, is, off); return;
        case lo::IBLTZ: std::snprintf(buf, n, "ibltz vi%u, %+d", is, off); return;
        case lo::IBGTZ: std::snprintf(buf, n, "ibgtz vi%u, %+d", is, off); return;
        case lo::IBLEZ: std::snprintf(buf, n, "iblez vi%u, %+d", is, off); return;
        case lo::IBGEZ: std::snprintf(buf, n, "ibgez vi%u, %+d", is, off); return;
        default: std::snprintf(buf, n, "lower? %08x", w); return;
    }
}

}  // namespace ps2::vu
