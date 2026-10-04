// VU upper (FMAC) micro instructions (M5, lane O; contract in vu_ops.h).
//
// Every operation goes through vu_alu.h exactly as the COP2 macro path
// (ee/ee_cop2.cpp) does, so micro and macro mode share one FMAC:
//   - ADD/SUB/MUL/MADD/MSUB in the plain, bc, i and q forms, and the A forms
//     (fd = kAcc), update MAC and status; MAX/MINI/ABS/FTOI/ITOF do not.
//   - The q forms read Q as the pair sees it (vu.q_visible(): a pending FDIV
//     result only once it has landed), the i forms read VuRegs::i (the core
//     loads I from an I-bit pair's lower word after the pair).
//   - ITOF/FTOI/ABS write ft (the fd bits are part of the 11-bit opcode).
//   - CLIP compares fs.xyz against |ft.w| and shifts the clip register.
//   - OPMULA / OPMSUB always use xyz (the dest field is ignored).
// Unknown encodings (low 6 bits 0x30..0x3B, or an unassigned 11-bit
// opcode) execute as NOP. TODO(verify): hardware behaviour for them is
// undocumented; the upper word has no `invalid` channel in UpperOut, so
// they are only visible through disasm ("upper?").
#include <cstdio>

#include "vu/vu.h"
#include "vu/vu_alu.h"
#include "vu/vu_ops.h"
#include "vu/vu_ops_decode.h"
#include "common/ps2float_avx512.h"
#include "common/ps2float_avx512_inl.h"

namespace ps2::vu {

namespace {

enum class Kind : u8 { Add, Sub, Madd, Msub, Max, Mini, Mul, Opmsub, Opmula, Itof, Ftoi, Abs, Clip, Nop, Invalid };
/// Second operand: ft, ft broadcast, I, Q, or none.
enum class Src : u8 { Ft, Bc, I, Q, None };

struct UOp {
    Kind kind = Kind::Invalid;
    Src src = Src::None;
    bool acc = false;    ///< writes ACC (the A forms)
    unsigned shift = 0;  ///< ITOF/FTOI
};

constexpr Kind kBcKinds[7] = {Kind::Add, Kind::Sub, Kind::Madd, Kind::Msub, Kind::Max, Kind::Mini, Kind::Mul};

UOp decode(u32 w) {
    namespace u = dec::up;
    const u32 op = dec::op6(w);
    if (op < u::MULq) return UOp{kBcKinds[op >> 2], Src::Bc, false, 0};
    switch (op) {
        case u::MULq: return UOp{Kind::Mul, Src::Q};
        case u::MAXi: return UOp{Kind::Max, Src::I};
        case u::MULi: return UOp{Kind::Mul, Src::I};
        case u::MINIi: return UOp{Kind::Mini, Src::I};
        case u::ADDq: return UOp{Kind::Add, Src::Q};
        case u::MADDq: return UOp{Kind::Madd, Src::Q};
        case u::ADDi: return UOp{Kind::Add, Src::I};
        case u::MADDi: return UOp{Kind::Madd, Src::I};
        case u::SUBq: return UOp{Kind::Sub, Src::Q};
        case u::MSUBq: return UOp{Kind::Msub, Src::Q};
        case u::SUBi: return UOp{Kind::Sub, Src::I};
        case u::MSUBi: return UOp{Kind::Msub, Src::I};
        case u::ADD: return UOp{Kind::Add, Src::Ft};
        case u::MADD: return UOp{Kind::Madd, Src::Ft};
        case u::MUL: return UOp{Kind::Mul, Src::Ft};
        case u::MAX: return UOp{Kind::Max, Src::Ft};
        case u::SUB: return UOp{Kind::Sub, Src::Ft};
        case u::MSUB: return UOp{Kind::Msub, Src::Ft};
        case u::OPMSUB: return UOp{Kind::Opmsub, Src::Ft};
        case u::MINI: return UOp{Kind::Mini, Src::Ft};
        default: break;
    }
    if (op < 0x3Cu) return UOp{};
    const u32 o = dec::op11(w);
    switch (o >> 2) {
        case u::ADDAbc: return UOp{Kind::Add, Src::Bc, true};
        case u::SUBAbc: return UOp{Kind::Sub, Src::Bc, true};
        case u::MADDAbc: return UOp{Kind::Madd, Src::Bc, true};
        case u::MSUBAbc: return UOp{Kind::Msub, Src::Bc, true};
        case u::MULAbc: return UOp{Kind::Mul, Src::Bc, true};
        default: break;
    }
    constexpr unsigned kShifts[4] = {0, 4, 12, 15};
    switch (o) {
        case u::ITOF0:
        case u::ITOF4:
        case u::ITOF12:
        case u::ITOF15: return UOp{Kind::Itof, Src::None, false, kShifts[o & 3u]};
        case u::FTOI0:
        case u::FTOI4:
        case u::FTOI12:
        case u::FTOI15: return UOp{Kind::Ftoi, Src::None, false, kShifts[o & 3u]};
        case u::MULAq: return UOp{Kind::Mul, Src::Q, true};
        case u::ABS: return UOp{Kind::Abs, Src::None};
        case u::MULAi: return UOp{Kind::Mul, Src::I, true};
        case u::CLIP: return UOp{Kind::Clip, Src::Ft};
        case u::ADDAq: return UOp{Kind::Add, Src::Q, true};
        case u::MADDAq: return UOp{Kind::Madd, Src::Q, true};
        case u::ADDAi: return UOp{Kind::Add, Src::I, true};
        case u::MADDAi: return UOp{Kind::Madd, Src::I, true};
        case u::SUBAq: return UOp{Kind::Sub, Src::Q, true};
        case u::MSUBAq: return UOp{Kind::Msub, Src::Q, true};
        case u::SUBAi: return UOp{Kind::Sub, Src::I, true};
        case u::MSUBAi: return UOp{Kind::Msub, Src::I, true};
        case u::ADDA: return UOp{Kind::Add, Src::Ft, true};
        case u::MADDA: return UOp{Kind::Madd, Src::Ft, true};
        case u::MULA: return UOp{Kind::Mul, Src::Ft, true};
        case u::SUBA: return UOp{Kind::Sub, Src::Ft, true};
        case u::MSUBA: return UOp{Kind::Msub, Src::Ft, true};
        case u::OPMULA: return UOp{Kind::Opmula, Src::Ft, true};
        case u::NOP: return UOp{Kind::Nop, Src::None};
        default: return UOp{};
    }
}

constexpr bool is_fmac(Kind k) {
    return k == Kind::Add || k == Kind::Sub || k == Kind::Madd || k == Kind::Msub || k == Kind::Mul ||
           k == Kind::Opmsub || k == Kind::Opmula;
}

constexpr u32 vf_bit(unsigned n) { return n ? (1u << n) : 0u; }

const char* kind_name(Kind k) {
    switch (k) {
        case Kind::Add: return "add";
        case Kind::Sub: return "sub";
        case Kind::Madd: return "madd";
        case Kind::Msub: return "msub";
        case Kind::Max: return "max";
        case Kind::Mini: return "mini";
        case Kind::Mul: return "mul";
        case Kind::Opmsub: return "opmsub";
        case Kind::Opmula: return "opmula";
        case Kind::Itof: return "itof";
        case Kind::Ftoi: return "ftoi";
        case Kind::Abs: return "abs";
        case Kind::Clip: return "clip";
        case Kind::Nop: return "nop";
        case Kind::Invalid: break;
    }
    return "upper?";
}

void dest_str(unsigned dest, char out[5]) {
    unsigned n = 0;
    for (unsigned c = 0; c < 4; ++c)
        if (dest_has(dest, c)) out[n++] = "xyzw"[c];
    out[n] = 0;
}

}  // namespace

OpRegs upper_regs(u32 w) {
    const UOp u = decode(w);
    OpRegs o{};
    switch (u.kind) {
        case Kind::Nop:
        case Kind::Invalid: return o;
        default: break;
    }
    o.vf_read = vf_bit(dec::fs(w));
    if (u.src == Src::Ft || u.src == Src::Bc) o.vf_read |= vf_bit(dec::ft(w));
    o.reads_acc = u.kind == Kind::Madd || u.kind == Kind::Msub || u.kind == Kind::Opmsub;
    return o;
}

UpperDecoded decode_upper(u32 w) {
    const UOp u = decode(w);
    UpperDecoded d;
    d.kind = static_cast<u8>(u.kind);
    d.src = static_cast<u8>(u.src);
    d.acc = u.acc;
    d.shift = static_cast<u8>(u.shift);
    d.nop = u.kind == Kind::Nop || u.kind == Kind::Invalid;
    d.vf_read = upper_regs(w).vf_read;
    return d;
}

void exec_upper(Vu& vu, u32 w, UpperOut& out) { exec_upper(vu, w, decode_upper(w), out); }

void exec_upper(Vu& vu, u32 w, const UpperDecoded& d, UpperOut& out) {
    if (d.nop) return;
    const UOp u{static_cast<Kind>(d.kind), static_cast<Src>(d.src), d.acc, d.shift};
    VuRegs& r = vu.regs();
    const unsigned dest = dec::dest(w);
    const unsigned ftn = dec::ft(w);
    const Vec4 fs = read_vf(r, dec::fs(w));
    const Vec4 ft = read_vf(r, ftn);
    Vec4 b{};
    switch (u.src) {
        case Src::Ft: b = ft; break;
        case Src::Bc: b = broadcast(ft, dec::bc(w)); break;
        case Src::I: b = splat(r.i); break;
        case Src::Q: b = splat(vu.q_visible()); break;
        case Src::None: break;
    }
    unsigned dst = u.acc ? kAcc : dec::fd(w);
    switch (u.kind) {
        case Kind::Add: fmac_add(r, dst, fs, b, dest); break;
        case Kind::Sub: fmac_sub(r, dst, fs, b, dest); break;
        case Kind::Mul: fmac_mul(r, dst, fs, b, dest); break;
        case Kind::Madd: fmac_madd(r, dst, fs, b, dest); break;
        case Kind::Msub: fmac_msub(r, dst, fs, b, dest); break;
        case Kind::Max: fmac_max(r, dst, fs, b, dest); break;
        case Kind::Mini: fmac_mini(r, dst, fs, b, dest); break;
        case Kind::Opmula: fmac_opmula(r, fs, ft); break;
        case Kind::Opmsub: fmac_opmsub(r, dst, fs, ft); break;
        case Kind::Itof:
            dst = ftn;
            conv_itof(r, dst, fs, dest, u.shift);
            break;
        case Kind::Ftoi:
            dst = ftn;
            conv_ftoi(r, dst, fs, dest, u.shift);
            break;
        case Kind::Abs:
            dst = ftn;
            fmac_abs(r, dst, fs, dest);
            break;
        case Kind::Clip:
            clip(r, fs, ft.c[3]);
            out.clip_written = true;
            return;
        case Kind::Nop:
        case Kind::Invalid: return;
    }
    out.flags_written = is_fmac(u.kind);
    const bool fixed_xyz = u.kind == Kind::Opmula || u.kind == Kind::Opmsub;
    const unsigned lanes = fixed_xyz ? unsigned{DXYZ} : dest;
    if (dst == kAcc) {
        out.acc_written = lanes != 0;
    } else if (dst != 0 && lanes != 0) {
        out.vf_written = static_cast<int>(dst);
    }
}

// --- M9: specialized FMAC handlers (upper_fast_fn) --------------------------------------
//
// ADD/SUB/MUL/MADD/MSUB with ft, bc, I or Q, plain or ACC form: exec_upper's
// effect with the operands in SSE registers and the four-lane kernels
// inlined. The AVX-512 build of each handler inlines the host-float kernels
// (common/ps2float_avx512_inl.h), the other the SSE2 integer ones; both are
// lane for lane the scalar ps2f results (DECISIONS #86).

namespace {

enum class FK : u8 { Add, Sub, Mul, Madd, Msub };

inline __m128i vf_reg(const VuRegs& r, unsigned n) {
    if (n == 0) return _mm_set_epi32(static_cast<int>(kVf0W), 0, 0, 0);
    return _mm_loadu_si128(reinterpret_cast<const __m128i*>(r.vf[n & 31u].w));
}

template <Src S>
inline __m128i operand_b(Vu& vu, const VuRegs& r, u32 w, __m128i ft) {
    if constexpr (S == Src::Ft) {
        return ft;
    } else if constexpr (S == Src::Bc) {
        switch (dec::bc(w)) {
            case 0: return _mm_shuffle_epi32(ft, 0x00);
            case 1: return _mm_shuffle_epi32(ft, 0x55);
            case 2: return _mm_shuffle_epi32(ft, 0xAA);
            default: return _mm_shuffle_epi32(ft, 0xFF);
        }
    } else if constexpr (S == Src::I) {
        return _mm_set1_epi32(static_cast<int>(r.i));
    } else {
        return _mm_set1_epi32(static_cast<int>(vu.q_visible()));
    }
}

struct KSse {
    template <FK K>
    static ps2f::simd::R4 run(__m128i acc, __m128i a, __m128i b) {
        namespace k = ps2f::simd;
        if constexpr (K == FK::Add) return k::add4(a, b);
        else if constexpr (K == FK::Sub) return k::sub4(a, b);
        else if constexpr (K == FK::Mul) return k::mul4(a, b);
        else if constexpr (K == FK::Madd) return k::madd4(acc, a, b);
        else return k::msub4(acc, a, b);
    }
};

struct KAvx {
    template <FK K>
    __attribute__((target("avx512f"))) static ps2f::simd::R4 run(__m128i acc, __m128i a, __m128i b) {
        namespace k = ps2f::avx512::inl;
        if constexpr (K == FK::Add) return k::add4(a, b);
        else if constexpr (K == FK::Sub) return k::sub4(a, b);
        else if constexpr (K == FK::Mul) return k::mul4(a, b);
        else if constexpr (K == FK::Madd) return k::madd4(acc, a, b);
        else return k::msub4(acc, a, b);
    }
};

template <FK K, Src S, bool A, class Kern>
__attribute__((always_inline)) inline void fmac_body(Vu& vu, u32 w, UpperOut& out) {
    VuRegs& r = vu.regs();
    const unsigned dest = dec::dest(w);
    const __m128i fs = vf_reg(r, dec::fs(w));
    const __m128i b = operand_b<S>(vu, r, w, vf_reg(r, dec::ft(w)));
    __m128i acc = _mm_setzero_si128();
    if constexpr (K == FK::Madd || K == FK::Msub) acc = _mm_loadu_si128(reinterpret_cast<const __m128i*>(r.acc.w));
    const unsigned dst = A ? kAcc : dec::fd(w);
    fmac_store4(r, dst, dest, Kern::template run<K>(acc, fs, b));
    out.flags_written = true;
    if (dst == kAcc)
        out.acc_written = dest != 0;
    else if (dst != 0 && dest != 0)
        out.vf_written = static_cast<int>(dst);
}

template <FK K, Src S, bool A>
void fmac_sse(Vu& vu, u32 w, UpperOut& out) {
    fmac_body<K, S, A, KSse>(vu, w, out);
}

template <FK K, Src S, bool A>
__attribute__((target("avx512f"))) void fmac_avx(Vu& vu, u32 w, UpperOut& out) {
    fmac_body<K, S, A, KAvx>(vu, w, out);
}

template <FK K, Src S>
UpperFn pick_fmac(bool acc, bool avx) {
    if (avx) return acc ? &fmac_avx<K, S, true> : &fmac_avx<K, S, false>;
    return acc ? &fmac_sse<K, S, true> : &fmac_sse<K, S, false>;
}

// --- M9 wave 2c: MAX/MINI, ABS, FTOI, ITOF, CLIP, OPMULA/OPMSUB -----------------------
//
// exec_upper's effect for these ops, on SSE registers:
//   - MAX/MINI: the sign-magnitude key (vu_alu minmax_key: sign ? ~mag :
//     mag, -0 below +0), raw bits returned, no flags;
//   - ABS: the magnitude, no flags; FTOI/ITOF/ABS write ft;
//   - FTOI: |x| * 2^shift < 2^31 is exact as a float (the exponent field
//     plus shift) and cvttps2dq truncates it toward zero; |x| >= 2^31
//     (exponent + shift >= 158, which includes exponent 255) saturates by
//     sign; exponent-0 inputs are zero (ps2f::ftoi);
//   - ITOF (AVX-512 only, else exec_upper): the int -> float conversion with
//     round-toward-zero ({rz-sae}) is ps2f::itof's truncation, and dividing
//     a nonzero result by 2^shift only lowers its exponent (>= 112);
//   - CLIP: the compare key (vu_alu cmp_key: exponent 0 reads as zero) of
//     x, y, z against +|w| and -|w|, six bits shifted into the clip flags;
//   - OPMULA/OPMSUB: MUL / MSUB of fs.yzx and ft.zxy on xyz, ACC / fd.

inline void store_dest(VuRegs& r, unsigned dst, unsigned dest, __m128i v) {
    if (dst == 0) return;
    u128& d = (dst == kAcc) ? r.acc : r.vf[dst & 31u];
    const __m128i bit = _mm_set_epi32(8, 4, 2, 1);
    const __m128i keep = _mm_cmpeq_epi32(_mm_and_si128(_mm_set1_epi32(kRev4[dest & 15u]), bit), bit);
    const __m128i old = _mm_loadu_si128(reinterpret_cast<const __m128i*>(d.w));
    _mm_storeu_si128(reinterpret_cast<__m128i*>(d.w), _mm_or_si128(_mm_and_si128(keep, v), _mm_andnot_si128(keep, old)));
}

inline void mark_written(UpperOut& out, unsigned dst, unsigned lanes) {
    if (dst == kAcc)
        out.acc_written = lanes != 0;
    else if (dst != 0 && lanes != 0)
        out.vf_written = static_cast<int>(dst);
}

inline __m128i minmax_key4(__m128i x) {
    return _mm_xor_si128(_mm_and_si128(x, _mm_set1_epi32(0x7FFFFFFF)), _mm_srai_epi32(x, 31));
}

template <bool Mini, Src S>
void minmax_h(Vu& vu, u32 w, UpperOut& out) {
    VuRegs& r = vu.regs();
    const unsigned dest = dec::dest(w);
    const __m128i a = vf_reg(r, dec::fs(w));
    const __m128i b = operand_b<S>(vu, r, w, vf_reg(r, dec::ft(w)));
    const __m128i ka = minmax_key4(a), kb = minmax_key4(b);
    const __m128i take_b = Mini ? _mm_cmpgt_epi32(ka, kb) : _mm_cmpgt_epi32(kb, ka);
    const __m128i v = _mm_or_si128(_mm_and_si128(take_b, b), _mm_andnot_si128(take_b, a));
    const unsigned dst = dec::fd(w);
    store_dest(r, dst, dest, v);
    mark_written(out, dst, dest);
}

void abs_h(Vu& vu, u32 w, UpperOut& out) {
    VuRegs& r = vu.regs();
    const unsigned dest = dec::dest(w), dst = dec::ft(w);
    store_dest(r, dst, dest, _mm_and_si128(vf_reg(r, dec::fs(w)), _mm_set1_epi32(0x7FFFFFFF)));
    mark_written(out, dst, dest);
}

template <unsigned Shift>
void ftoi_h(Vu& vu, u32 w, UpperOut& out) {
    VuRegs& r = vu.regs();
    const unsigned dest = dec::dest(w), dst = dec::ft(w);
    const __m128i x = vf_reg(r, dec::fs(w));
    const __m128i e = _mm_and_si128(_mm_srli_epi32(x, 23), _mm_set1_epi32(0xFF));
    const __m128i zero = _mm_cmpeq_epi32(e, _mm_setzero_si128());
    const __m128i sat = _mm_cmpgt_epi32(_mm_add_epi32(e, _mm_set1_epi32(static_cast<int>(Shift))), _mm_set1_epi32(157));
    const __m128i scaled = _mm_add_epi32(x, _mm_set1_epi32(static_cast<int>(Shift << 23)));
    // Lanes that are zero or saturate are replaced below; keep their
    // conversion input harmless (0.0).
    const __m128i safe = _mm_andnot_si128(_mm_or_si128(zero, sat), scaled);
    const __m128i t = _mm_cvttps_epi32(_mm_castsi128_ps(safe));
    const __m128i neg = _mm_srai_epi32(x, 31);
    const __m128i satv = _mm_xor_si128(_mm_set1_epi32(0x7FFFFFFF), neg);  // + -> INT_MAX, - -> INT_MIN
    __m128i v = _mm_or_si128(_mm_and_si128(sat, satv), _mm_andnot_si128(sat, t));
    v = _mm_andnot_si128(zero, v);
    store_dest(r, dst, dest, v);
    mark_written(out, dst, dest);
}

template <unsigned Shift>
__attribute__((target("avx512f"))) void itof_h(Vu& vu, u32 w, UpperOut& out) {
    VuRegs& r = vu.regs();
    const unsigned dest = dec::dest(w), dst = dec::ft(w);
    const __m128i i = vf_reg(r, dec::fs(w));
    const __m512 f = _mm512_cvt_roundepi32_ps(_mm512_zextsi128_si512(i), _MM_FROUND_TO_ZERO | _MM_FROUND_NO_EXC);
    const __m128i bits = _mm_castps_si128(_mm512_castps512_ps128(f));
    const __m128i nz = _mm_andnot_si128(_mm_cmpeq_epi32(i, _mm_setzero_si128()), _mm_set1_epi32(-1));
    const __m128i v = _mm_and_si128(nz, _mm_sub_epi32(bits, _mm_set1_epi32(static_cast<int>(Shift << 23))));
    store_dest(r, dst, dest, v);
    mark_written(out, dst, dest);
}

inline __m128i cmp_key4(__m128i x) {
    const __m128i mag = _mm_and_si128(x, _mm_set1_epi32(0x7FFFFFFF));
    const __m128i neg = _mm_srai_epi32(x, 31);
    const __m128i k = _mm_sub_epi32(_mm_xor_si128(mag, neg), neg);  // neg ? -mag : mag
    const __m128i e0 = _mm_cmpeq_epi32(_mm_and_si128(_mm_srli_epi32(x, 23), _mm_set1_epi32(0xFF)), _mm_setzero_si128());
    return _mm_andnot_si128(e0, k);
}

void clip_h(Vu& vu, u32 w, UpperOut& out) {
    VuRegs& r = vu.regs();
    const __m128i fs = vf_reg(r, dec::fs(w));
    const __m128i ft = vf_reg(r, dec::ft(w));
    const __m128i kv = cmp_key4(fs);
    // |w| as a compare key (exponent 0 reads as zero), broadcast.
    const __m128i kw = _mm_shuffle_epi32(cmp_key4(_mm_and_si128(ft, _mm_set1_epi32(0x7FFFFFFF))), 0xFF);
    const __m128i plus = _mm_cmpgt_epi32(kv, kw);                                   // v > +|w|
    const __m128i minus = _mm_cmplt_epi32(kv, _mm_sub_epi32(_mm_setzero_si128(), kw));  // v < -|w|
    static constexpr u8 kSpread[8] = {0x00, 0x01, 0x04, 0x05, 0x10, 0x11, 0x14, 0x15};
    const unsigned pm = static_cast<unsigned>(_mm_movemask_ps(_mm_castsi128_ps(plus))) & 7u;
    const unsigned mm = static_cast<unsigned>(_mm_movemask_ps(_mm_castsi128_ps(minus))) & 7u;
    const u32 f = kSpread[pm] | (u32{kSpread[mm]} << 1);
    r.clip = ((r.clip << 6) | f) & 0xFFFFFFu;
    out.clip_written = true;
}

template <bool Sub, class Kern>
__attribute__((always_inline)) inline void op_body(Vu& vu, u32 w, UpperOut& out) {
    VuRegs& r = vu.regs();
    const __m128i a = _mm_shuffle_epi32(vf_reg(r, dec::fs(w)), _MM_SHUFFLE(3, 0, 2, 1));  // yzx
    const __m128i b = _mm_shuffle_epi32(vf_reg(r, dec::ft(w)), _MM_SHUFFLE(3, 1, 0, 2));  // zxy
    const unsigned dst = Sub ? dec::fd(w) : kAcc;
    if constexpr (Sub) {
        const __m128i acc = _mm_loadu_si128(reinterpret_cast<const __m128i*>(r.acc.w));
        fmac_store4(r, dst, DXYZ, Kern::template run<FK::Msub>(acc, a, b));
    } else {
        fmac_store4(r, dst, DXYZ, Kern::template run<FK::Mul>(_mm_setzero_si128(), a, b));
    }
    out.flags_written = true;
    mark_written(out, dst, DXYZ);
}

template <bool Sub>
void op_sse(Vu& vu, u32 w, UpperOut& out) {
    op_body<Sub, KSse>(vu, w, out);
}
template <bool Sub>
__attribute__((target("avx512f"))) void op_avx(Vu& vu, u32 w, UpperOut& out) {
    op_body<Sub, KAvx>(vu, w, out);
}

template <bool Mini>
UpperFn pick_minmax(Src s) {
    switch (s) {
        case Src::Ft: return &minmax_h<Mini, Src::Ft>;
        case Src::Bc: return &minmax_h<Mini, Src::Bc>;
        case Src::I: return &minmax_h<Mini, Src::I>;
        default: return nullptr;
    }
}

UpperFn pick_ftoi(unsigned shift) {
    switch (shift) {
        case 0: return &ftoi_h<0>;
        case 4: return &ftoi_h<4>;
        case 12: return &ftoi_h<12>;
        case 15: return &ftoi_h<15>;
        default: return nullptr;
    }
}

UpperFn pick_itof(unsigned shift) {
    switch (shift) {
        case 0: return &itof_h<0>;
        case 4: return &itof_h<4>;
        case 12: return &itof_h<12>;
        case 15: return &itof_h<15>;
        default: return nullptr;
    }
}

template <FK K>
UpperFn pick_src(Src s, bool acc, bool avx) {
    switch (s) {
        case Src::Ft: return pick_fmac<K, Src::Ft>(acc, avx);
        case Src::Bc: return pick_fmac<K, Src::Bc>(acc, avx);
        case Src::I: return pick_fmac<K, Src::I>(acc, avx);
        case Src::Q: return pick_fmac<K, Src::Q>(acc, avx);
        default: return nullptr;
    }
}

}  // namespace

UpperFn upper_fast_fn(const UpperDecoded& d) {
    if (d.nop) return nullptr;
    const Kind k = static_cast<Kind>(d.kind);
    const Src s = static_cast<Src>(d.src);
    const bool avx = ps2f::avx512::enabled();
    switch (k) {
        case Kind::Add: return pick_src<FK::Add>(s, d.acc, avx);
        case Kind::Sub: return pick_src<FK::Sub>(s, d.acc, avx);
        case Kind::Mul: return pick_src<FK::Mul>(s, d.acc, avx);
        case Kind::Madd: return pick_src<FK::Madd>(s, d.acc, avx);
        case Kind::Msub: return pick_src<FK::Msub>(s, d.acc, avx);
        case Kind::Max: return pick_minmax<false>(s);
        case Kind::Mini: return pick_minmax<true>(s);
        case Kind::Abs: return &abs_h;
        case Kind::Ftoi: return pick_ftoi(d.shift);
        case Kind::Itof: return avx ? pick_itof(d.shift) : nullptr;
        case Kind::Clip: return &clip_h;
        case Kind::Opmula: return avx ? &op_avx<false> : &op_sse<false>;
        case Kind::Opmsub: return avx ? &op_avx<true> : &op_sse<true>;
        default: return nullptr;
    }
}

FmacForm fmac_form(u32 w) {
    const UOp u = decode(w);
    FmacForm f;
    switch (u.kind) {
        case Kind::Add: f.op = FmacForm::Add; break;
        case Kind::Sub: f.op = FmacForm::Sub; break;
        case Kind::Mul: f.op = FmacForm::Mul; break;
        case Kind::Madd: f.op = FmacForm::Madd; break;
        case Kind::Msub: f.op = FmacForm::Msub; break;
        default: return f;
    }
    switch (u.src) {
        case Src::Ft: f.b = FmacForm::Ft; break;
        case Src::Bc: f.b = FmacForm::Bc; break;
        case Src::I: f.b = FmacForm::I; break;
        case Src::Q: f.b = FmacForm::Q; break;
        default: return f;
    }
    f.ok = true;
    f.bc = static_cast<u8>(dec::bc(w));
    f.fs = static_cast<u8>(dec::fs(w));
    f.ft = static_cast<u8>(dec::ft(w));
    f.fd = static_cast<u8>(u.acc ? kAcc : dec::fd(w));
    f.dest = static_cast<u8>(dec::dest(w));
    return f;
}

void disasm_upper(u32 w, char* buf, unsigned n) {
    if (!buf || n == 0) return;
    const UOp u = decode(w);
    // " [i] [e] [m] [d] [t]" for the set flag bits (built by hand: no
    // snprintf into a small buffer, GCC's -Wformat-truncation).
    char flags[24];
    unsigned nf = 0;
    for (unsigned b = 0; b < 5; ++b) {
        if (!((w >> (31u - b)) & 1u)) continue;
        flags[nf++] = ' ';
        flags[nf++] = '[';
        flags[nf++] = "iemdt"[b];
        flags[nf++] = ']';
    }
    flags[nf] = 0;
    if (u.kind == Kind::Invalid) {
        std::snprintf(buf, n, "upper? %08x", w);
        return;
    }
    if (u.kind == Kind::Nop) {
        std::snprintf(buf, n, "nop%s", flags);
        return;
    }
    char d[5];
    dest_str(dec::dest(w), d);
    const unsigned fs = dec::fs(w), ft = dec::ft(w), fd = dec::fd(w);
    const char* name = kind_name(u.kind);
    switch (u.kind) {
        case Kind::Itof:
        case Kind::Ftoi:
            std::snprintf(buf, n, "%s%u.%s vf%u, vf%u%s", name, u.shift, d, ft, fs, flags);
            return;
        case Kind::Abs: std::snprintf(buf, n, "abs.%s vf%u, vf%u%s", d, ft, fs, flags); return;
        case Kind::Clip: std::snprintf(buf, n, "clipw.xyz vf%u, vf%u%s", fs, ft, flags); return;
        case Kind::Opmula: std::snprintf(buf, n, "opmula.xyz acc, vf%u, vf%u%s", fs, ft, flags); return;
        case Kind::Opmsub: std::snprintf(buf, n, "opmsub.xyz vf%u, vf%u, vf%u%s", fd, fs, ft, flags); return;
        default: break;
    }
    char dst[8] = {'a', 'c', 'c', 0};
    if (!u.acc) {
        dst[0] = 'v';
        dst[1] = 'f';
        dst[2] = static_cast<char>(fd >= 10 ? '0' + fd / 10 : '0' + fd);
        dst[3] = static_cast<char>(fd >= 10 ? '0' + fd % 10 : 0);
        dst[4] = 0;
    }
    const char* a = u.acc ? "a" : "";
    switch (u.src) {
        case Src::Bc:
            std::snprintf(buf, n, "%s%s%c.%s %s, vf%u, vf%u%c%s", name, a, "xyzw"[dec::bc(w)], d, dst, fs, ft,
                          "xyzw"[dec::bc(w)], flags);
            break;
        case Src::I: std::snprintf(buf, n, "%s%si.%s %s, vf%u, i%s", name, a, d, dst, fs, flags); break;
        case Src::Q: std::snprintf(buf, n, "%s%sq.%s %s, vf%u, q%s", name, a, d, dst, fs, flags); break;
        default: std::snprintf(buf, n, "%s%s.%s %s, vf%u, vf%u%s", name, a, d, dst, fs, ft, flags); break;
    }
}

}  // namespace ps2::vu
