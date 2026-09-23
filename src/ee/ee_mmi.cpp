// R5900 MMI (opcode 0x1C): the 128-bit SIMD set, the pipeline-1 multiply/
// divide twins, PMFHL/PMTHL, PLZCW and the parallel shifts.
//
// Sources: ps2tek MMI instruction descriptions for the encodings and lane
// layouts; ps2autotests ee_simd/*.expected (hardware recordings) for every
// corner case. Where the two disagree the recordings win; those spots are
// marked [hw] below.
//
// Conventions (ee_state.h): MMI results write all 128 bits of rd; the
// pipeline-1 moves and PLZCW write d[0] only. Operands are copied before
// any write so rd may alias rs/rt.
#include "ee/ee_interp.h"
#include "ee/ee_mmi_lanes.h"
#include "ee/ee_muldiv.h"

namespace ps2::ee::interp {

namespace {

using namespace ps2::ee::lanes;
namespace mm = opc::mmi;

// --- HI/LO helpers ------------------------------------------------------------------

/// Halfword-lane accumulator slot of the PMULTH family. Lane i of the 8
/// products lives at: 0 lo.w0, 1 lo.w1, 2 hi.w0, 3 hi.w1, 4 lo.w2, 5 lo.w3,
/// 6 hi.w2, 7 hi.w3 [hw].
u32& hl_slot(EeState& s, unsigned i) {
    u128& reg = (i & 2u) ? s.hi : s.lo;
    return reg.w[((i >> 2) << 1) | (i & 1u)];
}

/// Word-lane result of the PMULTW family: LO/HI doubleword k receive the
/// sign-extended low/high halves of the 64-bit value.
void store_hilo64(EeState& s, unsigned k, u64 v) {
    s.lo.d[k] = sx32(static_cast<u32>(v));
    s.hi.d[k] = sx32(static_cast<u32>(v >> 32));
}
/// The 64-bit accumulator of word lane k: HI.w[2k] : LO.w[2k].
u64 hilo_acc(const EeState& s, unsigned k) {
    return (static_cast<u64>(s.hi.w[2 * k]) << 32) | s.lo.w[2 * k];
}

// --- multiply families ---------------------------------------------------------------

/// PMULTW / PMADDW / PMSUBW / PMULTUW / PMADDUW on lanes w0 and w2.
/// mode: 0 = replace, +1 = add to accumulator, -1 = subtract.
void pmult_w(EeCore& c, u32 w, int mode, bool is_unsigned) {
    const u128 a = gpr128(c, mips::rs(w));
    const u128 b = gpr128(c, mips::rt(w));
    u128 r{};
    for (unsigned k = 0; k < 2; ++k) {
        const u32 x = a.w[2 * k], y = b.w[2 * k];
        const u64 prod = is_unsigned ? static_cast<u64>(x) * static_cast<u64>(y)
                                     : static_cast<u64>(static_cast<s64>(static_cast<s32>(x)) *
                                                        static_cast<s64>(static_cast<s32>(y)));
        u64 v = prod;
        if (mode > 0) v = hilo_acc(c.s, k) + prod;
        if (mode < 0) v = hilo_acc(c.s, k) - prod;
        store_hilo64(c.s, k, v);
        r.d[k] = v;
    }
    set_gpr128(c, mips::rd(w), r);
}

/// PMULTH / PMADDH / PMSUBH: eight 16x16 products, lane-wise wrapping
/// accumulation in the hl_slot layout; rd receives the even lanes.
void pmult_h(EeCore& c, u32 w, int mode) {
    const u128 a = gpr128(c, mips::rs(w));
    const u128 b = gpr128(c, mips::rt(w));
    u128 r{};
    for (unsigned i = 0; i < 8; ++i) {
        const u32 p = static_cast<u32>(s16_of(a.h[i]) * s16_of(b.h[i]));
        u32& slot = hl_slot(c.s, i);
        if (mode == 0)
            slot = p;
        else if (mode > 0)
            slot += p;
        else
            slot -= p;
        if ((i & 1u) == 0) r.w[i >> 1] = slot;
    }
    set_gpr128(c, mips::rd(w), r);
}

/// PHMADH / PHMSBH: horizontal pair sums. rd.w[j] = s_j; the even HI/LO
/// slots take s_j and the odd slots take the odd product (PHMADH) or its
/// bitwise complement (PHMSBH) [hw: ps2tek calls the odd words undefined].
void phm_h(EeCore& c, u32 w, bool subtract) {
    const u128 a = gpr128(c, mips::rs(w));
    const u128 b = gpr128(c, mips::rt(w));
    u128 r{};
    for (unsigned j = 0; j < 4; ++j) {
        const u32 p_even = static_cast<u32>(s16_of(a.h[2 * j]) * s16_of(b.h[2 * j]));
        const u32 p_odd = static_cast<u32>(s16_of(a.h[2 * j + 1]) * s16_of(b.h[2 * j + 1]));
        const u32 s = subtract ? p_odd - p_even : p_even + p_odd;
        hl_slot(c.s, 2 * j) = s;
        hl_slot(c.s, 2 * j + 1) = subtract ? ~p_odd : p_odd;
        r.w[j] = s;
    }
    set_gpr128(c, mips::rd(w), r);
}

// --- divides -------------------------------------------------------------------------

void pdiv_w(EeCore& c, u32 w, bool is_unsigned) {
    const u128 a = gpr128(c, mips::rs(w));
    const u128 b = gpr128(c, mips::rt(w));
    for (unsigned k = 0; k < 2; ++k) {
        const DivResult r = is_unsigned ? divu_u32(a.w[2 * k], b.w[2 * k])
                                        : div_s32(s32_of(a.w[2 * k]), s32_of(b.w[2 * k]));
        c.s.lo.d[k] = sx32(r.q);
        c.s.hi.d[k] = sx32(r.r);
    }
}

/// PDIVBW: every word of rs divided by the sign-extended low halfword of
/// rt; quotients to LO.w[i], remainders to HI.w[i], no cross-lane
/// extension [hw].
void pdivbw(EeCore& c, u32 w) {
    const u128 a = gpr128(c, mips::rs(w));
    const s32 d = s16_of(gpr128(c, mips::rt(w)).h[0]);
    for (unsigned i = 0; i < 4; ++i) {
        const DivResult r = div_s32(s32_of(a.w[i]), d);
        c.s.lo.w[i] = r.q;
        c.s.hi.w[i] = r.r;
    }
}

// --- PMFHL / PMTHL ---------------------------------------------------------------------

void pmfhl(EeCore& c, u32 w) {
    const u128& lo = c.s.lo;
    const u128& hi = c.s.hi;
    u128 r{};
    switch (mips::sa(w)) {
        case mm::pmfhl::LW:
            r.w[0] = lo.w[0];
            r.w[1] = hi.w[0];
            r.w[2] = lo.w[2];
            r.w[3] = hi.w[2];
            break;
        case mm::pmfhl::UW:
            r.w[0] = lo.w[1];
            r.w[1] = hi.w[1];
            r.w[2] = lo.w[3];
            r.w[3] = hi.w[3];
            break;
        case mm::pmfhl::SLW:
            for (unsigned k = 0; k < 2; ++k) {
                const s64 v = static_cast<s64>((static_cast<u64>(hi.w[2 * k]) << 32) | lo.w[2 * k]);
                r.d[k] = sx32(static_cast<u32>(sat_s32(v)));
            }
            break;
        case mm::pmfhl::LH:
            r.h[0] = lo.h[0];
            r.h[1] = lo.h[2];
            r.h[2] = hi.h[0];
            r.h[3] = hi.h[2];
            r.h[4] = lo.h[4];
            r.h[5] = lo.h[6];
            r.h[6] = hi.h[4];
            r.h[7] = hi.h[6];
            break;
        case mm::pmfhl::SH: {
            const u32 src[8] = {lo.w[0], lo.w[1], hi.w[0], hi.w[1], lo.w[2], lo.w[3], hi.w[2], hi.w[3]};
            for (unsigned i = 0; i < 8; ++i)
                r.h[i] = static_cast<u16>(static_cast<u32>(sat_s16(s32_of(src[i]))));
            break;
        }
        default:
            reserved_instruction(c, w);
            return;
    }
    set_gpr128(c, mips::rd(w), r);
}

/// PMTHL.LW (the only variant): rs.w0 -> LO.w0, rs.w1 -> HI.w0,
/// rs.w2 -> LO.w2, rs.w3 -> HI.w2; the other words are untouched.
void pmthl(EeCore& c, u32 w) {
    if (mips::sa(w) != 0) {
        reserved_instruction(c, w);
        return;
    }
    const u128 a = gpr128(c, mips::rs(w));
    c.s.lo.w[0] = a.w[0];
    c.s.hi.w[0] = a.w[1];
    c.s.lo.w[2] = a.w[2];
    c.s.hi.w[2] = a.w[3];
}

// --- shuffles ------------------------------------------------------------------------------

/// rd.lane[2i] = rt.lane[i + base], rd.lane[2i + 1] = rs.lane[i + base].
u128 interleave_b(const u128& rs, const u128& rt, unsigned base) {
    u128 r{};
    for (unsigned i = 0; i < 8; ++i) {
        r.b[2 * i] = rt.b[base + i];
        r.b[2 * i + 1] = rs.b[base + i];
    }
    return r;
}
u128 interleave_h(const u128& rs, const u128& rt, unsigned base) {
    u128 r{};
    for (unsigned i = 0; i < 4; ++i) {
        r.h[2 * i] = rt.h[base + i];
        r.h[2 * i + 1] = rs.h[base + i];
    }
    return r;
}
u128 interleave_w(const u128& rs, const u128& rt, unsigned base) {
    u128 r{};
    for (unsigned i = 0; i < 2; ++i) {
        r.w[2 * i] = rt.w[base + i];
        r.w[2 * i + 1] = rs.w[base + i];
    }
    return r;
}

/// PPAC*: even lanes of rt to the lower half of rd, even lanes of rs to
/// the upper half.
u128 pack_b(const u128& rs, const u128& rt) {
    u128 r{};
    for (unsigned i = 0; i < 8; ++i) {
        r.b[i] = rt.b[2 * i];
        r.b[8 + i] = rs.b[2 * i];
    }
    return r;
}
u128 pack_h(const u128& rs, const u128& rt) {
    u128 r{};
    for (unsigned i = 0; i < 4; ++i) {
        r.h[i] = rt.h[2 * i];
        r.h[4 + i] = rs.h[2 * i];
    }
    return r;
}
u128 pack_w(const u128& rs, const u128& rt) {
    u128 r{};
    r.w[0] = rt.w[0];
    r.w[1] = rt.w[2];
    r.w[2] = rs.w[0];
    r.w[3] = rs.w[2];
    return r;
}

/// QFSRV rd, rs, rt: rd.b[i] = (i + sa < 16) ? rt.b[i + sa] : rs.b[i + sa - 16],
/// sa = SA register in bytes.
u128 qfsrv(const u128& rs, const u128& rt, u32 sa) {
    u128 r{};
    for (unsigned i = 0; i < 16; ++i) {
        const unsigned j = i + (sa & 0xFu);
        r.b[i] = j < 16 ? rt.b[j] : rs.b[j - 16];
    }
    return r;
}

// --- the four sub-tables (keyed by the sa field) --------------------------------------------

void exec_mmi0(EeCore& c, u32 w) {
    namespace m0 = mm::mmi0;
    const u128 a = gpr128(c, mips::rs(w));
    const u128 b = gpr128(c, mips::rt(w));
    const u32 rd = mips::rd(w);
    u128 r{};
    switch (mips::sa(w)) {
        case m0::PADDW: r = map_w(a, b, [](u32 x, u32 y) { return x + y; }); break;
        case m0::PSUBW: r = map_w(a, b, [](u32 x, u32 y) { return x - y; }); break;
        case m0::PCGTW: r = map_w(a, b, [](u32 x, u32 y) { return s32_of(x) > s32_of(y) ? 0xFFFFFFFFu : 0u; }); break;
        case m0::PMAXW: r = map_w(a, b, [](u32 x, u32 y) { return s32_of(x) > s32_of(y) ? x : y; }); break;
        case m0::PADDH: r = map_h(a, b, [](u16 x, u16 y) { return static_cast<u32>(x) + y; }); break;
        case m0::PSUBH: r = map_h(a, b, [](u16 x, u16 y) { return static_cast<u32>(x) - y; }); break;
        case m0::PCGTH: r = map_h(a, b, [](u16 x, u16 y) { return s16_of(x) > s16_of(y) ? 0xFFFFu : 0u; }); break;
        case m0::PMAXH: r = map_h(a, b, [](u16 x, u16 y) { return s16_of(x) > s16_of(y) ? x : y; }); break;
        case m0::PADDB: r = map_b(a, b, [](u8 x, u8 y) { return static_cast<u32>(x) + y; }); break;
        case m0::PSUBB: r = map_b(a, b, [](u8 x, u8 y) { return static_cast<u32>(x) - y; }); break;
        case m0::PCGTB: r = map_b(a, b, [](u8 x, u8 y) { return s8_of(x) > s8_of(y) ? 0xFFu : 0u; }); break;
        case m0::PADDSW:
            r = map_w(a, b, [](u32 x, u32 y) {
                return static_cast<u32>(sat_s32(static_cast<s64>(s32_of(x)) + static_cast<s64>(s32_of(y))));
            });
            break;
        case m0::PSUBSW:
            r = map_w(a, b, [](u32 x, u32 y) {
                return static_cast<u32>(sat_s32(static_cast<s64>(s32_of(x)) - static_cast<s64>(s32_of(y))));
            });
            break;
        case m0::PEXTLW: r = interleave_w(a, b, 0); break;
        case m0::PPACW: r = pack_w(a, b); break;
        case m0::PADDSH: r = map_h(a, b, [](u16 x, u16 y) { return static_cast<u32>(sat_s16(s16_of(x) + s16_of(y))); }); break;
        case m0::PSUBSH: r = map_h(a, b, [](u16 x, u16 y) { return static_cast<u32>(sat_s16(s16_of(x) - s16_of(y))); }); break;
        case m0::PEXTLH: r = interleave_h(a, b, 0); break;
        case m0::PPACH: r = pack_h(a, b); break;
        case m0::PADDSB: r = map_b(a, b, [](u8 x, u8 y) { return static_cast<u32>(sat_s8(s8_of(x) + s8_of(y))); }); break;
        case m0::PSUBSB: r = map_b(a, b, [](u8 x, u8 y) { return static_cast<u32>(sat_s8(s8_of(x) - s8_of(y))); }); break;
        case m0::PEXTLB: r = interleave_b(a, b, 0); break;
        case m0::PPACB: r = pack_b(a, b); break;
        case m0::PEXT5: r = map1_w(b, [](u32 x) { return pext5(x); }); break;
        case m0::PPAC5: r = map1_w(b, [](u32 x) { return ppac5(x); }); break;
        default:
            reserved_instruction(c, w);
            return;
    }
    set_gpr128(c, rd, r);
}

void exec_mmi1(EeCore& c, u32 w) {
    namespace m1 = mm::mmi1;
    const u128 a = gpr128(c, mips::rs(w));
    const u128 b = gpr128(c, mips::rt(w));
    const u32 rd = mips::rd(w);
    u128 r{};
    switch (mips::sa(w)) {
        case m1::PABSW: r = map1_w(b, [](u32 x) { return static_cast<u32>(abs_sat_s32(s32_of(x))); }); break;
        case m1::PCEQW: r = map_w(a, b, [](u32 x, u32 y) { return x == y ? 0xFFFFFFFFu : 0u; }); break;
        case m1::PMINW: r = map_w(a, b, [](u32 x, u32 y) { return s32_of(x) < s32_of(y) ? x : y; }); break;
        case m1::PADSBH:
            for (unsigned i = 0; i < 4; ++i) {
                r.h[i] = static_cast<u16>(static_cast<u32>(a.h[i]) - b.h[i]);
                r.h[4 + i] = static_cast<u16>(static_cast<u32>(a.h[4 + i]) + b.h[4 + i]);
            }
            break;
        case m1::PABSH: r = map1_h(b, [](u16 x) { return static_cast<u32>(abs_sat_s16(s16_of(x))); }); break;
        case m1::PCEQH: r = map_h(a, b, [](u16 x, u16 y) { return x == y ? 0xFFFFu : 0u; }); break;
        case m1::PMINH: r = map_h(a, b, [](u16 x, u16 y) { return s16_of(x) < s16_of(y) ? x : y; }); break;
        case m1::PCEQB: r = map_b(a, b, [](u8 x, u8 y) { return x == y ? 0xFFu : 0u; }); break;
        case m1::PADDUW:
            r = map_w(a, b, [](u32 x, u32 y) { return sat_u32(static_cast<s64>(x) + static_cast<s64>(y)); });
            break;
        case m1::PSUBUW:
            r = map_w(a, b, [](u32 x, u32 y) { return sat_u32(static_cast<s64>(x) - static_cast<s64>(y)); });
            break;
        case m1::PEXTUW: r = interleave_w(a, b, 2); break;
        case m1::PADDUH: r = map_h(a, b, [](u16 x, u16 y) { return sat_u16(static_cast<s32>(x) + y); }); break;
        case m1::PSUBUH: r = map_h(a, b, [](u16 x, u16 y) { return sat_u16(static_cast<s32>(x) - y); }); break;
        case m1::PEXTUH: r = interleave_h(a, b, 4); break;
        case m1::PADDUB: r = map_b(a, b, [](u8 x, u8 y) { return sat_u8(static_cast<s32>(x) + y); }); break;
        case m1::PSUBUB: r = map_b(a, b, [](u8 x, u8 y) { return sat_u8(static_cast<s32>(x) - y); }); break;
        case m1::PEXTUB: r = interleave_b(a, b, 8); break;
        case m1::QFSRV: r = qfsrv(a, b, c.s.sa); break;
        default:
            reserved_instruction(c, w);
            return;
    }
    set_gpr128(c, rd, r);
}

void exec_mmi2(EeCore& c, u32 w) {
    namespace m2 = mm::mmi2;
    const u32 rd = mips::rd(w);
    switch (mips::sa(w)) {
        case m2::PMADDW: pmult_w(c, w, +1, false); return;
        case m2::PMSUBW: pmult_w(c, w, -1, false); return;
        case m2::PMULTW: pmult_w(c, w, 0, false); return;
        case m2::PDIVW: pdiv_w(c, w, false); return;
        case m2::PMADDH: pmult_h(c, w, +1); return;
        case m2::PMSUBH: pmult_h(c, w, -1); return;
        case m2::PMULTH: pmult_h(c, w, 0); return;
        case m2::PHMADH: phm_h(c, w, false); return;
        case m2::PHMSBH: phm_h(c, w, true); return;
        case m2::PDIVBW: pdivbw(c, w); return;
        case m2::PMFHI: set_gpr128(c, rd, c.s.hi); return;
        case m2::PMFLO: set_gpr128(c, rd, c.s.lo); return;
        default: break;
    }
    const u128 a = gpr128(c, mips::rs(w));
    const u128 b = gpr128(c, mips::rt(w));
    u128 r{};
    switch (mips::sa(w)) {
        case m2::PSLLVW:
            for (unsigned k = 0; k < 2; ++k) r.d[k] = sx32(b.w[2 * k] << (a.w[2 * k] & 31u));
            break;
        case m2::PSRLVW:
            for (unsigned k = 0; k < 2; ++k) r.d[k] = sx32(b.w[2 * k] >> (a.w[2 * k] & 31u));
            break;
        case m2::PINTH:
            for (unsigned i = 0; i < 4; ++i) {
                r.h[2 * i] = b.h[i];
                r.h[2 * i + 1] = a.h[4 + i];
            }
            break;
        case m2::PCPYLD:
            r.d[0] = b.d[0];
            r.d[1] = a.d[0];
            break;
        case m2::PAND: r = map_w(a, b, [](u32 x, u32 y) { return x & y; }); break;
        case m2::PXOR: r = map_w(a, b, [](u32 x, u32 y) { return x ^ y; }); break;
        case m2::PEXEH:
            r = b;
            for (unsigned k = 0; k < 2; ++k) {
                r.h[4 * k] = b.h[4 * k + 2];
                r.h[4 * k + 2] = b.h[4 * k];
            }
            break;
        case m2::PREVH:
            for (unsigned k = 0; k < 2; ++k)
                for (unsigned i = 0; i < 4; ++i) r.h[4 * k + i] = b.h[4 * k + 3 - i];
            break;
        case m2::PEXEW:
            r = b;
            r.w[0] = b.w[2];
            r.w[2] = b.w[0];
            break;
        case m2::PROT3W:
            r.w[0] = b.w[1];
            r.w[1] = b.w[2];
            r.w[2] = b.w[0];
            r.w[3] = b.w[3];
            break;
        default:
            reserved_instruction(c, w);
            return;
    }
    set_gpr128(c, rd, r);
}

void exec_mmi3(EeCore& c, u32 w) {
    namespace m3 = mm::mmi3;
    const u32 rd = mips::rd(w);
    switch (mips::sa(w)) {
        case m3::PMADDUW: pmult_w(c, w, +1, true); return;
        case m3::PMULTUW: pmult_w(c, w, 0, true); return;
        case m3::PDIVUW: pdiv_w(c, w, true); return;
        case m3::PMTHI: c.s.hi = gpr128(c, mips::rs(w)); return;
        case m3::PMTLO: c.s.lo = gpr128(c, mips::rs(w)); return;
        default: break;
    }
    const u128 a = gpr128(c, mips::rs(w));
    const u128 b = gpr128(c, mips::rt(w));
    u128 r{};
    switch (mips::sa(w)) {
        case m3::PSRAVW:
            for (unsigned k = 0; k < 2; ++k)
                r.d[k] = sx32(static_cast<u32>(s32_of(b.w[2 * k]) >> (a.w[2 * k] & 31u)));
            break;
        case m3::PINTEH:
            for (unsigned i = 0; i < 4; ++i) {
                r.h[2 * i] = b.h[2 * i];
                r.h[2 * i + 1] = a.h[2 * i];
            }
            break;
        case m3::PCPYUD:
            r.d[0] = a.d[1];
            r.d[1] = b.d[1];
            break;
        case m3::POR: r = map_w(a, b, [](u32 x, u32 y) { return x | y; }); break;
        case m3::PNOR: r = map_w(a, b, [](u32 x, u32 y) { return ~(x | y); }); break;
        case m3::PEXCH:
            r = b;
            for (unsigned k = 0; k < 2; ++k) {
                r.h[4 * k + 1] = b.h[4 * k + 2];
                r.h[4 * k + 2] = b.h[4 * k + 1];
            }
            break;
        case m3::PCPYH:
            for (unsigned k = 0; k < 2; ++k)
                for (unsigned i = 0; i < 4; ++i) r.h[4 * k + i] = b.h[4 * k];
            break;
        case m3::PEXCW:
            r = b;
            r.w[1] = b.w[2];
            r.w[2] = b.w[1];
            break;
        default:
            reserved_instruction(c, w);
            return;
    }
    set_gpr128(c, rd, r);
}

// --- parallel immediate shifts ----------------------------------------------------------------

void shift_h(EeCore& c, u32 w, u32 kind) {
    const u128 b = gpr128(c, mips::rt(w));
    const u32 n = mips::sa(w) & 0xFu;
    u128 r{};
    switch (kind) {
        case mm::PSLLH: r = map1_h(b, [n](u16 x) { return static_cast<u32>(x) << n; }); break;
        case mm::PSRLH: r = map1_h(b, [n](u16 x) { return static_cast<u32>(x) >> n; }); break;
        default: r = map1_h(b, [n](u16 x) { return static_cast<u32>(s16_of(x) >> n); }); break;  // PSRAH
    }
    set_gpr128(c, mips::rd(w), r);
}

void shift_w(EeCore& c, u32 w, u32 kind) {
    const u128 b = gpr128(c, mips::rt(w));
    const u32 n = mips::sa(w) & 0x1Fu;
    u128 r{};
    switch (kind) {
        case mm::PSLLW: r = map1_w(b, [n](u32 x) { return x << n; }); break;
        case mm::PSRLW: r = map1_w(b, [n](u32 x) { return x >> n; }); break;
        default: r = map1_w(b, [n](u32 x) { return static_cast<u32>(s32_of(x) >> n); }); break;  // PSRAW
    }
    set_gpr128(c, mips::rd(w), r);
}

/// PLZCW rd, rs: leading sign-bit count minus one for w0 and w1; d[1] kept.
void plzcw(EeCore& c, u32 w) {
    const u128 a = gpr128(c, mips::rs(w));
    const u64 v = (static_cast<u64>(plzc(a.w[1])) << 32) | plzc(a.w[0]);
    set_gpr64(c, mips::rd(w), v);
}

}  // namespace

void exec_mmi(EeCore& c, u32 w) {
    switch (mips::funct(w)) {
        case mm::MADD:
        case mm::MADDU: exec_muldiv(c, w, 0); return;
        case mm::MADD1:
        case mm::MADDU1:
        case mm::MULT1:
        case mm::MULTU1:
        case mm::DIV1:
        case mm::DIVU1: exec_muldiv(c, w, 1); return;
        case mm::PLZCW: plzcw(c, w); return;
        case mm::MMI0: exec_mmi0(c, w); return;
        case mm::MMI1: exec_mmi1(c, w); return;
        case mm::MMI2: exec_mmi2(c, w); return;
        case mm::MMI3: exec_mmi3(c, w); return;
        case mm::MFHI1: set_gpr64(c, mips::rd(w), c.s.hi.d[1]); return;
        case mm::MTHI1: c.s.hi.d[1] = gpr64(c, mips::rs(w)); return;
        case mm::MFLO1: set_gpr64(c, mips::rd(w), c.s.lo.d[1]); return;
        case mm::MTLO1: c.s.lo.d[1] = gpr64(c, mips::rs(w)); return;
        case mm::PMFHL: pmfhl(c, w); return;
        case mm::PMTHL: pmthl(c, w); return;
        case mm::PSLLH:
        case mm::PSRLH:
        case mm::PSRAH: shift_h(c, w, mips::funct(w)); return;
        case mm::PSLLW:
        case mm::PSRLW:
        case mm::PSRAW: shift_w(c, w, mips::funct(w)); return;
        default:
            reserved_instruction(c, w);
            return;
    }
}

}  // namespace ps2::ee::interp
