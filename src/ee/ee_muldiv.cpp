// MULT/MULTU/DIV/DIVU/MADD/MADDU for both multiply pipelines.
//
// pipe 0 = HI/LO (hi.d[0]/lo.d[0]), pipe 1 = HI1/LO1 (d[1]). Semantics are
// hardware-recorded (ps2autotests ee/muldiv.expected):
//   MULT   p = s64(s32 rs) * s64(s32 rt); lo = sx32(p), hi = sx32(p >> 32)
//   MULTU  p = u64(u32 rs) * u64(u32 rt); same split
//   MADD   acc = (u64(hi.w[low]) << 32 | lo.w[low]) + p (wrapping u64), split
//   MADDU  same with the unsigned product
//   the rd field (bits 15..11), when non-zero, receives LO (64-bit write)
//   DIV/DIVU per ee_muldiv.h; rd is never written
// Only the low 32 bits of rs/rt and the low words of HI/LO take part; the
// results are always sign-extended 32-bit values in a 64-bit register.
#include "ee/ee_muldiv.h"

#include "ee/ee_interp.h"

namespace ps2::ee::interp {

namespace {

/// Split a 64-bit product/accumulator into the sign-extended LO/HI halves.
void store_split(u64& lo, u64& hi, u64 v) {
    lo = sx32(static_cast<u32>(v));
    hi = sx32(static_cast<u32>(v >> 32));
}

/// The accumulator MADD/MADDU add to: HI.w[low] : LO.w[low] of the pipe.
u64 accumulator(u64 hi, u64 lo) {
    return (static_cast<u64>(static_cast<u32>(hi)) << 32) | static_cast<u32>(lo);
}

}  // namespace

void exec_muldiv(EeCore& c, u32 w, unsigned pipe) {
    const unsigned p = pipe & 1u;
    u64& lo = c.s.lo.d[p];
    u64& hi = c.s.hi.d[p];
    const u32 rs = gpr32(c, mips::rs(w));
    const u32 rt = gpr32(c, mips::rt(w));
    const u32 rd = mips::rd(w);

    switch (mips::funct(w) & 0x1Fu) {
        case 0x18: {  // MULT
            const u64 prod = static_cast<u64>(static_cast<s64>(static_cast<s32>(rs)) *
                                              static_cast<s64>(static_cast<s32>(rt)));
            store_split(lo, hi, prod);
            if (rd != 0) set_gpr64(c, rd, lo);
            return;
        }
        case 0x19: {  // MULTU
            const u64 prod = static_cast<u64>(rs) * static_cast<u64>(rt);
            store_split(lo, hi, prod);
            if (rd != 0) set_gpr64(c, rd, lo);
            return;
        }
        case 0x1A: {  // DIV
            const DivResult r = div_s32(static_cast<s32>(rs), static_cast<s32>(rt));
            lo = sx32(r.q);
            hi = sx32(r.r);
            return;
        }
        case 0x1B: {  // DIVU
            const DivResult r = divu_u32(rs, rt);
            lo = sx32(r.q);
            hi = sx32(r.r);
            return;
        }
        case 0x00: {  // MADD
            const u64 prod = static_cast<u64>(static_cast<s64>(static_cast<s32>(rs)) *
                                              static_cast<s64>(static_cast<s32>(rt)));
            store_split(lo, hi, accumulator(hi, lo) + prod);
            if (rd != 0) set_gpr64(c, rd, lo);
            return;
        }
        case 0x01: {  // MADDU
            const u64 prod = static_cast<u64>(rs) * static_cast<u64>(rt);
            store_split(lo, hi, accumulator(hi, lo) + prod);
            if (rd != 0) set_gpr64(c, rd, lo);
            return;
        }
        default:
            reserved_instruction(c, w);
            return;
    }
}

}  // namespace ps2::ee::interp
