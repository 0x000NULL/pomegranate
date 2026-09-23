// VU micro instruction field decoding, private to vu_ops_upper.cpp /
// vu_ops_lower.cpp (M5, lane O). Encodings: ps2autotests
// tests/vu/assemble/{encoding.h,ops.cpp} (ISC) and ps2tek "VU Instruction
// Format and Decoding".
//
// Upper word:  I E M D T (bits 31..27) | dest 24..21 | ft 20..16 | fs 15..11
//              | fd 10..6 | op 5..0. op 0x00..0x1B = the bc forms (op >> 2,
//              bc = op & 3), 0x1C..0x2F = the three-register forms, 0x3C..
//              0x3F = an 11-bit opcode in bits 10..0 (the ACC/bc-ACC forms
//              and the two-register forms; fd is part of the opcode).
// Lower word:  bits 31..25 = 0x40 selects the "special" group whose op is
//              bits 5..0 (IADD/ISUB/IADDI/IAND/IOR) or, for 0x3C..0x3F, the
//              11-bit opcode in bits 10..0. Any other value of bits 31..25 is
//              a 7-bit opcode (LQ/SQ/ILW/ISW/IADDIU/ISUBIU/flag ops/branches).
// Register fields hold VF numbers for float operands and VI numbers (low 4
// bits of the 5-bit field) for integer operands.
#pragma once
#include "common/types.h"

namespace ps2::vu::dec {

constexpr unsigned dest(u32 w) { return (w >> 21) & 0xFu; }
constexpr unsigned ft(u32 w) { return (w >> 16) & 0x1Fu; }
constexpr unsigned fs(u32 w) { return (w >> 11) & 0x1Fu; }
constexpr unsigned fd(u32 w) { return (w >> 6) & 0x1Fu; }
constexpr unsigned bc(u32 w) { return w & 3u; }
/// fsf (bits 22..21) / ftf (bits 24..23): the lane the FDIV/EFU/MTIR/RINIT/
/// RXOR forms select.
constexpr unsigned fsf(u32 w) { return (w >> 21) & 3u; }
constexpr unsigned ftf(u32 w) { return (w >> 23) & 3u; }
/// VI register numbers in the ft / fs / fd fields.
constexpr unsigned it(u32 w) { return ft(w) & 15u; }
constexpr unsigned is(u32 w) { return fs(w) & 15u; }
constexpr unsigned id(u32 w) { return fd(w) & 15u; }

/// imm5 (bits 10..6), signed (IADDI).
constexpr s32 imm5(u32 w) {
    const u32 v = (w >> 6) & 0x1Fu;
    return (v & 0x10u) ? static_cast<s32>(v) - 32 : static_cast<s32>(v);
}
/// imm11 (bits 10..0), signed (LQ/SQ/ILW/ISW offsets, branch offsets).
constexpr s32 imm11(u32 w) {
    const u32 v = w & 0x7FFu;
    return (v & 0x400u) ? static_cast<s32>(v) - 0x800 : static_cast<s32>(v);
}
/// imm15: bits 10..0 plus bits 24..21 as bits 14..11 (IADDIU/ISUBIU; the
/// FS* ops take its low 12 bits).
constexpr u32 imm15(u32 w) { return (w & 0x7FFu) | ((w >> 10) & 0x7800u); }
constexpr u32 imm12(u32 w) { return imm15(w) & 0xFFFu; }
/// imm24 (bits 23..0), the FC* ops.
constexpr u32 imm24(u32 w) { return w & 0xFFFFFFu; }

// --- upper ------------------------------------------------------------------------

/// Low 6 bits: bc groups (op >> 2 for op < 0x1C).
namespace up {
inline constexpr u32 ADDbc = 0x0, SUBbc = 0x1, MADDbc = 0x2, MSUBbc = 0x3, MAXbc = 0x4, MINIbc = 0x5,
                     MULbc = 0x6;
inline constexpr u32 MULq = 0x1C, MAXi = 0x1D, MULi = 0x1E, MINIi = 0x1F, ADDq = 0x20, MADDq = 0x21,
                     ADDi = 0x22, MADDi = 0x23, SUBq = 0x24, MSUBq = 0x25, SUBi = 0x26, MSUBi = 0x27,
                     ADD = 0x28, MADD = 0x29, MUL = 0x2A, MAX = 0x2B, SUB = 0x2C, MSUB = 0x2D,
                     OPMSUB = 0x2E, MINI = 0x2F;
/// 11-bit opcodes (bits 10..0) when the low 6 bits are 0x3C..0x3F; the bc
/// ACC forms are (group << 2) | bc.
inline constexpr u32 ADDAbc = 0x0F, SUBAbc = 0x1F, MADDAbc = 0x2F, MSUBAbc = 0x3F, MULAbc = 0x6F;
inline constexpr u32 ITOF0 = 0x13C, ITOF4 = 0x13D, ITOF12 = 0x13E, ITOF15 = 0x13F, FTOI0 = 0x17C,
                     FTOI4 = 0x17D, FTOI12 = 0x17E, FTOI15 = 0x17F, MULAq = 0x1FC, ABS = 0x1FD,
                     MULAi = 0x1FE, CLIP = 0x1FF, ADDAq = 0x23C, MADDAq = 0x23D, ADDAi = 0x23E,
                     MADDAi = 0x23F, SUBAq = 0x27C, MSUBAq = 0x27D, SUBAi = 0x27E, MSUBAi = 0x27F,
                     ADDA = 0x2BC, MADDA = 0x2BD, MULA = 0x2BE, SUBA = 0x2FC, MSUBA = 0x2FD,
                     OPMULA = 0x2FE, NOP = 0x2FF;
}  // namespace up

constexpr u32 op6(u32 w) { return w & 0x3Fu; }
constexpr u32 op11(u32 w) { return w & 0x7FFu; }

// --- lower ------------------------------------------------------------------------

namespace lo {
/// Bits 31..25.
inline constexpr u32 LQ = 0x00, SQ = 0x01, ILW = 0x04, ISW = 0x05, IADDIU = 0x08, ISUBIU = 0x09,
                     FCEQ = 0x10, FCSET = 0x11, FCAND = 0x12, FCOR = 0x13, FSEQ = 0x14, FSSET = 0x15,
                     FSAND = 0x16, FSOR = 0x17, FMEQ = 0x18, FMAND = 0x1A, FMOR = 0x1B, FCGET = 0x1C,
                     B = 0x20, BAL = 0x21, JR = 0x24, JALR = 0x25, IBEQ = 0x28, IBNE = 0x29,
                     IBLTZ = 0x2C, IBGTZ = 0x2D, IBLEZ = 0x2E, IBGEZ = 0x2F, SPECIAL = 0x40;
/// Special group, bits 5..0.
inline constexpr u32 IADD = 0x30, ISUB = 0x31, IADDI = 0x32, IAND = 0x34, IOR = 0x35;
/// Special group, 11-bit opcodes (bits 10..0).
inline constexpr u32 MOVE = 0x33C, MR32 = 0x33D, LQI = 0x37C, SQI = 0x37D, LQD = 0x37E, SQD = 0x37F,
                     DIV = 0x3BC, SQRT = 0x3BD, RSQRT = 0x3BE, WAITQ = 0x3BF, MTIR = 0x3FC,
                     MFIR = 0x3FD, ILWR = 0x3FE, ISWR = 0x3FF, RNEXT = 0x43C, RGET = 0x43D,
                     RINIT = 0x43E, RXOR = 0x43F, MFP = 0x67C, XTOP = 0x6BC, XITOP = 0x6BD,
                     XGKICK = 0x6FC, ESADD = 0x73C, ERSADD = 0x73D, ELENG = 0x73E, ERLENG = 0x73F,
                     EATANxy = 0x77C, EATANxz = 0x77D, ESUM = 0x77E, ESQRT = 0x7BC, ERSQRT = 0x7BD,
                     ERCPR = 0x7BE, WAITP = 0x7BF, ESIN = 0x7FC, EATAN = 0x7FD, EEXP = 0x7FE;
}  // namespace lo

constexpr u32 op7(u32 w) { return w >> 25; }

}  // namespace ps2::vu::dec
