// R5900 opcode tables: every primary opcode, SPECIAL/REGIMM function, COP0/
// COP1/COP2 sub-opcode and MMI sub-function the EE interpreter decodes, as
// named constants. Sources: ps2tek "EE Instruction Decoding" (primary,
// SPECIAL, REGIMM, COP0, COP1, MMI0-3 tables), ps2autotests' VU assembler
// table (COP2 special1/special2), and the MIPS III/IV architecture for the
// rows both agree on. Field extractors live in common/mips_decode.h; the
// COP1/COP2-specific ones are added here.
//
// Rows that ps2tek marks "----" (DMULT/DMULTU/DDIV/DDIVU, LL/SC/LLD/SCD,
// LDC1/SDC1, LWC2/SWC2) are deliberately absent: the R5900 raises a
// Reserved Instruction exception for them (DECISIONS.md M1).
#pragma once
#include "common/mips_decode.h"
#include "common/types.h"

namespace ps2::ee::opc {

// --- Primary opcode (bits 31..26) -------------------------------------------
enum : u32 {
    SPECIAL = 0x00, REGIMM = 0x01, J = 0x02, JAL = 0x03, BEQ = 0x04, BNE = 0x05, BLEZ = 0x06, BGTZ = 0x07,
    ADDI = 0x08, ADDIU = 0x09, SLTI = 0x0A, SLTIU = 0x0B, ANDI = 0x0C, ORI = 0x0D, XORI = 0x0E, LUI = 0x0F,
    COP0 = 0x10, COP1 = 0x11, COP2 = 0x12, BEQL = 0x14, BNEL = 0x15, BLEZL = 0x16, BGTZL = 0x17,
    DADDI = 0x18, DADDIU = 0x19, LDL = 0x1A, LDR = 0x1B, MMI = 0x1C, LQ = 0x1E, SQ = 0x1F,
    LB = 0x20, LH = 0x21, LWL = 0x22, LW = 0x23, LBU = 0x24, LHU = 0x25, LWR = 0x26, LWU = 0x27,
    SB = 0x28, SH = 0x29, SWL = 0x2A, SW = 0x2B, SDL = 0x2C, SDR = 0x2D, SWR = 0x2E, CACHE = 0x2F,
    LWC1 = 0x31, PREF = 0x33, LQC2 = 0x36, LD = 0x37, SWC1 = 0x39, SQC2 = 0x3E, SD = 0x3F,
};

// --- SPECIAL (op 0x00) function field (bits 5..0) -------------------------
namespace special {
enum : u32 {
    SLL = 0x00, SRL = 0x02, SRA = 0x03, SLLV = 0x04, SRLV = 0x06, SRAV = 0x07,
    JR = 0x08, JALR = 0x09, MOVZ = 0x0A, MOVN = 0x0B, SYSCALL = 0x0C, BREAK = 0x0D, SYNC = 0x0F,
    MFHI = 0x10, MTHI = 0x11, MFLO = 0x12, MTLO = 0x13, DSLLV = 0x14, DSRLV = 0x16, DSRAV = 0x17,
    MULT = 0x18, MULTU = 0x19, DIV = 0x1A, DIVU = 0x1B,
    ADD = 0x20, ADDU = 0x21, SUB = 0x22, SUBU = 0x23, AND = 0x24, OR = 0x25, XOR = 0x26, NOR = 0x27,
    MFSA = 0x28, MTSA = 0x29, SLT = 0x2A, SLTU = 0x2B, DADD = 0x2C, DADDU = 0x2D, DSUB = 0x2E, DSUBU = 0x2F,
    TGE = 0x30, TGEU = 0x31, TLT = 0x32, TLTU = 0x33, TEQ = 0x34, TNE = 0x36,
    DSLL = 0x38, DSRL = 0x3A, DSRA = 0x3B, DSLL32 = 0x3C, DSRL32 = 0x3E, DSRA32 = 0x3F,
};
}  // namespace special

// --- REGIMM (op 0x01) rt field (bits 20..16) ---------------------------------
namespace regimm {
enum : u32 {
    BLTZ = 0x00, BGEZ = 0x01, BLTZL = 0x02, BGEZL = 0x03,
    TGEI = 0x08, TGEIU = 0x09, TLTI = 0x0A, TLTIU = 0x0B, TEQI = 0x0C, TNEI = 0x0E,
    BLTZAL = 0x10, BGEZAL = 0x11, BLTZALL = 0x12, BGEZALL = 0x13,
    MTSAB = 0x18, MTSAH = 0x19,
};
}  // namespace regimm

// --- COP0 (op 0x10) rs field (bits 25..21) and CO function (bits 5..0) ------
namespace cop0 {
enum : u32 { MFC0 = 0x00, MTC0 = 0x04, BC0 = 0x08, CO = 0x10 };
/// BC0 condition in rt.
enum : u32 { BC0F = 0, BC0T = 1, BC0FL = 2, BC0TL = 3 };
namespace co {
enum : u32 { TLBR = 0x01, TLBWI = 0x02, TLBWR = 0x06, TLBP = 0x08, ERET = 0x18, EI = 0x38, DI = 0x39 };
}  // namespace co
}  // namespace cop0

// --- COP1 (op 0x11) ----------------------------------------------------------
/// rs field: MFC1 CFC1 MTC1 CTC1 BC1, then the S (0x10) and W (0x14) formats.
/// Operand fields for the S/W formats: ft = bits 20..16, fs = 15..11,
/// fd = 10..6, function = 5..0.
namespace cop1 {
enum : u32 { MFC1 = 0x00, CFC1 = 0x02, MTC1 = 0x04, CTC1 = 0x06, BC1 = 0x08, S = 0x10, W = 0x14 };
/// BC1 condition in rt.
enum : u32 { BC1F = 0, BC1T = 1, BC1FL = 2, BC1TL = 3 };
/// fmt = S function codes (ps2tek "FPU.S" table).
namespace s {
enum : u32 {
    ADD = 0x00, SUB = 0x01, MUL = 0x02, DIV = 0x03, SQRT = 0x04, ABS = 0x05, MOV = 0x06, NEG = 0x07,
    RSQRT = 0x16,
    ADDA = 0x18, SUBA = 0x19, MULA = 0x1A, MADD = 0x1C, MSUB = 0x1D, MADDA = 0x1E, MSUBA = 0x1F,
    CVT_W = 0x24, MAX = 0x28, MIN = 0x29,
    C_F = 0x30, C_EQ = 0x32, C_LT = 0x34, C_LE = 0x36,
};
}  // namespace s
/// fmt = W function codes.
namespace w {
enum : u32 { CVT_S = 0x20 };
}  // namespace w
}  // namespace cop1

// --- COP2 (op 0x12) ----------------------------------------------------------
/// rs field: register moves and BC2; rs 0x10..0x1F is a VU macro
/// instruction whose low 25 bits are laid out exactly like a VU upper
/// instruction word: dest = bits 24..21 (x y z w), ft = 20..16, fs = 15..11,
/// fd = 10..6, function = 5..0. Function 0x3C..0x3F selects "special2",
/// indexed by (sa << 2) | (function & 3).
namespace cop2 {
enum : u32 { QMFC2 = 0x01, CFC2 = 0x02, QMTC2 = 0x05, CTC2 = 0x06, BC2 = 0x08, SPECIAL_MIN = 0x10 };
enum : u32 { BC2F = 0, BC2T = 1, BC2FL = 2, BC2TL = 3 };
/// Bit 0 of a QMFC2/QMTC2/CFC2/CTC2 word: the ".I" interlock form.
inline constexpr u32 INTERLOCK = 1u;
/// special1 function codes (bits 5..0). "bc" forms use bits 1..0 as the
/// broadcast component (0 x, 1 y, 2 z, 3 w).
namespace s1 {
enum : u32 {
    VADDbc = 0x00, VSUBbc = 0x04, VMADDbc = 0x08, VMSUBbc = 0x0C, VMAXbc = 0x10, VMINIbc = 0x14, VMULbc = 0x18,
    VMULq = 0x1C, VMAXi = 0x1D, VMULi = 0x1E, VMINIi = 0x1F,
    VADDq = 0x20, VMADDq = 0x21, VADDi = 0x22, VMADDi = 0x23, VSUBq = 0x24, VMSUBq = 0x25, VSUBi = 0x26, VMSUBi = 0x27,
    VADD = 0x28, VMADD = 0x29, VMUL = 0x2A, VMAX = 0x2B, VSUB = 0x2C, VMSUB = 0x2D, VOPMSUB = 0x2E, VMINI = 0x2F,
    VIADD = 0x30, VISUB = 0x31, VIADDI = 0x32, VIAND = 0x34, VIOR = 0x35,
    VCALLMS = 0x38, VCALLMSR = 0x39,
    SPECIAL2_MIN = 0x3C,
};
}  // namespace s1
/// special2 index = (sa << 2) | (function & 3).
namespace s2 {
enum : u32 {
    VADDAbc = 0x00, VSUBAbc = 0x04, VMADDAbc = 0x08, VMSUBAbc = 0x0C,
    VITOF0 = 0x10, VITOF4 = 0x11, VITOF12 = 0x12, VITOF15 = 0x13,
    VFTOI0 = 0x14, VFTOI4 = 0x15, VFTOI12 = 0x16, VFTOI15 = 0x17,
    VMULAbc = 0x18, VMULAq = 0x1C, VABS = 0x1D, VMULAi = 0x1E, VCLIP = 0x1F,
    VADDAq = 0x20, VMADDAq = 0x21, VADDAi = 0x22, VMADDAi = 0x23, VSUBAq = 0x24, VMSUBAq = 0x25, VSUBAi = 0x26, VMSUBAi = 0x27,
    VADDA = 0x28, VMADDA = 0x29, VMULA = 0x2A, VSUBA = 0x2C, VMSUBA = 0x2D, VOPMULA = 0x2E, VNOP = 0x2F,
    VMOVE = 0x30, VMR32 = 0x31, VLQI = 0x34, VSQI = 0x35, VLQD = 0x36, VSQD = 0x37,
    VDIV = 0x38, VSQRT = 0x39, VRSQRT = 0x3A, VWAITQ = 0x3B, VMTIR = 0x3C, VMFIR = 0x3D, VILWR = 0x3E, VISWR = 0x3F,
    VRNEXT = 0x40, VRGET = 0x41, VRINIT = 0x42, VRXOR = 0x43,
};
}  // namespace s2
}  // namespace cop2

// --- MMI (op 0x1C) function field (bits 5..0) --------------------------------
namespace mmi {
enum : u32 {
    MADD = 0x00, MADDU = 0x01, PLZCW = 0x04, MMI0 = 0x08, MMI2 = 0x09,
    MFHI1 = 0x10, MTHI1 = 0x11, MFLO1 = 0x12, MTLO1 = 0x13,
    MULT1 = 0x18, MULTU1 = 0x19, DIV1 = 0x1A, DIVU1 = 0x1B, MADD1 = 0x20, MADDU1 = 0x21,
    MMI1 = 0x28, MMI3 = 0x29, PMFHL = 0x30, PMTHL = 0x31,
    PSLLH = 0x34, PSRLH = 0x36, PSRAH = 0x37, PSLLW = 0x3C, PSRLW = 0x3E, PSRAW = 0x3F,
};
/// PMFHL variant (sa field) / PMTHL (sa = 0 -> .LW).
namespace pmfhl {
enum : u32 { LW = 0, UW = 1, SLW = 2, LH = 3, SH = 4 };
}  // namespace pmfhl
/// MMI0 sub-function (sa field, bits 10..6).
namespace mmi0 {
enum : u32 {
    PADDW = 0x00, PSUBW = 0x01, PCGTW = 0x02, PMAXW = 0x03, PADDH = 0x04, PSUBH = 0x05, PCGTH = 0x06, PMAXH = 0x07,
    PADDB = 0x08, PSUBB = 0x09, PCGTB = 0x0A,
    PADDSW = 0x10, PSUBSW = 0x11, PEXTLW = 0x12, PPACW = 0x13, PADDSH = 0x14, PSUBSH = 0x15, PEXTLH = 0x16, PPACH = 0x17,
    PADDSB = 0x18, PSUBSB = 0x19, PEXTLB = 0x1A, PPACB = 0x1B, PEXT5 = 0x1E, PPAC5 = 0x1F,
};
}  // namespace mmi0
namespace mmi1 {
enum : u32 {
    PABSW = 0x01, PCEQW = 0x02, PMINW = 0x03, PADSBH = 0x04, PABSH = 0x05, PCEQH = 0x06, PMINH = 0x07, PCEQB = 0x0A,
    PADDUW = 0x10, PSUBUW = 0x11, PEXTUW = 0x12, PADDUH = 0x14, PSUBUH = 0x15, PEXTUH = 0x16,
    PADDUB = 0x18, PSUBUB = 0x19, PEXTUB = 0x1A, QFSRV = 0x1B,
};
}  // namespace mmi1
namespace mmi2 {
enum : u32 {
    PMADDW = 0x00, PSLLVW = 0x02, PSRLVW = 0x03, PMSUBW = 0x04, PMFHI = 0x08, PMFLO = 0x09, PINTH = 0x0A,
    PMULTW = 0x0C, PDIVW = 0x0D, PCPYLD = 0x0E, PMADDH = 0x10, PHMADH = 0x11, PAND = 0x12, PXOR = 0x13,
    PMSUBH = 0x14, PHMSBH = 0x15, PEXEH = 0x1A, PREVH = 0x1B, PMULTH = 0x1C, PDIVBW = 0x1D, PEXEW = 0x1E, PROT3W = 0x1F,
};
}  // namespace mmi2
namespace mmi3 {
enum : u32 {
    PMADDUW = 0x00, PSRAVW = 0x03, PMTHI = 0x08, PMTLO = 0x09, PINTEH = 0x0A, PMULTUW = 0x0C, PDIVUW = 0x0D,
    PCPYUD = 0x0E, POR = 0x12, PNOR = 0x13, PEXCH = 0x1A, PCPYH = 0x1B, PEXCW = 0x1E,
};
}  // namespace mmi3
}  // namespace mmi

// --- Extra field extractors ----------------------------------------------------
/// COP1 S/W-format operands.
constexpr u32 ft(u32 w) { return mips::rt(w); }
constexpr u32 fs(u32 w) { return mips::rd(w); }
constexpr u32 fd(u32 w) { return mips::sa(w); }
/// COP2 macro word: dest mask (bit 3 = x ... bit 0 = w), broadcast field,
/// special2 index. ft/fs/fd are the same positions as COP1.
constexpr u32 vdest(u32 w) { return (w >> 21) & 0xFu; }
constexpr u32 vbc(u32 w) { return w & 3u; }
constexpr u32 special2_index(u32 w) { return (mips::sa(w) << 2) | (w & 3u); }
/// VU integer-register fields of the macro integer ops (VIADD etc.):
/// it = bits 20..16, is = 15..11, id = 10..6; VIADDI imm5 = bits 10..6.
constexpr u32 vit(u32 w) { return mips::rt(w); }
constexpr u32 vis(u32 w) { return mips::rd(w); }
constexpr u32 vid(u32 w) { return mips::sa(w); }

}  // namespace ps2::ee::opc
