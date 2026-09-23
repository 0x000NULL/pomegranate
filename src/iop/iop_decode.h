// R3000A (IOP) opcode tables: MIPS I only. The IOP core is a plain MIPS I
// implementation (ps2tek: "IOP ... R3000A-compatible"); it has none of the
// R5900/MIPS-II-and-later extras the EE interpreter decodes:
//   - no branch-likely family (BEQL/BNEL/BLEZL/BGTZL, REGIMM's *L/*ALL rows)
//   - no trap instructions (TEQ/TNE/TGE.../TEQI/TNEI/...): MIPS II+
//   - no SYNC, MOVZ/MOVN, MFSA/MTSA, 64-bit GPRs or D*-family opcodes
//   - no FPU/VU coprocessors (COP1/COP2), no LWC/SWC/LQ/SQ, no LL/SC, no LD/SD
//   - no on-chip MMU/TLB opcodes
// Anything in that list, and anything else this table has no row for, is
// Reserved Instruction on real hardware (iop_interp*.cpp raises RI and
// counts it under Cat::iop_op via reserved_instruction()).
//
// Field extractors are common/mips_decode.h (shared with the EE). Numeric
// values for the subset the EE also decodes are the same MIPS I bit
// patterns ee_decode.h already uses (both cores agree on the base ISA);
// they are independent constants here so lane I never depends on ee/.
//
// Sources (clean room): ps2tek "IOP" and the public MIPS I / IDT R30xx
// architecture (industry-standard ISA encoding, not any emulator's code).
#pragma once
#include "common/mips_decode.h"
#include "common/types.h"

namespace ps2::iop::opc {

// --- Primary opcode (bits 31..26) -------------------------------------------
enum : u32 {
    SPECIAL = 0x00, REGIMM = 0x01, J = 0x02, JAL = 0x03, BEQ = 0x04, BNE = 0x05, BLEZ = 0x06, BGTZ = 0x07,
    ADDI = 0x08, ADDIU = 0x09, SLTI = 0x0A, SLTIU = 0x0B, ANDI = 0x0C, ORI = 0x0D, XORI = 0x0E, LUI = 0x0F,
    COP0 = 0x10,
    LB = 0x20, LH = 0x21, LWL = 0x22, LW = 0x23, LBU = 0x24, LHU = 0x25, LWR = 0x26,
    SB = 0x28, SH = 0x29, SWL = 0x2A, SW = 0x2B, SWR = 0x2E,
};

// --- SPECIAL (op 0x00) function field (bits 5..0) -------------------------
namespace special {
enum : u32 {
    SLL = 0x00, SRL = 0x02, SRA = 0x03, SLLV = 0x04, SRLV = 0x06, SRAV = 0x07,
    JR = 0x08, JALR = 0x09, SYSCALL = 0x0C, BREAK = 0x0D,
    MFHI = 0x10, MTHI = 0x11, MFLO = 0x12, MTLO = 0x13,
    MULT = 0x18, MULTU = 0x19, DIV = 0x1A, DIVU = 0x1B,
    ADD = 0x20, ADDU = 0x21, SUB = 0x22, SUBU = 0x23, AND = 0x24, OR = 0x25, XOR = 0x26, NOR = 0x27,
    SLT = 0x2A, SLTU = 0x2B,
};
}  // namespace special

// --- REGIMM (op 0x01) rt field (bits 20..16) ---------------------------------
namespace regimm {
enum : u32 { BLTZ = 0x00, BGEZ = 0x01, BLTZAL = 0x10, BGEZAL = 0x11 };
}  // namespace regimm

// --- COP0 (op 0x10) rs field (bits 25..21) and CO function (bits 5..0) ------
namespace cop0 {
enum : u32 { MF = 0x00, MT = 0x04, CO = 0x10 };
namespace co {
enum : u32 { RFE = 0x10 };
}  // namespace co
}  // namespace cop0

}  // namespace ps2::iop::opc
