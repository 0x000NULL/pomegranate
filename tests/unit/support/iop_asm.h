// Test-only R3000A (IOP) instruction encoders, built on common/mips_decode.h
// enc_* helpers and iop/iop_decode.h opcode constants. MIPS I only - there
// is no encoder here for anything the IOP interpreter treats as Reserved
// Instruction (branch-likely, traps, SYNC, MOVZ/MOVN, 64-bit ops, FPU/VU,
// LD/SD/LQ/SQ/LL/SC): see iop_decode.h's header comment.
//
// This is a separate file from tests/unit/support/mips_asm.h (that one is
// shared and EE-specific; do not edit it from here). Register operands are
// register numbers; branch offsets are in instructions (words), matching
// the hardware's pc+4+(off<<2).
#pragma once
#include "common/mips_decode.h"
#include "iop/iop_decode.h"

namespace ps2::test::iop_asm {

using namespace ps2::mips;
namespace opc = ps2::iop::opc;

// --- generic shapes ------------------------------------------------------------
constexpr u32 r(u32 op_, u32 rs_, u32 rt_, u32 rd_, u32 sa_, u32 funct_) { return enc_r_type(op_, rs_, rt_, rd_, sa_, funct_); }
constexpr u32 i(u32 op_, u32 rs_, u32 rt_, s32 imm_) { return enc_i_type(op_, rs_, rt_, imm_); }

constexpr u32 special(u32 funct_, u32 rs_, u32 rt_, u32 rd_, u32 sa_ = 0) { return r(opc::SPECIAL, rs_, rt_, rd_, sa_, funct_); }
constexpr u32 regimm(u32 sub, u32 rs_, s32 imm_) { return i(opc::REGIMM, rs_, sub, imm_); }

// COP0
constexpr u32 mfc0(u32 rt_, u32 rd_) { return r(opc::COP0, opc::cop0::MF, rt_, rd_, 0, 0); }
constexpr u32 mtc0(u32 rt_, u32 rd_) { return r(opc::COP0, opc::cop0::MT, rt_, rd_, 0, 0); }
constexpr u32 rfe() { return r(opc::COP0, opc::cop0::CO, 0, 0, 0, opc::cop0::co::RFE); }

// --- loads / stores: (rt, base, offset) -------------------------------------------
constexpr u32 lb(u32 rt_, u32 base, s32 off) { return i(opc::LB, base, rt_, off); }
constexpr u32 lh(u32 rt_, u32 base, s32 off) { return i(opc::LH, base, rt_, off); }
constexpr u32 lw(u32 rt_, u32 base, s32 off) { return i(opc::LW, base, rt_, off); }
constexpr u32 lbu(u32 rt_, u32 base, s32 off) { return i(opc::LBU, base, rt_, off); }
constexpr u32 lhu(u32 rt_, u32 base, s32 off) { return i(opc::LHU, base, rt_, off); }
constexpr u32 lwl(u32 rt_, u32 base, s32 off) { return i(opc::LWL, base, rt_, off); }
constexpr u32 lwr(u32 rt_, u32 base, s32 off) { return i(opc::LWR, base, rt_, off); }
constexpr u32 sb(u32 rt_, u32 base, s32 off) { return i(opc::SB, base, rt_, off); }
constexpr u32 sh(u32 rt_, u32 base, s32 off) { return i(opc::SH, base, rt_, off); }
constexpr u32 sw(u32 rt_, u32 base, s32 off) { return i(opc::SW, base, rt_, off); }
constexpr u32 swl(u32 rt_, u32 base, s32 off) { return i(opc::SWL, base, rt_, off); }
constexpr u32 swr(u32 rt_, u32 base, s32 off) { return i(opc::SWR, base, rt_, off); }

// --- immediates: (rt, rs, imm) ------------------------------------------------------
constexpr u32 addi(u32 rt_, u32 rs_, s32 imm_) { return i(opc::ADDI, rs_, rt_, imm_); }
constexpr u32 addiu(u32 rt_, u32 rs_, s32 imm_) { return i(opc::ADDIU, rs_, rt_, imm_); }
constexpr u32 slti(u32 rt_, u32 rs_, s32 imm_) { return i(opc::SLTI, rs_, rt_, imm_); }
constexpr u32 sltiu(u32 rt_, u32 rs_, s32 imm_) { return i(opc::SLTIU, rs_, rt_, imm_); }
constexpr u32 andi(u32 rt_, u32 rs_, s32 imm_) { return i(opc::ANDI, rs_, rt_, imm_); }
constexpr u32 ori(u32 rt_, u32 rs_, s32 imm_) { return i(opc::ORI, rs_, rt_, imm_); }
constexpr u32 xori(u32 rt_, u32 rs_, s32 imm_) { return i(opc::XORI, rs_, rt_, imm_); }
constexpr u32 lui(u32 rt_, s32 imm_) { return i(opc::LUI, 0, rt_, imm_); }

// --- SPECIAL: three-operand (rd, rs, rt); shifts (rd, rt, sa) --------------------
namespace sp = opc::special;
constexpr u32 sll(u32 rd_, u32 rt_, u32 sa_) { return special(sp::SLL, 0, rt_, rd_, sa_); }
constexpr u32 srl(u32 rd_, u32 rt_, u32 sa_) { return special(sp::SRL, 0, rt_, rd_, sa_); }
constexpr u32 sra(u32 rd_, u32 rt_, u32 sa_) { return special(sp::SRA, 0, rt_, rd_, sa_); }
constexpr u32 sllv(u32 rd_, u32 rt_, u32 rs_) { return special(sp::SLLV, rs_, rt_, rd_); }
constexpr u32 srlv(u32 rd_, u32 rt_, u32 rs_) { return special(sp::SRLV, rs_, rt_, rd_); }
constexpr u32 srav(u32 rd_, u32 rt_, u32 rs_) { return special(sp::SRAV, rs_, rt_, rd_); }
constexpr u32 jr(u32 rs_) { return special(sp::JR, rs_, 0, 0); }
constexpr u32 jalr(u32 rd_, u32 rs_) { return special(sp::JALR, rs_, 0, rd_); }
constexpr u32 syscall(u32 code = 0) { return enc_syscall(code); }
constexpr u32 brk(u32 code = 0) { return enc_break(code); }
constexpr u32 mfhi(u32 rd_) { return special(sp::MFHI, 0, 0, rd_); }
constexpr u32 mthi(u32 rs_) { return special(sp::MTHI, rs_, 0, 0); }
constexpr u32 mflo(u32 rd_) { return special(sp::MFLO, 0, 0, rd_); }
constexpr u32 mtlo(u32 rs_) { return special(sp::MTLO, rs_, 0, 0); }
constexpr u32 mult(u32 rs_, u32 rt_) { return special(sp::MULT, rs_, rt_, 0); }
constexpr u32 multu(u32 rs_, u32 rt_) { return special(sp::MULTU, rs_, rt_, 0); }
constexpr u32 div_(u32 rs_, u32 rt_) { return special(sp::DIV, rs_, rt_, 0); }
constexpr u32 divu(u32 rs_, u32 rt_) { return special(sp::DIVU, rs_, rt_, 0); }
constexpr u32 add(u32 rd_, u32 rs_, u32 rt_) { return special(sp::ADD, rs_, rt_, rd_); }
constexpr u32 addu(u32 rd_, u32 rs_, u32 rt_) { return special(sp::ADDU, rs_, rt_, rd_); }
constexpr u32 sub(u32 rd_, u32 rs_, u32 rt_) { return special(sp::SUB, rs_, rt_, rd_); }
constexpr u32 subu(u32 rd_, u32 rs_, u32 rt_) { return special(sp::SUBU, rs_, rt_, rd_); }
constexpr u32 and_(u32 rd_, u32 rs_, u32 rt_) { return special(sp::AND, rs_, rt_, rd_); }
constexpr u32 or_(u32 rd_, u32 rs_, u32 rt_) { return special(sp::OR, rs_, rt_, rd_); }
constexpr u32 xor_(u32 rd_, u32 rs_, u32 rt_) { return special(sp::XOR, rs_, rt_, rd_); }
constexpr u32 nor(u32 rd_, u32 rs_, u32 rt_) { return special(sp::NOR, rs_, rt_, rd_); }
constexpr u32 slt(u32 rd_, u32 rs_, u32 rt_) { return special(sp::SLT, rs_, rt_, rd_); }
constexpr u32 sltu(u32 rd_, u32 rs_, u32 rt_) { return special(sp::SLTU, rs_, rt_, rd_); }
constexpr u32 nop() { return 0; }

// --- jumps / branches (offset in words) ----------------------------------------------
constexpr u32 j_(u32 target_addr) { return enc_j(target_addr); }
constexpr u32 jal(u32 target_addr) { return enc_jal(target_addr); }
constexpr u32 beq(u32 rs_, u32 rt_, s32 off) { return i(opc::BEQ, rs_, rt_, off); }
constexpr u32 bne(u32 rs_, u32 rt_, s32 off) { return i(opc::BNE, rs_, rt_, off); }
constexpr u32 blez(u32 rs_, s32 off) { return i(opc::BLEZ, rs_, 0, off); }
constexpr u32 bgtz(u32 rs_, s32 off) { return i(opc::BGTZ, rs_, 0, off); }
namespace ri = opc::regimm;
constexpr u32 bltz(u32 rs_, s32 off) { return regimm(ri::BLTZ, rs_, off); }
constexpr u32 bgez(u32 rs_, s32 off) { return regimm(ri::BGEZ, rs_, off); }
constexpr u32 bltzal(u32 rs_, s32 off) { return regimm(ri::BLTZAL, rs_, off); }
constexpr u32 bgezal(u32 rs_, s32 off) { return regimm(ri::BGEZAL, rs_, off); }

}  // namespace ps2::test::iop_asm
