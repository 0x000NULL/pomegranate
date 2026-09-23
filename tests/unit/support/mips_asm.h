// Test-only R5900 instruction encoders, built on ee/ee_decode.h constants.
// Generic builders (r/i/j and the per-family shapes) cover every
// instruction; the named wrappers are the ones tests use most. Lanes that
// need more named forms add them in their own test file's anonymous
// namespace (this header is shared; do not edit it from a lane).
//
// Register operands are register numbers; branch offsets are in
// instructions (words), matching the hardware's pc+4+(off<<2).
#pragma once
#include "common/mips_decode.h"
#include "ee/ee_decode.h"

namespace ps2::test::mips_asm {

using namespace ps2::mips;
namespace opc = ps2::ee::opc;

// --- generic shapes ------------------------------------------------------------
constexpr u32 r(u32 op_, u32 rs_, u32 rt_, u32 rd_, u32 sa_, u32 funct_) { return enc_r_type(op_, rs_, rt_, rd_, sa_, funct_); }
constexpr u32 i(u32 op_, u32 rs_, u32 rt_, s32 imm_) { return enc_i_type(op_, rs_, rt_, imm_); }
constexpr u32 j(u32 op_, u32 addr) { return enc_j_type(op_, addr); }

constexpr u32 special(u32 funct_, u32 rs_, u32 rt_, u32 rd_, u32 sa_ = 0) { return r(opc::SPECIAL, rs_, rt_, rd_, sa_, funct_); }
constexpr u32 regimm(u32 sub, u32 rs_, s32 imm_) { return i(opc::REGIMM, rs_, sub, imm_); }
constexpr u32 mmi(u32 funct_, u32 rs_, u32 rt_, u32 rd_, u32 sa_ = 0) { return r(opc::MMI, rs_, rt_, rd_, sa_, funct_); }
constexpr u32 mmi0(u32 sub, u32 rs_, u32 rt_, u32 rd_) { return mmi(opc::mmi::MMI0, rs_, rt_, rd_, sub); }
constexpr u32 mmi1(u32 sub, u32 rs_, u32 rt_, u32 rd_) { return mmi(opc::mmi::MMI1, rs_, rt_, rd_, sub); }
constexpr u32 mmi2(u32 sub, u32 rs_, u32 rt_, u32 rd_) { return mmi(opc::mmi::MMI2, rs_, rt_, rd_, sub); }
constexpr u32 mmi3(u32 sub, u32 rs_, u32 rt_, u32 rd_) { return mmi(opc::mmi::MMI3, rs_, rt_, rd_, sub); }

// COP0
constexpr u32 mfc0(u32 rt_, u32 rd_) { return r(opc::COP0, opc::cop0::MFC0, rt_, rd_, 0, 0); }
constexpr u32 mtc0(u32 rt_, u32 rd_) { return r(opc::COP0, opc::cop0::MTC0, rt_, rd_, 0, 0); }
constexpr u32 bc0(u32 cond, s32 off) { return i(opc::COP0, opc::cop0::BC0, cond, off); }
constexpr u32 cop0_co(u32 funct_) { return r(opc::COP0, opc::cop0::CO, 0, 0, 0, funct_); }
constexpr u32 eret() { return cop0_co(opc::cop0::co::ERET); }
constexpr u32 ei() { return cop0_co(opc::cop0::co::EI); }
constexpr u32 di() { return cop0_co(opc::cop0::co::DI); }
constexpr u32 tlbwi() { return cop0_co(opc::cop0::co::TLBWI); }

// COP1
constexpr u32 cop1_s(u32 funct_, u32 ft_, u32 fs_, u32 fd_) { return r(opc::COP1, opc::cop1::S, ft_, fs_, fd_, funct_); }
constexpr u32 cop1_w(u32 funct_, u32 ft_, u32 fs_, u32 fd_) { return r(opc::COP1, opc::cop1::W, ft_, fs_, fd_, funct_); }
constexpr u32 mfc1(u32 rt_, u32 fs_) { return r(opc::COP1, opc::cop1::MFC1, rt_, fs_, 0, 0); }
constexpr u32 cfc1(u32 rt_, u32 fs_) { return r(opc::COP1, opc::cop1::CFC1, rt_, fs_, 0, 0); }
constexpr u32 mtc1(u32 rt_, u32 fs_) { return r(opc::COP1, opc::cop1::MTC1, rt_, fs_, 0, 0); }
constexpr u32 ctc1(u32 rt_, u32 fs_) { return r(opc::COP1, opc::cop1::CTC1, rt_, fs_, 0, 0); }
constexpr u32 bc1(u32 cond, s32 off) { return i(opc::COP1, opc::cop1::BC1, cond, off); }
constexpr u32 lwc1(u32 ft_, u32 base, s32 off) { return i(opc::LWC1, base, ft_, off); }
constexpr u32 swc1(u32 ft_, u32 base, s32 off) { return i(opc::SWC1, base, ft_, off); }

// COP2. special1: dest in bits 24..21 (x=8 y=4 z=2 w=1), rs bit 4 set.
constexpr u32 cop2_s1(u32 funct_, u32 dest, u32 ft_, u32 fs_, u32 fd_) {
    return (opc::COP2 << 26) | (1u << 25) | ((dest & 0xFu) << 21) | ((ft_ & 0x1Fu) << 16) | ((fs_ & 0x1Fu) << 11) |
           ((fd_ & 0x1Fu) << 6) | (funct_ & 0x3Fu);
}
/// special2 index = (sa << 2) | (funct & 3); fd field carries sa.
constexpr u32 cop2_s2(u32 idx, u32 dest, u32 ft_, u32 fs_) {
    return cop2_s1(0x3Cu | (idx & 3u), dest, ft_, fs_, idx >> 2);
}
constexpr u32 qmfc2(u32 rt_, u32 fs_, bool interlock = false) { return r(opc::COP2, opc::cop2::QMFC2, rt_, fs_, 0, interlock ? 1u : 0u); }
constexpr u32 qmtc2(u32 rt_, u32 fs_, bool interlock = false) { return r(opc::COP2, opc::cop2::QMTC2, rt_, fs_, 0, interlock ? 1u : 0u); }
constexpr u32 cfc2(u32 rt_, u32 fs_, bool interlock = false) { return r(opc::COP2, opc::cop2::CFC2, rt_, fs_, 0, interlock ? 1u : 0u); }
constexpr u32 ctc2(u32 rt_, u32 fs_, bool interlock = false) { return r(opc::COP2, opc::cop2::CTC2, rt_, fs_, 0, interlock ? 1u : 0u); }
constexpr u32 bc2(u32 cond, s32 off) { return i(opc::COP2, opc::cop2::BC2, cond, off); }
constexpr u32 lqc2(u32 ft_, u32 base, s32 off) { return i(opc::LQC2, base, ft_, off); }
constexpr u32 sqc2(u32 ft_, u32 base, s32 off) { return i(opc::SQC2, base, ft_, off); }

// --- loads / stores: (rt, base, offset) -------------------------------------------
constexpr u32 lb(u32 rt_, u32 base, s32 off) { return i(opc::LB, base, rt_, off); }
constexpr u32 lh(u32 rt_, u32 base, s32 off) { return i(opc::LH, base, rt_, off); }
constexpr u32 lw(u32 rt_, u32 base, s32 off) { return i(opc::LW, base, rt_, off); }
constexpr u32 lbu(u32 rt_, u32 base, s32 off) { return i(opc::LBU, base, rt_, off); }
constexpr u32 lhu(u32 rt_, u32 base, s32 off) { return i(opc::LHU, base, rt_, off); }
constexpr u32 lwu(u32 rt_, u32 base, s32 off) { return i(opc::LWU, base, rt_, off); }
constexpr u32 ld(u32 rt_, u32 base, s32 off) { return i(opc::LD, base, rt_, off); }
constexpr u32 lq(u32 rt_, u32 base, s32 off) { return i(opc::LQ, base, rt_, off); }
constexpr u32 lwl(u32 rt_, u32 base, s32 off) { return i(opc::LWL, base, rt_, off); }
constexpr u32 lwr(u32 rt_, u32 base, s32 off) { return i(opc::LWR, base, rt_, off); }
constexpr u32 ldl(u32 rt_, u32 base, s32 off) { return i(opc::LDL, base, rt_, off); }
constexpr u32 ldr(u32 rt_, u32 base, s32 off) { return i(opc::LDR, base, rt_, off); }
constexpr u32 sb(u32 rt_, u32 base, s32 off) { return i(opc::SB, base, rt_, off); }
constexpr u32 sh(u32 rt_, u32 base, s32 off) { return i(opc::SH, base, rt_, off); }
constexpr u32 sw(u32 rt_, u32 base, s32 off) { return i(opc::SW, base, rt_, off); }
constexpr u32 sd(u32 rt_, u32 base, s32 off) { return i(opc::SD, base, rt_, off); }
constexpr u32 sq(u32 rt_, u32 base, s32 off) { return i(opc::SQ, base, rt_, off); }
constexpr u32 swl(u32 rt_, u32 base, s32 off) { return i(opc::SWL, base, rt_, off); }
constexpr u32 swr(u32 rt_, u32 base, s32 off) { return i(opc::SWR, base, rt_, off); }
constexpr u32 sdl(u32 rt_, u32 base, s32 off) { return i(opc::SDL, base, rt_, off); }
constexpr u32 sdr(u32 rt_, u32 base, s32 off) { return i(opc::SDR, base, rt_, off); }

// --- immediates: (rt, rs, imm) ------------------------------------------------------
constexpr u32 addi(u32 rt_, u32 rs_, s32 imm_) { return i(opc::ADDI, rs_, rt_, imm_); }
constexpr u32 addiu(u32 rt_, u32 rs_, s32 imm_) { return i(opc::ADDIU, rs_, rt_, imm_); }
constexpr u32 slti(u32 rt_, u32 rs_, s32 imm_) { return i(opc::SLTI, rs_, rt_, imm_); }
constexpr u32 sltiu(u32 rt_, u32 rs_, s32 imm_) { return i(opc::SLTIU, rs_, rt_, imm_); }
constexpr u32 andi(u32 rt_, u32 rs_, s32 imm_) { return i(opc::ANDI, rs_, rt_, imm_); }
constexpr u32 ori(u32 rt_, u32 rs_, s32 imm_) { return i(opc::ORI, rs_, rt_, imm_); }
constexpr u32 xori(u32 rt_, u32 rs_, s32 imm_) { return i(opc::XORI, rs_, rt_, imm_); }
constexpr u32 lui(u32 rt_, s32 imm_) { return i(opc::LUI, 0, rt_, imm_); }
constexpr u32 daddi(u32 rt_, u32 rs_, s32 imm_) { return i(opc::DADDI, rs_, rt_, imm_); }
constexpr u32 daddiu(u32 rt_, u32 rs_, s32 imm_) { return i(opc::DADDIU, rs_, rt_, imm_); }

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
constexpr u32 movz(u32 rd_, u32 rs_, u32 rt_) { return special(sp::MOVZ, rs_, rt_, rd_); }
constexpr u32 movn(u32 rd_, u32 rs_, u32 rt_) { return special(sp::MOVN, rs_, rt_, rd_); }
constexpr u32 syscall(u32 code = 0) { return enc_syscall(code); }
constexpr u32 brk(u32 code = 0) { return enc_break(code); }
constexpr u32 sync() { return special(sp::SYNC, 0, 0, 0); }
constexpr u32 mfhi(u32 rd_) { return special(sp::MFHI, 0, 0, rd_); }
constexpr u32 mthi(u32 rs_) { return special(sp::MTHI, rs_, 0, 0); }
constexpr u32 mflo(u32 rd_) { return special(sp::MFLO, 0, 0, rd_); }
constexpr u32 mtlo(u32 rs_) { return special(sp::MTLO, rs_, 0, 0); }
constexpr u32 dsllv(u32 rd_, u32 rt_, u32 rs_) { return special(sp::DSLLV, rs_, rt_, rd_); }
constexpr u32 dsrlv(u32 rd_, u32 rt_, u32 rs_) { return special(sp::DSRLV, rs_, rt_, rd_); }
constexpr u32 dsrav(u32 rd_, u32 rt_, u32 rs_) { return special(sp::DSRAV, rs_, rt_, rd_); }
constexpr u32 mult(u32 rs_, u32 rt_, u32 rd_ = 0) { return special(sp::MULT, rs_, rt_, rd_); }
constexpr u32 multu(u32 rs_, u32 rt_, u32 rd_ = 0) { return special(sp::MULTU, rs_, rt_, rd_); }
constexpr u32 div(u32 rs_, u32 rt_) { return special(sp::DIV, rs_, rt_, 0); }
constexpr u32 divu(u32 rs_, u32 rt_) { return special(sp::DIVU, rs_, rt_, 0); }
constexpr u32 add(u32 rd_, u32 rs_, u32 rt_) { return special(sp::ADD, rs_, rt_, rd_); }
constexpr u32 addu(u32 rd_, u32 rs_, u32 rt_) { return special(sp::ADDU, rs_, rt_, rd_); }
constexpr u32 sub(u32 rd_, u32 rs_, u32 rt_) { return special(sp::SUB, rs_, rt_, rd_); }
constexpr u32 subu(u32 rd_, u32 rs_, u32 rt_) { return special(sp::SUBU, rs_, rt_, rd_); }
constexpr u32 and_(u32 rd_, u32 rs_, u32 rt_) { return special(sp::AND, rs_, rt_, rd_); }
constexpr u32 or_(u32 rd_, u32 rs_, u32 rt_) { return special(sp::OR, rs_, rt_, rd_); }
constexpr u32 xor_(u32 rd_, u32 rs_, u32 rt_) { return special(sp::XOR, rs_, rt_, rd_); }
constexpr u32 nor(u32 rd_, u32 rs_, u32 rt_) { return special(sp::NOR, rs_, rt_, rd_); }
constexpr u32 mfsa(u32 rd_) { return special(sp::MFSA, 0, 0, rd_); }
constexpr u32 mtsa(u32 rs_) { return special(sp::MTSA, rs_, 0, 0); }
constexpr u32 slt(u32 rd_, u32 rs_, u32 rt_) { return special(sp::SLT, rs_, rt_, rd_); }
constexpr u32 sltu(u32 rd_, u32 rs_, u32 rt_) { return special(sp::SLTU, rs_, rt_, rd_); }
constexpr u32 dadd(u32 rd_, u32 rs_, u32 rt_) { return special(sp::DADD, rs_, rt_, rd_); }
constexpr u32 daddu(u32 rd_, u32 rs_, u32 rt_) { return special(sp::DADDU, rs_, rt_, rd_); }
constexpr u32 dsub(u32 rd_, u32 rs_, u32 rt_) { return special(sp::DSUB, rs_, rt_, rd_); }
constexpr u32 dsubu(u32 rd_, u32 rs_, u32 rt_) { return special(sp::DSUBU, rs_, rt_, rd_); }
constexpr u32 tge(u32 rs_, u32 rt_) { return special(sp::TGE, rs_, rt_, 0); }
constexpr u32 tgeu(u32 rs_, u32 rt_) { return special(sp::TGEU, rs_, rt_, 0); }
constexpr u32 tlt(u32 rs_, u32 rt_) { return special(sp::TLT, rs_, rt_, 0); }
constexpr u32 tltu(u32 rs_, u32 rt_) { return special(sp::TLTU, rs_, rt_, 0); }
constexpr u32 teq(u32 rs_, u32 rt_) { return special(sp::TEQ, rs_, rt_, 0); }
constexpr u32 tne(u32 rs_, u32 rt_) { return special(sp::TNE, rs_, rt_, 0); }
constexpr u32 dsll(u32 rd_, u32 rt_, u32 sa_) { return special(sp::DSLL, 0, rt_, rd_, sa_); }
constexpr u32 dsrl(u32 rd_, u32 rt_, u32 sa_) { return special(sp::DSRL, 0, rt_, rd_, sa_); }
constexpr u32 dsra(u32 rd_, u32 rt_, u32 sa_) { return special(sp::DSRA, 0, rt_, rd_, sa_); }
constexpr u32 dsll32(u32 rd_, u32 rt_, u32 sa_) { return special(sp::DSLL32, 0, rt_, rd_, sa_); }
constexpr u32 dsrl32(u32 rd_, u32 rt_, u32 sa_) { return special(sp::DSRL32, 0, rt_, rd_, sa_); }
constexpr u32 dsra32(u32 rd_, u32 rt_, u32 sa_) { return special(sp::DSRA32, 0, rt_, rd_, sa_); }

// --- jumps / branches (offset in words) ----------------------------------------------
constexpr u32 j_(u32 target_addr) { return enc_j(target_addr); }
constexpr u32 jal(u32 target_addr) { return enc_jal(target_addr); }
constexpr u32 beq(u32 rs_, u32 rt_, s32 off) { return i(opc::BEQ, rs_, rt_, off); }
constexpr u32 bne(u32 rs_, u32 rt_, s32 off) { return i(opc::BNE, rs_, rt_, off); }
constexpr u32 blez(u32 rs_, s32 off) { return i(opc::BLEZ, rs_, 0, off); }
constexpr u32 bgtz(u32 rs_, s32 off) { return i(opc::BGTZ, rs_, 0, off); }
constexpr u32 beql(u32 rs_, u32 rt_, s32 off) { return i(opc::BEQL, rs_, rt_, off); }
constexpr u32 bnel(u32 rs_, u32 rt_, s32 off) { return i(opc::BNEL, rs_, rt_, off); }
constexpr u32 blezl(u32 rs_, s32 off) { return i(opc::BLEZL, rs_, 0, off); }
constexpr u32 bgtzl(u32 rs_, s32 off) { return i(opc::BGTZL, rs_, 0, off); }
namespace ri = opc::regimm;
constexpr u32 bltz(u32 rs_, s32 off) { return regimm(ri::BLTZ, rs_, off); }
constexpr u32 bgez(u32 rs_, s32 off) { return regimm(ri::BGEZ, rs_, off); }
constexpr u32 bltzl(u32 rs_, s32 off) { return regimm(ri::BLTZL, rs_, off); }
constexpr u32 bgezl(u32 rs_, s32 off) { return regimm(ri::BGEZL, rs_, off); }
constexpr u32 bltzal(u32 rs_, s32 off) { return regimm(ri::BLTZAL, rs_, off); }
constexpr u32 bgezal(u32 rs_, s32 off) { return regimm(ri::BGEZAL, rs_, off); }
constexpr u32 bltzall(u32 rs_, s32 off) { return regimm(ri::BLTZALL, rs_, off); }
constexpr u32 bgezall(u32 rs_, s32 off) { return regimm(ri::BGEZALL, rs_, off); }
constexpr u32 tgei(u32 rs_, s32 imm_) { return regimm(ri::TGEI, rs_, imm_); }
constexpr u32 tgeiu(u32 rs_, s32 imm_) { return regimm(ri::TGEIU, rs_, imm_); }
constexpr u32 tlti(u32 rs_, s32 imm_) { return regimm(ri::TLTI, rs_, imm_); }
constexpr u32 tltiu(u32 rs_, s32 imm_) { return regimm(ri::TLTIU, rs_, imm_); }
constexpr u32 teqi(u32 rs_, s32 imm_) { return regimm(ri::TEQI, rs_, imm_); }
constexpr u32 tnei(u32 rs_, s32 imm_) { return regimm(ri::TNEI, rs_, imm_); }
constexpr u32 mtsab(u32 rs_, s32 imm_) { return regimm(ri::MTSAB, rs_, imm_); }
constexpr u32 mtsah(u32 rs_, s32 imm_) { return regimm(ri::MTSAH, rs_, imm_); }

// --- MMI named forms ----------------------------------------------------------------
namespace mm = opc::mmi;
constexpr u32 madd(u32 rs_, u32 rt_, u32 rd_ = 0) { return mmi(mm::MADD, rs_, rt_, rd_); }
constexpr u32 maddu(u32 rs_, u32 rt_, u32 rd_ = 0) { return mmi(mm::MADDU, rs_, rt_, rd_); }
constexpr u32 plzcw(u32 rd_, u32 rs_) { return mmi(mm::PLZCW, rs_, 0, rd_); }
constexpr u32 mfhi1(u32 rd_) { return mmi(mm::MFHI1, 0, 0, rd_); }
constexpr u32 mthi1(u32 rs_) { return mmi(mm::MTHI1, rs_, 0, 0); }
constexpr u32 mflo1(u32 rd_) { return mmi(mm::MFLO1, 0, 0, rd_); }
constexpr u32 mtlo1(u32 rs_) { return mmi(mm::MTLO1, rs_, 0, 0); }
constexpr u32 mult1(u32 rs_, u32 rt_, u32 rd_ = 0) { return mmi(mm::MULT1, rs_, rt_, rd_); }
constexpr u32 multu1(u32 rs_, u32 rt_, u32 rd_ = 0) { return mmi(mm::MULTU1, rs_, rt_, rd_); }
constexpr u32 div1(u32 rs_, u32 rt_) { return mmi(mm::DIV1, rs_, rt_, 0); }
constexpr u32 divu1(u32 rs_, u32 rt_) { return mmi(mm::DIVU1, rs_, rt_, 0); }
constexpr u32 madd1(u32 rs_, u32 rt_, u32 rd_ = 0) { return mmi(mm::MADD1, rs_, rt_, rd_); }
constexpr u32 maddu1(u32 rs_, u32 rt_, u32 rd_ = 0) { return mmi(mm::MADDU1, rs_, rt_, rd_); }
constexpr u32 pmfhl(u32 variant, u32 rd_) { return mmi(mm::PMFHL, 0, 0, rd_, variant); }
constexpr u32 pmthl(u32 rs_) { return mmi(mm::PMTHL, rs_, 0, 0, 0); }
constexpr u32 psllh(u32 rd_, u32 rt_, u32 sa_) { return mmi(mm::PSLLH, 0, rt_, rd_, sa_); }
constexpr u32 psrlh(u32 rd_, u32 rt_, u32 sa_) { return mmi(mm::PSRLH, 0, rt_, rd_, sa_); }
constexpr u32 psrah(u32 rd_, u32 rt_, u32 sa_) { return mmi(mm::PSRAH, 0, rt_, rd_, sa_); }
constexpr u32 psllw(u32 rd_, u32 rt_, u32 sa_) { return mmi(mm::PSLLW, 0, rt_, rd_, sa_); }
constexpr u32 psrlw(u32 rd_, u32 rt_, u32 sa_) { return mmi(mm::PSRLW, 0, rt_, rd_, sa_); }
constexpr u32 psraw(u32 rd_, u32 rt_, u32 sa_) { return mmi(mm::PSRAW, 0, rt_, rd_, sa_); }
constexpr u32 nop() { return 0; }

}  // namespace ps2::test::mips_asm
