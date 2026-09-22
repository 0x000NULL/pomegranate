// MIPS (R5900 EE / R3000A IOP / VU) instruction field extractors, pattern
// predicates and encoders shared by the interpreters and the static recon
// scanners. Header-only and constexpr: no code generated unless used, and
// the recon scanners can build test fixtures at compile time.
//
// Field layout (standard MIPS 32-bit word):
//   31....26 25....21 20....16 15....11 10.....6 5......0
//   [ op   ] [  rs  ] [  rt  ] [  rd  ] [  sa  ] [ funct]
// I-type immediate is bits 15..0; J-type target is bits 25..0.
#pragma once
#include "common/types.h"

namespace ps2::mips {

// --- Register numbers used by the EE ABI (o32-derived) -------------------
inline constexpr u32 kZero = 0;
inline constexpr u32 kAt = 1;
inline constexpr u32 kV0 = 2;
inline constexpr u32 kV1 = 3;
inline constexpr u32 kA0 = 4;
inline constexpr u32 kA1 = 5;
inline constexpr u32 kA2 = 6;
inline constexpr u32 kA3 = 7;
inline constexpr u32 kT0 = 8;
inline constexpr u32 kSp = 29;
inline constexpr u32 kRa = 31;

// --- Field extractors ------------------------------------------------------

constexpr u32 op(u32 w) {
    return (w >> 26) & 0x3Fu;
}
constexpr u32 rs(u32 w) {
    return (w >> 21) & 0x1Fu;
}
constexpr u32 rt(u32 w) {
    return (w >> 16) & 0x1Fu;
}
constexpr u32 rd(u32 w) {
    return (w >> 11) & 0x1Fu;
}
constexpr u32 sa(u32 w) {
    return (w >> 6) & 0x1Fu;
}
constexpr u32 funct(u32 w) {
    return w & 0x3Fu;
}
/// Raw 16-bit immediate, unextended.
constexpr u16 imm(u32 w) {
    return static_cast<u16>(w & 0xFFFFu);
}
/// Immediate sign-extended to 32 bits (ADDIU/branches/loads/stores).
constexpr s32 simm(u32 w) {
    return static_cast<s32>(static_cast<s16>(w & 0xFFFFu));
}
/// Raw 26-bit jump target field (not yet combined with PC+4's top nibble).
constexpr u32 target(u32 w) {
    return w & 0x3FFFFFFu;
}

// --- Pattern predicates ------------------------------------------------------

/// SPECIAL opcode, funct SYSCALL (0x0C); the 20-bit code field is ignored.
constexpr bool is_syscall(u32 w) {
    return (w & 0xFC00003Fu) == 0x0000000Cu;
}
/// SPECIAL opcode, funct BREAK (0x0D); the 20-bit code field is ignored.
constexpr bool is_break(u32 w) {
    return (w & 0xFC00003Fu) == 0x0000000Du;
}
/// The 20-bit BREAK/SYSCALL code field, bits 25..6.
constexpr u32 break_code(u32 w) {
    return (w >> 6) & 0xFFFFFu;
}
/// `addiu rt_, rs_, imm` with specific register operands (e.g. the
/// `addiu $v1, $zero, N` idiom that loads a syscall number).
constexpr bool is_addiu(u32 w, u32 rt_, u32 rs_) {
    return op(w) == 0x09u && rt(w) == rt_ && rs(w) == rs_;
}
/// `ori rt_, rs_, imm` with specific register operands.
constexpr bool is_ori(u32 w, u32 rt_, u32 rs_) {
    return op(w) == 0x0Du && rt(w) == rt_ && rs(w) == rs_;
}
/// `jr $ra`, the standard leaf-function return.
constexpr bool is_jr_ra(u32 w) {
    return w == 0x03E00008u;
}
constexpr bool is_nop(u32 w) {
    return w == 0u;
}

// --- Encoders (hand-assembled test fixtures / HLE trampolines) ------------

constexpr u32 enc_r_type(u32 op_, u32 rs_, u32 rt_, u32 rd_, u32 sa_, u32 funct_) {
    return (op_ << 26) | ((rs_ & 0x1Fu) << 21) | ((rt_ & 0x1Fu) << 16) | ((rd_ & 0x1Fu) << 11) |
           ((sa_ & 0x1Fu) << 6) | (funct_ & 0x3Fu);
}
constexpr u32 enc_i_type(u32 op_, u32 rs_, u32 rt_, s32 imm_) {
    return (op_ << 26) | ((rs_ & 0x1Fu) << 21) | ((rt_ & 0x1Fu) << 16) | (static_cast<u32>(imm_) & 0xFFFFu);
}
constexpr u32 enc_j_type(u32 op_, u32 addr) {
    return (op_ << 26) | ((addr >> 2) & 0x3FFFFFFu);
}

constexpr u32 enc_addiu(u32 rt_, u32 rs_, s32 imm_) {
    return enc_i_type(0x09u, rs_, rt_, imm_);
}
constexpr u32 enc_ori(u32 rt_, u32 rs_, s32 imm_) {
    return enc_i_type(0x0Du, rs_, rt_, imm_);
}
/// `syscall code`; `code` defaults to 0 (games almost always leave it 0 and
/// pass the syscall number in $v1 instead).
constexpr u32 enc_syscall(u32 code = 0) {
    return ((code & 0xFFFFFu) << 6) | 0x0Cu;
}
constexpr u32 enc_break(u32 code) {
    return ((code & 0xFFFFFu) << 6) | 0x0Du;
}
constexpr u32 enc_nop() {
    return 0u;
}
constexpr u32 enc_jr(u32 rs_) {
    return enc_r_type(0u, rs_, 0u, 0u, 0u, 0x08u);
}
constexpr u32 enc_j(u32 target_addr) {
    return enc_j_type(0x02u, target_addr);
}
constexpr u32 enc_jal(u32 target_addr) {
    return enc_j_type(0x03u, target_addr);
}
constexpr u32 enc_lui(u32 rt_, s32 imm_) {
    return enc_i_type(0x0Fu, 0u, rt_, imm_);
}
constexpr u32 enc_sw(u32 rt_, u32 base, s32 off) {
    return enc_i_type(0x2Bu, base, rt_, off);
}
constexpr u32 enc_sb(u32 rt_, u32 base, s32 off) {
    return enc_i_type(0x28u, base, rt_, off);
}
constexpr u32 enc_lw(u32 rt_, u32 base, s32 off) {
    return enc_i_type(0x23u, base, rt_, off);
}
/// `beq rs_, rt_, off_words`: `off_words` is the branch displacement in
/// instructions (not bytes), matching the hardware's PC+4+(imm<<2) rule.
constexpr u32 enc_beq(u32 rs_, u32 rt_, s32 off_words) {
    return enc_i_type(0x04u, rs_, rt_, off_words);
}

}  // namespace ps2::mips
