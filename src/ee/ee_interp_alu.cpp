// R5900 SPECIAL family and the I-type ALU immediates.
//
// Conventions (ee_state.h, DECISIONS.md M1 #26): 32-bit results are
// sign-extended into gpr.d[0] (set_gpr32), 64-bit results write d[0]
// (set_gpr64); d[1] is never touched here. All arithmetic is done in
// unsigned types; signed views are taken only for comparisons and the
// explicit arithmetic-shift helpers, so nothing here can overflow or shift
// by the operand width (UBSan-clean by construction).
//
// Semantics pinned by hardware-recorded ps2autotests output (alu.expected,
// ee_simd/funnel.expected): SLT/SLTU compare the full 64-bit registers;
// SLL/SRL/SRA/SLLV/SRLV/SRAV act on the low 32 bits and sign-extend;
// variable shifts mask rs to 5 (32-bit) or 6 (64-bit) bits; MOVZ/MOVN move
// 64 bits; MFSA/MTSA: SA is a byte count 0..15 (mtsa 16 -> 0, 0xFFFF ->
// 0xF). DMULT/DMULTU/DDIV/DDIVU (0x1C-0x1F) do not exist on the R5900
// (DECISIONS.md M1 #23) and raise Reserved Instruction.
#include "ee/ee_interp.h"
#include "ee/ee_regs.h"

namespace ps2::ee::interp {

namespace {

/// Arithmetic right shift of a 32-bit value by n in [0, 31], spelled out on
/// unsigned types so no implementation-defined signed shift is relied on.
constexpr u32 sra32(u32 v, u32 n) {
    const u32 r = v >> n;
    if (n == 0u || (v & 0x80000000u) == 0u) return r;
    return r | (0xFFFFFFFFu << (32u - n));
}

/// Arithmetic right shift of a 64-bit value by n in [0, 63].
constexpr u64 sra64(u64 v, u32 n) {
    const u64 r = v >> n;
    if (n == 0u || (v & (u64{1} << 63)) == 0u) return r;
    return r | (~u64{0} << (64u - n));
}

/// Two's-complement add/sub overflow tests (sign of the result differs from
/// the sign both operands agree on).
constexpr bool add_overflows32(u32 a, u32 b, u32 r) { return (((a ^ r) & (b ^ r)) >> 31) != 0u; }
constexpr bool sub_overflows32(u32 a, u32 b, u32 r) { return (((a ^ b) & (a ^ r)) >> 31) != 0u; }
constexpr bool add_overflows64(u64 a, u64 b, u64 r) { return (((a ^ r) & (b ^ r)) >> 63) != 0u; }
constexpr bool sub_overflows64(u64 a, u64 b, u64 r) { return (((a ^ b) & (a ^ r)) >> 63) != 0u; }

constexpr s64 as_s64(u64 v) { return static_cast<s64>(v); }

}  // namespace

PS2_EE_OP_INLINE void special_impl(EeCore& c, u32 w, u32 fn) {
    const u32 rs = mips::rs(w);
    const u32 rt = mips::rt(w);
    const u32 rd = mips::rd(w);
    const u32 sa = mips::sa(w);
    using namespace opc::special;

    switch (fn) {
        // --- 32-bit shifts (result sign-extended) ---------------------------
        case SLL: set_gpr32(c, rd, gpr32(c, rt) << sa); break;
        case SRL: set_gpr32(c, rd, gpr32(c, rt) >> sa); break;
        case SRA: set_gpr32(c, rd, sra32(gpr32(c, rt), sa)); break;
        case SLLV: set_gpr32(c, rd, gpr32(c, rt) << (gpr32(c, rs) & 31u)); break;
        case SRLV: set_gpr32(c, rd, gpr32(c, rt) >> (gpr32(c, rs) & 31u)); break;
        case SRAV: set_gpr32(c, rd, sra32(gpr32(c, rt), gpr32(c, rs) & 31u)); break;

        // --- register jumps ---------------------------------------------------
        case JR: {
            if (!branch_allowed(c, w)) return;
            take_branch(c, gpr32(c, rs));
            break;
        }
        case JALR: {
            if (!branch_allowed(c, w)) return;
            // Read the target before linking: rd may equal rs (hardware-
            // recorded "jalr: rs/rd match" in branchdelay.expected).
            const u32 target = gpr32(c, rs);
            set_gpr32(c, rd, link_addr(c));
            take_branch(c, target);
            break;
        }

        // --- conditional moves (64-bit) -------------------------------------
        case MOVZ:
            if (gpr64(c, rt) == 0u) set_gpr64(c, rd, gpr64(c, rs));
            break;
        case MOVN:
            if (gpr64(c, rt) != 0u) set_gpr64(c, rd, gpr64(c, rs));
            break;

        case SYSCALL:
        case BREAK: exec_syscall_break(c, w); return;
        case SYNC: break;  // no memory ordering to emulate

        // --- HI/LO (pipeline 0 halves only) --------------------------------
        case MFHI: set_gpr64(c, rd, c.s.hi.d[0]); break;
        case MTHI: c.s.hi.d[0] = gpr64(c, rs); break;
        case MFLO: set_gpr64(c, rd, c.s.lo.d[0]); break;
        case MTLO: c.s.lo.d[0] = gpr64(c, rs); break;

        // --- 64-bit variable shifts (rs & 63) --------------------------------
        case DSLLV: set_gpr64(c, rd, gpr64(c, rt) << (gpr32(c, rs) & 63u)); break;
        case DSRLV: set_gpr64(c, rd, gpr64(c, rt) >> (gpr32(c, rs) & 63u)); break;
        case DSRAV: set_gpr64(c, rd, sra64(gpr64(c, rt), gpr32(c, rs) & 63u)); break;

        // --- multiply / divide, pipeline 0 (ee_muldiv.cpp) ------------------
        case MULT:
        case MULTU:
        case DIV:
        case DIVU: exec_muldiv(c, w, 0); return;

        // --- 32-bit add / sub ---------------------------------------------------
        case ADD: {
            const u32 a = gpr32(c, rs), b = gpr32(c, rt), r = a + b;
            if (add_overflows32(a, b, r)) {
                c.raise(cop0::exc::OVERFLOW);
                return;
            }
            set_gpr32(c, rd, r);
            break;
        }
        case ADDU: set_gpr32(c, rd, gpr32(c, rs) + gpr32(c, rt)); break;
        case SUB: {
            const u32 a = gpr32(c, rs), b = gpr32(c, rt), r = a - b;
            if (sub_overflows32(a, b, r)) {
                c.raise(cop0::exc::OVERFLOW);
                return;
            }
            set_gpr32(c, rd, r);
            break;
        }
        case SUBU: set_gpr32(c, rd, gpr32(c, rs) - gpr32(c, rt)); break;

        // --- 64-bit logic --------------------------------------------------------
        case AND: set_gpr64(c, rd, gpr64(c, rs) & gpr64(c, rt)); break;
        case OR: set_gpr64(c, rd, gpr64(c, rs) | gpr64(c, rt)); break;
        case XOR: set_gpr64(c, rd, gpr64(c, rs) ^ gpr64(c, rt)); break;
        case NOR: set_gpr64(c, rd, ~(gpr64(c, rs) | gpr64(c, rt))); break;

        // --- shift-amount register (byte count 0..15) ----------------------
        case MFSA: set_gpr64(c, rd, static_cast<u64>(c.s.sa)); break;
        case MTSA: c.s.sa = gpr32(c, rs) & 0xFu; break;

        // --- 64-bit compares ------------------------------------------------------
        case SLT: set_gpr64(c, rd, as_s64(gpr64(c, rs)) < as_s64(gpr64(c, rt)) ? 1u : 0u); break;
        case SLTU: set_gpr64(c, rd, gpr64(c, rs) < gpr64(c, rt) ? 1u : 0u); break;

        // --- 64-bit add / sub ----------------------------------------------------
        case DADD: {
            const u64 a = gpr64(c, rs), b = gpr64(c, rt), r = a + b;
            if (add_overflows64(a, b, r)) {
                c.raise(cop0::exc::OVERFLOW);
                return;
            }
            set_gpr64(c, rd, r);
            break;
        }
        case DADDU: set_gpr64(c, rd, gpr64(c, rs) + gpr64(c, rt)); break;
        case DSUB: {
            const u64 a = gpr64(c, rs), b = gpr64(c, rt), r = a - b;
            if (sub_overflows64(a, b, r)) {
                c.raise(cop0::exc::OVERFLOW);
                return;
            }
            set_gpr64(c, rd, r);
            break;
        }
        case DSUBU: set_gpr64(c, rd, gpr64(c, rs) - gpr64(c, rt)); break;

        // --- conditional traps (fatal at M1: DECISIONS.md M1 #25) ---------
        case TGE:
            if (as_s64(gpr64(c, rs)) >= as_s64(gpr64(c, rt))) c.raise(cop0::exc::TRAP);
            break;
        case TGEU:
            if (gpr64(c, rs) >= gpr64(c, rt)) c.raise(cop0::exc::TRAP);
            break;
        case TLT:
            if (as_s64(gpr64(c, rs)) < as_s64(gpr64(c, rt))) c.raise(cop0::exc::TRAP);
            break;
        case TLTU:
            if (gpr64(c, rs) < gpr64(c, rt)) c.raise(cop0::exc::TRAP);
            break;
        case TEQ:
            if (gpr64(c, rs) == gpr64(c, rt)) c.raise(cop0::exc::TRAP);
            break;
        case TNE:
            if (gpr64(c, rs) != gpr64(c, rt)) c.raise(cop0::exc::TRAP);
            break;

        // --- 64-bit immediate shifts ------------------------------------------
        case DSLL: set_gpr64(c, rd, gpr64(c, rt) << sa); break;
        case DSRL: set_gpr64(c, rd, gpr64(c, rt) >> sa); break;
        case DSRA: set_gpr64(c, rd, sra64(gpr64(c, rt), sa)); break;
        case DSLL32: set_gpr64(c, rd, gpr64(c, rt) << (sa + 32u)); break;
        case DSRL32: set_gpr64(c, rd, gpr64(c, rt) >> (sa + 32u)); break;
        case DSRA32: set_gpr64(c, rd, sra64(gpr64(c, rt), sa + 32u)); break;

        // DMULT/DMULTU/DDIV/DDIVU (0x1C..0x1F), 0x01, 0x05, 0x0E, 0x15, 0x35,
        // 0x37, 0x39: not on the R5900.
        default: reserved_instruction(c, w); break;
    }
}

PS2_EE_OP_INLINE void alu_imm_impl(EeCore& c, u32 w, u32 opcode) {
    const u32 rs = mips::rs(w);
    const u32 rt = mips::rt(w);
    const u32 simm32 = static_cast<u32>(mips::simm(w));  // sign-extended to 32
    const u64 simm64 = sx32(simm32);                       // sign-extended to 64
    const u64 zimm = static_cast<u64>(mips::imm(w));      // zero-extended

    switch (opcode) {
        case opc::ADDI: {
            const u32 a = gpr32(c, rs), r = a + simm32;
            if (add_overflows32(a, simm32, r)) {
                c.raise(cop0::exc::OVERFLOW);
                return;
            }
            set_gpr32(c, rt, r);
            break;
        }
        case opc::ADDIU: set_gpr32(c, rt, gpr32(c, rs) + simm32); break;
        case opc::SLTI: set_gpr64(c, rt, as_s64(gpr64(c, rs)) < as_s64(simm64) ? 1u : 0u); break;
        case opc::SLTIU: set_gpr64(c, rt, gpr64(c, rs) < simm64 ? 1u : 0u); break;
        case opc::ANDI: set_gpr64(c, rt, gpr64(c, rs) & zimm); break;
        case opc::ORI: set_gpr64(c, rt, gpr64(c, rs) | zimm); break;
        case opc::XORI: set_gpr64(c, rt, gpr64(c, rs) ^ zimm); break;
        case opc::LUI: set_gpr32(c, rt, static_cast<u32>(mips::imm(w)) << 16); break;
        case opc::DADDI: {
            const u64 a = gpr64(c, rs), r = a + simm64;
            if (add_overflows64(a, simm64, r)) {
                c.raise(cop0::exc::OVERFLOW);
                return;
            }
            set_gpr64(c, rt, r);
            break;
        }
        case opc::DADDIU: set_gpr64(c, rt, gpr64(c, rs) + simm64); break;
        default: reserved_instruction(c, w); break;
    }
}

void exec_special(EeCore& c, u32 w) { special_impl(c, w, mips::funct(w)); }
void exec_alu_imm(EeCore& c, u32 w) { alu_imm_impl(c, w, mips::op(w)); }

namespace {
constexpr auto kSpecialOps = make_op_table<special_impl>(std::make_integer_sequence<u32, 64>{});
constexpr auto kAluImmOps = make_op_table<alu_imm_impl>(std::make_integer_sequence<u32, 64>{});
}  // namespace

const OpFn* special_ops() { return kSpecialOps.data(); }
const OpFn* alu_imm_ops() { return kAluImmOps.data(); }

}  // namespace ps2::ee::interp
