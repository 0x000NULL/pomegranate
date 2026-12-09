// R3000A SPECIAL family and the I-type ALU immediates.
//
// The IOP is plain 32-bit MIPS I: every result is a 32-bit gpr write (no
// sign-extension-into-64-bits concern the EE has). SLL/SRL/SRA/SLLV/SRLV/
// SRAV mask variable shift amounts to 5 bits; there are no 64-bit shifts, no
// MOVZ/MOVN, no MFSA/MTSA, no trap instructions (all MIPS II+/R5900-only).
//
// MULT/MULTU/DIV/DIVU semantics (hardware-recorded, ps2autotests
// cpu/iop/muldiv.expected): DIV never traps -
//   DIV  rs, 0       -> lo = rs >= 0 ? 0xFFFFFFFF : 1,  hi = rs
//   DIV  INT_MIN, -1 -> lo = 0x80000000,               hi = 0
//   DIVU rs, 0       -> lo = 0xFFFFFFFF,               hi = rs
//   otherwise           truncating quotient / remainder with the sign of rs
// identical to the EE's rule (DECISIONS.md M1 #32) but re-derived here
// independently (lane I owns no ee/ file). No MADD/MADDU on the IOP (MMI is
// an R5900 extension) and MFHI/MFLO/MTHI/MTLO/MULT/DIV have no interlock to
// model: ps2autotests cpu/iop/hilodelay's every row is exactly the value a
// synchronous (non-pipelined) implementation produces with zero artificial
// staleness, so IopCore's one-instruction-per-step loop already matches
// hardware with no extra bookkeeping.
//
// ADD/ADDI/SUB overflow raises Overflow (fatal per DECISIONS/the original spec
// M1 policy, mirrored for the IOP): the ps2autotests IOP alu corpus
// deliberately excludes trapping ops ("gas automatically inserts a divide by
// zero trap, annoyingly" / the alu.c comment listing add/dadd/tne as
// excluded), so no hardware row needs a non-fatal overflow.
#include "iop/iop_interp.h"
#include "iop/iop_regs.h"

namespace ps2::iop::interp {

namespace {

/// Arithmetic right shift of a 32-bit value by n in [0, 31], spelled out on
/// unsigned types so no implementation-defined signed shift is relied on.
constexpr u32 sra32(u32 v, u32 n) {
    const u32 r = v >> n;
    if (n == 0u || (v & 0x80000000u) == 0u) return r;
    return r | (0xFFFFFFFFu << (32u - n));
}

constexpr bool add_overflows32(u32 a, u32 b, u32 r) { return (((a ^ r) & (b ^ r)) >> 31) != 0u; }
constexpr bool sub_overflows32(u32 a, u32 b, u32 r) { return (((a ^ b) & (a ^ r)) >> 31) != 0u; }

constexpr s32 as_s32(u32 v) { return static_cast<s32>(v); }

struct DivResult {
    u32 q, r;
};
/// Signed 32-bit divide with the R3000A corner-case results [hw].
constexpr DivResult div_s32(s32 a, s32 b) {
    if (b == 0) return {a >= 0 ? 0xFFFFFFFFu : 1u, static_cast<u32>(a)};
    if (a == static_cast<s32>(0x80000000u) && b == -1) return {0x80000000u, 0u};
    return {static_cast<u32>(a / b), static_cast<u32>(a % b)};
}
/// Unsigned 32-bit divide with the R3000A divide-by-zero result [hw].
constexpr DivResult divu_u32(u32 a, u32 b) {
    if (b == 0) return {0xFFFFFFFFu, a};
    return {a / b, a % b};
}

}  // namespace

void exec_special(IopCore& c, u32 w) {
    const u32 rs = mips::rs(w);
    const u32 rt = mips::rt(w);
    const u32 rd = mips::rd(w);
    const u32 sa = mips::sa(w);
    using namespace opc::special;

    switch (mips::funct(w)) {
        // --- shifts (immediate: sa; variable: rs & 31) ----------------------
        case SLL: set_gpr(c, rd, gpr(c, rt) << sa); break;
        case SRL: set_gpr(c, rd, gpr(c, rt) >> sa); break;
        case SRA: set_gpr(c, rd, sra32(gpr(c, rt), sa)); break;
        case SLLV: set_gpr(c, rd, gpr(c, rt) << (gpr(c, rs) & 31u)); break;
        case SRLV: set_gpr(c, rd, gpr(c, rt) >> (gpr(c, rs) & 31u)); break;
        case SRAV: set_gpr(c, rd, sra32(gpr(c, rt), gpr(c, rs) & 31u)); break;

        // --- register jumps ---------------------------------------------------
        case JR: take_branch(c, gpr(c, rs)); break;
        case JALR: {
            // Read the target before linking: rs may equal rd
            // (ps2autotests cpu/iop/branchdelay "jalr: rs/rd match").
            const u32 target = gpr(c, rs);
            set_gpr(c, rd, link_addr(c));
            take_branch(c, target);
            break;
        }

        case SYSCALL:
        case BREAK: exec_syscall_break(c, w); return;

        // --- HI/LO (immediate; no interlock to model, see file header) ------
        case MFHI: set_gpr(c, rd, c.s.hi); break;
        case MTHI: c.s.hi = gpr(c, rs); break;
        case MFLO: set_gpr(c, rd, c.s.lo); break;
        case MTLO: c.s.lo = gpr(c, rs); break;

        // --- multiply / divide ------------------------------------------------
        case MULT: {
            const u64 prod = static_cast<u64>(static_cast<s64>(as_s32(gpr(c, rs))) * static_cast<s64>(as_s32(gpr(c, rt))));
            c.s.lo = static_cast<u32>(prod);
            c.s.hi = static_cast<u32>(prod >> 32);
            break;
        }
        case MULTU: {
            const u64 prod = static_cast<u64>(gpr(c, rs)) * static_cast<u64>(gpr(c, rt));
            c.s.lo = static_cast<u32>(prod);
            c.s.hi = static_cast<u32>(prod >> 32);
            break;
        }
        case DIV: {
            const DivResult r = div_s32(as_s32(gpr(c, rs)), as_s32(gpr(c, rt)));
            c.s.lo = r.q;
            c.s.hi = r.r;
            break;
        }
        case DIVU: {
            const DivResult r = divu_u32(gpr(c, rs), gpr(c, rt));
            c.s.lo = r.q;
            c.s.hi = r.r;
            break;
        }

        // --- add / sub (32-bit, ADD/SUB trap on overflow) -------------------
        case ADD: {
            const u32 a = gpr(c, rs), b = gpr(c, rt), r = a + b;
            if (add_overflows32(a, b, r)) {
                c.raise(cop0::exc::OVERFLOW);
                return;
            }
            set_gpr(c, rd, r);
            break;
        }
        case ADDU: set_gpr(c, rd, gpr(c, rs) + gpr(c, rt)); break;
        case SUB: {
            const u32 a = gpr(c, rs), b = gpr(c, rt), r = a - b;
            if (sub_overflows32(a, b, r)) {
                c.raise(cop0::exc::OVERFLOW);
                return;
            }
            set_gpr(c, rd, r);
            break;
        }
        case SUBU: set_gpr(c, rd, gpr(c, rs) - gpr(c, rt)); break;

        // --- logic --------------------------------------------------------------
        case AND: set_gpr(c, rd, gpr(c, rs) & gpr(c, rt)); break;
        case OR: set_gpr(c, rd, gpr(c, rs) | gpr(c, rt)); break;
        case XOR: set_gpr(c, rd, gpr(c, rs) ^ gpr(c, rt)); break;
        case NOR: set_gpr(c, rd, ~(gpr(c, rs) | gpr(c, rt))); break;

        // --- compares ------------------------------------------------------------
        case SLT: set_gpr(c, rd, as_s32(gpr(c, rs)) < as_s32(gpr(c, rt)) ? 1u : 0u); break;
        case SLTU: set_gpr(c, rd, gpr(c, rs) < gpr(c, rt) ? 1u : 0u); break;

        // Everything else (SYNC/MOVZ/MOVN/MFSA/MTSA/D*/traps/...) is MIPS
        // II+ or R5900-only: Reserved Instruction on the R3000A.
        default: reserved_instruction(c, w); break;
    }
}

void exec_alu_imm(IopCore& c, u32 w) {
    const u32 rs = mips::rs(w);
    const u32 rt = mips::rt(w);
    const u32 simm = static_cast<u32>(mips::simm(w));  // sign-extended to 32
    const u32 zimm = static_cast<u32>(mips::imm(w));   // zero-extended

    switch (mips::op(w)) {
        case opc::ADDI: {
            const u32 a = gpr(c, rs), r = a + simm;
            if (add_overflows32(a, simm, r)) {
                c.raise(cop0::exc::OVERFLOW);
                return;
            }
            set_gpr(c, rt, r);
            break;
        }
        case opc::ADDIU: set_gpr(c, rt, gpr(c, rs) + simm); break;
        case opc::SLTI: set_gpr(c, rt, as_s32(gpr(c, rs)) < static_cast<s32>(simm) ? 1u : 0u); break;
        case opc::SLTIU: set_gpr(c, rt, gpr(c, rs) < simm ? 1u : 0u); break;
        case opc::ANDI: set_gpr(c, rt, gpr(c, rs) & zimm); break;
        case opc::ORI: set_gpr(c, rt, gpr(c, rs) | zimm); break;
        case opc::XORI: set_gpr(c, rt, gpr(c, rs) ^ zimm); break;
        case opc::LUI: set_gpr(c, rt, zimm << 16); break;
        default: reserved_instruction(c, w); break;
    }
}

}  // namespace ps2::iop::interp
