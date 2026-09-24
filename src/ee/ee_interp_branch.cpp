// R5900 jumps, conditional branches and the REGIMM family (branches with
// link, immediate traps, MTSAB/MTSAH).
//
// Delay-slot mechanics are the core's (ee_state.h): a taken branch calls
// take_branch(); a "likely" branch that is not taken calls skip_delay_slot();
// a branch executing inside another branch's delay slot is undefined on
// hardware and is counted and executed as a non-branch (branch_allowed,
// DECISIONS.md M1 #24).
//
// Hardware-recorded semantics (ps2autotests branch.expected /
// branchdelay.expected / ee_simd/funnel.expected):
//   - BEQ/BNE compare all 64 bits of d[0]; BLEZ/BGTZ/BLTZ/BGEZ are signed
//     64-bit compares against zero (C_S64_MIN branches as negative even
//     though its low word is 0).
//   - BLTZAL/BGEZAL/BLTZALL/BGEZALL write $ra whether or not the branch is
//     taken ("skipped, set ra").
//   - JAL/JALR link = pc + 8; the link is written when the jump executes,
//     so a delay slot that writes the same register wins ("jal: ra order").
//     JALR reads rs before writing rd ("jalr: rs/rd match").
//   - MTSAB rs,imm -> SA = (rs ^ imm) & 0xF; MTSAH rs,imm -> SA = ((rs ^ imm)
//     & 7) * 2 (mtsab 15/16/17 -> F/0/1; mtsah 7/8/9 -> E/0/2).
#include "ee/ee_interp.h"
#include "ee/ee_regs.h"

namespace ps2::ee::interp {

namespace {

constexpr s64 as_s64(u64 v) { return static_cast<s64>(v); }

/// Common tail of every PC-relative conditional branch.
inline void finish_branch(EeCore& c, u32 w, bool taken, bool likely) {
    if (taken)
        take_branch(c, branch_target(c, w));
    else if (likely)
        skip_delay_slot(c);
}

}  // namespace

void exec_jump(EeCore& c, u32 w) {
    if (!branch_allowed(c, w)) return;
    const u32 target = ((c.s.pc + 4u) & 0xF0000000u) | (mips::target(w) << 2);
    if (mips::op(w) == opc::JAL) set_gpr32(c, mips::kRa, link_addr(c));
    take_branch(c, target);
}

PS2_EE_OP_INLINE void branch_impl(EeCore& c, u32 w, u32 opcode) {
    if (!branch_allowed(c, w)) return;
    const u64 a = gpr64(c, mips::rs(w));
    const u64 b = gpr64(c, mips::rt(w));
    switch (opcode) {
        case opc::BEQ: finish_branch(c, w, a == b, false); break;
        case opc::BNE: finish_branch(c, w, a != b, false); break;
        case opc::BLEZ: finish_branch(c, w, as_s64(a) <= 0, false); break;
        case opc::BGTZ: finish_branch(c, w, as_s64(a) > 0, false); break;
        case opc::BEQL: finish_branch(c, w, a == b, true); break;
        case opc::BNEL: finish_branch(c, w, a != b, true); break;
        case opc::BLEZL: finish_branch(c, w, as_s64(a) <= 0, true); break;
        case opc::BGTZL: finish_branch(c, w, as_s64(a) > 0, true); break;
        default: reserved_instruction(c, w); break;
    }
}

PS2_EE_OP_INLINE void regimm_impl(EeCore& c, u32 w, u32 sub) {
    const u32 rs = mips::rs(w);
    using namespace opc::regimm;

    switch (sub) {
        case BLTZ:
        case BGEZ:
        case BLTZL:
        case BGEZL:
        case BLTZAL:
        case BGEZAL:
        case BLTZALL:
        case BGEZALL: {
            if (!branch_allowed(c, w)) return;
            // Bit layout of the sub-opcode: bit 4 = link, bit 1 = likely,
            // bit 0 = "greater or equal" (else "less than").
            const bool link = (sub & 0x10u) != 0u;
            const bool likely = (sub & 0x02u) != 0u;
            const bool ge = (sub & 0x01u) != 0u;
            const s64 v = as_s64(gpr64(c, rs));
            const bool taken = ge ? (v >= 0) : (v < 0);
            if (link) set_gpr32(c, mips::kRa, link_addr(c));  // always, even when not taken [hw]
            finish_branch(c, w, taken, likely);
            return;
        }

        case TGEI:
            if (as_s64(gpr64(c, rs)) >= static_cast<s64>(mips::simm(w))) c.raise(cop0::exc::TRAP);
            return;
        case TGEIU:
            if (gpr64(c, rs) >= sx32(static_cast<u32>(mips::simm(w)))) c.raise(cop0::exc::TRAP);
            return;
        case TLTI:
            if (as_s64(gpr64(c, rs)) < static_cast<s64>(mips::simm(w))) c.raise(cop0::exc::TRAP);
            return;
        case TLTIU:
            if (gpr64(c, rs) < sx32(static_cast<u32>(mips::simm(w)))) c.raise(cop0::exc::TRAP);
            return;
        case TEQI:
            if (gpr64(c, rs) == sx32(static_cast<u32>(mips::simm(w)))) c.raise(cop0::exc::TRAP);
            return;
        case TNEI:
            if (gpr64(c, rs) != sx32(static_cast<u32>(mips::simm(w)))) c.raise(cop0::exc::TRAP);
            return;

        case MTSAB: c.s.sa = (gpr32(c, rs) ^ static_cast<u32>(mips::imm(w))) & 0xFu; return;
        case MTSAH: c.s.sa = ((gpr32(c, rs) ^ static_cast<u32>(mips::imm(w))) & 7u) * 2u; return;

        default: reserved_instruction(c, w); return;
    }
}

void exec_branch(EeCore& c, u32 w) { branch_impl(c, w, mips::op(w)); }
void exec_regimm(EeCore& c, u32 w) { regimm_impl(c, w, mips::rt(w)); }

namespace {
constexpr auto kBranchOps = make_op_table<branch_impl>(std::make_integer_sequence<u32, 64>{});
constexpr auto kRegimmOps = make_op_table<regimm_impl>(std::make_integer_sequence<u32, 32>{});
}  // namespace

const OpFn* branch_ops() { return kBranchOps.data(); }
const OpFn* regimm_ops() { return kRegimmOps.data(); }

}  // namespace ps2::ee::interp
