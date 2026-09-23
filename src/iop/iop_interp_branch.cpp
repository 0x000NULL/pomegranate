// R3000A jumps, conditional branches and the REGIMM family.
//
// MIPS I has no branch-likely instructions (BEQL/BNEL/BLEZL/BGTZL and
// REGIMM's *L/*ALL rows are MIPS II+): the IOP primary-opcode table
// (iop_decode.h) simply has no entries for them, so they fall through to
// Reserved Instruction like any other unknown opcode.
//
// Hardware-recorded semantics (ps2autotests cpu/iop/branchdelay.expected):
//   - JAL/JALR/BLTZAL/BGEZAL link = pc + 8, written immediately (not
//     delayed like a load): a delay-slot instruction that writes the same
//     register afterwards simply overwrites it in plain program order
//     ("jal: ra order" = 2, "jalr: non-ra order" = 1, "bltzal/bgezal: ra
//     order" = 2 - every one of these is just "the later, non-delayed
//     write wins", nothing IOP-specific to model).
//   - JALR reads rs before writing rd ("jalr: rs/rd match" = 2) and a delay
//     slot that clobbers rs afterward cannot retarget an already-taken jump
//     ("jalr: clobber rs" = 2): both fall out for free because the jump
//     target is computed and latched into delay_pc at JALR's own step.
//   - BLTZAL/BGEZAL write $ra whether or not the branch is taken (same rule
//     the EE's REGIMM family documents; ps2tek gives no reason to expect
//     otherwise and the R3000A shares this MIPS I encoding).
//   - A branch executing inside another branch's delay slot is not valid
//     MIPS ("beq: delay branch" in branchdelay.c is explicitly commented
//     "technically not valid MIPS anyway" and its checked output is
//     disabled in the corpus - only "did not crash" is asserted), so no
//     particular override behaviour is pinned; whatever falls out of the
//     plain delay-slot state machine (the same one ee_interp_branch.cpp
//     documents) is fine.
#include "iop/iop_interp.h"
#include "iop/iop_regs.h"

namespace ps2::iop::interp {

namespace {

constexpr s32 as_s32(u32 v) { return static_cast<s32>(v); }

/// Common tail of every PC-relative conditional branch (no likely forms).
inline void finish_branch(IopCore& c, u32 w, bool taken) {
    if (taken) take_branch(c, branch_target(c, w));
}

}  // namespace

void exec_jump(IopCore& c, u32 w) {
    const u32 target = ((c.s.pc + 4u) & 0xF0000000u) | (mips::target(w) << 2);
    if (mips::op(w) == opc::JAL) set_gpr(c, mips::kRa, link_addr(c));
    take_branch(c, target);
}

void exec_branch(IopCore& c, u32 w) {
    const u32 a = gpr(c, mips::rs(w));
    const u32 b = gpr(c, mips::rt(w));
    switch (mips::op(w)) {
        case opc::BEQ: finish_branch(c, w, a == b); break;
        case opc::BNE: finish_branch(c, w, a != b); break;
        case opc::BLEZ: finish_branch(c, w, as_s32(a) <= 0); break;
        case opc::BGTZ: finish_branch(c, w, as_s32(a) > 0); break;
        default: reserved_instruction(c, w); break;
    }
}

void exec_regimm(IopCore& c, u32 w) {
    const u32 rs = mips::rs(w);
    const u32 sub = mips::rt(w);
    using namespace opc::regimm;

    switch (sub) {
        case BLTZ:
        case BGEZ:
        case BLTZAL:
        case BGEZAL: {
            const bool link = (sub & 0x10u) != 0u;
            const bool ge = (sub & 0x01u) != 0u;
            const s32 v = as_s32(gpr(c, rs));
            const bool taken = ge ? (v >= 0) : (v < 0);
            if (link) set_gpr(c, mips::kRa, link_addr(c));  // always, even when not taken [hw]
            finish_branch(c, w, taken);
            return;
        }
        default: reserved_instruction(c, w); return;
    }
}

}  // namespace ps2::iop::interp
