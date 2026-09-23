// Instruction-family entry points of the R3000A (IOP) interpreter and the
// small set of inline helpers every family shares. One translation unit per
// family, mirroring ee/ee_interp.h:
//
//   exec_primary      iop_interp.cpp        top-level opcode switch (in iop_core.cpp)
//   exec_special      iop_interp_alu.cpp    SPECIAL (ALU, shifts, MULT/DIV, MFHI/MTHI/MFLO/MTLO, JR/JALR)
//   exec_alu_imm      iop_interp_alu.cpp    ADDI..LUI
//   exec_jump/branch  iop_interp_branch.cpp J/JAL, BEQ..BGTZ
//   exec_regimm       iop_interp_branch.cpp REGIMM (BLTZ/BGEZ/BLTZAL/BGEZAL only: no *L/*ALL on MIPS I)
//   exec_load_store   iop_interp_ls.cpp     LB..SW, LWL/LWR/SWL/SWR
//   exec_cop0         iop_cop0.cpp          MFC0/MTC0/RFE
//   exec_syscall_break                       owned by the core (iop_core.cpp)
//
// Contract: an implementation reads operands from core.s, writes results via
// the helpers below, and either returns normally (next_pc already holds the
// continuation), takes a branch (take_branch), or raises (core.raise). It
// never touches s.pc, s.cycles, s.gpr[0] or s.load_delay_watch directly
// outside the helpers below.
//
// Load delay (MIPS I, no interlock): a load sets a *pending* write
// (set_load) instead of writing gpr[] immediately. Every other register
// write (ALU results, branch links, MFHI/MFLO/MTHI/MTLO, LUI, ...) goes
// through set_gpr(), which writes at once *and* cancels a same-register
// pending load - the write that happens during the delay-slot instruction's
// own execution beats the deferred commit IopCore::step() applies right
// after it (see iop_core.cpp; hardware rows: ps2autotests cpu/iop/lsudelay).
#pragma once
#include "common/counters.h"
#include "iop/iop_core.h"
#include "iop/iop_decode.h"

namespace ps2::iop::interp {

void exec_primary(IopCore& core, u32 w);
void exec_special(IopCore& core, u32 w);
void exec_alu_imm(IopCore& core, u32 w);
void exec_jump(IopCore& core, u32 w);
void exec_branch(IopCore& core, u32 w);
void exec_regimm(IopCore& core, u32 w);
void exec_load_store(IopCore& core, u32 w);
void exec_cop0(IopCore& core, u32 w);
/// SYSCALL and BREAK (SPECIAL 0x0C/0x0D). Owned by the core (iop_core.cpp):
/// routes to IopKernelHook::on_syscall / on_break, detects trampoline-page
/// BREAKs, and raises the real exception when the hook declines.
void exec_syscall_break(IopCore& core, u32 w);

// --- Shared helpers ---------------------------------------------------------

inline u32 gpr(const IopCore& c, u32 n) { return c.s.gpr[n]; }

/// Immediate (non-delayed) register write: every instruction except a load.
/// Writing gpr[0] is a no-op (mirrors EE convention; also cleared again at
/// the end of step()). A write here cancels a pending load from the
/// *previous* instruction if it targets the same register - see the header
/// comment and iop_core.cpp's step().
inline void set_gpr(IopCore& c, u32 reg, u32 val) {
    if (reg == 0) return;
    c.s.gpr[reg] = val;
    if (reg == c.s.load_delay_watch) c.s.load_delay_watch = 0;
}

/// A load's result: parked for one instruction (MIPS I load-delay slot),
/// never visible to the very next instruction's reads. reg == 0 is tracked
/// like any other (harmless: gpr[0] is reset to 0 at the end of every step).
inline void set_load(IopCore& c, u32 reg, u32 val) {
    c.s.load_reg = static_cast<u8>(reg);
    c.s.load_val = val;
}

/// PC-relative branch target: pc + 4 + (simm << 2).
inline u32 branch_target(const IopCore& c, u32 w) {
    return c.s.pc + 4u + (static_cast<u32>(mips::simm(w)) << 2);
}
/// Return address written by JAL/JALR/BxxAL: the instruction after the slot.
inline u32 link_addr(const IopCore& c) { return c.s.pc + 8u; }

/// Taken branch/jump: the next instruction is the delay slot, then target.
/// MIPS I has no branch-likely instructions, so there is no "skip the delay
/// slot" case on the IOP (unlike the EE).
inline void take_branch(IopCore& c, u32 target) {
    c.s.delay_pc = target;
    c.s.branch_pending = true;
}

}  // namespace ps2::iop::interp
