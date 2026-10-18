// Instruction-family entry points of the R5900 interpreter and the small
// set of inline helpers every family shares. Each family lives in its own
// translation unit so lanes can be developed and tested independently:
//
//   exec_primary      ee_interp.cpp        top-level opcode switch
//   exec_special      ee_interp_alu.cpp    SPECIAL (routes MULT/DIV to exec_muldiv)
//   exec_alu_imm      ee_interp_alu.cpp    ADDI..LUI, DADDI, DADDIU
//   exec_jump/branch  ee_interp_branch.cpp J/JAL, BEQ..BGTZL
//   exec_regimm       ee_interp_branch.cpp REGIMM (incl. MTSAB/MTSAH, traps)
//   exec_load_store   ee_interp_ls.cpp     LB..SD, LWL/LWR/LDL/LDR/..., LQ/SQ
//   exec_cop0         ee_cop0.cpp          MFC0/MTC0/BC0/TLB*/ERET/EI/DI
//   exec_muldiv       ee_muldiv.cpp        MULT/MULTU/DIV/DIVU/MADD/MADDU (+pipe 1)
//   exec_mmi          ee_mmi.cpp           MMI, MMI0..3, PMFHL/PMTHL, shifts
//   exec_cop1         ee_cop1.cpp          FPU
//   exec_lwc1_swc1    ee_cop1.cpp
//   exec_cop2         ee_cop2.cpp          VU0 macro mode
//   exec_lqc2_sqc2    ee_cop2.cpp
//
// Contract: an implementation reads operands from core.s, writes results
// per the conventions in ee_state.h, and either returns normally (next_pc
// already holds the continuation), takes a branch (take_branch), skips a
// likely slot (skip_delay_slot), or raises (core.raise). It never touches
// s.pc, s.cycles or gpr[0].
#pragma once
#include <array>
#include <utility>

#include "common/counters.h"
#include "ee/ee_core.h"
#include "ee/ee_decode.h"

namespace ps2::ee::interp {

void exec_primary(EeCore& core, u32 w);
void exec_special(EeCore& core, u32 w);
void exec_alu_imm(EeCore& core, u32 w);
void exec_jump(EeCore& core, u32 w);
void exec_branch(EeCore& core, u32 w);
void exec_regimm(EeCore& core, u32 w);
void exec_load_store(EeCore& core, u32 w);
void exec_cop0(EeCore& core, u32 w);
/// `pipe` 0 = HI/LO, 1 = HI1/LO1. The operation is `funct(w) & 0x1F`:
/// 0x18 MULT, 0x19 MULTU, 0x1A DIV, 0x1B DIVU, 0x00 MADD, 0x01 MADDU
/// (identical low bits for the SPECIAL and MMI encodings; MMI MADD1 =
/// 0x20 masks to 0x00).
void exec_muldiv(EeCore& core, u32 w, unsigned pipe);
void exec_mmi(EeCore& core, u32 w);
void exec_cop1(EeCore& core, u32 w);
void exec_lwc1_swc1(EeCore& core, u32 w, bool store);
void exec_cop2(EeCore& core, u32 w);
void exec_lqc2_sqc2(EeCore& core, u32 w, bool store);
// M7 JIT entry points (ee/jit/ee_jit.h). exec_cop2 / exec_lqc2_sqc2 are
// "vu_sync, then the body"; vu_sync does nothing while VU0 is idle.
/// Exactly the vu_sync exec_cop2 / exec_lqc2_sqc2 would do before `w`
/// (the interlock rules of ee_cop2.cpp); returns 1 if VU0 is idle
/// afterwards (always, with no Cop2Host).
u32 cop2_sync(EeCore& core, u32 w);
/// The body of COP2 instruction `w` without the leading sync, for the
/// register-only macro operations (every V* form except VCALLMS/VCALLMSR,
/// VLQI/VSQI/VLQD/VSQD, VILWR/VISWR and reserved encodings; the FMAC,
/// conversion, CLIP, DIV/SQRT/RSQRT, MOVE/MR32/ABS forms pre-decoded) and
/// QMFC2/QMTC2/CFC2 (not VPU_STAT); null for anything
/// else. Only valid while VU0 is idle (cop2_sync returned 1 and nothing
/// since could start it).
OpFn cop2_nosync_fn(u32 w);
/// LQC2/SQC2 without the leading sync (same condition).
void lqc2_sqc2_nosync(EeCore& core, u32 w);
/// SYSCALL and BREAK (SPECIAL 0x0C/0x0D). Owned by the core (ee_core.cpp):
/// routes to KernelHook::on_syscall / on_break, detects trampoline-page
/// BREAKs, and raises the real exception when the hook declines.
/// exec_special must call this for those two functions.
void exec_syscall_break(EeCore& core, u32 w);

// --- Per-opcode handler tables (M7 block cache, ee_block.h) -----------------
//
// Each family's switch lives in one always-inline `*_impl(core, w, key)`;
// exec_<family>(core, w) calls it with the key extracted from w, and entry
// `key` of the family's table calls it with that key as a constant, so the
// compiler folds the switch down to the one case. Same body either way, so
// the table handler for w behaves exactly like exec_primary(core, w).
#define PS2_EE_OP_INLINE static inline __attribute__((always_inline))

template <void (*Impl)(EeCore&, u32, u32), u32 K>
void op_thunk(EeCore& c, u32 w) {
    Impl(c, w, K);
}
template <void (*Impl)(EeCore&, u32, u32), u32... K>
constexpr std::array<OpFn, sizeof...(K)> make_op_table(std::integer_sequence<u32, K...>) {
    return {{&op_thunk<Impl, K>...}};
}

const OpFn* special_ops();     ///< [funct], 64 entries
const OpFn* alu_imm_ops();     ///< [primary op], 64 (only the ALU-immediate rows are meaningful)
const OpFn* branch_ops();      ///< [primary op], 64 (BEQ..BGTZL rows)
const OpFn* regimm_ops();      ///< [rt], 32
const OpFn* load_store_ops();  ///< [primary op], 64 (the exec_load_store rows)

// --- Shared helpers ---------------------------------------------------------

/// Sign-extend a 32-bit result to the 64-bit register width.
constexpr u64 sx32(u32 v) {
    return static_cast<u64>(static_cast<s64>(static_cast<s32>(v)));
}

inline u64 gpr64(const EeCore& c, u32 n) { return c.s.gpr[n].d[0]; }
inline u32 gpr32(const EeCore& c, u32 n) { return c.s.gpr[n].w[0]; }
inline const u128& gpr128(const EeCore& c, u32 n) { return c.s.gpr[n]; }
/// 64-bit result: d[0] only, d[1] preserved. Writing gpr[0] is harmless
/// (cleared after the instruction).
inline void set_gpr64(EeCore& c, u32 n, u64 v) { c.s.gpr[n].d[0] = v; }
/// 32-bit result, sign-extended.
inline void set_gpr32(EeCore& c, u32 n, u32 v) { c.s.gpr[n].d[0] = sx32(v); }
inline void set_gpr128(EeCore& c, u32 n, const u128& v) { c.s.gpr[n] = v; }

/// Raises the TLB exception (ee_cop0.h tlb_fault) a guest access to
/// `addr` takes, if any, and reports whether the instruction must stop
/// (touching neither memory nor its destination). A writable host page -
/// every RAM access - is decided by one page-table lookup.
inline bool mem_fault(EeCore& c, u32 addr, bool store) {
    const PageEntry& e = c.bus->entry(addr);
    if (e.host && (!store || (e.flags & PF_WRITE))) return false;
    return c.tlb_exception(addr, store);
}

/// PC-relative branch target: pc + 4 + (simm << 2).
inline u32 branch_target(const EeCore& c, u32 w) {
    return c.s.pc + 4u + (static_cast<u32>(mips::simm(w)) << 2);
}
/// Return address written by JAL/JALR/BxxAL: the instruction after the slot.
inline u32 link_addr(const EeCore& c) { return c.s.pc + 8u; }

/// A branch or jump executing inside another branch's delay slot is not
/// valid MIPS, but hardware-recorded runs (ps2autotests cpu/ee/branchdelay
/// "beq: delay branch" = 2, ee_fpu "bc1tl: delay branch" = 2) show the
/// inner branch simply overriding: the outer target's first instruction
/// executes as the inner branch's delay slot, then the inner target is
/// taken. That falls out of the delay-slot state machine with no special
/// code (next_pc is already the outer target; take_branch() re-arms
/// delay_pc), so this helper only logs the first occurrence and always
/// allows the branch. (Non-likely COP1 branches in a slot read 4 on
/// hardware, i.e. some other pipeline quirk: ee_fpu/branchdelay is xfail.)
inline bool branch_allowed(EeCore& c, u32 w) {
    if (c.s.in_delay_slot) LOG_ONCE(ee_cpu, "branch in a delay slot at %08x (%08x): inner branch overrides", c.s.pc, w);
    return true;
}
/// Taken branch/jump: the next instruction is the delay slot, then target.
inline void take_branch(EeCore& c, u32 target) {
    c.s.delay_pc = target;
    c.s.branch_pending = true;
}
/// Branch-likely not taken: the delay slot is skipped. Inside another
/// branch's delay slot next_pc is that branch's target, which must not be
/// disturbed (undefined on hardware; keeping the outer flow is the least
/// surprising choice).
inline void skip_delay_slot(EeCore& c) {
    if (!c.s.in_delay_slot) c.s.next_pc += 4u;
}

}  // namespace ps2::ee::interp
