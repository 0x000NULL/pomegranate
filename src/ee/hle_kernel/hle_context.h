// ThreadContext: the register file the HLE kernel saves per thread and per
// "call guest code from HLE" frame (PS2EMU_PROMPT.md 4.4). It is the
// kernel's view of a thread: GPRs, HI/LO (both pipelines), SA, the resume
// pc and the FPU. VU0 registers are deliberately NOT part of it - the real
// kernel's thread_context (ps2tek "BIOS EE Threading") has no VU fields
// either; TODO(verify) whether a game ever depends on VU0 state surviving a
// thread switch (nothing in the corpus does).
//
// Two call sites, two redirect modes (Site). The kernel is entered either
// from inside an instruction (SYSCALL, trampoline BREAK: EeCore::step has
// computed `s.next_pc` and the instruction's successor is `s.next_pc`) or
// between instructions (KernelHook::on_interrupt from check_interrupt(),
// alarm events dispatched by Machine::run: the next instruction to fetch is
// `s.pc`). The resume point and the register a redirect must write differ:
//
//   InInstruction       resume = s.next_pc      redirect writes s.next_pc
//   BetweenInstructions resume = s.pc, or       redirect writes s.pc and
//                       s.pc - 4 if a branch     clears branch_pending
//                       is pending (hardware's
//                       EPC/BD rule: the branch
//                       re-executes afterwards)
//
// Getting the site wrong is the one bug that "interrupt delivered while
// branch_pending" in hle_calls_test.cpp pins.
#pragma once
#include "common/types.h"
#include "ee/ee_state.h"

namespace ps2 {
class Stream;
}

namespace ps2::ee {

enum class Site : u8 {
    InInstruction,        // inside EeCore::step (syscall / trampoline break)
    BetweenInstructions,  // check_interrupt() or a scheduler event
};

/// The resume pc for the current site (see above).
inline u32 resume_pc(const EeState& s, Site site) {
    if (site == Site::InInstruction) return s.next_pc;
    return s.branch_pending ? s.pc - 4u : s.pc;
}

/// Continue execution at `pc` (drops any pending branch).
inline void redirect(EeState& s, u32 pc, Site site) {
    if (site == Site::InInstruction) {
        s.next_pc = pc;
    } else {
        s.pc = pc;
    }
    s.branch_pending = false;
    s.delay_pc = 0;
}

struct ThreadContext {
    u128 gpr[32]{};
    u128 hi{}, lo{};
    u32 sa = 0;
    u32 pc = 0;  // resume pc
    u32 fpr[32]{};
    u32 acc = 0;
    u32 fcr31 = 0;

    /// Snapshot the core's registers; `pc` = resume_pc(s, site).
    void save(const EeState& s, Site site);
    /// Load the registers back and redirect execution to `pc`.
    void restore(EeState& s, Site site) const;
    void serialize(Stream& st);
};

}  // namespace ps2::ee
