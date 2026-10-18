// The seam between the R5900 interpreter and the (HLE) kernel. The core
// never knows what a syscall means; it hands SYSCALL, BREAK, deliverable
// interrupts and PC intercepts to whatever KernelHook is attached.
//
// Contract for every callback: the core has already computed
// `s.next_pc` (pc+4, or the branch target when the instruction sits in a
// delay slot). A hook that "returns to the caller" leaves next_pc alone;
// one that redirects execution writes s.next_pc. Hooks may call
// EeCore::request_stop() / fatal().
#pragma once
#include <vector>

#include "common/types.h"

namespace ps2::ee {

class EeCore;

class KernelHook {
public:
    virtual ~KernelHook() = default;

    /// SYSCALL executed. The number is in gpr[3] ($v1) as a signed 32-bit
    /// value: negative means the interrupt-context ("i") variant of -N.
    /// Return true if handled (execution continues at s.next_pc); false to
    /// deliver the real exception (vector 0x80000180, EPC = the SYSCALL).
    virtual bool on_syscall(EeCore& core) = 0;

    /// BREAK executed with `code` (bits 25..6). Trampoline-page BREAKs
    /// (code >= 0x1000 fetched from EeBus::kTrampolineBase) never reach
    /// here: the core reports them as StopReason::Trampoline. Return true
    /// if handled; false delivers the Breakpoint exception (fatal at M1).
    virtual bool on_break(EeCore& core, u32 code) = 0;

    /// An interrupt is deliverable (Status permits and a masked IP bit is
    /// set). Called between instructions (the next instruction to fetch is
    /// s.pc; a redirect writes s.pc). Return true if the kernel serviced it
    /// without vectoring (HLE runs the registered handlers / acknowledges
    /// the source); false to take the real Interrupt exception (vector
    /// 0x80000200).
    virtual bool on_interrupt(EeCore& core) = 0;

    /// BREAK 0x1000+slot fetched from the trampoline page (M2, DECISIONS.md
    /// #35): the guest call the HLE kernel made has returned. Return true
    /// if the hook consumed it (execution continues at s.next_pc); false
    /// makes the core stop with StopReason::Trampoline (stop_code = slot),
    /// which is what NullKernelHook does.
    virtual bool on_trampoline(EeCore& core, u32 slot) = 0;

    /// A level 1 exception other than Interrupt/Syscall was entered
    /// (EeCore::raise has set Cause, EPC, BadVAddr, Status.EXL and next_pc
    /// = the hardware vector). Return true if the kernel vectored to a
    /// guest handler (s.next_pc written); false stops the core (fatal).
    virtual bool on_exception(EeCore& core, u32 exccode) {
        (void)core;
        (void)exccode;
        return false;
    }

    /// pc == s.hook_pc: the instruction at pc is NOT executed; the hook
    /// emulates the function (typically sets $v0 and next_pc = $ra).
    virtual void on_pc_hit(EeCore& core) = 0;

    virtual const char* name() const = 0;
};

/// Default hook for unit tests and bare-core runs: records every syscall
/// number, returns 0 in $v0, never services interrupts (so the real
/// vector is taken), never handles BREAK.
class NullKernelHook final : public KernelHook {
public:
    std::vector<s32> syscalls;
    u32 pc_hits = 0;
    u32 interrupts_seen = 0;

    bool on_syscall(EeCore& core) override;
    bool on_break(EeCore& core, u32 code) override;
    bool on_interrupt(EeCore& core) override;
    bool on_trampoline(EeCore& core, u32 slot) override;
    void on_pc_hit(EeCore& core) override;
    const char* name() const override { return "null"; }
};

}  // namespace ps2::ee
