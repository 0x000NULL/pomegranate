// The seam between the R3000A interpreter and the IOP HLE kernel
// (src/iop/hle/iop_hle.h), mirroring ee/ee_kernel_hook.h. The core never
// knows what an import stub or a trampoline means.
//
// Contract for every callback: the core has already computed `s.next_pc`
// (pc+4, or the branch target when the instruction sits in a delay slot) and
// committed any pending load. A hook that "returns to the caller" writes
// $v0 and sets s.next_pc = $ra; one that redirects writes s.next_pc.
//
// BREAK codes (DECISIONS.md "M3 interface amendments", amending #8):
//   0x80000 | lib<<8 | ordinal   HLE import stub (lib < 0x80, ordinal < 0x100)
//   0x70000 | index              unresolved import stub (IMPORT-MISSING, index
//                                into the HLE kernel's missing-import table)
//   0x2000 + slot                fetched from the IOP trampoline page
//                                (IopBus::kTrampolineBase): on_trampoline
#pragma once
#include <vector>

#include "common/types.h"

namespace ps2::iop {

class IopCore;

inline constexpr u32 kImportTrapBase = 0x80000u;
inline constexpr u32 kMissingTrapBase = 0x70000u;
inline constexpr u32 kTrampolineCodeBase = 0x2000u;

/// BREAK code for an HLE import stub.
constexpr u32 import_trap_code(u32 lib, u32 ordinal) { return kImportTrapBase | ((lib & 0x7Fu) << 8) | (ordinal & 0xFFu); }

class IopKernelHook {
public:
    virtual ~IopKernelHook() = default;

    /// SYSCALL executed (the IOP BIOS kernel uses SYSCALL for a few
    /// intrman entry points). Return true if handled; false delivers the
    /// real exception (fatal: there is no guest vector).
    virtual bool on_syscall(IopCore& core) = 0;

    /// BREAK with `code` (bits 25..6), trampoline-page breaks excluded.
    /// Return true if handled; false delivers the Breakpoint exception (fatal).
    virtual bool on_break(IopCore& core, u32 code) = 0;

    /// BREAK 0x2000+slot fetched from the IOP trampoline page: a guest call
    /// the HLE kernel made has returned. False stops the core with
    /// StopReason::Trampoline (NullIopKernelHook).
    virtual bool on_trampoline(IopCore& core, u32 slot) = 0;

    /// An interrupt is deliverable (SR.IEc && SR.IM2 && int_line). Called
    /// between instructions (the next instruction to fetch is s.pc; a
    /// redirect writes s.pc). Return true if serviced without vectoring.
    virtual bool on_interrupt(IopCore& core) = 0;

    virtual const char* name() const = 0;
};

/// Default hook for unit tests and bare-core runs: records every BREAK code,
/// never handles anything else.
class NullIopKernelHook final : public IopKernelHook {
public:
    std::vector<u32> breaks;
    u32 syscalls = 0;
    u32 interrupts_seen = 0;

    bool on_syscall(IopCore&) override {
        ++syscalls;
        return false;
    }
    bool on_break(IopCore&, u32 code) override {
        breaks.push_back(code);
        return false;
    }
    bool on_trampoline(IopCore&, u32) override { return false; }
    bool on_interrupt(IopCore&) override {
        ++interrupts_seen;
        return false;
    }
    const char* name() const override { return "iop.null"; }
};

}  // namespace ps2::iop
