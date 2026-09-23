// R3000A (IOP) interpreter core: fetch/step loop, load-delay slot, COP0
// (SR/Cause/EPC/BadVAddr, RFE), exception entry, interrupt delivery, fatal
// diagnostics and save state. Instruction semantics live in iop_interp*.cpp
// (lane I). Mirrors ee/ee_core.h; nothing is shared with the EE interpreter
// except common/mips_decode.h field extractors (the EE's is 64/128-bit).
//
// Time: `s.cycles` is in EE cycles and advances by kEeCyclesPerInstr per
// instruction. run_to() executes until cycles >= target or a stop condition;
// the Machine runs the EE slice first, then the IOP to the same target.
//
// Interrupts: `set_int_line` mirrors the IOP INTC output into Cause.IP2.
// Deliverable when SR.IEc && (SR.IM & Cause.IP) — the hook is asked first
// (HLE intrman dispatch); if it declines, the real exception vector is taken
// (there is no guest vector without a BIOS: fatal).
#pragma once
#include <cstdio>

#include "common/bus.h"
#include "common/types.h"
#include "iop/iop_kernel_hook.h"
#include "iop/iop_state.h"

namespace ps2 {
class Stream;
}

namespace ps2::iop {

/// COP0 PRId of the PS2's IOP (ps2tek: R3000A-compatible, 0x1F).
inline constexpr u32 kPrId = 0x1Fu;

class IopCore {
public:
    IopCore() = default;

    /// Bind the bus and kernel hook. Construction-time only; not saved.
    void attach(IopBus& bus, IopKernelHook& hook);

    /// Post-boot state: SR = kernel mode, interrupts off, BEV clear;
    /// PRId; pc = entry_pc. Does not touch memory.
    void reset(u32 entry_pc);

    /// Run until s.cycles >= target or a stop condition. Returns Halted if
    /// halted and Idle if parked (s.idle). Never returns None.
    StopReason run_to(Cycles target);
    /// Exactly n instructions (interrupts still delivered), for tests.
    StopReason run_steps(u64 n);
    /// One instruction.
    void step();

    /// Enter exception `exccode`: EPC/BD, Cause.ExcCode, the SR mode stack
    /// push (KUo/IEo <- KUp/IEp <- KUc/IEc <- 0), next_pc = vector. Codes
    /// other than INTERRUPT/SYSCALL fall through to fatal() after the
    /// registers are set.
    void raise(u32 exccode, u32 badvaddr = 0);
    /// Dump the last 64 PCs and the registers, count Cat::progress
    /// "iop fatal", stop with StopReason::Fatal and halt.
    void fatal(const char* why);

    /// INTC output level -> Cause.IP2.
    void set_int_line(bool level);
    /// Stop after the current instruction. ExitPort and Fatal also halt.
    void request_stop(StopReason reason, u32 code);

    bool interrupt_deliverable() const;
    /// Cause with the live IP2 merged in.
    u32 cop0_cause() const;
    /// Commit a pending load now (the HLE kernel calls this before it reads
    /// or saves registers from outside the step loop).
    void commit_load();

    const Cycles* clock() const { return &s.cycles; }
    void dump(FILE* out) const;

    /// "IOPC" v1.
    void serialize(Stream& st);

    IopState s{};
    IopBus* bus = nullptr;
    IopKernelHook* hook = nullptr;

private:
    void check_interrupt();
};

/// Reserved/unknown opcode (mirrors ee::reserved_instruction): counts under
/// Cat::iop_op (id = op_signature(instr)), logs once, then raises RI (fatal
/// per IopCore::raise()'s policy - see iop_core.cpp).
void reserved_instruction(IopCore& core, u32 instr);
/// The stable counter id for an instruction word: opcode + function field
/// only, operands stripped (mirrors ee::op_signature).
u32 op_signature(u32 instr);

}  // namespace ps2::iop
