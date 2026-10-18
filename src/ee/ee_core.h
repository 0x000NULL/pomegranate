// R5900 interpreter core: fetch/step loop, exception entry, interrupt
// delivery, fatal diagnostics and save state. Instruction semantics live in
// the ee_interp*.cpp / ee_cop*.cpp / ee_mmi.cpp / ee_muldiv.cpp families
// (see ee_interp.h); this class only owns the loop and the state.
//
// Time: `s.cycles` advances by kCyclesPerInstr per instruction. run_to()
// executes until cycles >= target or a stop condition; the machine then
// advances the scheduler to `s.cycles`. The core has no scheduler
// dependency: COP0 Count/Compare is checked inline every step.
//
// Interrupts: INT0/INT1 are level inputs (set_int_line) mirrored into
// Cause.IP2/IP3 on read; IP7 is set when Count == Compare. Deliverability
// (Status.IE && EIE && !EXL && !ERL && (IP & IM)) is re-evaluated only when
// `s.irq_recheck` is set, i.e. after anything that can change it, so the
// per-instruction cost is one predictable branch.
#pragma once
#include <cstdio>

#include "common/bus.h"
#include "common/types.h"
#include "ee/ee_block.h"
#include "ee/ee_cop2_host.h"
#include "ee/ee_kernel_hook.h"
#include "ee/ee_spin.h"
#include "ee/ee_state.h"
#include "ee/jit/ee_jit.h"

namespace ps2 {
class Stream;
}

namespace ps2::ee {

class EeCore {
public:
    EeCore() = default;

    /// Bind the bus and kernel hook. Construction-time only; not saved.
    void attach(EeBus& bus, KernelHook& hook);

    /// Post-BIOS boot state (cop0::STATUS_BOOT, PRId, Config, fcr31, vf0)
    /// with pc = entry_pc. Does not touch memory or the bus.
    void reset(u32 entry_pc);

    /// Run until s.cycles >= target, or until a stop condition
    /// (ExitPort / Trampoline / Fatal / Idle). Returns Halted immediately if
    /// the core is halted and Idle if it is parked (s.idle). Never returns
    /// None.
    StopReason run_to(Cycles target);
    /// Exactly n instructions (interrupts still delivered), for tests.
    StopReason run_steps(u64 n);
    /// One instruction (or one hook_pc intercept, or one fetch fault).
    void step();

    /// Enter an exception: EPC/BD (unless EXL), ExcCode, CE, BadVAddr for
    /// address/TLB codes, Status.EXL, next_pc = vector (0x000 for a TLB
    /// Refill taken with EXL clear, `refill`; 0x200 for an interrupt; else
    /// 0x180; ps2tek "EE COP0 Registers"). Codes other than
    /// INTERRUPT/SYSCALL then go to KernelHook::on_exception (M10), which
    /// may vector to a handler the guest installed; when it declines, the
    /// core stops with fatal() after the registers are set, so the dump
    /// shows the true exception state.
    void raise(u32 exccode, u32 badvaddr = 0, u32 coproc = 0, bool refill = false);
    /// Raises the TLB exception an access to `vaddr` takes (tlb_fault), if
    /// any; returns whether it raised.
    bool tlb_exception(u32 vaddr, bool store);
    /// Dump the last 64 PCs and every register, count Cat::progress
    /// "ee fatal", stop with StopReason::Fatal and halt.
    void fatal(const char* why);

    /// Level inputs: line 0 = INT0 (INTC, Cause.IP2), 1 = INT1 (DMAC, IP3).
    void set_int_line(unsigned line, bool level);
    /// Stop after the current instruction (callable from a bus handler
    /// mid-instruction). ExitPort and Fatal also halt the core.
    void request_stop(StopReason reason, u32 code);

    /// Stable pointer for Log::set_clock.
    const Cycles* clock() const { return &s.cycles; }

    u32 cop0_count() const { return static_cast<u32>(s.cycles - s.cop0.count_base); }
    /// Cause with the live IP2/IP3 lines merged in.
    u32 cop0_cause() const;
    bool interrupt_deliverable() const;

    void dump(FILE* out) const;

    /// "EECP" v2 followed by "VU0R" v1.
    void serialize(Stream& st);

    EeState s{};
    EeBus* bus = nullptr;
    KernelHook* hook = nullptr;
    /// VU micro-mode cores (M5); null = COP2 as at M1 (no VU0 execution).
    /// Construction-time wiring, not saved.
    Cop2Host* cop2 = nullptr;
    /// Idle-loop fast-forward (M7, ee_spin.h): host-side cache, not state;
    /// cleared by reset() and a state load. `spin.enabled = false` gives
    /// plain stepping.
    SpinSkip spin;
    /// Decoded-block cache (M7, ee_block.h): host-side, not state; cleared
    /// by reset() and a state load. `blocks.enabled = false` makes run_to()
    /// fetch and decode every instruction through step().
    BlockCache blocks;
    /// x86-64 block JIT (M7, ee/jit/ee_jit.h): host-side, not state;
    /// cleared by reset() and a state load. Off by default
    /// (MachineConfig::jit turns it on); run_to() tries it before the
    /// block cache for every block it may enter.
    jit::EeJit jit;

private:
    void check_interrupt();
    inline void begin_step(u32 pc);
    inline void end_step();
    void after_slot(Cycles target);
};

/// Instruction implementations call these instead of asserting.
/// unimplemented(): counts under Cat::ee_op (id = op_signature(instr)),
/// logs once, and execution continues as if the instruction were a NOP.
void unimplemented(EeCore& core, u32 instr, const char* name);
/// reserved_instruction(): the hardware would raise RI; at M1 that is a
/// fatal stop with a dump (raise(RESERVED_INSTRUCTION)).
void reserved_instruction(EeCore& core, u32 instr);
/// The stable counter id for an instruction word: opcode + function/sub-
/// function fields only, operands stripped.
u32 op_signature(u32 instr);

}  // namespace ps2::ee
