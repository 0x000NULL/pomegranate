// R3000A (IOP) architectural state. A plain struct, like ee_state.h, so the
// instruction implementations are pure functions of (state, opcode).
//
// Register conventions:
//   - gpr[n] is 32 bits; gpr[0] is cleared after every instruction.
//   - hi/lo are the MULT/DIV results.
//
// Delay slots (IopCore::step), the same scheme as the EE:
//   branch_pending  set by a taken branch; the NEXT instruction is its slot
//   in_delay_slot   true only while that slot instruction executes
//   delay_pc        the branch target (valid iff branch_pending)
//   next_pc         where execution continues after the current instruction
//
// Load-delay slot (MIPS I): a load does not write its destination at once.
// It parks the value in (load_reg, load_val); the instruction after the load
// still sees the old register value, and the pending load is committed when
// that instruction retires. What happens when the slot instruction writes the
// same register, and whether MFHI/MFLO interlock, is decided by the
// hardware-recorded ps2autotests rows cpu/iop/lsudelay and cpu/iop/hilodelay
// (lane I records the rule in DECISIONS). Lane I may add fields here
// (additive only; they must be serialized).
#pragma once
#include "common/types.h"

namespace ps2::iop {

/// One IOP instruction = one IOP cycle = 8 EE cycles (36.864 MHz = EE/8).
/// The core keeps time in EE cycles so the Machine's slice arithmetic and the
/// scheduler share one clock.
inline constexpr Cycles kEeCyclesPerInstr = 8;

inline constexpr unsigned kPcRingSize = 64;

/// Why IopCore::run_to / run_steps returned (mirrors ee::StopReason).
enum class StopReason : u8 {
    None,        // still running (never returned)
    SliceDone,   // reached the requested cycle target
    Halted,      // the core is halted (exited or fatal)
    ExitPort,    // guest wrote the IOP emulator exit port (stop_code = exit code)
    Trampoline,  // BREAK from the IOP trampoline page no hook consumed (stop_code = slot)
    Fatal,       // unrecoverable exception / bug; state dumped
    StepLimit,   // run_steps() executed its n instructions
    Idle,        // the IOP HLE kernel parked the core (nothing runnable)
};

/// COP0 register numbers used by the IOP (ps2tek "IOP COP0").
namespace cop0reg {
inline constexpr unsigned BADVADDR = 8;
inline constexpr unsigned SR = 12;
inline constexpr unsigned CAUSE = 13;
inline constexpr unsigned EPC = 14;
inline constexpr unsigned PRID = 15;
}  // namespace cop0reg

struct IopState {
    u32 gpr[32]{};
    u32 hi = 0, lo = 0;

    u32 pc = 0;
    u32 next_pc = 0;
    u32 delay_pc = 0;
    bool branch_pending = false;
    bool in_delay_slot = false;

    /// Pending load (MIPS I load-delay slot). load_reg == 0: none. Set by a
    /// load instruction; committed into gpr[] by IopCore::step() only after
    /// the NEXT instruction has fully executed (see iop_core.cpp / lane I's
    /// runs/laneI-notes.md for the hardware rows this encodes).
    u8 load_reg = 0;
    u32 load_val = 0;
    /// Transient scratch IopCore::step() uses to detect a load-delay-slot
    /// instruction that writes the same register the pending load targets
    /// (that write wins; the load is simply dropped - a hardware-recorded
    /// row, see lsudelay.expected). Always 0 between instructions, so it is
    /// never observed by a save (not serialized, like EeState::irq_recheck).
    u8 load_delay_watch = 0;
    /// The value of the load being resolved while load_delay_watch != 0
    /// (transient like load_delay_watch). Kept in the state rather than in
    /// a local so IopCore::commit_load() can resolve it from inside a hook:
    /// an HLE import trap whose argument was loaded in the caller's `jal`
    /// delay slot must see the loaded value.
    u32 load_delay_val = 0;

    /// Absolute time in EE cycles (+kEeCyclesPerInstr per instruction).
    Cycles cycles = 0;
    u64 instructions = 0;

    /// cop0[SR], cop0[CAUSE] (IP2 comes live from int_line), cop0[EPC], ...
    u32 cop0[32]{};

    /// INTC output level (I_CTRL && (I_STAT & I_MASK)) -> Cause.IP2.
    bool int_line = false;
    /// Set whenever interrupt deliverability may have changed; consumed by
    /// the run loop before the next step (transient, forced true on load).
    bool irq_recheck = true;
    /// Stopped for good (exit port / fatal).
    bool halted = false;
    /// Nothing runnable on the IOP (HLE kernel idle). run_to() returns Idle
    /// without fetching; cleared by the HLE kernel or by the Machine when an
    /// interrupt becomes deliverable.
    bool idle = false;

    StopReason stop = StopReason::None;
    u32 stop_code = 0;

    /// Last kPcRingSize fetched PCs, oldest at pc_ring[pc_ring_pos & 63].
    u32 pc_ring[kPcRingSize]{};
    u32 pc_ring_pos = 0;
};

}  // namespace ps2::iop
