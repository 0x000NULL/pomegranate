// R5900 architectural state. A plain struct so instruction implementations
// are pure functions of (state, opcode) and a later cached interpreter/JIT
// can reuse them unchanged (the original spec 4.3).
//
// Register conventions used by every instruction implementation:
//   - gpr[n] is 128 bits. A 64-bit (or sign-extended 32-bit) result writes
//     gpr[n].d[0] ONLY and leaves d[1] untouched (hardware-recorded
//     behaviour, ps2autotests); only LQ/SQ/MMI ops touch all 128 bits.
//   - 32-bit results are sign-extended into d[0] (ADDU, SLL, LW, ...).
//   - hi/lo: d[0] is HI/LO (pipeline 0), d[1] is HI1/LO1 (pipeline 1,
//     MULT1/DIV1/MFHI1/...). PMFHI/PMFLO/PMTHI/PMTLO move all 128 bits.
//   - sa is the funnel-shift amount in BYTES (0..15). MTSA/MTSAB/MTSAH
//     write it; QFSRV reads it.
//   - gpr[0] is cleared after every instruction, so implementations never
//     need to special-case rd == 0.
//
// Delay slots (EeCore::step):
//   branch_pending  set by a taken branch; the NEXT instruction is its slot
//   in_delay_slot   true only while that slot instruction executes
//   delay_pc        the branch target (valid iff branch_pending)
//   next_pc         where execution continues after the current
//                   instruction: pc+4 normally, delay_pc while in the slot,
//                   or an exception vector after raise()
// A "branch likely" that is not taken skips its slot by adding 4 to
// next_pc. Exceptions read in_delay_slot to set Cause.BD / EPC = pc-4.
#pragma once
#include "common/types.h"
#include "vu/vu_regs.h"

namespace ps2::ee {

/// Cycle model at M1: one EE cycle per instruction, delay slots included.
/// Deterministic by construction. Tuning knobs for M7 live here so no
/// instruction implementation ever mentions a cycle count.
inline constexpr Cycles kCyclesPerInstr = 1;
inline constexpr Cycles kMulDivExtraCycles = 0;

inline constexpr unsigned kPcRingSize = 64;

/// Why EeCore::run_to / run_steps returned.
enum class StopReason : u8 {
    None,        // still running (never returned)
    SliceDone,   // reached the requested cycle target
    Halted,      // the core is halted (idle EE, exited, or fatal)
    ExitPort,    // guest wrote the emulator exit port (stop_code = exit code)
    Trampoline,  // BREAK from the HLE trampoline page (stop_code = slot)
    Fatal,       // unrecoverable exception / bug; state dumped
    StepLimit,   // run_steps() executed its n instructions
    Idle,        // the HLE kernel parked the EE (nothing runnable); Machine skips time
};

struct TlbEntry {
    u32 entry_hi = 0, entry_lo0 = 0, entry_lo1 = 0, page_mask = 0;
};

struct Cop0State {
    /// Raw register file. r[COUNT] is unused: Count is virtual (see
    /// count_base). r[CAUSE] holds ExcCode/BD/CE and the software IP0/IP1
    /// bits; IP2/IP3 come live from EeState::int_lines and IP7 is stored.
    u32 r[32]{};
    /// Count == u32(cycles - count_base). MTC0 Count sets count_base.
    Cycles count_base = 0;
    /// Performance counters (MFPS/MTPS/MFPC/MTPC, COP0 reg 25; lane P at
    /// M2): PCCR and the two PCRs, each PCR lazy like Count when its event
    /// counts processor cycles (pcr_base = the cycle count at the last
    /// write/enable).
    u32 pccr = 0;
    u32 pcr[2]{};
    Cycles pcr_base[2]{};
    /// TLB scratch: TLBWI/TLBR/TLBP only read/write these at M1; the fixed
    /// page map is never modified by them (DECISIONS.md M0 #7).
    TlbEntry tlb[48]{};
};

struct Cop1State {
    u32 fpr[32]{};
    u32 acc = 0;
    /// FCR31 reset value (hardware-recorded): bits 24 and 0 read as 1.
    u32 fcr31 = 0x01000001u;
};

struct EeState {
    u128 gpr[32]{};
    u128 hi{}, lo{};
    u32 sa = 0;

    u32 pc = 0;
    u32 next_pc = 0;
    u32 delay_pc = 0;
    bool branch_pending = false;
    bool in_delay_slot = false;

    /// Absolute EE cycles executed. Equals the scheduler's time at every
    /// slice boundary; the log clock points here.
    Cycles cycles = 0;
    u64 instructions = 0;

    Cop0State cop0{};
    Cop1State cop1{};
    vu::VuRegs vu0{};

    /// bit 0 = INT0 (INTC) level -> Cause.IP2; bit 1 = INT1 (DMAC) -> IP3.
    u8 int_lines = 0;
    /// Set whenever something that can change interrupt deliverability
    /// happened (EI/DI/ERET/MTC0 Status|Cause|Compare|Count, set_int_line,
    /// slice start); consumed by the run loop before the next step.
    bool irq_recheck = true;
    /// Stopped for good (exit port / fatal).
    bool halted = false;
    /// Idle EE (M2 HLE: nothing runnable). run_to() returns StopReason::Idle
    /// without fetching; the Machine advances time to the next scheduler
    /// event instead. Cleared by the kernel (wake_from_idle) or by the
    /// Machine when an interrupt becomes deliverable. Serialized.
    bool idle = false;
    /// BC0x condition input (CPCOND0; DMAC "all channels idle" later).
    bool cpcond0 = true;

    StopReason stop = StopReason::None;
    u32 stop_code = 0;

    /// When non-zero and pc == hook_pc, KernelHook::on_pc_hit runs instead
    /// of the instruction (libc intercepts for test ELFs).
    u32 hook_pc = 0;

    /// Last kPcRingSize fetched PCs, oldest at pc_ring[pc_ring_pos & 63].
    u32 pc_ring[kPcRingSize]{};
    u32 pc_ring_pos = 0;
};

}  // namespace ps2::ee
