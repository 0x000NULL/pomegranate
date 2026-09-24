// Idle-loop fast-forward for the EE interpreter (M7).
//
// Games wait for vblank (or any other interrupt-driven flag) by spinning on
// a short loop such as
//     loop: lw   v0, 0(v1)        ; v1 = &INTC_STAT
//           andi v0, v0, 4
//           beq  v0, zero, loop
//           nop
// Nothing that loop reads can change until the next scheduler event, which
// never falls inside an EeCore::run_to slice (the Machine runs the EE alone
// up to the next deadline). Once one iteration is seen to leave the
// registers it writes unchanged, every further iteration inside the slice
// is the same iteration again, so SpinSkip advances k whole iterations in
// O(1): cycles, instructions, the pc ring and its position end up exactly
// where plain stepping would have left them, and the stop point is exactly
// the one plain stepping reaches (k * len never passes the slice target or
// the next Count == Compare cycle; the tail of the slice is stepped).
//
// A loop qualifies only if (static check, re-verified against memory every
// time a positive verdict is used):
//   - it is [head, slot]: straight-line code, one backward branch/jump at
//     slot-4 whose target is head (a GPR branch, J, or BC0F/BC0T[L] on
//     CPCOND0, which only DMAC scheduler events change), and its delay
//     slot; at most kMaxLen instructions;
//   - every other instruction writes only a GPR and has no other effect
//     (the non-trapping SPECIAL/immediate ALU ops, MFHI/MFLO, SYNC) or is a
//     plain load (LB/LBU/LH/LHU/LW/LWU/LD) whose base register the loop
//     never writes, so its address is the same every iteration;
//   - at skip time every load address is naturally aligned and is either
//     host-backed RAM/scratchpad/IOP RAM/BIOS (nothing else writes memory
//     during an EE slice, and the loop has no stores) or a register on the
//     side-effect-free whitelist (pure_mmio_read in ee_spin.cpp);
//   - the previous arrival at head was exactly one iteration (len
//     instructions) earlier in the same slice, and the written registers
//     (all 128 bits) are identical to what they were then;
//   - no interrupt re-check is pending and hook_pc is not in the loop.
// Countdown delay loops (the only register write is one `addiu r, r, -1`
// before a closing `bne r, zero`, everything else writes r0 or nothing, no
// loads) are no fixed point but are just as predictable: with x in r's low
// word at head, the next x - 1 iterations all branch back, so those are
// skipped the same way and r is set to sx32(x - k).
//
// Negative verdicts are cached by (head, len) without re-verification: a
// stale "no" only costs the optimisation, never correctness. A qualifying
// loop whose registers change on kMaxMisses consecutive iterations (a
// counter, not a poll) is turned into a negative verdict the same way.
//
// Host-side cache only: nothing here is serialized; EeCore resets it on
// reset and state load, and every slice starts with no candidate.
#pragma once
#include "common/types.h"

namespace ps2::ee {

class EeCore;

class SpinSkip {
public:
    /// Longest loop considered, branch and delay slot included.
    static constexpr unsigned kMaxLen = 16;

    /// Forget the in-progress candidate (each slice starts fresh).
    void reset_candidate() { cand_head_ = kNone; }
    /// Forget everything (reset, state load).
    void clear();

    /// Called by EeCore::run_to right after a delay-slot instruction whose
    /// continuation `c.s.pc` lies at or before the slot, within kMaxLen
    /// instructions. May advance the core by whole loop iterations, never
    /// to or past `target`.
    void on_backedge(EeCore& c, Cycles target);

    /// Off = plain stepping everywhere (equivalence tests, A/B checks).
    bool enabled = true;
    /// Diagnostics: iterations skipped so far (not state).
    u64 skipped_iterations = 0;

private:
    static constexpr u32 kNone = 0xFFFFFFFFu;
    static constexpr unsigned kCacheSize = 64;
    static constexpr u8 kMaxMisses = 16;

    struct Load {
        u8 base = 0;
        u8 bytes = 0;
        s32 imm = 0;
    };
    struct Verdict {
        u32 head = kNone;
        u32 len = 0;
        bool ok = false;
        u8 misses = 0;   // consecutive one-iteration arrivals whose registers changed
        u8 counter = 0;  // countdown loop: the decremented register (0 = not one)
        u32 written = 0;  // bitmask of the GPRs the loop writes
        u32 nloads = 0;
        Load loads[kMaxLen]{};
        u32 words[kMaxLen]{};
    };

    static void analyze(EeCore& c, Verdict& v, u32 head, u32 len);
    static bool words_match(EeCore& c, const Verdict& v);
    static bool loads_ok(EeCore& c, const Verdict& v);
    void snapshot(EeCore& c, const Verdict& v);
    bool regs_match(const EeCore& c, const Verdict& v) const;
    /// Skips up to max_k whole iterations; returns how many.
    u64 fast_forward(EeCore& c, const Verdict& v, Cycles target, u64 max_k);

    Verdict cache_[kCacheSize]{};

    u32 cand_head_ = kNone;
    u32 cand_len_ = 0;
    Cycles cand_cycles_ = 0;
    u64 cand_instructions_ = 0;
    u128 cand_regs_[32]{};
};

}  // namespace ps2::ee
