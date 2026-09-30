// x86-64 block JIT for VU1 micro mode (M9 wave 2d; `--jit`, off with
// `--no-vu-jit`).
//
// A block is a straight run of pairs from an entry pc, compiled from the
// same decoded form as the pair cache (Vu::decode_pair). It ends
//   - before a pair the JIT does not translate: a lower op of the Generic
//     class (FDIV / EFU / WAITQ / WAITP / XGKICK / XTOP / XITOP / the R ops /
//     invalid encodings) or an upper word with the D or T bit (their stop
//     depends on FBRST at run time);
//   - after a pair with the E bit (the interpreter runs the delay slot and
//     ends the program);
//   - after a branch and its delay slot, or after the branch alone when the
//     slot is itself a branch, carries a flag bit or is not translated (the
//     interpreter then runs the slot: branch_pending_ is in memory);
//   - after kMaxPairs pairs.
// The block function `u32 fn(Vu*, Cycles t)` first compares every pair it
// was compiled from with micro memory (verify on entry, as the EE JIT and
// the pair cache do: a mismatch returns kStale before anything ran), then
// runs pair after pair with exactly Vu::step_body's effects for those
// classes: the clock < t check before each pair (run_to's loop), a due
// XGKICK transfer moved first (step()), the VF hazard stall, pending Q/P
// landing, the lower op (inline: integer ALU, loads / stores, VF moves,
// branches with branch_vi's old-value rule; a helper: the flag readers),
// the upper op (the pair cache's handler or exec_upper, called directly),
// the VF ready times, the flag ring, the integer-branch bookkeeping, pc,
// branch / end state, pairs_ and the clock. Every field lives in the Vu
// at each pair boundary except the clock (a register, stored before every
// helper call and at every exit), so a block may stop before any pair.
//
// Host-side only: nothing here is saved, and the code never computes a
// float (the upper ops are the interpreter's own functions).
#pragma once
#include <memory>

#include "common/types.h"
#include "ee/jit/exec_mem.h"

namespace ps2::vu {

class Vu;

namespace jit {

class VuJit {
public:
    static constexpr u32 kRan = 0;
    static constexpr u32 kStale = 1;
    static constexpr u32 kMaxPairs = 64;
    static constexpr size_t kArenaBytes = size_t{64} << 20;
    /// Compiled versions kept per pc (most recently run first): games load
    /// different microprograms to the same address every frame.
    static constexpr unsigned kWays = 4;
    using BlockFn = u32 (*)(Vu*, Cycles);

    explicit VuJit(Vu& vu);
    ~VuJit();
    VuJit(const VuJit&) = delete;
    VuJit& operator=(const VuJit&) = delete;

    /// Runs one compiled block at the unit's pc (running, clock < t, no
    /// branch or end pending, no XGKICK stall: the caller checks). True if
    /// it ran; false if this pc must go through Vu::step (nothing changed).
    bool run(Cycles t);
    /// Drops every compiled block.
    void clear();

    // Diagnostics (not state).
    u64 blocks_compiled = 0;
    u64 blocks_run = 0;
    u64 stale = 0;
    u64 arena_resets = 0;

private:
    struct Entry {
        BlockFn fn[kWays]{};  ///< each verifies itself on entry
        u64 raw0 = 0;         ///< the first pair when `interp` was decided
        bool interp = false;  ///< the first pair is not translated
    };
    /// A new block for `pc` at the front of `e` (the oldest way drops).
    bool compile(Entry& e, u32 pc);

    Vu& vu_;
    std::unique_ptr<Entry[]> table_;  ///< by pc
    ee::jit::ExecArena arena_;
    bool init_failed_ = false;
};

}  // namespace jit
}  // namespace ps2::vu
