// x86-64 block JIT for VU1 micro mode (M9 wave 2d; `--jit`, off with
// `--no-vu-jit`).
//
// A block is a straight run of pairs from an entry pc, compiled from the
// same decoded form as the pair cache (Vu::decode_pair). It ends
//   - before a pair the JIT does not translate: XGKICK, or an upper word
//     with the D or T bit (their stop depends on FBRST at run time). The
//     other Generic lower ops (FDIV / EFU / WAITQ / WAITP / XTOP / XITOP / the
//     R ops / invalid encodings) run inside the block through two helpers
//     around the upper op, Vu::jit_lower_pre / jit_lower_post (M12 S5,
//     DECISIONS #126; they were block ends before);
//   - after a pair with the E bit (the interpreter runs the delay slot and
//     ends the program);
//   - after a branch and its delay slot, or after the branch alone when the
//     slot is itself a branch, carries a flag bit or is not translated (the
//     interpreter then runs the slot: branch_pending_ is in memory);
//   - after kMaxPairs pairs.
// M12 S5 (DECISIONS #126): a block that runs to its end jumps straight to
// the chain entry of the block compiled for the new pc (VuJit::chain_) when
// run_to would run one there, skipping the return, the lookup and the
// prologue; the chained block still verifies itself.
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
// branch / end state, pairs_ and the clock. (M9 wave 7 measured running a
// Generic pair as one Vu::step call inside the block: no faster, not kept,
// DECISIONS #96.) Every field lives in the Vu
// at each pair boundary except the clock (a register, stored before every
// helper call and at every exit), so a block may stop before any pair.
//
// Host-side only: nothing here is saved, and the code never computes a
// float (the upper ops are the interpreter's own functions).
#pragma once
#include <deque>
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
    /// M12 S6: a compiled version's identity: the pairs it was compiled
    /// from, and the micro-memory epoch (Vu::micro_epoch_) it was last
    /// checked against. The chain entry compares that one word; when it
    /// differs, run() compares the bytes and refreshes it, so an upload
    /// elsewhere in micro memory costs no recompile.
    struct Slot {
        u32 epoch = 0;
        u32 n = 0;
        u32 pcs[kMaxPairs];
        u64 raw[kMaxPairs];
    };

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
    u64 blocks_run = 0;  ///< blocks entered through run(); a chained block's entries are `chained`
    u64 stale = 0;       ///< run() found versions at the pc and none matched micro memory
    u64 arena_resets = 0;
    u64 pairs_compiled = 0;  ///< M12 S3: pairs in the blocks compiled
    u64 code_bytes = 0;      ///< M12 S3: their host code bytes
    u64 not_run = 0;  ///< run() returned false: the pair went through Vu::step
    u64 chained = 0;  ///< M12 S5: block-to-block jumps (counted only while `upper_stats`: blocks compiled then)
    /// M9 (bench --jit-stats): upper-op calls of blocks compiled while
    /// `upper_stats` is on, [upper_key(w) * 4 + kind]: kind 0 exec_upper, 1
    /// the pair cache's own handler, 2 emitted inline (W2), 3 an inline op's
    /// cold path (an unsafe lane: the handler ran after all).
    static constexpr u32 kUpperKeys = 256;
    static u32 upper_key(u32 upper) {
        const u32 funct = upper & 0x3Fu;
        return funct < 0x3Cu ? funct : 64u + (((upper >> 6) & 0x1Fu) << 2) + (upper & 3u);
    }
    bool upper_stats = false;
    std::unique_ptr<u64[]> upper_calls;
    /// With `upper_stats`: not_run by the lower op of the pair at pc
    /// (lower_key), the last row for pairs with the D or T bit.
    static constexpr u32 kLowerKeys = 384;
    static u32 lower_key(u64 raw) {
        const u32 lower = static_cast<u32>(raw), upper = static_cast<u32>(raw >> 32);
        if (upper & 0x18000000u) return kLowerKeys - 1;
        const u32 op = lower >> 25;
        if (op != 0x40u) return op;
        const u32 funct = lower & 0x3Fu;
        return funct < 0x3Cu ? 128u + funct : 192u + (((lower >> 6) & 0x1Fu) << 2) + (lower & 3u);
    }
    std::unique_ptr<u64[]> not_run_by;

private:
    struct Entry {
        BlockFn fn[kWays]{};  ///< each checks its epoch on entry (M12 S6)
        u32 chain_off[kWays]{};  ///< M12 S5: its chain entry, from fn
        Slot* slot[kWays]{};     ///< M12 S6: its identity (in slots_)
        u64 raw0 = 0;         ///< the first pair when `interp` was decided
        bool interp = false;  ///< the first pair is not translated
    };
    /// A new block for `pc` at the front of `e` (the oldest way drops).
    bool compile(Entry& e, u32 pc, bool retried = false);
    /// M12 S6: whether the version's pairs still read as compiled.
    bool verify(const Slot& s);
    std::deque<Slot> slots_;  ///< M12 S6: stable addresses (the blocks embed them)
    /// Way `w` of `e` (it just ran) to the front, and chain_[pc] to it.
    void front(Entry& e, u32 pc, unsigned w);

    Vu& vu_;
    std::unique_ptr<Entry[]> table_;  ///< by pc
    /// M12 S5 (DECISIONS #126): by pc, the chain entry of the block a block
    /// ending at that pc jumps to (the most recently run way; null: return
    /// to VuJit::run). Host side, rebuilt as blocks run.
    std::unique_ptr<const u8*[]> chain_;
    ee::jit::ExecArena arena_;
    bool init_failed_ = false;
};

}  // namespace jit
}  // namespace ps2::vu
