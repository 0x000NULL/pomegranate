// x86-64 block JIT for the EE (M7, lane J; MachineConfig::jit, `--jit`).
//
// Front end: the same basic blocks as the decoded-block cache (ee_block.h:
// a straight run from pc to the delay slot of the first branch/jump, or to
// a SYSCALL/BREAK/COP0 instruction, a 4 KB page boundary or kMaxOps),
// decoded with decode_op() so every instruction the compiler does not
// translate itself runs the exact interpreter handler.
//
// A compiled block is a host function `u32 fn(EeState*, const u8* host,
// Cycles target)`, `host` = the block's first instruction in guest memory
// as currently mapped. It
//   1. compares every instruction word against `host` (verify on entry,
//      exactly like BlockCache::get; a mismatch returns kStale and nothing
//      has run, the caller recompiles),
//   2. runs the instructions with exactly EeCore::step()'s per-instruction
//      effects: one pc ring entry per instruction; cycles, instructions,
//      pc/next_pc, in_delay_slot, branch_pending/delay_pc materialized
//      whenever something could observe them and at every exit; gpr[0]
//      cleared after anything that may write it; Count == Compare checked
//      wherever step() could first reach it,
//   3. leaves at an instruction boundary: at the end of the block, after a
//      branch-likely that is not taken, after a helper that stopped the
//      core, raised, redirected control or requested an interrupt check,
//      after a store that may have rewritten a later instruction of the
//      block (host-pointer overlap), after a slow-path load/store whose
//      device access may have (re-verified inline), or when VU0 turned out
//      busy after a COP2 sync,
//   4. at a clean exit, continues directly with the next compiled block
//      (the shared exit stub, chaining) when the dispatcher would enter it
//      now: no interrupt check pending, not a short backward loop edge (the
//      idle-loop fast-forward gets those), the target block compiled and
//      entirely before the slice target and the next Count == Compare
//      cycle, hook_pc outside it, its page RAM/BIOS. Otherwise it returns.
//
// The dispatcher (EeCore::run_to -> run_block) only enters a block under
// the same conditions (plus branch_pending clear and gpr[0] zero, which
// hold at every clean exit); otherwise the interpreter (block cache / step)
// runs that pc. So every stop point and every observable counter is the
// interpreter's.
//
// Instruction classes:
//   inline  GPR ALU (SPECIAL shifts/logic/add/sub/compares/HI-LO and SA
//           moves/MOVZ/MOVN, I-type immediates; ADD/ADDI/SUB/DADD/DADDI/
//           DSUB with the overflow case sent to the helper), J/JAL/JR/JALR
//           and every conditional GPR branch (likely, and-link), aligned
//           LB..LD/LQ, SB..SD/SQ, LWC1/SWC1, LQC2/SQC2 through the page
//           table's host pointer (misaligned / non-host / read-only pages
//           go to the helper, which raises or runs the device handler).
//   light   MMI, MULT/DIV families, traps, MTSAB/MTSAH, COP1 (not BC1),
//           COP2 moves/CTC2/VCALLMS: the interpreter handler with pc,
//           next_pc, in_delay_slot and cycles materialized (they cannot
//           observe anything else); if it raised or asked for an interrupt
//           check, the rest of step() is applied and the block ends.
//   COP2    register-only macro operations call the pre-decoded bodies of
//           ee_cop2.cpp without vu_sync while VU0 is known idle: one
//           cop2_sync (the exact vu_sync the interpreter does first) per
//           run of COP2 instructions; the run ends at anything that could
//           start VU0 (VCALLMS, CTC2, any full helper, a device access).
//   full    everything else (COP0, SYSCALL/BREAK, BC1/BC2, LWL..SDR, a
//           branch in a delay slot, the slow paths): step()'s complete
//           surroundings.
//
// Host-side cache only: nothing here is serialized; EeCore clears it on
// reset and state load. No host floats (float ops stay in ps2float).
#pragma once
#include <cstdio>
#include <memory>

#include "common/types.h"
#include "ee/jit/exec_mem.h"

namespace ps2 {
struct PageEntry;
}

namespace ps2::ee {
class EeCore;
struct EeState;
}  // namespace ps2::ee

namespace ps2::ee::jit {

class EeJit {
public:
    /// Block function results.
    static constexpr u32 kRan = 0;
    static constexpr u32 kStale = 1;
    using BlockFn = u32 (*)(EeState*, const u8*, Cycles);

    static constexpr u32 kMaxOps = 32;
    static constexpr u32 kEntries = 1u << 20;  // direct-mapped by pc (M12 S1: 4 MB of code before two pcs share a slot)
    static constexpr size_t kArenaBytes = size_t{256} << 20;  // M9: God of War II outgrew 64 MB

    /// One table slot; the exit stub reads it (layout fixed).
    struct Entry {
        u32 pc = 0xFFFFFFFFu;
        u32 n = 0;
        BlockFn fn = nullptr;
        u64 hits = 0;  // diagnostics: entries (dispatcher + chained)
    };
    static_assert(sizeof(Entry) == 24);

    EeJit();
    ~EeJit();

    /// Try to run compiled code at c.s.pc without crossing `target`. True
    /// if at least one block ran (the core is at an instruction boundary
    /// with every per-step effect applied); false if this pc must go
    /// through the interpreter (the core is untouched).
    bool run_block(EeCore& c, Cycles target);

    /// Drop every compiled block (reset, state load).
    void clear();

    /// Off = interpreter only (the default; MachineConfig::jit turns it on).
    bool enabled = false;
    /// Off = every block returns to the dispatcher (A/B checks, tests).
    bool chaining = true;

    /// Diagnostics (not state).
    u64 blocks_compiled = 0;
    u64 blocks_run = 0;
    u64 arena_resets = 0;
    u64 fallbacks = 0;
    u64 evictions = 0;  ///< compiles that replaced another pc's block (table conflict)
    u64 stale = 0;      ///< blocks whose code changed under them (recompiled)
    /// fallbacks by cause: compile failed, hook_pc inside, the slice target
    /// inside, Count == Compare inside, still stale.
    u64 fallback_why[5]{};
    /// Print the `top` blocks by instructions executed (hits * length).
    void dump_hot(FILE* out, unsigned top) const;

    /// M9 diagnostics (bench --jit-stats): calls out of compiled code into
    /// C++ handlers, by kind and instruction class (the word with its
    /// register fields cleared). Blocks compiled while `helper_stats` is on
    /// count every call they make; off (the default) emits nothing.
    enum HelperKind : u8 {
        HelperLight = 0,
        HelperFull,
        HelperSlow,
        HelperCop2,
        HelperCop2Sync,
        HelperCop2Inline,  ///< M12 S6: a COP2 FMAC emitted inline (its body runs only for an unsafe lane, counted as cop2)
        HelperKinds
    };
    struct HelperRow {
        u32 key = 0;
        u8 kind = 0;
        u64 calls = 0;
    };
    static constexpr u32 kHelperRows = 1024;  // the last row takes every class past it
    bool helper_stats = false;
    std::unique_ptr<HelperRow[]> helper_rows;
    u32 helper_used = 0;
    /// The row counting (key, kind); allocates the table on first use.
    u64* helper_counter(u32 w, HelperKind kind);
    /// Print the `top` rows by calls.
    void dump_helpers(FILE* out, unsigned top) const;

private:
    bool compile(EeCore& c, Entry& e, u32 pc, const u8* host);
    bool ensure_init(EeCore& c);
    bool build_stub(EeCore& c);

    std::unique_ptr<Entry[]> table_;
    ExecArena arena_;
    bool init_failed_ = false;
    const PageEntry* page_table_ = nullptr;
    const u8* stub_ = nullptr;      // shared exit/chain tail
    const u8* stub_end_ = nullptr;  // blocks start after it
    bool stub_chains_ = true;       // `chaining` when the stub was built
    u32 chain_off_ = 0;             // chained entry offset in every block
};

}  // namespace ps2::ee::jit
