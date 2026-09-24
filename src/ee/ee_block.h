// Decoded-block cache for the EE interpreter (M7).
//
// A block is a straight run of guest instructions starting at some pc, each
// decoded once into the handler that implements it (the same functions the
// exec_primary switch reaches, see decode_op) plus its instruction word. It
// ends after a branch/jump and its delay slot, after an instruction that can
// change the machine's control or mapping state (SYSCALL, BREAK, any COP0
// instruction), at a 4 KB page boundary, or at kMaxOps.
//
// EeCore::run_to executes a block instruction by instruction with exactly
// the per-step effects of EeCore::step (pc ring, delay-slot flags, next_pc,
// cycles, instructions, gpr[0], Count == Compare), so nothing observable
// changes; only the fetch and the opcode switches are skipped.
//
// Invalidation is by verification, not by write tracking: every time a
// block is entered, its instruction words are compared against guest memory
// as currently mapped (EeBus::entry, so TLB changes are covered too), and a
// mismatch recompiles it. Inside a block, after any instruction that may
// write memory (a store, or a load that reached an MMIO handler: the bus
// counts slow-path accesses) the remaining words are compared again before
// continuing. Host-side writers (DMA, SIF, the HLE kernel, ELF load, state
// load) therefore need no hooks: they all run outside a block, or inside an
// instruction that triggers the re-check.
//
// Host-side cache only: never serialized; cleared on reset and state load.
#pragma once
#include <memory>

#include "common/types.h"

namespace ps2::ee {

class EeCore;

using OpFn = void (*)(EeCore&, u32);

/// DecodedOp::flags
enum : u16 {
    kOpStore = 1u << 0,  // may write memory: re-verify the rest of the block
    kOpLoad = 1u << 1,   // re-verify only if it went through the bus slow path
    kOpBranch = 1u << 2, // branch/jump: the block ends after its delay slot
    kOpEnd = 1u << 3,    // the block ends after this instruction
    kOpSimple = 1u << 4, // GPR/HI/LO/SA-only, never observes pc/cycles (ee_block.cpp simple_op)
};

struct DecodedOp {
    OpFn fn = nullptr;
    u32 w = 0;
    u16 flags = 0;
    /// Number of consecutive kOpSimple instructions starting here (0 if
    /// this one is not simple).
    u8 run = 0;
};

/// The handler exec_primary would reach for `w`, and its flags.
OpFn decode_op(u32 w, u16& flags);

class BlockCache {
public:
    static constexpr u32 kMaxOps = 32;
    static constexpr u32 kEntries = 4096;  // direct-mapped by pc

    struct Block {
        u32 pc = 0xFFFFFFFFu;
        u32 n = 0;
        DecodedOp ops[kMaxOps];
    };

    BlockCache();

    /// The block starting at `pc`, verified against memory, or null when pc
    /// must go through EeCore::step (misaligned, not RAM/BIOS, hook_pc inside).
    const Block* get(EeCore& c, u32 pc);

    /// True if ops[from..n) of `b` still match guest memory.
    static bool verify_from(EeCore& c, const Block& b, u32 from);

    void clear();

    /// Off = EeCore::step for every instruction (A/B checks, tests).
    bool enabled = true;

private:
    void compile(Block& b, u32 pc, const u8* page);

    std::unique_ptr<Block[]> table_;
};

}  // namespace ps2::ee
