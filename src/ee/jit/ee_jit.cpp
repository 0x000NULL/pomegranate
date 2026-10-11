#include "ee/jit/ee_jit.h"

#include "common/ps2float_avx512.h"
#include "vu/jit/fmac_emit.h"
#include "vu/vu_ops.h"
#include "vu/vu_regs.h"

#include <algorithm>
#include <cinttypes>
#include <cstddef>
#include <cstring>
#include <vector>

#include "common/bus.h"
#include "ee/ee_block.h"
#include "ee/ee_core.h"
#include "ee/ee_decode.h"
#include "ee/ee_interp.h"
#include "ee/ee_regs.h"
#include "ee/ee_spin.h"
#include "ee/jit/x64_emitter.h"

namespace ps2::ee::jit {

namespace {

// Host register roles inside compiled code (all callee-saved on both the
// SysV and the Win64 ABI, so helper calls preserve them):
//   rbx  EeState*
//   rbp  host pointer of the current block's first instruction word
//   r12  pc ring position base: begin_step of op j writes ring[(r12 + j) & 63]
//   r13  "the branch before this delay slot was taken" (0/1)
//   r14  cycles base: while op j executes, s.cycles == r14 + j
//   r15  EeBus page table (PageEntry[1 << 20])
// Stack frame (the same for every block, so chaining just jumps):
//   [rsp + 0..31]  Win64 shadow space for helper calls
//   [rsp + 32]     instructions base (like r14)
//   [rsp + 40]     u32 scratch (VU0 idle after a COP2 sync)
//   [rsp + 44]     u32 1 once a block was entered by chaining
//   [rsp + 48]     the slice target
// rsi/rdi are pushed too (callee-saved on Win64), so every other
// general-purpose register is scratch. xmm0 is the only vector register used.
constexpr s32 kInstrBase = 32;
constexpr s32 kSyncIdle = 40;
constexpr s32 kChained = 44;
constexpr s32 kTarget = 48;
constexpr s32 kFrame = 56;  // 8 pushes + 56 + return address = 128: rsp 16-aligned at calls
constexpr Reg kSaved[] = {RBX, RBP, R12, R13, R14, R15, RSI, RDI};

// The generated page-table lookups read PageEntry by offset.
static_assert(sizeof(PageEntry) == 16 && offsetof(PageEntry, host) == 0 && offsetof(PageEntry, kind) == 8 &&
              offsetof(PageEntry, flags) == 9 && sizeof(PageKind) == 1);
static_assert(sizeof(u128) == 16 && kPcRingSize == 64);

#if defined(_WIN32)
constexpr Reg kArg0 = RCX, kArg1 = RDX, kArg2 = R8;
#else
constexpr Reg kArg0 = RDI, kArg1 = RSI, kArg2 = RDX;
#endif

/// Byte offsets of the EeState fields the generated code touches, taken
/// from a live core (EeState is not standard-layout-guaranteed for offsetof).
struct Offs {
    s32 gpr, hi, lo, sa, pc, next_pc, delay_pc, branch_pending, in_delay_slot, cycles, instructions;
    s32 cause, compare, count_base, irq_recheck, stop, ring, ring_pos, hook_pc, fpr, vf;
    s32 vu0_acc, vu0_q, vu0_i, vu0_mac, vu0_status;  ///< M12 S6: the inline COP2 FMAC's VU0 fields
    s32 core;  // EeCore* = EeState* + core
};

Offs offsets_of(EeCore& c) {
    const char* b = reinterpret_cast<const char*>(&c.s);
    auto off = [b](const void* p) { return static_cast<s32>(reinterpret_cast<const char*>(p) - b); };
    Offs o{};
    o.gpr = off(&c.s.gpr[0]);
    o.hi = off(&c.s.hi);
    o.lo = off(&c.s.lo);
    o.sa = off(&c.s.sa);
    o.pc = off(&c.s.pc);
    o.next_pc = off(&c.s.next_pc);
    o.delay_pc = off(&c.s.delay_pc);
    o.branch_pending = off(&c.s.branch_pending);
    o.in_delay_slot = off(&c.s.in_delay_slot);
    o.cycles = off(&c.s.cycles);
    o.instructions = off(&c.s.instructions);
    o.cause = off(&c.s.cop0.r[cop0::CAUSE]);
    o.compare = off(&c.s.cop0.r[cop0::COMPARE]);
    o.count_base = off(&c.s.cop0.count_base);
    o.irq_recheck = off(&c.s.irq_recheck);
    o.stop = off(&c.s.stop);
    o.ring = off(&c.s.pc_ring[0]);
    o.ring_pos = off(&c.s.pc_ring_pos);
    o.hook_pc = off(&c.s.hook_pc);
    o.fpr = off(&c.s.cop1.fpr[0]);
    o.vf = off(&c.s.vu0.vf[0]);
    o.vu0_acc = off(&c.s.vu0.acc);
    o.vu0_q = off(&c.s.vu0.q);
    o.vu0_i = off(&c.s.vu0.i);
    o.vu0_mac = off(&c.s.vu0.mac);
    o.vu0_status = off(&c.s.vu0.status);
    o.core = off(&c);
    return o;
}

/// The part of every block's entry before the chained entry point: saves,
/// frame, arguments, "not chained", page table. Fixed length.
void entry_prologue(X64& a, const PageEntry* pt) {
    for (Reg r : kSaved) a.push(r);
    a.alu_imm(SUB, RSP, kFrame, true);
    a.mov64(RBX, kArg0);
    a.mov64(RBP, kArg1);
    a.store64(mem(RSP, kTarget), kArg2);
    a.store32_imm(mem(RSP, kChained), 0);
    a.mov_imm64_fixed(R15, reinterpret_cast<u64>(pt));
}

void epilogue(X64& a) {
    a.alu_imm(ADD, RSP, kFrame, true);
    for (size_t i = sizeof kSaved / sizeof kSaved[0]; i-- > 0;) a.pop(kSaved[i]);
    a.ret();
}

/// Count == Compare after an instruction that left s.cycles in `cyc`
/// (clobbered): IP7 and an interrupt check, as end_step.
void count_compare_check(X64& a, const Offs& o, Reg cyc) {
    const X64::Label no = a.new_label();
    a.alu(SUB, cyc, mem(RBX, o.count_base), false);
    a.alu(CMP, cyc, mem(RBX, o.compare), false);
    a.jcc(CC_NE, no);
    a.alu_imm(OR, mem(RBX, o.cause), static_cast<s32>(cop0::cause::IP7), false);
    a.store8_imm(mem(RBX, o.irq_recheck), 1);
    a.bind(no);
}

struct Op {
    u32 w = 0;
    u16 flags = 0;
    OpFn fn = nullptr;
};

/// "Light" instructions: the handler only reads GPR/HI/LO/SA/FPU/VU state
/// and pc/next_pc/in_delay_slot/cycles, writes registers, and otherwise
/// can only raise (which sets irq_recheck) or ask for an interrupt check
/// (a VU sync). Never touches memory that could hold code.
bool light_op(u32 w, u16 flags) {
    if (flags & (kOpBranch | kOpEnd | kOpLoad | kOpStore)) return false;
    switch (mips::op(w)) {
        case opc::SPECIAL:
            switch (mips::funct(w)) {
                case opc::special::MULT:
                case opc::special::MULTU:
                case opc::special::DIV:
                case opc::special::DIVU:
                case opc::special::TGE:
                case opc::special::TGEU:
                case opc::special::TLT:
                case opc::special::TLTU:
                case opc::special::TEQ:
                case opc::special::TNE: return true;
                default: return false;
            }
        case opc::REGIMM: return (mips::rt(w) & 0x0Cu) != 0u;  // traps, MTSAB/MTSAH
        case opc::MMI:
        case opc::COP1: return true;  // BC1 carries kOpBranch
        case opc::COP2: {
            // Not the VU0 data memory transfers (bus accesses).
            if (mips::rs(w) < opc::cop2::SPECIAL_MIN) return true;  // BC2 carries kOpBranch
            if (mips::funct(w) < opc::cop2::s1::SPECIAL2_MIN) return true;
            const u32 idx = opc::special2_index(w);
            return idx != opc::cop2::s2::VLQI && idx != opc::cop2::s2::VSQI && idx != opc::cop2::s2::VLQD &&
                   idx != opc::cop2::s2::VSQD && idx != opc::cop2::s2::VILWR && idx != opc::cop2::s2::VISWR;
        }
        default: return false;
    }
}

class Compiler {
public:
    Compiler(const Offs& o, const Op* ops, u32 n, u32 pc0, const PageEntry* pt, const u8* stub, EeJit* stats)
        : o_(o), ops_(ops), n_(n), pc0_(pc0), pt_(pt), stub_(stub), stats_(stats) {}

    bool build(X64& out);

private:
    enum ColdKind : u8 { kFullHelper, kFinishLight, kExitAfter, kCop2Body };
    struct Cold {
        X64::Label entry;
        X64::Label resume;  // continue here after a full helper; kNoResume = leave
        u32 j;
        ColdKind kind;
        OpFn fn;
    };
    static constexpr X64::Label kNoResume = 0xFFFFFFFFu;

    Mem G(u32 r, s32 extra = 0) const { return mem(RBX, o_.gpr + static_cast<s32>(r) * 16 + extra); }
    Mem S(s32 off) const { return mem(RBX, off); }
    u32 pc_of(u32 j) const { return pc0_ + 4u * j; }
    bool is_slot(u32 j) const { return j > 0 && (ops_[j - 1].flags & kOpBranch) != 0; }

    void body_prologue();
    void ring_store(u32 j);
    void op(u32 j);
    bool inline_op(u32 j, X64::Label resume);
    void begin_step(u32 j);
    void full_helper(u32 j, OpFn fn);
    void light_helper(u32 j, OpFn fn);
    void finish_light(u32 j);
    void cop2_op(u32 j);
    bool inline_cop2(u32 j);
    void exit_after(u32 k, u32 cont, bool branch_end);
    void verify_rest(u32 from);
    X64::Label cold(u32 j, X64::Label resume, ColdKind kind, OpFn fn) {
        const X64::Label l = a_.new_label();
        colds_.push_back(Cold{l, resume, j, kind, fn});
        return l;
    }
    /// Where the slow path of an inline memory op goes: the full helper,
    /// then back - or out, when the code after relies on VU0 being known
    /// idle (a device access could start it).
    X64::Label slow_path(u32 j, X64::Label resume, OpFn fn) {
        return cold(j, vu0_idle_ ? kNoResume : resume, kFullHelper, fn);
    }
    /// Page-table lookup of the 32-bit guest address in eax: rcx = host
    /// pointer of the byte (rax, rdx clobbered), or a jump to `slow`.
    void host_addr(X64::Label slow, bool store);
    void store_overlap_exit(u32 j, u32 bytes);
    void inline_branch_tail(u32 j, bool likely, Cond not_taken_cc, u32 target);
    void zero_gpr0();
    void call(u32 w, u64 fn);
    /// Diagnostics (EeJit::helper_stats): one more call of `kind` for `w`.
    void count(u32 w, EeJit::HelperKind kind) {
        if (!stats_) return;
        a_.mov_imm64(RAX, reinterpret_cast<u64>(stats_->helper_counter(w, kind)));
        a_.alu_imm(ADD, mem(RAX), 1, true);
    }

    const Offs& o_;
    const Op* ops_;
    u32 n_;
    u32 pc0_;
    const PageEntry* pt_;
    const u8* stub_;
    EeJit* stats_;
    X64 a_;
    X64::Label stale_{}, exit_now_{};
    std::vector<Cold> colds_;
    /// VU0 is known idle at this point of the block (a COP2 sync returned 1
    /// and nothing since could have started it): COP2 bodies skip the sync.
    bool vu0_idle_ = false;
};

void Compiler::body_prologue() {
    // Chained entry point: rbp = host pointer, r15 = page table, frame set.
    for (u32 i = 0; i < n_; ++i) {
        a_.alu_imm(CMP, mem(RBP, static_cast<s32>(4 * i)), static_cast<s32>(ops_[i].w), false);
        a_.jcc(CC_NE, stale_);
    }
    a_.load64(R14, S(o_.cycles));
    a_.load64(RAX, S(o_.instructions));
    a_.store64(mem(RSP, kInstrBase), RAX);
    a_.load32(R12, S(o_.ring_pos));
    a_.alu(XOR, R13, R13, false);
}

void Compiler::ring_store(u32 j) {
    a_.lea(RAX, mem(R12, static_cast<s32>(j)), false);
    a_.alu_imm(AND, RAX, kPcRingSize - 1, false);
    a_.store32_imm(mem(RBX, RAX, 4, o_.ring), pc_of(j));
}

void Compiler::zero_gpr0() {
    a_.alu(XOR, RCX, RCX, false);
    a_.store64(G(0), RCX);
    a_.store64(G(0, 8), RCX);
}

void Compiler::call(u32 w, u64 fn) {
    a_.lea(kArg0, mem(RBX, o_.core));
    a_.mov_imm32(kArg1, w);
    a_.mov_imm64(RAX, fn);
    a_.call(RAX);
}

/// Leave after k instructions with pc = next_pc = cont (the counters are
/// still the bases), through the shared exit stub (Count == Compare, then
/// chaining). branch_end: the block's last instruction is a branch whose
/// slot is outside the block (branch_pending = r13).
void Compiler::exit_after(u32 k, u32 cont, bool branch_end) {
    a_.lea(RCX, mem(R12, static_cast<s32>(k)), false);
    a_.store32(S(o_.ring_pos), RCX);
    a_.load64(RCX, mem(RSP, kInstrBase));
    a_.lea(RCX, mem(RCX, static_cast<s32>(k)));
    a_.store64(S(o_.instructions), RCX);
    a_.store32_imm(S(o_.pc), cont);
    a_.store32_imm(S(o_.next_pc), cont);
    a_.store8_imm(S(o_.in_delay_slot), 0);
    if (branch_end) a_.store8(S(o_.branch_pending), R13);
    a_.lea(RAX, mem(R14, static_cast<s32>(k)));
    a_.store64(S(o_.cycles), RAX);
    a_.jmp_abs(stub_);
}

void Compiler::verify_rest(u32 from) {
    for (u32 i = from; i < n_; ++i) {
        a_.alu_imm(CMP, mem(RBP, static_cast<s32>(4 * i)), static_cast<s32>(ops_[i].w), false);
        a_.jcc(CC_NE, exit_now_);
    }
}

/// begin_step's pc / next_pc / in_delay_slot (branch_pending is already 0
/// in memory) and the cycle count op j runs at.
void Compiler::begin_step(u32 j) {
    const u32 pc = pc_of(j);
    a_.store32_imm(S(o_.pc), pc);
    if (is_slot(j)) {
        const X64::Label nt = a_.new_label();
        a_.mov_imm32(RAX, pc + 4u);
        a_.test(R13, R13, false);
        a_.jcc(CC_E, nt);
        a_.load32(RAX, S(o_.delay_pc));
        a_.bind(nt);
        a_.store32(S(o_.next_pc), RAX);
        a_.store8(S(o_.in_delay_slot), R13);
    } else {
        a_.store32_imm(S(o_.next_pc), pc + 4u);
        a_.store8_imm(S(o_.in_delay_slot), 0);
    }
    a_.lea(RAX, mem(R14, static_cast<s32>(j)));
    a_.store64(S(o_.cycles), RAX);
}

/// The interpreter handler for op j with step()'s exact surroundings, then
/// the block executor's checks. Continues after op j (counters rebased) or
/// leaves via exit_now.
void Compiler::full_helper(u32 j, OpFn fn) {
    const Op& op = ops_[j];
    const bool slot = is_slot(j);
    const u32 pc = pc_of(j);
    begin_step(j);
    a_.load64(RAX, mem(RSP, kInstrBase));
    a_.lea(RAX, mem(RAX, static_cast<s32>(j)));
    a_.store64(S(o_.instructions), RAX);
    a_.lea(RAX, mem(R12, static_cast<s32>(j + 1)), false);
    a_.store32(S(o_.ring_pos), RAX);
    call(op.w, reinterpret_cast<u64>(fn));
    // end_step: pc = next_pc, cycles/instructions + 1, gpr[0] = 0, IP7.
    a_.load32(RAX, S(o_.next_pc));
    a_.store32(S(o_.pc), RAX);
    a_.load64(RAX, S(o_.cycles));
    a_.lea(RAX, mem(RAX, 1));
    a_.store64(S(o_.cycles), RAX);
    a_.lea(R14, mem(RAX, -static_cast<s32>(j + 1)));
    a_.load64(RCX, S(o_.instructions));
    a_.lea(RCX, mem(RCX, 1));
    a_.store64(S(o_.instructions), RCX);
    a_.lea(RCX, mem(RCX, -static_cast<s32>(j + 1)));
    a_.store64(mem(RSP, kInstrBase), RCX);
    a_.load32(RCX, S(o_.ring_pos));
    a_.lea(R12, mem(RCX, -static_cast<s32>(j + 1)), false);
    zero_gpr0();
    a_.mov64(RDX, RAX);
    count_compare_check(a_, o_, RAX);
    // Block-executor checks (EeCore::run_to).
    a_.cmp8_imm(S(o_.stop), 0);
    a_.jcc(CC_NE, exit_now_);
    a_.cmp8_imm(S(o_.irq_recheck), 0);
    a_.jcc(CC_NE, exit_now_);
    if (slot || j + 1 == n_) {
        a_.jmp(exit_now_);
        return;
    }
    a_.alu_imm(CMP, S(o_.pc), static_cast<s32>(pc + 4u), false);
    a_.jcc(CC_NE, exit_now_);
    // Defensive: the rest of the block must still not reach Count ==
    // Compare before its last instruction (the dispatcher's entry
    // condition), in case the helper moved Count or Compare.
    {
        const u32 rest = n_ - (j + 1);
        a_.load32(RAX, S(o_.compare));
        a_.alu(SUB, RDX, S(o_.count_base), false);
        a_.alu(SUB, RAX, RDX, false);  // eax = Compare - Count
        const X64::Label ok = a_.new_label();
        a_.test(RAX, RAX, false);
        a_.jcc(CC_E, ok);
        a_.alu_imm(CMP, RAX, static_cast<s32>(rest), false);
        a_.jcc(CC_B, exit_now_);
        a_.bind(ok);
    }
    // A load/store helper may have run a device handler that rewrote the
    // rest of this block (DMA from a register access): re-verify.
    if (op.flags & (kOpLoad | kOpStore)) verify_rest(j + 1);
    if (op.flags & kOpBranch) {
        // A helper branch (BC1x/BC2x): its delay slot is next in the block.
        a_.movzx8(R13, S(o_.branch_pending));
        a_.store8_imm(S(o_.branch_pending), 0);
    }
}

/// A light helper raised or asked for an interrupt check: apply the rest
/// of step() (pc/next_pc/in_delay_slot/cycles are already in memory) and
/// leave.
void Compiler::finish_light(u32 j) {
    a_.load32(RAX, S(o_.next_pc));
    a_.store32(S(o_.pc), RAX);
    a_.lea(RCX, mem(R12, static_cast<s32>(j + 1)), false);
    a_.store32(S(o_.ring_pos), RCX);
    a_.load64(RCX, mem(RSP, kInstrBase));
    a_.lea(RCX, mem(RCX, static_cast<s32>(j + 1)));
    a_.store64(S(o_.instructions), RCX);
    zero_gpr0();
    a_.lea(RAX, mem(R14, static_cast<s32>(j + 1)));
    a_.store64(S(o_.cycles), RAX);
    count_compare_check(a_, o_, RAX);
    a_.jmp(exit_now_);
}

void Compiler::light_helper(u32 j, OpFn fn) {
    begin_step(j);
    call(ops_[j].w, reinterpret_cast<u64>(fn));
    const X64::Label fin = cold(j, kNoResume, kFinishLight, nullptr);
    a_.cmp8_imm(S(o_.irq_recheck), 0);
    a_.jcc(CC_NE, fin);
    a_.cmp8_imm(S(o_.stop), 0);
    a_.jcc(CC_NE, fin);
    zero_gpr0();  // the handler may have written r0 (rd/rt = 0)
}

void Compiler::host_addr(X64::Label slow, bool store) {
    a_.mov32(RDX, RAX);
    a_.shift_imm(SHR, RDX, 12, false);
    a_.shift_imm(SHL, RDX, 4, true);
    a_.load64(RCX, mem(R15, RDX, 1, 0));
    a_.test(RCX, RCX, true);
    a_.jcc(CC_E, slow);
    if (store) {
        a_.test8_imm(mem(R15, RDX, 1, 9), PF_WRITE);
        a_.jcc(CC_E, slow);
    }
    a_.alu_imm(AND, RAX, 0xFFF, false);
    a_.alu(ADD, RCX, RAX, true);
}

/// After an inline store of `bytes` at host rcx: if it may have rewritten
/// a later instruction of this block (host-pointer overlap, so any virtual
/// alias counts), leave after op j.
void Compiler::store_overlap_exit(u32 j, u32 bytes) {
    if (j + 1 >= n_ || is_slot(j)) return;
    const s32 lo = static_cast<s32>(4u * (j + 1));
    const s32 hi = static_cast<s32>(4u * n_);
    a_.lea(RAX, mem(RCX, static_cast<s32>(bytes) - 1 - lo));
    a_.alu(SUB, RAX, RBP, true);
    a_.alu_imm(CMP, RAX, hi - lo + static_cast<s32>(bytes) - 1, true);
    a_.jcc(CC_B, cold(j, kNoResume, kExitAfter, nullptr));
}

/// Conditional branch whose condition flags are set: not_taken_cc true =
/// fall through (likely: leave the block, the slot is skipped).
void Compiler::inline_branch_tail(u32 j, bool likely, Cond not_taken_cc, u32 target) {
    const X64::Label nt = a_.new_label(), done = a_.new_label();
    a_.jcc(not_taken_cc, nt);
    a_.store32_imm(S(o_.delay_pc), target);
    a_.mov_imm32(R13, 1);
    a_.jmp(done);
    a_.bind(nt);
    if (likely) {
        exit_after(j + 1, pc_of(j) + 8u, false);
    } else {
        a_.alu(XOR, R13, R13, false);
    }
    a_.bind(done);
}

bool Compiler::inline_op(u32 j, X64::Label resume) {
    const Op& op = ops_[j];
    const u32 w = op.w;
    const u32 rs = mips::rs(w), rt = mips::rt(w), rd = mips::rd(w), sa = mips::sa(w);
    const s32 simm = static_cast<s32>(mips::simm(w));
    const u32 pc = pc_of(j);
    // A branch in a delay slot goes to the interpreter (branch_allowed's
    // override semantics).
    if (is_slot(j) && (op.flags & kOpBranch)) return false;

    auto st64 = [&](u32 r, Reg v) {
        if (r != 0) a_.store64(G(r), v);
    };
    auto st32 = [&](u32 r, Reg v) {
        if (r == 0) return;
        a_.movsxd(v, v);
        a_.store64(G(r), v);
    };
    auto link = [&](u32 r) {
        if (r != 0) a_.store64_imm(G(r), static_cast<s32>(pc + 8u));
    };
    auto effective_address = [&](bool quad) {
        a_.load32(RAX, G(rs));
        if (simm != 0) a_.alu_imm(ADD, RAX, simm, false);
        if (quad) a_.alu_imm(AND, RAX, ~0xF, false);
    };
    auto align_check = [&](u32 mask, X64::Label slow) {
        if (mask == 0) return;
        a_.test_imm(RAX, mask);
        a_.jcc(CC_NE, slow);
    };

    switch (mips::op(w)) {
        case opc::SPECIAL: {
            namespace sp = opc::special;
            const u32 f = mips::funct(w);
            switch (f) {
                case sp::SLL:
                case sp::SRL:
                case sp::SRA:
                    if (rd == 0) return true;
                    a_.load32(RAX, G(rt));
                    if (sa != 0) a_.shift_imm(f == sp::SLL ? SHL : f == sp::SRL ? SHR : SAR, RAX, static_cast<u8>(sa), false);
                    st32(rd, RAX);
                    return true;
                case sp::SLLV:
                case sp::SRLV:
                case sp::SRAV:
                    if (rd == 0) return true;
                    a_.load32(RCX, G(rs));
                    a_.load32(RAX, G(rt));
                    a_.shift_cl(f == sp::SLLV ? SHL : f == sp::SRLV ? SHR : SAR, RAX, false);
                    st32(rd, RAX);
                    return true;
                case sp::DSLLV:
                case sp::DSRLV:
                case sp::DSRAV:
                    if (rd == 0) return true;
                    a_.load32(RCX, G(rs));
                    a_.load64(RAX, G(rt));
                    a_.shift_cl(f == sp::DSLLV ? SHL : f == sp::DSRLV ? SHR : SAR, RAX, true);
                    st64(rd, RAX);
                    return true;
                case sp::DSLL:
                case sp::DSRL:
                case sp::DSRA:
                case sp::DSLL32:
                case sp::DSRL32:
                case sp::DSRA32: {
                    if (rd == 0) return true;
                    const u32 n = sa + (f >= sp::DSLL32 ? 32u : 0u);
                    const Shift k = (f == sp::DSLL || f == sp::DSLL32) ? SHL : (f == sp::DSRL || f == sp::DSRL32) ? SHR : SAR;
                    a_.load64(RAX, G(rt));
                    if (n != 0) a_.shift_imm(k, RAX, static_cast<u8>(n), true);
                    st64(rd, RAX);
                    return true;
                }
                case sp::JR:
                case sp::JALR:
                    a_.load32(RAX, G(rs));  // before the link: rd may equal rs
                    if (f == sp::JALR) link(rd);
                    a_.store32(S(o_.delay_pc), RAX);
                    a_.mov_imm32(R13, 1);
                    return true;
                case sp::MOVZ:
                case sp::MOVN: {
                    if (rd == 0) return true;
                    const X64::Label skip = a_.new_label();
                    a_.alu_imm(CMP, G(rt), 0, true);
                    a_.jcc(f == sp::MOVZ ? CC_NE : CC_E, skip);
                    a_.load64(RAX, G(rs));
                    a_.store64(G(rd), RAX);
                    a_.bind(skip);
                    return true;
                }
                case sp::SYNC: return true;
                case sp::MFHI:
                case sp::MFLO:
                    if (rd == 0) return true;
                    a_.load64(RAX, S(f == sp::MFHI ? o_.hi : o_.lo));
                    st64(rd, RAX);
                    return true;
                case sp::MTHI:
                case sp::MTLO:
                    a_.load64(RAX, G(rs));
                    a_.store64(S(f == sp::MTHI ? o_.hi : o_.lo), RAX);
                    return true;
                case sp::MFSA:
                    if (rd == 0) return true;
                    a_.load32(RAX, S(o_.sa));
                    st64(rd, RAX);
                    return true;
                case sp::MTSA:
                    a_.load32(RAX, G(rs));
                    a_.alu_imm(AND, RAX, 0xF, false);
                    a_.store32(S(o_.sa), RAX);
                    return true;
                case sp::ADDU:
                case sp::SUBU:
                    if (rd == 0) return true;
                    a_.load32(RAX, G(rs));
                    a_.alu(f == sp::ADDU ? Alu::ADD : Alu::SUB, RAX, G(rt), false);
                    st32(rd, RAX);
                    return true;
                case sp::ADD:
                case sp::SUB:
                    a_.load32(RAX, G(rs));
                    a_.alu(f == sp::ADD ? Alu::ADD : Alu::SUB, RAX, G(rt), false);
                    a_.jcc(CC_O, cold(j, resume, kFullHelper, op.fn));
                    st32(rd, RAX);
                    return true;
                case sp::DADDU:
                case sp::DSUBU:
                    if (rd == 0) return true;
                    a_.load64(RAX, G(rs));
                    a_.alu(f == sp::DADDU ? Alu::ADD : Alu::SUB, RAX, G(rt), true);
                    st64(rd, RAX);
                    return true;
                case sp::DADD:
                case sp::DSUB:
                    a_.load64(RAX, G(rs));
                    a_.alu(f == sp::DADD ? Alu::ADD : Alu::SUB, RAX, G(rt), true);
                    a_.jcc(CC_O, cold(j, resume, kFullHelper, op.fn));
                    st64(rd, RAX);
                    return true;
                case sp::AND:
                case sp::OR:
                case sp::XOR:
                case sp::NOR:
                    if (rd == 0) return true;
                    a_.load64(RAX, G(rs));
                    a_.alu(f == sp::AND ? Alu::AND : f == sp::XOR ? Alu::XOR : Alu::OR, RAX, G(rt), true);
                    if (f == sp::NOR) a_.not_(RAX, true);
                    st64(rd, RAX);
                    return true;
                case sp::SLT:
                case sp::SLTU:
                    if (rd == 0) return true;
                    a_.load64(RCX, G(rs));
                    a_.alu(XOR, RAX, RAX, false);
                    a_.alu(CMP, RCX, G(rt), true);
                    a_.setcc(f == sp::SLT ? CC_L : CC_B, RAX);
                    st64(rd, RAX);
                    return true;
                default: return false;
            }
        }
        case opc::ADDIU:
            if (rt == 0) return true;
            a_.load32(RAX, G(rs));
            if (simm != 0) a_.alu_imm(ADD, RAX, simm, false);
            st32(rt, RAX);
            return true;
        case opc::ADDI:
            a_.load32(RAX, G(rs));
            a_.alu_imm(ADD, RAX, simm, false);
            a_.jcc(CC_O, cold(j, resume, kFullHelper, op.fn));
            st32(rt, RAX);
            return true;
        case opc::DADDIU:
            if (rt == 0) return true;
            a_.load64(RAX, G(rs));
            if (simm != 0) a_.alu_imm(ADD, RAX, simm, true);
            st64(rt, RAX);
            return true;
        case opc::DADDI:
            a_.load64(RAX, G(rs));
            a_.alu_imm(ADD, RAX, simm, true);
            a_.jcc(CC_O, cold(j, resume, kFullHelper, op.fn));
            st64(rt, RAX);
            return true;
        case opc::SLTI:
        case opc::SLTIU:
            if (rt == 0) return true;
            a_.load64(RCX, G(rs));
            a_.alu(XOR, RAX, RAX, false);
            a_.alu_imm(CMP, RCX, simm, true);
            a_.setcc(mips::op(w) == opc::SLTI ? CC_L : CC_B, RAX);
            st64(rt, RAX);
            return true;
        case opc::ANDI:
        case opc::ORI:
        case opc::XORI: {
            if (rt == 0) return true;
            const s32 zimm = static_cast<s32>(mips::imm(w));
            const u32 f = mips::op(w);
            a_.load64(RAX, G(rs));
            a_.alu_imm(f == opc::ANDI ? Alu::AND : f == opc::ORI ? Alu::OR : Alu::XOR, RAX, zimm, true);
            st64(rt, RAX);
            return true;
        }
        case opc::LUI:
            if (rt == 0) return true;
            a_.store64_imm(G(rt), static_cast<s32>(static_cast<u32>(mips::imm(w)) << 16));
            return true;
        case opc::J:
        case opc::JAL: {
            const u32 target = ((pc + 4u) & 0xF0000000u) | (mips::target(w) << 2);
            if (mips::op(w) == opc::JAL) link(mips::kRa);
            a_.store32_imm(S(o_.delay_pc), target);
            a_.mov_imm32(R13, 1);
            return true;
        }
        case opc::BEQ:
        case opc::BNE:
        case opc::BEQL:
        case opc::BNEL: {
            const u32 f = mips::op(w);
            const bool eq = f == opc::BEQ || f == opc::BEQL;
            a_.load64(RAX, G(rs));
            a_.alu(CMP, RAX, G(rt), true);
            inline_branch_tail(j, f == opc::BEQL || f == opc::BNEL, eq ? CC_NE : CC_E, pc + 4u + (static_cast<u32>(simm) << 2));
            return true;
        }
        case opc::BLEZ:
        case opc::BGTZ:
        case opc::BLEZL:
        case opc::BGTZL: {
            const u32 f = mips::op(w);
            const bool lez = f == opc::BLEZ || f == opc::BLEZL;
            a_.alu_imm(CMP, G(rs), 0, true);
            inline_branch_tail(j, f == opc::BLEZL || f == opc::BGTZL, lez ? CC_G : CC_LE, pc + 4u + (static_cast<u32>(simm) << 2));
            return true;
        }
        case opc::REGIMM: {
            const u32 sub = rt;
            if ((sub & 0x0Cu) != 0u) return false;  // traps, MTSAB/MTSAH
            const bool with_link = (sub & 0x10u) != 0u, likely = (sub & 0x02u) != 0u, ge = (sub & 0x01u) != 0u;
            a_.load64(RAX, G(rs));
            if (with_link) link(mips::kRa);  // always, after reading rs (rs may be ra)
            a_.alu_imm(CMP, RAX, 0, true);
            inline_branch_tail(j, likely, ge ? CC_L : CC_GE, pc + 4u + (static_cast<u32>(simm) << 2));
            return true;
        }
        case opc::CACHE:
        case opc::PREF: return true;

        // --- loads ---------------------------------------------------------------
        case opc::LB:
        case opc::LBU:
        case opc::LH:
        case opc::LHU:
        case opc::LW:
        case opc::LWU:
        case opc::LD:
        case opc::LQ:
        case opc::LWC1: {
            const u32 f = mips::op(w);
            u32 align = 0;
            if (f == opc::LH || f == opc::LHU) align = 1;
            if (f == opc::LW || f == opc::LWU || f == opc::LWC1) align = 3;
            if (f == opc::LD) align = 7;
            const X64::Label slow = slow_path(j, resume, op.fn);
            effective_address(f == opc::LQ);
            align_check(align, slow);
            host_addr(slow, false);
            if (f == opc::LWC1) {
                a_.load32(RAX, mem(RCX));
                a_.store32(S(o_.fpr + 4 * static_cast<s32>(rt)), RAX);
                return true;
            }
            if (rt == 0) return true;
            switch (f) {
                case opc::LB: a_.movsx8_64(RAX, mem(RCX)); break;
                case opc::LBU: a_.movzx8(RAX, mem(RCX)); break;
                case opc::LH: a_.movsx16_64(RAX, mem(RCX)); break;
                case opc::LHU: a_.movzx16(RAX, mem(RCX)); break;
                case opc::LW: a_.movsxd(RAX, mem(RCX)); break;
                case opc::LWU: a_.load32(RAX, mem(RCX)); break;
                case opc::LD: a_.load64(RAX, mem(RCX)); break;
                default:
                    a_.movdqu_load(0, mem(RCX));
                    a_.movdqu_store(G(rt), 0);
                    return true;
            }
            a_.store64(G(rt), RAX);
            return true;
        }

        // --- stores ----------------------------------------------------------------
        case opc::SB:
        case opc::SH:
        case opc::SW:
        case opc::SD:
        case opc::SQ:
        case opc::SWC1: {
            const u32 f = mips::op(w);
            u32 bytes = 16;
            if (f == opc::SB) bytes = 1;
            if (f == opc::SH) bytes = 2;
            if (f == opc::SW || f == opc::SWC1) bytes = 4;
            if (f == opc::SD) bytes = 8;
            const u32 align = (f == opc::SQ || f == opc::SB) ? 0u : bytes - 1u;
            const X64::Label slow = slow_path(j, resume, op.fn);
            effective_address(f == opc::SQ);
            align_check(align, slow);
            host_addr(slow, true);
            switch (f) {
                case opc::SB:
                    a_.load32(RDX, G(rt));
                    a_.store8(mem(RCX), RDX);
                    break;
                case opc::SH:
                    a_.load32(RDX, G(rt));
                    a_.store16(mem(RCX), RDX);
                    break;
                case opc::SW:
                    a_.load32(RDX, G(rt));
                    a_.store32(mem(RCX), RDX);
                    break;
                case opc::SWC1:
                    a_.load32(RDX, S(o_.fpr + 4 * static_cast<s32>(rt)));
                    a_.store32(mem(RCX), RDX);
                    break;
                case opc::SD:
                    a_.load64(RDX, G(rt));
                    a_.store64(mem(RCX), RDX);
                    break;
                default:
                    a_.movdqu_load(0, G(rt));
                    a_.movdqu_store(mem(RCX), 0);
                    break;
            }
            store_overlap_exit(j, bytes);
            return true;
        }
        case opc::COP1: {
            // M12 S6: the moves (every other COP1 op is a light helper).
            const s32 f = o_.fpr + 4 * static_cast<s32>(opc::fs(w));
            if (rs == opc::cop1::MFC1) {  // set_gpr32: the word sign-extended into d[0]
                if (rt != 0) {
                    a_.movsxd(RAX, S(f));
                    a_.store64(G(rt), RAX);
                }
                return true;
            }
            if (rs == opc::cop1::MTC1) {
                a_.load32(RAX, G(rt));
                a_.store32(S(f), RAX);
                return true;
            }
            return false;
        }
        default: return false;
    }
}

/// COP2 macro operation / move / LQC2 / SQC2 outside a delay slot, with a
/// no-sync body. The first one of a run does the interpreter's vu_sync
/// (cop2_sync) with step()'s surroundings; if that left VU0 busy or asked
/// for an interrupt check, the block ends right after this instruction.
void Compiler::cop2_op(u32 j) {
    const u32 w = ops_[j].w;
    const u32 f = mips::op(w);
    const bool synced = !vu0_idle_;
    if (synced) {
        count(w, EeJit::HelperCop2Sync);
        begin_step(j);
        call(w, reinterpret_cast<u64>(&interp::cop2_sync));
        a_.store32(mem(RSP, kSyncIdle), RAX);
    }
    if (f == opc::LQC2 || f == opc::SQC2) {
        // The slow path (device / unmapped / read-only page) must not sync
        // again: the no-sync handler with full surroundings, then out.
        const X64::Label slow = cold(j, kNoResume, kFullHelper, &interp::lqc2_sqc2_nosync);
        const u32 ft = mips::rt(w);
        const s32 simm = static_cast<s32>(mips::simm(w));
        a_.load32(RAX, G(mips::rs(w)));
        if (simm != 0) a_.alu_imm(ADD, RAX, simm, false);
        a_.alu_imm(AND, RAX, ~0xF, false);
        host_addr(slow, f == opc::SQC2);
        const Mem vf = S(o_.vf + 16 * static_cast<s32>(ft));
        if (f == opc::LQC2) {
            if (ft != 0) {
                a_.movdqu_load(0, mem(RCX));
                a_.movdqu_store(vf, 0);
            }
        } else {
            if (ft != 0) {
                a_.movdqu_load(0, vf);
                a_.movdqu_store(mem(RCX), 0);
            } else {
                // read_vf(0) = (0, 0, 0, 1.0)
                a_.alu(XOR, RAX, RAX, false);
                a_.store64(mem(RCX), RAX);
                a_.mov_imm64(RAX, u64{vu::kVf0W} << 32);
                a_.store64(mem(RCX, 8), RAX);
            }
            store_overlap_exit(j, 16);
        }
    } else if (!inline_cop2(j)) {
        count(w, EeJit::HelperCop2);
        call(w, reinterpret_cast<u64>(interp::cop2_nosync_fn(w)));
        const u32 rs = mips::rs(w);
        if ((rs == opc::cop2::QMFC2 || rs == opc::cop2::CFC2) && mips::rt(w) == 0) zero_gpr0();
    }
    if (synced) {
        const X64::Label out = cold(j, kNoResume, kExitAfter, nullptr);
        // The sync can end a VU program, whose DMA kick asks the EE to stop
        // here (Machine::ee_horizon); the interpreter returns at once.
        a_.cmp8_imm(S(o_.stop), 0);
        a_.jcc(CC_NE, out);
        a_.cmp8_imm(S(o_.irq_recheck), 0);
        a_.jcc(CC_NE, out);
        a_.alu_imm(CMP, mem(RSP, kSyncIdle), 0, false);
        a_.jcc(CC_E, out);
    }
    vu0_idle_ = true;
}

/// M12 S6: the COP2 ops whose no-sync body is cheap enough to emit in
/// place: QMFC2 / QMTC2 as 16-byte moves, VNOP / VWAITQ as nothing (macro
/// mode writes Q at once), and the FMAC families (ADD / SUB / MUL / MADD /
/// MSUB in the ft, bc, i and q forms, with or without ACC) through the VU1
/// JIT's emitters on VU0's registers - the macro word carries the VU
/// upper layout in its low 25 bits - with the body as the cold path for an
/// unsafe lane. True when emitted; false leaves the op to its body.
bool Compiler::inline_cop2(u32 j) {
    namespace k = opc::cop2;
    const u32 w = ops_[j].w;
    const u32 rs = mips::rs(w), rt = mips::rt(w), fs = opc::fs(w);
    auto V = [&](u32 n, u32 c = 0) {
        return S(o_.vf + 16 * static_cast<s32>(n & 31u) + 4 * static_cast<s32>(c));
    };
    if (rs == k::QMFC2) {
        if (rt == 0) return true;  // exec_move writes r0, which is cleared after: nothing
        if (fs == 0) {             // read_vf(0) = (0, 0, 0, 1.0)
            a_.alu(XOR, RAX, RAX, false);
            a_.store64(G(rt), RAX);
            a_.mov_imm64(RAX, u64{vu::kVf0W} << 32);
            a_.store64(G(rt, 8), RAX);
        } else {
            a_.movdqu_load(0, V(fs));
            a_.movdqu_store(G(rt), 0);
        }
        return true;
    }
    if (rs == k::QMTC2) {
        if (fs != 0) {  // gpr[0] reads as 0: it is kept 0 in memory between instructions
            a_.movdqu_load(0, G(rt));
            a_.movdqu_store(V(fs), 0);
        }
        return true;
    }
    if (rs < k::SPECIAL_MIN) return false;  // CFC2
    if (mips::funct(w) >= k::s1::SPECIAL2_MIN) {
        const u32 idx = opc::special2_index(w);
        if (idx == k::s2::VNOP || idx == k::s2::VWAITQ) return true;
    }
    const vu::FmacForm fm = vu::fmac_form(w & 0x01FFFFFFu);
    if (!fm.ok || !ps2f::avx512::enabled()) return false;
    count(w, EeJit::HelperCop2Inline);
    const X64::Label done = a_.new_label();
    const X64::Label unsafe = cold(j, done, kCop2Body, interp::cop2_nosync_fn(w));
    a_.mov_imm64(RSI, reinterpret_cast<u64>(vu::jit::fmac_table()));  // scratch here: pushed by the prologue
    a_.vmovdqu_load(0, V(fm.fs));
    switch (fm.b) {
        case vu::FmacForm::Ft: a_.vmovdqu_load(1, V(fm.ft)); break;
        case vu::FmacForm::Bc: a_.vpbroadcastd(1, V(fm.ft, fm.bc)); break;
        case vu::FmacForm::Q: a_.vpbroadcastd(1, S(o_.vu0_q)); break;
        default: a_.vpbroadcastd(1, S(o_.vu0_i)); break;
    }
    const Mem acc = S(o_.vu0_acc);
    vu::jit::emit_fmac_fast(a_, fm.op, acc, unsafe, RSI);
    const bool to_acc = fm.fd == vu::kAcc;
    vu::jit::emit_fmac_store(a_, fm.dest, to_acc || fm.fd != 0, to_acc ? acc : V(fm.fd), S(o_.vu0_mac),
                             S(o_.vu0_status), RSI);
    a_.bind(done);
    return true;
}

void Compiler::op(u32 j) {
    ring_store(j);
    const Op& op = ops_[j];
    const u32 f = mips::op(op.w);
    const bool slot = is_slot(j);
    // COP2 fast path (not in a delay slot, where the block ends anyway).
    if (!slot && ((f == opc::COP2 && interp::cop2_nosync_fn(op.w)) || f == opc::LQC2 || f == opc::SQC2)) {
        cop2_op(j);
        return;
    }
    const X64::Label resume = a_.new_label();
    if (inline_op(j, resume)) {
        a_.bind(resume);
        return;
    }
    if (!(slot && (op.flags & kOpBranch)) && light_op(op.w, op.flags)) {
        count(op.w, EeJit::HelperLight);
        light_helper(j, op.fn);
        // COP2 handlers here (CTC2, VCALLMS, CFC2 VPU_STAT, and any COP2
        // op in a slot) may start a VU; MMI/COP1/muldiv cannot.
        if (f == opc::COP2) vu0_idle_ = false;
    } else {
        count(op.w, EeJit::HelperFull);
        full_helper(j, op.fn);
        vu0_idle_ = false;
    }
    a_.bind(resume);
}

bool Compiler::build(X64& out) {
    stale_ = a_.new_label();
    exit_now_ = a_.new_label();
    entry_prologue(a_, pt_);
    body_prologue();
    for (u32 j = 0; j < n_; ++j) op(j);
    // Fell off the end of the block.
    const u32 last = n_ - 1;
    if (is_slot(last)) {
        // cont = taken ? delay_pc : slot + 4; in_delay_slot = taken.
        const X64::Label nt = a_.new_label();
        a_.lea(RCX, mem(R12, static_cast<s32>(n_)), false);
        a_.store32(S(o_.ring_pos), RCX);
        a_.load64(RCX, mem(RSP, kInstrBase));
        a_.lea(RCX, mem(RCX, static_cast<s32>(n_)));
        a_.store64(S(o_.instructions), RCX);
        a_.mov_imm32(RCX, pc_of(last) + 4u);
        a_.test(R13, R13, false);
        a_.jcc(CC_E, nt);
        a_.load32(RCX, S(o_.delay_pc));
        a_.bind(nt);
        a_.store32(S(o_.pc), RCX);
        a_.store32(S(o_.next_pc), RCX);
        a_.store8(S(o_.in_delay_slot), R13);
        a_.lea(RAX, mem(R14, static_cast<s32>(n_)));
        a_.store64(S(o_.cycles), RAX);
        a_.jmp_abs(stub_);
    } else {
        exit_after(n_, pc_of(last) + 4u, (ops_[last].flags & kOpBranch) != 0);
    }
    // Cold paths. (full_helper can add none; the loop sees every entry.)
    for (size_t i = 0; i < colds_.size(); ++i) {
        const Cold c = colds_[i];
        a_.bind(c.entry);
        switch (c.kind) {
            case kFullHelper:
                // The interpreter handler for an inline op whose fast path
                // does not apply (overflow, misaligned, non-host or
                // read-only page); every field is materialized afterwards.
                count(ops_[c.j].w, EeJit::HelperSlow);
                full_helper(c.j, c.fn);
                if (c.resume != kNoResume)
                    a_.jmp(c.resume);
                else
                    a_.jmp(exit_now_);
                break;
            case kFinishLight: finish_light(c.j); break;
            case kExitAfter: exit_after(c.j + 1, pc_of(c.j) + 4u, false); break;
            case kCop2Body:
                // M12 S6: an inline COP2 FMAC met an unsafe lane: its body
                // (nothing was written), then on. vzeroupper first: a product
                // may sit in a zmm.
                a_.vzeroupper();
                count(ops_[c.j].w, EeJit::HelperCop2);
                call(ops_[c.j].w, reinterpret_cast<u64>(c.fn));
                a_.jmp(c.resume);
                break;
        }
    }
    a_.bind(stale_);
    {
        // Stale words: nothing ran in this block. The first block of a
        // chain reports it (the dispatcher recompiles); a chained one
        // returns "ran": the previous block's exit state is intact.
        const X64::Label ran = a_.new_label();
        a_.alu_imm(CMP, mem(RSP, kChained), 0, false);
        a_.jcc(CC_NE, ran);
        a_.mov_imm32(RAX, EeJit::kStale);
        epilogue(a_);
        a_.bind(ran);
    }
    a_.bind(exit_now_);
    a_.alu(XOR, RAX, RAX, false);
    epilogue(a_);
    if (!a_.finish()) return false;
    out = std::move(a_);
    return true;
}

}  // namespace

EeJit::EeJit() = default;
EeJit::~EeJit() = default;

void EeJit::dump_hot(FILE* out, unsigned top) const {
    if (!table_) return;
    std::vector<const Entry*> v;
    for (u32 i = 0; i < kEntries; ++i)
        if (table_[i].hits) v.push_back(&table_[i]);
    std::sort(v.begin(), v.end(), [](const Entry* x, const Entry* y) { return x->hits * x->n > y->hits * y->n; });
    std::fprintf(out, "jit: %" PRIu64 " compiled, %" PRIu64 " dispatched, %" PRIu64 " fallbacks, %" PRIu64 " arena resets\n",
                 blocks_compiled, blocks_run, fallbacks, arena_resets);
    for (size_t i = 0; i < v.size() && i < top; ++i)
        std::fprintf(out, "jit hot %08x n %u hits %" PRIu64 " instr %" PRIu64 " code %p\n", v[i]->pc, v[i]->n,
                     v[i]->hits, v[i]->hits * v[i]->n, reinterpret_cast<const void*>(v[i]->fn));
}

namespace {
/// The instruction class of `w`: the opcode fields kept, registers cleared.
u32 helper_key(u32 w) {
    switch (mips::op(w)) {
        case opc::SPECIAL: return w & 0xFC00003Fu;  // funct
        case opc::REGIMM: return w & 0xFC1F0000u;   // rt
        case opc::MMI: return w & 0xFC0007FFu;      // funct + sub-op (sa)
        case opc::COP0:
        case opc::COP1:
        case opc::COP2: return w & 0xFFE007FFu;  // rs/fmt + funct (+ special2)
        default: return w & 0xFC000000u;
    }
}
}  // namespace

u64* EeJit::helper_counter(u32 w, HelperKind kind) {
    if (!helper_rows) helper_rows = std::make_unique<HelperRow[]>(kHelperRows);
    const u32 key = helper_key(w);
    for (u32 i = 0; i < helper_used; ++i)
        if (helper_rows[i].key == key && helper_rows[i].kind == kind) return &helper_rows[i].calls;
    if (helper_used + 1 >= kHelperRows) return &helper_rows[kHelperRows - 1].calls;
    HelperRow& r = helper_rows[helper_used++];
    r.key = key;
    r.kind = kind;
    return &r.calls;
}

void EeJit::dump_helpers(FILE* out, unsigned top) const {
    if (!helper_rows) return;
    static constexpr const char* kKind[HelperKinds] = {"light", "full", "slow", "cop2", "cop2_sync", "cop2_inline"};
    std::vector<const HelperRow*> v;
    u64 total[HelperKinds]{};
    for (u32 i = 0; i < helper_used; ++i) {
        v.push_back(&helper_rows[i]);
        total[helper_rows[i].kind] += helper_rows[i].calls;
    }
    std::sort(v.begin(), v.end(), [](const HelperRow* x, const HelperRow* y) { return x->calls > y->calls; });
    std::fprintf(out, "jit helpers:");
    for (unsigned k = 0; k < HelperKinds; ++k) std::fprintf(out, " %s %" PRIu64, kKind[k], total[k]);
    std::fprintf(out, "\n");
    for (size_t i = 0; i < v.size() && i < top && v[i]->calls; ++i)
        std::fprintf(out, "jit helper %-9s key %08x op %02x funct %02x rs %02x sa %02x calls %" PRIu64 "\n",
                     kKind[v[i]->kind], v[i]->key, v[i]->key >> 26, v[i]->key & 0x3Fu, (v[i]->key >> 21) & 0x1Fu,
                     (v[i]->key >> 6) & 0x1Fu, v[i]->calls);
}

void EeJit::clear() {
    if (table_)
        for (u32 i = 0; i < kEntries; ++i) table_[i] = Entry{};
    if (stub_) arena_.reset_to(static_cast<size_t>(stub_end_ - arena_.base()));
}

/// The shared exit tail every clean block exit jumps to with rax = s.cycles
/// and every field materialized: Count == Compare (end_step of the last
/// instruction), then the dispatcher's entry conditions for the block at
/// s.pc, and either a jump into that block's chained entry or a return.
bool EeJit::build_stub(EeCore& c) {
    const Offs o = offsets_of(c);
    X64 a;
    const X64::Label ret0 = a.new_label();
    a.mov64(RDX, RAX);
    count_compare_check(a, o, RAX);
    a.cmp8_imm(mem(RBX, o.irq_recheck), 0);
    a.jcc(CC_NE, ret0);
    a.cmp8_imm(mem(RBX, o.stop), 0);  // never chain past a stop (EeCore::run_to returns)
    a.jcc(CC_NE, ret0);
    if (chaining) {
        a.cmp8_imm(mem(RBX, o.branch_pending), 0);
        a.jcc(CC_NE, ret0);
        // A short backward loop edge: the dispatcher offers it to the
        // idle-loop fast-forward (EeCore::after_slot's condition).
        const X64::Label not_slot = a.new_label();
        a.cmp8_imm(mem(RBX, o.in_delay_slot), 0);
        a.jcc(CC_E, not_slot);
        a.load32(RCX, mem(RBX, o.ring_pos));
        a.alu_imm(SUB, RCX, 1, false);
        a.alu_imm(AND, RCX, kPcRingSize - 1, false);
        a.load32(RCX, mem(RBX, RCX, 4, o.ring));
        a.alu(SUB, RCX, mem(RBX, o.pc), false);
        a.alu_imm(CMP, RCX, static_cast<s32>(SpinSkip::kMaxLen * 4u), false);
        a.jcc(CC_B, ret0);
        a.bind(not_slot);
        // The table entry for pc.
        a.load32(RSI, mem(RBX, o.pc));
        a.test_imm(RSI, 3);
        a.jcc(CC_NE, ret0);
        a.mov32(RCX, RSI);
        a.shift_imm(SHR, RCX, 2, false);
        a.alu_imm(AND, RCX, static_cast<s32>(kEntries - 1), false);
        a.lea(RCX, mem(RCX, RCX, 2, 0));  // * 3
        a.mov_imm64_fixed(RDI, reinterpret_cast<u64>(table_.get()));
        a.lea(RDI, mem(RDI, RCX, 8, 0));  // + idx * 24
        a.alu(CMP, RSI, mem(RDI, 0), false);
        a.jcc(CC_NE, ret0);
        a.load32(R8, mem(RDI, 4));  // n
        // hook_pc inside the block?
        const X64::Label no_hook = a.new_label();
        a.load32(RCX, mem(RBX, o.hook_pc));
        a.test(RCX, RCX, false);
        a.jcc(CC_E, no_hook);
        a.alu(SUB, RCX, RSI, false);
        a.mov32(R9, R8);
        a.shift_imm(SHL, R9, 2, false);
        a.alu(CMP, RCX, R9, false);
        a.jcc(CC_B, ret0);
        a.bind(no_hook);
        // Room before the slice target: target - cycles >= n.
        a.load64(RCX, mem(RSP, kTarget));
        a.alu(SUB, RCX, RDX, true);
        a.alu(CMP, RCX, R8, true);
        a.jcc(CC_L, ret0);
        // Count == Compare not before the block's last instruction.
        const X64::Label cmp_ok = a.new_label();
        a.load32(RAX, mem(RBX, o.compare));
        a.mov32(RCX, RDX);
        a.alu(SUB, RCX, mem(RBX, o.count_base), false);
        a.alu(SUB, RAX, RCX, false);
        a.jcc(CC_E, cmp_ok);
        a.alu(CMP, RAX, R8, false);
        a.jcc(CC_B, ret0);
        a.bind(cmp_ok);
        // Its page: host-backed RAM or BIOS.
        a.mov32(RCX, RSI);
        a.shift_imm(SHR, RCX, 12, false);
        a.shift_imm(SHL, RCX, 4, true);
        a.load64(RBP, mem(R15, RCX, 1, 0));
        a.test(RBP, RBP, true);
        a.jcc(CC_E, ret0);
        a.movzx8(RAX, mem(R15, RCX, 1, 8));
        const X64::Label kind_ok = a.new_label();
        a.alu_imm(CMP, RAX, static_cast<s32>(PageKind::Ram), false);
        a.jcc(CC_E, kind_ok);
        a.alu_imm(CMP, RAX, static_cast<s32>(PageKind::Bios), false);
        a.jcc(CC_NE, ret0);
        a.bind(kind_ok);
        a.mov32(RAX, RSI);
        a.alu_imm(AND, RAX, 0xFFF, false);
        a.alu(ADD, RBP, RAX, true);
        a.alu_imm(ADD, mem(RDI, 16), 1, true);  // hits
        a.store32_imm(mem(RSP, kChained), 1);
        a.load64(RAX, mem(RDI, 8));
        a.alu_imm(ADD, RAX, static_cast<s32>(chain_off_), true);
        a.jmp(RAX);
    }
    a.bind(ret0);
    a.alu(XOR, RAX, RAX, false);
    epilogue(a);
    if (!a.finish() || !a.link(arena_.next())) return false;
    stub_ = arena_.put(a.code.data(), a.code.size());
    if (!stub_) return false;
    stub_end_ = stub_ + a.code.size();
    stub_chains_ = chaining;
    return true;
}

bool EeJit::ensure_init(EeCore& c) {
    if (init_failed_) return false;
    const PageEntry* pt = &c.bus->entry(0);
    if (stub_ && pt == page_table_ && stub_chains_ == chaining) return true;
    if (!arena_.ready()) {
        if (!arena_.init(kArenaBytes)) {
            init_failed_ = true;
            return false;
        }
        table_.reset(new Entry[kEntries]);
        X64 probe;
        entry_prologue(probe, pt);
        chain_off_ = static_cast<u32>(probe.size());
    }
    page_table_ = pt;
    for (u32 i = 0; i < kEntries; ++i) table_[i] = Entry{};
    // Nothing at the arena's first bytes (no code pointer is ever the
    // start of the mapping), then the shared stub, then the blocks.
    arena_.reset_to(64);
    stub_ = nullptr;
    if (!build_stub(c)) {
        init_failed_ = true;
        return false;
    }
    return true;
}

bool EeJit::compile(EeCore& c, Entry& e, u32 pc, const u8* host) {
    Op ops[kMaxOps];
    u32 n = 0;
    bool slot_next = false;
    for (u32 a = pc; n < kMaxOps; a += 4u) {
        Op& op = ops[n++];
        std::memcpy(&op.w, host + (a - pc), sizeof op.w);
        op.fn = decode_op(op.w, op.flags);
        if (slot_next || (op.flags & kOpEnd)) break;
        if (op.flags & kOpBranch) slot_next = true;
        if (((a + 4u) & 0xFFFu) == 0u) break;
    }
    const Offs o = offsets_of(c);
    X64 code;
    Compiler comp(o, ops, n, pc, page_table_, stub_, helper_stats ? this : nullptr);
    if (!comp.build(code)) return false;
    for (int attempt = 0; attempt < 2; ++attempt) {
        const u8* at = arena_.next();
        if (at && code.link(at)) {
            if (const u8* p = arena_.put(code.code.data(), code.code.size())) {
                e.pc = pc;
                e.n = n;
                e.fn = reinterpret_cast<BlockFn>(reinterpret_cast<uintptr_t>(p));
                e.hits = 0;
                ++blocks_compiled;
                return true;
            }
        }
        // Full: drop every block and start over (the stub stays).
        clear();
        ++arena_resets;
    }
    return false;
}

#if defined(__clang__)
__attribute__((no_sanitize("function")))
#endif
bool EeJit::run_block(EeCore& c, Cycles target) {
    EeState& s = c.s;
    const u32 pc = s.pc;
    if ((pc & 3u) != 0u || s.branch_pending || (s.gpr[0].d[0] | s.gpr[0].d[1]) != 0u) return false;
    if (!ensure_init(c)) return false;
    const PageEntry& pe = c.bus->entry(pc);
    if (!pe.host || (pe.kind != PageKind::Ram && pe.kind != PageKind::Bios)) return false;
    const u8* host = pe.host + (pc & 0xFFFu);
    Entry& e = table_[(pc >> 2) & (kEntries - 1)];
    for (int attempt = 0; attempt < 2; ++attempt) {
        if (e.pc != pc && e.pc != 0xFFFFFFFFu) ++evictions;
        if (e.pc != pc && !compile(c, e, pc, host)) {
            ++fallbacks;
            ++fallback_why[0];
            return false;
        }
        const u32 n = e.n;
        if ((s.hook_pc != 0u && s.hook_pc - pc < n * 4u) || static_cast<Cycles>(n) > target - s.cycles) {
            ++fallbacks;
            ++fallback_why[s.hook_pc != 0u && s.hook_pc - pc < n * 4u ? 1 : 2];
            return false;
        }
        const u32 to_compare = s.cop0.r[cop0::COMPARE] - c.cop0_count();
        if (to_compare != 0u && to_compare < n) {
            ++fallbacks;
            ++fallback_why[3];
            return false;
        }
        if (e.fn(&s, host, target) == kRan) {
            ++blocks_run;
            ++e.hits;
            return true;
        }
        e.pc = 0xFFFFFFFFu;  // stale: recompile from memory as it is now
        ++stale;
    }
    ++fallbacks;
    ++fallback_why[4];
    return false;
}

}  // namespace ps2::ee::jit
