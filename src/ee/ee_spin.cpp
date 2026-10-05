#include "ee/ee_spin.h"

#include <algorithm>
#include <cstring>

#include "common/bus.h"
#include "ee/ee_core.h"
#include "ee/ee_decode.h"
#include "ee/ee_regs.h"

namespace ps2::ee {

namespace {

constexpr u32 bit(u32 r) { return 1u << r; }
/// ADDIU's 32-bit result, sign-extended into d[0] (ee_interp.h sx32).
constexpr u64 interp_sx32(u32 v) { return static_cast<u64>(static_cast<s64>(static_cast<s32>(v))); }

/// Instruction word at `pc`, or false if the page is not host-backed.
bool fetch_word(EeCore& c, u32 pc, u32& w) {
    const PageEntry& e = c.bus->entry(pc);
    if (!e.host) return false;
    std::memcpy(&w, e.host + (pc & 0xFFFu), sizeof w);
    return true;
}

/// The backward branch/jump closing the loop: true if `w` at `pc` is a
/// branch without side effects other than the jump itself (no link) whose
/// target is `head`.
bool closes_loop(u32 w, u32 pc, u32 head) {
    const u32 rel = pc + 4u + (static_cast<u32>(mips::simm(w)) << 2);
    switch (mips::op(w)) {
        case opc::BEQ:
        case opc::BNE:
        case opc::BLEZ:
        case opc::BGTZ:
        case opc::BEQL:
        case opc::BNEL:
        case opc::BLEZL:
        case opc::BGTZL: return rel == head;
        case opc::REGIMM:
            switch (mips::rt(w)) {
                case opc::regimm::BLTZ:
                case opc::regimm::BGEZ:
                case opc::regimm::BLTZL:
                case opc::regimm::BGEZL: return rel == head;
                default: return false;
            }
        case opc::J: return (((pc + 4u) & 0xF0000000u) | (mips::target(w) << 2)) == head;
        case opc::COP0:
            // BC0F/BC0T/BC0FL/BC0TL (M7, lane J): the condition is CPCOND0,
            // which only the DMAC changes - from scheduler events, never
            // inside an EE slice, and not from the loads a loop may contain
            // (plain memory or the pure INTC registers). A DMA-wait loop is
            // a pure poll like any other.
            return mips::rs(w) == opc::cop0::BC0 && mips::rt(w) <= opc::cop0::BC0TL && rel == head;
        default: return false;
    }
}

/// Classifies a loop-body instruction. Returns false unless it only writes
/// one GPR (reported in `dst`, 0 for none) from GPR/HI/LO inputs, with no
/// trap, exception or other effect; a plain load also reports its base,
/// offset and width.
bool body_op(u32 w, u32& dst, bool& is_load, u8& base, s32& imm, u8& bytes) {
    dst = 0;
    is_load = false;
    switch (mips::op(w)) {
        case opc::ADDIU:
        case opc::SLTI:
        case opc::SLTIU:
        case opc::ANDI:
        case opc::ORI:
        case opc::XORI:
        case opc::LUI:
        case opc::DADDIU: dst = mips::rt(w); return true;
        case opc::LB:
        case opc::LBU: bytes = 1; break;
        case opc::LH:
        case opc::LHU: bytes = 2; break;
        case opc::LW:
        case opc::LWU: bytes = 4; break;
        case opc::LD: bytes = 8; break;
        case opc::SPECIAL: {
            using namespace opc::special;
            switch (mips::funct(w)) {
                case SLL:
                case SRL:
                case SRA:
                case SLLV:
                case SRLV:
                case SRAV:
                case MOVZ:
                case MOVN:
                case MFHI:
                case MFLO:
                case DSLLV:
                case DSRLV:
                case DSRAV:
                case ADDU:
                case SUBU:
                case AND:
                case OR:
                case XOR:
                case NOR:
                case SLT:
                case SLTU:
                case DADDU:
                case DSUBU:
                case DSLL:
                case DSRL:
                case DSRA:
                case DSLL32:
                case DSRL32:
                case DSRA32: dst = mips::rd(w); return true;
                case SYNC: return true;
                default: return false;
            }
        }
        default: return false;
    }
    is_load = true;
    dst = mips::rt(w);
    base = static_cast<u8>(mips::rs(w));
    imm = mips::simm(w);
    return true;
}

/// EE registers whose reads have no side effect and whose value cannot
/// change during an EE slice unless the EE itself writes them (the loop
/// never stores). The Machine routes the whole 0x10000000 window through
/// EeIoHub ("ee.io"), block 0xF0 to the INTC: Intc::read32 returns
/// I_STAT / I_MASK (or 0 for the +4/+8/+C words) and changes only on a
/// device raise (scheduler events) or an EE write.
bool pure_mmio_read(EeCore& c, u32 addr, u32 bytes) {
    const u32 seg = addr >> 29;  // kuseg (0), kseg0 (4) and kseg1 (5) aliases only
    if (seg != 0u && seg != 4u && seg != 5u) return false;
    const u32 p = addr & 0x1FFFFFFFu;
    const MmioHandler* h = c.bus->mmio_handler(addr);
    if (!h || std::strcmp(h->name(), "ee.io") != 0) return false;
    return p >= intc::I_STAT && p + bytes <= intc::I_MASK + 0x10u;
}

}  // namespace

void SpinSkip::clear() {
    for (Verdict& v : cache_) v = Verdict{};
    cand_head_ = kNone;
}

void SpinSkip::analyze(EeCore& c, Verdict& v, u32 head, u32 len) {
    v = Verdict{};
    v.head = head;
    v.len = len;
    const u32 branch_index = len - 2u;
    u32 writers = 0;         // body instructions writing a GPR other than r0
    u32 decrement = kNone;  // index of the last `addiu r, r, -1`
    for (u32 i = 0; i < len; ++i) {
        const u32 pc = head + i * 4u;
        u32 w = 0;
        if (!fetch_word(c, pc, w)) return;
        v.words[i] = w;
        if (i == branch_index) {
            if (!closes_loop(w, pc, head)) return;
            continue;
        }
        u32 dst = 0;
        bool is_load = false;
        Load ld{};
        if (!body_op(w, dst, is_load, ld.base, ld.imm, ld.bytes)) return;
        if (dst != 0u) {
            v.written |= bit(dst);  // r0 stays zero
            ++writers;
        }
        if (is_load) v.loads[v.nloads++] = ld;
        if (mips::op(w) == opc::ADDIU && dst != 0u && mips::rs(w) == dst && mips::simm(w) == -1) decrement = i;
    }
    // A load address must be the same every iteration.
    for (u32 i = 0; i < v.nloads; ++i)
        if (v.written & bit(v.loads[i].base)) return;
    v.ok = true;
    // Countdown delay loop: the only register write is one `addiu r, r, -1`
    // before the closing `bne r, zero` (either operand order); everything
    // else writes r0 or nothing.
    const u32 bw = v.words[branch_index];
    const u32 r = decrement != kNone ? mips::rt(v.words[decrement]) : 0u;
    if (writers == 1u && v.nloads == 0u && decrement < branch_index && mips::op(bw) == opc::BNE &&
        ((mips::rs(bw) == r && mips::rt(bw) == 0u) || (mips::rs(bw) == 0u && mips::rt(bw) == r)))
        v.counter = static_cast<u8>(r);
}

bool SpinSkip::words_match(EeCore& c, const Verdict& v) {
    for (u32 i = 0; i < v.len; ++i) {
        u32 w = 0;
        if (!fetch_word(c, v.head + i * 4u, w) || w != v.words[i]) return false;
    }
    return true;
}

bool SpinSkip::loads_ok(EeCore& c, const Verdict& v) {
    for (u32 i = 0; i < v.nloads; ++i) {
        const Load& ld = v.loads[i];
        const u32 addr = c.s.gpr[ld.base].w[0] + static_cast<u32>(ld.imm);
        if (addr & (ld.bytes - 1u)) return false;  // would raise Address Error
        const PageEntry& e = c.bus->entry(addr);
        if (e.host) {
            switch (e.kind) {
                case PageKind::Ram:
                case PageKind::Spr:
                case PageKind::IopRam:
                case PageKind::Bios: continue;
                default: return false;
            }
        }
        if (e.kind != PageKind::Mmio || !pure_mmio_read(c, addr, ld.bytes)) return false;
    }
    return true;
}

void SpinSkip::snapshot(EeCore& c, const Verdict& v) {
    for (u32 r = 0; r < 32; ++r)
        if (v.written & bit(r)) cand_regs_[r] = c.s.gpr[r];
}

bool SpinSkip::regs_match(const EeCore& c, const Verdict& v) const {
    for (u32 r = 0; r < 32; ++r)
        if ((v.written & bit(r)) && std::memcmp(&cand_regs_[r], &c.s.gpr[r], sizeof(u128)) != 0) return false;
    return true;
}

u64 SpinSkip::fast_forward(EeCore& c, const Verdict& v, Cycles target, u64 max_k) {
    if (c.s.irq_recheck || c.s.stop != StopReason::None || c.s.idle || c.s.halted) return 0;
    if (!loads_ok(c, v)) return 0;
    const Cycles per = static_cast<Cycles>(v.len) * kCyclesPerInstr;
    const Cycles room = target - c.s.cycles;
    if (room < per) return 0;
    u64 k = static_cast<u64>(room / per);
    // EeCore::step raises IP7 after the instruction that makes Count equal
    // Compare; the skipped span must end strictly before that cycle
    // (d == 0: it just happened, the next match is 2^32 cycles away).
    const u32 d = c.s.cop0.r[cop0::COMPARE] - c.cop0_count();
    const u64 limit = d == 0u ? (u64{1} << 32) : static_cast<u64>(d);
    k = std::min({k, (limit - 1u) / static_cast<u64>(per), max_k});
    if (k == 0) return 0;

    // Iteration t of the skipped span (0-based, n = k * len steps in all)
    // executes pc head + 4 * (t mod len) and writes the ring at pos + t.
    const u64 n = k * v.len;
    const u32 pos = c.s.pc_ring_pos;
    const u64 fill = std::min<u64>(n, kPcRingSize);
    // One division for the first written iteration, then a wrapping step
    // (M12 S1: the per-iteration u64 modulo showed in the PC profile).
    u32 j = static_cast<u32>((n - fill) % v.len);
    for (u64 t = n - fill; t < n; ++t) {
        c.s.pc_ring[(pos + static_cast<u32>(t)) & (kPcRingSize - 1)] = v.head + 4u * j;
        if (++j == v.len) j = 0;
    }
    c.s.pc_ring_pos = pos + static_cast<u32>(n);
    c.s.cycles += static_cast<Cycles>(k) * per;
    c.s.instructions += n;
    skipped_iterations += k;
    return k;
}

void SpinSkip::on_backedge(EeCore& c, Cycles target) {
    const u32 head = c.s.pc;
    const u32 pos = c.s.pc_ring_pos;
    const u32 slot = c.s.pc_ring[(pos - 1u) & (kPcRingSize - 1)];
    const u32 len = (slot - head) / 4u + 1u;
    // The slot must follow the closing branch directly (not a jump into a
    // delay slot or a branch-in-slot chain), and hook_pc must stay out.
    if ((head & 3u) != 0u || len < 2u || len > kMaxLen || c.s.pc_ring[(pos - 2u) & (kPcRingSize - 1)] != slot - 4u ||
        (c.s.hook_pc != 0u && c.s.hook_pc - head < len * 4u)) {
        cand_head_ = kNone;
        return;
    }
    Verdict& v = cache_[(head >> 2) & (kCacheSize - 1)];
    if (v.head != head || v.len != len || (v.ok && !words_match(c, v))) analyze(c, v, head, len);
    if (!v.ok) {
        cand_head_ = kNone;
        return;
    }
    if (v.counter != 0u) {
        // Countdown: at head the counter holds x (low word); iteration j
        // leaves sx32(x - j) and branches back while that is non-zero, so
        // the first x - 1 iterations (2^32 - 1 for x == 0) all return here.
        // Skip whole ones, leave the last for plain stepping.
        const u32 x = c.s.gpr[v.counter].w[0];
        const u64 k = fast_forward(c, v, target, x == 0u ? 0xFFFFFFFFull : static_cast<u64>(x - 1u));
        if (k != 0) c.s.gpr[v.counter].d[0] = interp_sx32(x - static_cast<u32>(k));
        cand_head_ = kNone;
        return;
    }
    const bool one_iteration = cand_head_ == head && cand_len_ == len && c.s.instructions - cand_instructions_ == len &&
                               c.s.cycles - cand_cycles_ == static_cast<Cycles>(len) * kCyclesPerInstr;
    if (one_iteration && regs_match(c, v)) {
        v.misses = 0;
        fast_forward(c, v, target, ~u64{0});
    } else {
        if (one_iteration && ++v.misses >= kMaxMisses) {
            // The loop keeps changing its registers (a counter, not a
            // poll): stop snapshotting it every iteration. A stale "no"
            // only costs the optimisation.
            v.ok = false;
            cand_head_ = kNone;
            return;
        }
        snapshot(c, v);
        cand_head_ = head;
        cand_len_ = len;
    }
    cand_cycles_ = c.s.cycles;
    cand_instructions_ = c.s.instructions;
}

}  // namespace ps2::ee
