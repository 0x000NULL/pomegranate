#include "ee/ee_core.h"

#include <cinttypes>
#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_cop0.h"
#include "ee/ee_decode.h"
#include "ee/ee_interp.h"
#include "ee/ee_regs.h"

namespace ps2::ee {

namespace {

const char* exc_name(u32 code) {
    switch (code) {
        case cop0::exc::INTERRUPT: return "Interrupt";
        case cop0::exc::TLB_MODIFIED: return "TLB modified";
        case cop0::exc::TLB_REFILL_LOAD: return "TLB refill (load/fetch)";
        case cop0::exc::TLB_REFILL_STORE: return "TLB refill (store)";
        case cop0::exc::ADDRESS_ERROR_LOAD: return "Address error (load/fetch)";
        case cop0::exc::ADDRESS_ERROR_STORE: return "Address error (store)";
        case cop0::exc::BUS_ERROR_INSTRUCTION: return "Bus error (instruction)";
        case cop0::exc::BUS_ERROR_DATA: return "Bus error (data)";
        case cop0::exc::SYSCALL: return "Syscall";
        case cop0::exc::BREAKPOINT: return "Breakpoint";
        case cop0::exc::RESERVED_INSTRUCTION: return "Reserved instruction";
        case cop0::exc::COPROCESSOR_UNUSABLE: return "Coprocessor unusable";
        case cop0::exc::OVERFLOW: return "Integer overflow";
        case cop0::exc::TRAP: return "Trap";
        default: return "?";
    }
}

}  // namespace

// --- NullKernelHook --------------------------------------------------------

bool NullKernelHook::on_syscall(EeCore& core) {
    const s32 n = static_cast<s32>(core.s.gpr[mips::kV1].w[0]);
    syscalls.push_back(n);
    core.s.gpr[mips::kV0].d[0] = 0;
    return true;
}
bool NullKernelHook::on_break(EeCore&, u32) { return false; }
bool NullKernelHook::on_interrupt(EeCore&) {
    ++interrupts_seen;
    return false;
}
bool NullKernelHook::on_trampoline(EeCore&, u32) { return false; }
void NullKernelHook::on_pc_hit(EeCore& core) {
    ++pc_hits;
    core.s.next_pc = core.s.gpr[mips::kRa].w[0];
}

// --- EeCore ------------------------------------------------------------------

void EeCore::attach(EeBus& b, KernelHook& h) {
    bus = &b;
    hook = &h;
}

void EeCore::reset(u32 entry_pc) {
    s = EeState{};
    s.pc = entry_pc;
    s.next_pc = entry_pc + 4;
    s.cop0.r[cop0::STATUS] = cop0::STATUS_BOOT;
    s.cop0.r[cop0::PRID] = cop0::PRID_R5900;
    s.cop0.r[cop0::CONFIG] = cop0::CONFIG_BOOT;
    s.vu0.reset();
    spin.clear();
    blocks.clear();
    jit.clear();
    // The TLB table is now all zero (every entry invalid): drop any overlay
    // a previous run installed. The HLE boot seeds the kernel layout.
    tlb_rebuild(*this);
}

u32 EeCore::cop0_cause() const {
    u32 c = s.cop0.r[cop0::CAUSE] & ~(cop0::cause::IP2 | cop0::cause::IP3);
    if (s.int_lines & 1u) c |= cop0::cause::IP2;
    if (s.int_lines & 2u) c |= cop0::cause::IP3;
    return c;
}

bool EeCore::interrupt_deliverable() const {
    const u32 st = s.cop0.r[cop0::STATUS];
    using namespace cop0::status;
    if ((st & (IE | EIE)) != (IE | EIE)) return false;
    if (st & (EXL | ERL)) return false;
    const u32 pending = cop0_cause() & (cop0::cause::IP2 | cop0::cause::IP3 | cop0::cause::IP7);
    const u32 enabled = st & (IM2 | IM3 | IM7);
    return (pending & enabled) != 0;
}

void EeCore::set_int_line(unsigned line, bool level) {
    const u8 bit = static_cast<u8>(1u << (line & 1u));
    if (level)
        s.int_lines |= bit;
    else
        s.int_lines &= static_cast<u8>(~bit);
    s.irq_recheck = true;
}

void EeCore::request_stop(StopReason reason, u32 code) {
    s.stop = reason;
    s.stop_code = code;
    if (reason == StopReason::ExitPort || reason == StopReason::Fatal) s.halted = true;
}

void EeCore::raise(u32 exccode, u32 badvaddr, u32 coproc, bool refill) {
    u32* r = s.cop0.r;
    using namespace cop0;
    const bool was_exl = (r[STATUS] & status::EXL) != 0;
    if (!was_exl) {
        r[EPC] = s.in_delay_slot ? s.pc - 4u : s.pc;
        r[CAUSE] = (r[CAUSE] & ~cause::BD) | (s.in_delay_slot ? cause::BD : 0u);
    }
    r[CAUSE] = (r[CAUSE] & ~(cause::EXCCODE_MASK | cause::CE_MASK)) | ((exccode << cause::EXCCODE_SHIFT) & cause::EXCCODE_MASK) |
               ((coproc << cause::CE_SHIFT) & cause::CE_MASK);
    switch (exccode) {
        case exc::TLB_MODIFIED:
        case exc::TLB_REFILL_LOAD:
        case exc::TLB_REFILL_STORE:
        case exc::ADDRESS_ERROR_LOAD:
        case exc::ADDRESS_ERROR_STORE:
            r[BADVADDR] = badvaddr;
            break;
        default:
            break;
    }
    r[STATUS] |= status::EXL;
    const u32 base = (r[STATUS] & status::BEV) ? VEC_BOOTSTRAP_BASE : VEC_TLB_REFILL;
    u32 offset = 0x180;
    if (exccode == exc::INTERRUPT)
        offset = 0x200;
    else if (refill && !was_exl)
        offset = 0x000;
    s.next_pc = base + offset;
    s.branch_pending = false;
    s.irq_recheck = true;
    LOG(ee_exc, "exception %s (code %u) at pc %08x epc %08x badvaddr %08x -> %08x", exc_name(exccode), exccode, s.pc,
        r[EPC], badvaddr, s.next_pc);
    if (exccode == exc::INTERRUPT || exccode == exc::SYSCALL) return;
    if (hook && hook->on_exception(*this, exccode)) return;
    fatal(exc_name(exccode));
}

bool EeCore::tlb_exception(u32 vaddr, bool store) {
    bool refill = false;
    const u32 code = tlb_fault(*this, vaddr, store, refill);
    if (code == 0u) return false;
    raise(code, vaddr, 0, refill);
    return true;
}

void EeCore::fatal(const char* why) {
    g_log.printf(LogCh::ee_exc, "EE FATAL: %s", why);
    dump(g_log.sink());
    g_counters.bump(Cat::progress, fnv1a32("ee fatal"), "EE fatal exception");
    request_stop(StopReason::Fatal, s.cop0.r[cop0::CAUSE]);
}

void EeCore::dump(FILE* out) const {
    std::fprintf(out, "--- EE state dump ---\n");
    std::fprintf(out, "pc %08x next_pc %08x delay_pc %08x bd %d pending %d cycles %" PRId64 " instr %" PRIu64 "\n", s.pc,
                 s.next_pc, s.delay_pc, s.in_delay_slot ? 1 : 0, s.branch_pending ? 1 : 0, s.cycles, s.instructions);
    std::fprintf(out, "last PCs (oldest first):");
    for (unsigned i = 0; i < kPcRingSize; ++i) {
        if (i % 8 == 0) std::fprintf(out, "\n ");
        std::fprintf(out, " %08x", s.pc_ring[(s.pc_ring_pos + i) & (kPcRingSize - 1)]);
    }
    std::fprintf(out, "\n");
    for (unsigned i = 0; i < 32; ++i)
        std::fprintf(out, "r%-2u %016" PRIx64 "%016" PRIx64 "%s", i, s.gpr[i].d[1], s.gpr[i].d[0], (i % 2) ? "\n" : "  ");
    std::fprintf(out, "hi  %016" PRIx64 "%016" PRIx64 "  lo  %016" PRIx64 "%016" PRIx64 "  sa %u\n", s.hi.d[1], s.hi.d[0],
                 s.lo.d[1], s.lo.d[0], s.sa);
    const u32* r = s.cop0.r;
    std::fprintf(out, "Status %08x Cause %08x EPC %08x ErrorEPC %08x BadVAddr %08x Count %08x Compare %08x int_lines %u\n",
                 r[cop0::STATUS], cop0_cause(), r[cop0::EPC], r[cop0::ERROREPC], r[cop0::BADVADDR], cop0_count(),
                 r[cop0::COMPARE], s.int_lines);
    std::fprintf(out, "FCR31 %08x ACC %08x  VU0 status %03x mac %04x clip %06x\n", s.cop1.fcr31, s.cop1.acc, s.vu0.status,
                 s.vu0.mac, s.vu0.clip);
    for (unsigned i = 0; i < 32; ++i)
        std::fprintf(out, "f%-2u %08x%s", i, s.cop1.fpr[i], (i % 4 == 3) ? "\n" : "  ");
    std::fflush(out);
}

void EeCore::check_interrupt() {
    if (!interrupt_deliverable()) return;
    if (hook->on_interrupt(*this)) return;
    // Between instructions: if the next instruction is a delay slot, the
    // exception is charged to the branch (EPC = branch, BD = 1) and the
    // branch re-executes after ERET.
    s.in_delay_slot = s.branch_pending;
    s.branch_pending = false;
    s.next_pc = s.pc;
    raise(cop0::exc::INTERRUPT);
    s.pc = s.next_pc;
    s.in_delay_slot = false;
}

// Per-instruction effects around the instruction itself, shared by step()
// and the block executor in run_to() so both are the same sequence.
inline void EeCore::begin_step(u32 pc) {
    s.pc_ring[s.pc_ring_pos++ & (kPcRingSize - 1)] = pc;
    s.in_delay_slot = s.branch_pending;
    s.branch_pending = false;
    s.next_pc = s.in_delay_slot ? s.delay_pc : pc + 4u;
}

inline void EeCore::end_step() {
    s.pc = s.next_pc;
    s.cycles += kCyclesPerInstr;
    ++s.instructions;
    s.gpr[0] = u128{};
    if (cop0_count() == s.cop0.r[cop0::COMPARE]) {
        s.cop0.r[cop0::CAUSE] |= cop0::cause::IP7;
        s.irq_recheck = true;
    }
}

void EeCore::step() {
    const u32 pc = s.pc;
    begin_step(pc);

    if (pc & 3u) {
        raise(cop0::exc::ADDRESS_ERROR_LOAD, pc);
    } else {
        const PageEntry& e = bus->entry(pc);
        if (!e.host) {
            if (!tlb_exception(pc, false)) {
                LOG(ee_exc, "fetch from non-host-backed address %08x", pc);
                fatal("PC left mapped memory");
            }
        } else {
            u32 w;
            std::memcpy(&w, e.host + (pc & 0xFFFu), sizeof w);
            if (pc == s.hook_pc && s.hook_pc != 0)
                hook->on_pc_hit(*this);
            else
                interp::exec_primary(*this, w);
        }
    }

    end_step();
}

void EeCore::after_slot(Cycles target) {
    // A delay slot just ran: a continuation at or shortly before it is the
    // back edge of a short loop (idle-loop fast-forward).
    const u32 slot = s.pc_ring[(s.pc_ring_pos - 1u) & (kPcRingSize - 1)];
    if (s.pc <= slot && slot - s.pc < SpinSkip::kMaxLen * 4u && spin.enabled) spin.on_backedge(*this, target);
}

StopReason EeCore::run_to(Cycles target) {
    if (s.halted) return StopReason::Halted;
    if (s.idle) return StopReason::Idle;
    s.stop = StopReason::None;
    s.irq_recheck = true;
    spin.reset_candidate();
    while (s.cycles < target) {
        if (s.irq_recheck) {
            s.irq_recheck = false;
            check_interrupt();
            if (s.stop != StopReason::None) return s.stop;
        }
        if (jit.enabled && jit.run_block(*this, target)) {
            // A compiled block ran with step()'s per-instruction effects
            // (ee/jit/ee_jit.h); same exits as the block executor below.
            if (s.stop != StopReason::None) return s.stop;
            if (s.in_delay_slot) after_slot(target);
            continue;
        }
        const BlockCache::Block* b = blocks.enabled ? blocks.get(*this, s.pc) : nullptr;
        if (!b) {
            step();
            if (s.stop != StopReason::None) return s.stop;
            if (s.in_delay_slot) after_slot(target);
            continue;
        }
        // The block's instructions with exactly step()'s per-instruction
        // effects; leave it when control does not fall through to the next
        // one, an interrupt check is due, the slice ends, or memory the
        // rest of the block was decoded from may have changed.
        for (u32 i = 0;;) {
            const DecodedOp& op = b->ops[i];
            if (op.run != 0 && !s.branch_pending && (s.gpr[0].d[0] | s.gpr[0].d[1]) == 0u) {
                // A stretch of simple instructions (ee_block.h): none of them
                // reads pc, cycles, the delay state or the ring, raises or
                // writes r0, so their handlers run back to back and the
                // per-step effects are applied once, to the same end state.
                // The stretch stops at the slice target and at the Count ==
                // Compare cycle, where step() would raise IP7 and the loop
                // would check interrupts before the next instruction.
                static_assert(kCyclesPerInstr == 1, "stretch length assumes one cycle per instruction");
                u32 n = op.run;
                const Cycles room = target - s.cycles;
                if (room < static_cast<Cycles>(n)) n = static_cast<u32>(room);
                const u32 to_compare = s.cop0.r[cop0::COMPARE] - cop0_count();
                if (to_compare != 0u && to_compare < n) n = to_compare;
                const u32 pc0 = s.pc;
                const u32 pos = s.pc_ring_pos;
                for (u32 j = 0; j < n; ++j) {
                    s.pc_ring[(pos + j) & (kPcRingSize - 1)] = pc0 + 4u * j;
                    const DecodedOp& o = b->ops[i + j];
                    o.fn(*this, o.w);
                }
                s.pc_ring_pos = pos + n;
                s.in_delay_slot = false;
                s.pc = s.next_pc = pc0 + 4u * n;
                s.cycles += static_cast<Cycles>(n);
                s.instructions += n;
                if (cop0_count() == s.cop0.r[cop0::COMPARE]) {
                    s.cop0.r[cop0::CAUSE] |= cop0::cause::IP7;
                    s.irq_recheck = true;
                }
                i += n;
                if (i == b->n || s.irq_recheck || s.cycles >= target) break;
                continue;
            }
            const u32 pc = s.pc;
            const u32 slow = bus->slow_accesses();
            begin_step(pc);
            op.fn(*this, op.w);
            end_step();
            if (s.stop != StopReason::None) return s.stop;
            if (++i == b->n || s.pc != pc + 4u || s.irq_recheck || s.cycles >= target) break;
            if (((op.flags & kOpStore) || ((op.flags & kOpLoad) && bus->slow_accesses() != slow)) &&
                !BlockCache::verify_from(*this, *b, i))
                break;
        }
        if (s.in_delay_slot) after_slot(target);
    }
    return StopReason::SliceDone;
}

StopReason EeCore::run_steps(u64 n) {
    if (s.halted) return StopReason::Halted;
    if (s.idle) return StopReason::Idle;
    s.stop = StopReason::None;
    s.irq_recheck = true;
    for (u64 i = 0; i < n; ++i) {
        if (s.irq_recheck) {
            s.irq_recheck = false;
            check_interrupt();
            if (s.stop != StopReason::None) return s.stop;
        }
        step();
        if (s.stop != StopReason::None) return s.stop;
    }
    return StopReason::StepLimit;
}

void EeCore::serialize(Stream& st) {
    if (st.section_begin("EECP", 2)) {
        for (auto& g : s.gpr) st.quad(g);
        st.quad(s.hi);
        st.quad(s.lo);
        st.value(s.sa);
        st.value(s.pc);
        st.value(s.next_pc);
        st.value(s.delay_pc);
        u8 bp = s.branch_pending ? 1 : 0, ds = s.in_delay_slot ? 1 : 0;
        st.value(bp);
        st.value(ds);
        s.branch_pending = bp != 0;
        s.in_delay_slot = ds != 0;
        st.value(s.cycles);
        st.value(s.instructions);
        st.array(s.cop0.r);
        st.value(s.cop0.count_base);
        st.value(s.cop0.pccr);
        st.array(s.cop0.pcr);
        st.array(s.cop0.pcr_base);
        for (auto& t : s.cop0.tlb) {
            st.value(t.entry_hi);
            st.value(t.entry_lo0);
            st.value(t.entry_lo1);
            st.value(t.page_mask);
        }
        st.array(s.cop1.fpr);
        st.value(s.cop1.acc);
        st.value(s.cop1.fcr31);
        st.value(s.int_lines);
        // irq_recheck is transient (forced true after a load) and not saved.
        u8 ha = s.halted ? 1 : 0, id = s.idle ? 1 : 0, cp = s.cpcond0 ? 1 : 0, stop = static_cast<u8>(s.stop);
        st.value(ha);
        st.value(id);
        st.value(cp);
        st.value(stop);
        s.halted = ha != 0;
        s.idle = id != 0;
        s.cpcond0 = cp != 0;
        s.stop = static_cast<StopReason>(stop);
        st.value(s.stop_code);
        st.value(s.hook_pc);
        st.array(s.pc_ring);
        st.value(s.pc_ring_pos);
        st.section_end();
    }
    s.vu0.serialize(st, "VU0R");
    if (st.loading()) {
        s.irq_recheck = true;
        spin.clear();
        blocks.clear();
        jit.clear();
        // The page-table overlay is derived state: rebuild it from the
        // loaded TLB table (M6).
        tlb_rebuild(*this);
    }
}

// --- SYSCALL / BREAK -----------------------------------------------------------

namespace interp {
void exec_syscall_break(EeCore& c, u32 w) {
    if (mips::funct(w) == opc::special::SYSCALL) {
        LOG(ee_syscall, "syscall $v1=%d at %08x", static_cast<s32>(c.s.gpr[mips::kV1].w[0]), c.s.pc);
        if (!c.hook->on_syscall(c)) c.raise(cop0::exc::SYSCALL);
        return;
    }
    const u32 code = mips::break_code(w);
    if (code >= 0x1000u && (c.s.pc & 0x1FFFF000u) == EeBus::kTrampolineBase) {
        // A guest call made by the HLE kernel returned (or a syscall entry
        // address was called). The hook owns the slot table; a hook that
        // declines leaves the core stopped with the slot for its caller.
        if (c.hook->on_trampoline(c, code - 0x1000u)) return;
        c.request_stop(StopReason::Trampoline, code - 0x1000u);
        return;
    }
    if (!c.hook->on_break(c, code)) c.raise(cop0::exc::BREAKPOINT);
}
}  // namespace interp

// --- reporting helpers -----------------------------------------------------

u32 op_signature(u32 w) {
    const u32 op = mips::op(w);
    u32 sig = w & 0xFC000000u;
    switch (op) {
        case opc::SPECIAL: sig |= w & 0x3Fu; break;
        case opc::REGIMM: sig |= w & 0x001F0000u; break;
        case opc::COP0:
        case opc::COP1:
        case opc::COP2: sig |= w & 0x03E0003Fu; break;
        case opc::MMI: sig |= w & 0x000007FFu; break;
        default: break;
    }
    return sig;
}

void unimplemented(EeCore& core, u32 instr, const char* name) {
    LOG_ONCE(ee_cpu, "unimplemented EE instruction (first: %08x %s at %08x; further hits only counted)", instr, name,
             core.s.pc);
    g_counters.bump(Cat::ee_op, op_signature(instr), name);
}

void reserved_instruction(EeCore& core, u32 instr) {
    LOG(ee_exc, "reserved instruction %08x at %08x", instr, core.s.pc);
    core.raise(cop0::exc::RESERVED_INSTRUCTION);
}

}  // namespace ps2::ee
