// R3000A (IOP) interpreter core. Mirrors ee/ee_core.cpp's structure (fetch/
// step loop, exception entry, interrupt delivery, fatal diagnostics, save
// state); the differences are architectural, not stylistic:
//   - 32-bit GPRs only, no delay-slot-skipping (no branch-likely on MIPS I).
//   - A MIPS I load-delay slot instead of the R5900's load-delay-free model
//     (see iop_interp.h and step() below).
//   - No EXL/ERL: exception entry always pushes the SR mode stack (see
//     iop_cop0.cpp); RFE (not ERET) pops it.
//   - Only one external interrupt line (INTC -> Cause.IP2 / SR.IM2, bit 10);
//     IP0/IP1 are the two MIPS I software interrupts.
//   - Every exception except INTERRUPT is fatal here (DECISIONS/the original spec
//     M1 policy for the EE, mirrored for the IOP: SYSCALL and BREAK fatal on
//     a declined hook too, since there is no BIOS to vector into either way -
//     the task's routing rules for lane I say so explicitly).
#include "iop/iop_core.h"

#include <cinttypes>
#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "iop/iop_decode.h"
#include "iop/iop_interp.h"
#include "iop/iop_regs.h"

namespace ps2::iop {

namespace {

const char* exc_name(u32 code) {
    switch (code) {
        case cop0::exc::INTERRUPT: return "Interrupt";
        case cop0::exc::ADDRESS_ERROR_LOAD: return "Address error (load/fetch)";
        case cop0::exc::ADDRESS_ERROR_STORE: return "Address error (store)";
        case cop0::exc::BUS_ERROR_INSTRUCTION: return "Bus error (instruction)";
        case cop0::exc::BUS_ERROR_DATA: return "Bus error (data)";
        case cop0::exc::SYSCALL: return "Syscall";
        case cop0::exc::BREAKPOINT: return "Breakpoint";
        case cop0::exc::RESERVED_INSTRUCTION: return "Reserved instruction";
        case cop0::exc::COPROCESSOR_UNUSABLE: return "Coprocessor unusable";
        case cop0::exc::OVERFLOW: return "Integer overflow";
        default: return "?";
    }
}

}  // namespace

// --- IopCore -----------------------------------------------------------------

void IopCore::attach(IopBus& b, IopKernelHook& h) {
    bus = &b;
    hook = &h;
}

void IopCore::reset(u32 entry_pc) {
    s = IopState{};
    s.pc = entry_pc;
    s.next_pc = entry_pc + 4;
    s.cop0[cop0::PRID] = kPrId;
}

u32 IopCore::cop0_cause() const {
    u32 c = s.cop0[cop0::CAUSE] & ~cop0::cause::IP2;
    if (s.int_line) c |= cop0::cause::IP2;
    return c;
}

bool IopCore::interrupt_deliverable() const {
    if (!(s.cop0[cop0::STATUS] & cop0::status::IEC)) return false;
    const u32 im = (s.cop0[cop0::STATUS] & cop0::status::IM_MASK) >> cop0::status::IM_SHIFT;
    const u32 ip = (cop0_cause() & cop0::cause::IP_MASK) >> cop0::cause::IP_SHIFT;
    return (im & ip) != 0;
}

void IopCore::set_int_line(bool level) {
    s.int_line = level;
    s.irq_recheck = true;
}

void IopCore::request_stop(StopReason reason, u32 code) {
    s.stop = reason;
    s.stop_code = code;
    if (reason == StopReason::ExitPort || reason == StopReason::Fatal) s.halted = true;
}

void IopCore::commit_load() {
    // The load resolving across the current instruction first (a hook runs
    // inside step()), then any load the current instruction started.
    if (s.load_delay_watch != 0) s.gpr[s.load_delay_watch] = s.load_delay_val;
    s.load_delay_watch = 0;
    if (s.load_reg != 0) {
        s.gpr[s.load_reg] = s.load_val;
        s.load_reg = 0;
    }
    s.gpr[0] = 0;
}

void IopCore::raise(u32 exccode, u32 badvaddr) {
    u32* r = s.cop0;
    using namespace cop0;
    const bool bd = s.in_delay_slot;
    r[EPC] = bd ? (s.pc - 4u) : s.pc;
    r[CAUSE] = (r[CAUSE] & ~(cause::BD | cause::EXCCODE_MASK)) | (bd ? cause::BD : 0u) |
               ((exccode << cause::EXCCODE_SHIFT) & cause::EXCCODE_MASK);
    if (exccode == exc::ADDRESS_ERROR_LOAD || exccode == exc::ADDRESS_ERROR_STORE) r[BADVADDR] = badvaddr;
    // SR mode-stack push (no EXL on the R3000A: see iop_cop0.cpp).
    r[STATUS] = (r[STATUS] & ~0x3Fu) | ((r[STATUS] << 2) & 0x3Cu);
    s.next_pc = (r[STATUS] & status::BEV) ? vec::GENERAL_BEV : vec::GENERAL;
    s.branch_pending = false;
    s.irq_recheck = true;
    LOG(iop_cpu, "iop exception %s (code %u) at pc %08x epc %08x badvaddr %08x -> %08x", exc_name(exccode), exccode,
        s.pc, r[EPC], badvaddr, s.next_pc);
    // Only INTERRUPT vectors "for real" at this milestone (no BIOS/HLE
    // handler installed yet); everything else - SYSCALL and BREAKPOINT
    // included, per the task's routing rules - is fatal.
    if (exccode != exc::INTERRUPT) fatal(exc_name(exccode));
}

void IopCore::fatal(const char* why) {
    g_log.printf(LogCh::iop_cpu, "IOP FATAL: %s", why);
    dump(g_log.sink());
    g_counters.bump(Cat::progress, fnv1a32("iop fatal"), "IOP fatal exception");
    request_stop(StopReason::Fatal, s.cop0[cop0::CAUSE]);
}

void IopCore::dump(FILE* out) const {
    std::fprintf(out, "--- IOP state dump ---\n");
    std::fprintf(out, "pc %08x next_pc %08x delay_pc %08x bd %d pending %d cycles %" PRId64 " instr %" PRIu64 "\n",
                 s.pc, s.next_pc, s.delay_pc, s.in_delay_slot ? 1 : 0, s.branch_pending ? 1 : 0, s.cycles,
                 s.instructions);
    std::fprintf(out, "last PCs (oldest first):");
    for (unsigned i = 0; i < kPcRingSize; ++i) {
        if (i % 8 == 0) std::fprintf(out, "\n ");
        std::fprintf(out, " %08x", s.pc_ring[(s.pc_ring_pos + i) & (kPcRingSize - 1)]);
    }
    std::fprintf(out, "\n");
    for (unsigned i = 0; i < 32; ++i) std::fprintf(out, "r%-2u %08x%s", i, s.gpr[i], (i % 4 == 3) ? "\n" : "  ");
    std::fprintf(out, "hi %08x lo %08x  pending load: r%u = %08x\n", s.hi, s.lo, s.load_reg, s.load_val);
    std::fprintf(out, "Status %08x Cause %08x EPC %08x BadVAddr %08x int_line %d\n", s.cop0[cop0::STATUS],
                 cop0_cause(), s.cop0[cop0::EPC], s.cop0[cop0::BADVADDR], s.int_line ? 1 : 0);
    std::fflush(out);
}

void IopCore::check_interrupt() {
    if (!interrupt_deliverable()) return;
    if (hook->on_interrupt(*this)) return;
    // Between instructions: if the next instruction is a delay slot, the
    // exception is charged to the branch (EPC = branch, BD = 1) and the
    // branch re-executes after RFE (mirrors the EE's ERET rule).
    s.in_delay_slot = s.branch_pending;
    s.branch_pending = false;
    s.next_pc = s.pc;
    raise(cop0::exc::INTERRUPT);
    s.pc = s.next_pc;
    s.in_delay_slot = false;
}

void IopCore::step() {
    const u32 pc = s.pc;
    s.pc_ring[s.pc_ring_pos++ & (kPcRingSize - 1)] = pc;
    s.in_delay_slot = s.branch_pending;
    s.branch_pending = false;
    s.next_pc = s.in_delay_slot ? s.delay_pc : pc + 4u;

    // Load-delay bookkeeping (iop_interp.h): the PREVIOUS instruction's
    // pending load resolves only after THIS instruction has fully executed,
    // and only if this instruction did not itself write the same register
    // (interp::set_gpr clears load_delay_watch on a matching write).
    s.load_delay_watch = s.load_reg;
    s.load_delay_val = s.load_val;
    s.load_reg = 0;

    if (pc & 3u) {
        raise(cop0::exc::ADDRESS_ERROR_LOAD, pc);
    } else {
        const PageEntry& e = bus->entry(pc);
        if (!e.host) {
            LOG(iop_cpu, "fetch from non-host-backed address %08x", pc);
            fatal("PC left mapped memory");
        } else {
            u32 w;
            std::memcpy(&w, e.host + (pc & 0xFFFu), sizeof w);
            interp::exec_primary(*this, w);
        }
    }

    // Still watched = neither overwritten by this instruction nor committed
    // by a hook (commit_load clears the watch).
    if (s.load_delay_watch != 0) s.gpr[s.load_delay_watch] = s.load_delay_val;
    s.load_delay_watch = 0;

    s.pc = s.next_pc;
    s.cycles += kEeCyclesPerInstr;
    ++s.instructions;
    s.gpr[0] = 0;
}

StopReason IopCore::run_to(Cycles target) {
    if (s.halted) return StopReason::Halted;
    if (s.idle) return StopReason::Idle;
    s.stop = StopReason::None;
    s.irq_recheck = true;
    while (s.cycles < target) {
        if (s.irq_recheck) {
            s.irq_recheck = false;
            check_interrupt();
            if (s.stop != StopReason::None) return s.stop;
        }
        step();
        if (s.stop != StopReason::None) return s.stop;
    }
    return StopReason::SliceDone;
}

StopReason IopCore::run_steps(u64 n) {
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

void IopCore::serialize(Stream& st) {
    if (st.section_begin("IOPC", 1)) {
        st.array(s.gpr);
        st.value(s.hi);
        st.value(s.lo);
        st.value(s.pc);
        st.value(s.next_pc);
        st.value(s.delay_pc);
        u8 bp = s.branch_pending ? 1 : 0, ds = s.in_delay_slot ? 1 : 0;
        st.value(bp);
        st.value(ds);
        s.branch_pending = bp != 0;
        s.in_delay_slot = ds != 0;
        st.value(s.load_reg);
        if (st.loading() && s.load_reg >= 32) st.fail("IOPC: load-delay register out of range");
        st.value(s.load_val);
        // load_delay_watch is transient scratch (always 0 between
        // instructions, like EeState::irq_recheck) and not saved.
        st.value(s.cycles);
        st.value(s.instructions);
        st.array(s.cop0);
        u8 il = s.int_line ? 1 : 0;
        st.value(il);
        s.int_line = il != 0;
        u8 ha = s.halted ? 1 : 0, id = s.idle ? 1 : 0, stop = static_cast<u8>(s.stop);
        st.value(ha);
        st.value(id);
        st.value(stop);
        s.halted = ha != 0;
        s.idle = id != 0;
        s.stop = static_cast<StopReason>(stop);
        st.value(s.stop_code);
        st.array(s.pc_ring);
        st.value(s.pc_ring_pos);
        st.section_end();
    }
    if (st.loading()) s.irq_recheck = true;
}

// --- SYSCALL / BREAK -----------------------------------------------------------

namespace interp {
void exec_syscall_break(IopCore& c, u32 w) {
    if (mips::funct(w) == opc::special::SYSCALL) {
        LOG(iop_cpu, "iop syscall at %08x", c.s.pc);
        if (!c.hook->on_syscall(c)) c.raise(cop0::exc::SYSCALL);
        return;
    }
    const u32 code = mips::break_code(w);
    if (code >= 0x2000u && code < 0x2000u + IopBus::kTrampolineSlots &&
        (c.s.pc & 0x1FFFF000u) == IopBus::kTrampolineBase) {
        // A guest call the HLE kernel made has returned. The hook owns the
        // slot table; a hook that declines leaves the core stopped with the
        // slot for its caller.
        if (c.hook->on_trampoline(c, code - 0x2000u)) return;
        c.request_stop(StopReason::Trampoline, code - 0x2000u);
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
        case opc::COP0: sig |= w & 0x03E0003Fu; break;
        default: break;
    }
    return sig;
}

void reserved_instruction(IopCore& core, u32 instr) {
    LOG(iop_cpu, "reserved instruction %08x at %08x", instr, core.s.pc);
    g_counters.bump(Cat::iop_op, op_signature(instr), "iop reserved instruction");
    core.raise(cop0::exc::RESERVED_INSTRUCTION);
}

}  // namespace ps2::iop
