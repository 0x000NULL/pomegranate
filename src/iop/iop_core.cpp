// STEP 0 STUB (M3): the interface compiles and parks idle; lane I replaces
// this file with the R3000A interpreter loop (iop_interp*.cpp, iop_cop0.cpp).
#include "iop/iop_core.h"

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"

namespace ps2::iop {

void IopCore::attach(IopBus& b, IopKernelHook& h) {
    bus = &b;
    hook = &h;
}

void IopCore::reset(u32 entry_pc) {
    s = IopState{};
    s.pc = entry_pc;
    s.next_pc = entry_pc + 4;
    s.cop0[cop0reg::PRID] = kPrId;
}

StopReason IopCore::run_to(Cycles target) {
    if (s.halted) return StopReason::Halted;
    if (s.idle) return StopReason::Idle;
    (void)target;
    fatal("IOP interpreter not implemented yet (M3 lane I)");
    return StopReason::Fatal;
}

StopReason IopCore::run_steps(u64 n) {
    (void)n;
    return run_to(s.cycles + 1);
}

void IopCore::step() { fatal("IOP interpreter not implemented yet (M3 lane I)"); }

void IopCore::raise(u32 exccode, u32 badvaddr) {
    (void)exccode;
    (void)badvaddr;
    fatal("IOP exception entry not implemented yet (M3 lane I)");
}

void IopCore::fatal(const char* why) {
    g_log.printf(LogCh::iop_cpu, "IOP FATAL: %s", why);
    g_counters.bump(Cat::progress, fnv1a32("iop fatal"), "IOP fatal exception");
    request_stop(StopReason::Fatal, 0);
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

bool IopCore::interrupt_deliverable() const { return false; }
u32 IopCore::cop0_cause() const { return s.cop0[cop0reg::CAUSE]; }
void IopCore::commit_load() {
    if (s.load_reg != 0) s.gpr[s.load_reg] = s.load_val;
    s.load_reg = 0;
}
void IopCore::check_interrupt() {}
void IopCore::dump(FILE* out) const { std::fprintf(out, "--- IOP state dump (stub) --- pc %08x\n", s.pc); }

void IopCore::serialize(Stream& st) {
    if (st.section_begin("IOPC", 1)) {
        st.array(s.gpr);
        st.value(s.pc);
        st.value(s.next_pc);
        st.value(s.cycles);
        u8 idle = s.idle ? 1 : 0, halted = s.halted ? 1 : 0;
        st.value(idle);
        st.value(halted);
        s.idle = idle != 0;
        s.halted = halted != 0;
        st.section_end();
    }
}

}  // namespace ps2::iop
