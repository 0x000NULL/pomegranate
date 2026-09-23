// R3000A COP0: MFC0/MTC0 and the CO-group RFE (Restore From Exception).
// The IOP has no ERET/EI/DI/TLB* (no on-chip MMU/TLB - iop_bus.h is a flat
// page table - and no separate "enable interrupts" instruction: Status.IEc
// is written directly through MTC0, unlike the EE's dedicated EI/DI/ERET).
//
// SR mode-stack push/pop (bits 0..5 = KUc/IEc/KUp/IEp/KUo/IEo, ps2tek and
// the classic MIPS I / IDT R30xx architecture manual - a public hardware
// spec, not any emulator's code):
//   exception entry (IopCore::raise): new[5:2] = old[3:0], new[1:0] = 0
//   RFE (pop):                        new[3:0] = old[5:2], new[5:4] unchanged
// i.e. `(sr & ~0x3F) | ((sr << 2) & 0x3C)` on entry and
// `(sr & ~0x0F) | ((sr >> 2) & 0x0F)` for RFE. There is no EXL bit on the
// R3000A (unlike the R5900): the push always happens, even for a nested
// exception - IopCore::raise() has no EXL guard.
#include "iop/iop_interp.h"
#include "iop/iop_regs.h"

namespace ps2::iop::interp {

namespace {

using namespace cop0;

/// Cause: only the software interrupt-pending bits IP0/IP1 are writable.
constexpr u32 kCauseWritable = cause::IP0 | cause::IP1;

void mfc0(IopCore& c, u32 w) {
    const u32 reg = mips::rd(w);
    u32 v;
    switch (reg) {
        case CAUSE: v = c.cop0_cause(); break;
        default: v = c.s.cop0[reg]; break;
    }
    set_gpr(c, mips::rt(w), v);
}

void mtc0(IopCore& c, u32 w) {
    const u32 reg = mips::rd(w);
    const u32 v = gpr(c, mips::rt(w));
    u32* r = c.s.cop0;
    switch (reg) {
        case STATUS:
            r[STATUS] = v;
            c.s.irq_recheck = true;
            break;
        case CAUSE:
            r[CAUSE] = (r[CAUSE] & ~kCauseWritable) | (v & kCauseWritable);
            c.s.irq_recheck = true;
            break;
        case PRID:
        case BADVADDR: break;  // read-only
        default: r[reg] = v; break;
    }
}

void rfe(IopCore& c) {
    u32& sr = c.s.cop0[STATUS];
    sr = (sr & ~0x0Fu) | ((sr >> 2) & 0x0Fu);
    c.s.irq_recheck = true;
}

}  // namespace

void exec_cop0(IopCore& c, u32 w) {
    switch (mips::rs(w)) {
        case opc::cop0::MF: mfc0(c, w); break;
        case opc::cop0::MT: mtc0(c, w); break;
        case opc::cop0::CO:
            if (mips::funct(w) == opc::cop0::co::RFE)
                rfe(c);
            else
                reserved_instruction(c, w);
            break;
        default: reserved_instruction(c, w); break;
    }
}

}  // namespace ps2::iop::interp
