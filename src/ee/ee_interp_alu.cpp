// M1 lane stub: every entry point counts itself as unimplemented and
// continues. The owning lane replaces this file wholesale.
#include "ee/ee_interp.h"

namespace ps2::ee::interp {

void exec_special(EeCore& c, u32 w) {
    switch (mips::funct(w)) {
        case opc::special::MULT:
        case opc::special::MULTU:
        case opc::special::DIV:
        case opc::special::DIVU: exec_muldiv(c, w, 0); return;
        case opc::special::SYSCALL:
        case opc::special::BREAK: exec_syscall_break(c, w); return;
        default: break;
    }
    unimplemented(c, w, "SPECIAL");
}

void exec_alu_imm(EeCore& c, u32 w) {
    unimplemented(c, w, "ALU immediate");
}

}  // namespace ps2::ee::interp
