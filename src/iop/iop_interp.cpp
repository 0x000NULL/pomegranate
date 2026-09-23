// Top-level R3000A opcode dispatch. Family implementations are in their own
// files (see iop_interp.h); this switch only routes. Anything not listed is
// Reserved Instruction (MIPS II+/R5900/FPU/VU extras the IOP does not have -
// see iop_decode.h's header comment).
#include "iop/iop_interp.h"

namespace ps2::iop::interp {

void exec_primary(IopCore& c, u32 w) {
    switch (mips::op(w)) {
        case opc::SPECIAL: exec_special(c, w); break;
        case opc::REGIMM: exec_regimm(c, w); break;
        case opc::J:
        case opc::JAL: exec_jump(c, w); break;
        case opc::BEQ:
        case opc::BNE:
        case opc::BLEZ:
        case opc::BGTZ: exec_branch(c, w); break;
        case opc::ADDI:
        case opc::ADDIU:
        case opc::SLTI:
        case opc::SLTIU:
        case opc::ANDI:
        case opc::ORI:
        case opc::XORI:
        case opc::LUI: exec_alu_imm(c, w); break;
        case opc::COP0: exec_cop0(c, w); break;
        case opc::LB:
        case opc::LH:
        case opc::LWL:
        case opc::LW:
        case opc::LBU:
        case opc::LHU:
        case opc::LWR:
        case opc::SB:
        case opc::SH:
        case opc::SWL:
        case opc::SW:
        case opc::SWR: exec_load_store(c, w); break;
        default: reserved_instruction(c, w); break;
    }
}

}  // namespace ps2::iop::interp
