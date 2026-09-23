// Top-level R5900 opcode dispatch. Family implementations are in their own
// files (see ee_interp.h); this switch only routes.
#include "ee/ee_interp.h"

namespace ps2::ee::interp {

void exec_primary(EeCore& c, u32 w) {
    switch (mips::op(w)) {
        case opc::SPECIAL: exec_special(c, w); break;
        case opc::REGIMM: exec_regimm(c, w); break;
        case opc::J:
        case opc::JAL: exec_jump(c, w); break;
        case opc::BEQ:
        case opc::BNE:
        case opc::BLEZ:
        case opc::BGTZ:
        case opc::BEQL:
        case opc::BNEL:
        case opc::BLEZL:
        case opc::BGTZL: exec_branch(c, w); break;
        case opc::ADDI:
        case opc::ADDIU:
        case opc::SLTI:
        case opc::SLTIU:
        case opc::ANDI:
        case opc::ORI:
        case opc::XORI:
        case opc::LUI:
        case opc::DADDI:
        case opc::DADDIU: exec_alu_imm(c, w); break;
        case opc::COP0: exec_cop0(c, w); break;
        case opc::COP1: exec_cop1(c, w); break;
        case opc::COP2: exec_cop2(c, w); break;
        case opc::MMI: exec_mmi(c, w); break;
        case opc::LDL:
        case opc::LDR:
        case opc::LQ:
        case opc::SQ:
        case opc::LB:
        case opc::LH:
        case opc::LWL:
        case opc::LW:
        case opc::LBU:
        case opc::LHU:
        case opc::LWR:
        case opc::LWU:
        case opc::SB:
        case opc::SH:
        case opc::SWL:
        case opc::SW:
        case opc::SDL:
        case opc::SDR:
        case opc::SWR:
        case opc::LD:
        case opc::SD: exec_load_store(c, w); break;
        case opc::CACHE:
        case opc::PREF: break;  // no cache emulation on either CPU
        case opc::LWC1: exec_lwc1_swc1(c, w, false); break;
        case opc::SWC1: exec_lwc1_swc1(c, w, true); break;
        case opc::LQC2: exec_lqc2_sqc2(c, w, false); break;
        case opc::SQC2: exec_lqc2_sqc2(c, w, true); break;
        default: reserved_instruction(c, w); break;
    }
}

}  // namespace ps2::ee::interp
