#include "ee/ee_block.h"

#include <cstring>

#include "common/bus.h"
#include "ee/ee_core.h"
#include "ee/ee_decode.h"
#include "ee/ee_interp.h"

namespace ps2::ee {

namespace {

void op_nop(EeCore&, u32) {}  // CACHE / PREF: no cache emulation
void op_reserved(EeCore& c, u32 w) { reserved_instruction(c, w); }
void op_lwc1(EeCore& c, u32 w) { interp::exec_lwc1_swc1(c, w, false); }
void op_swc1(EeCore& c, u32 w) { interp::exec_lwc1_swc1(c, w, true); }
void op_lqc2(EeCore& c, u32 w) { interp::exec_lqc2_sqc2(c, w, false); }
void op_sqc2(EeCore& c, u32 w) { interp::exec_lqc2_sqc2(c, w, true); }

/// COP0/1/2 rs field BC0/BC1/BC2 = 0x08: a branch.
constexpr bool cop_branch(u32 w) { return mips::rs(w) == 0x08u; }

/// "Simple" instructions (DecodedOp::run): their only effect is on GPRs,
/// HI/LO or SA; they never raise, log, stop, request an interrupt check or
/// read pc, cycles or the delay-slot state. The executor may run several in
/// a row and do the per-step bookkeeping once. `dst` is the one GPR the
/// instruction writes and nothing else (then a write to r0 is a no-op:
/// gpr[0] is cleared after every step), or kOther.
constexpr u32 kOther = 32;
bool simple_op(u32 w, u32& dst) {
    dst = kOther;
    switch (mips::op(w)) {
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
                case MFSA:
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
                case SYNC: dst = 0; return true;
                case MTHI:
                case MTLO:
                case MTSA:
                case MULT:  // HI/LO (and rd only when rd != 0), ee_muldiv.cpp
                case MULTU:
                case DIV:
                case DIVU: return true;
                default: return false;
            }
        }
        case opc::ADDIU:
        case opc::SLTI:
        case opc::SLTIU:
        case opc::ANDI:
        case opc::ORI:
        case opc::XORI:
        case opc::LUI:
        case opc::DADDIU: dst = mips::rt(w); return true;
        case opc::CACHE:
        case opc::PREF: dst = 0; return true;
        default: return false;
    }
}

}  // namespace

OpFn decode_op(u32 w, u16& flags) {
    flags = 0;
    switch (mips::op(w)) {
        case opc::SPECIAL:
            switch (mips::funct(w)) {
                case opc::special::JR:
                case opc::special::JALR: flags = kOpBranch; break;
                case opc::special::SYSCALL:
                case opc::special::BREAK: flags = kOpEnd; break;
                default: break;
            }
            return interp::special_ops()[mips::funct(w)];
        case opc::REGIMM:
            if ((mips::rt(w) & 0x0Cu) == 0u) flags = kOpBranch;  // BLTZ..BGEZALL (0x00-0x03, 0x10-0x13)
            return interp::regimm_ops()[mips::rt(w)];
        case opc::J:
        case opc::JAL: flags = kOpBranch; return interp::exec_jump;
        case opc::BEQ:
        case opc::BNE:
        case opc::BLEZ:
        case opc::BGTZ:
        case opc::BEQL:
        case opc::BNEL:
        case opc::BLEZL:
        case opc::BGTZL: flags = kOpBranch; return interp::branch_ops()[mips::op(w)];
        case opc::ADDI:
        case opc::ADDIU:
        case opc::SLTI:
        case opc::SLTIU:
        case opc::ANDI:
        case opc::ORI:
        case opc::XORI:
        case opc::LUI:
        case opc::DADDI:
        case opc::DADDIU: return interp::alu_imm_ops()[mips::op(w)];
        case opc::COP0: flags = kOpEnd; return interp::exec_cop0;
        case opc::COP1:
            if (cop_branch(w)) flags = kOpBranch;
            return interp::exec_cop1;
        case opc::COP2:
            if (cop_branch(w)) flags = kOpBranch;
            return interp::exec_cop2;
        case opc::MMI: return interp::exec_mmi;
        case opc::LDL:
        case opc::LDR:
        case opc::LQ:
        case opc::LB:
        case opc::LH:
        case opc::LWL:
        case opc::LW:
        case opc::LBU:
        case opc::LHU:
        case opc::LWR:
        case opc::LWU:
        case opc::LD: flags = kOpLoad; return interp::load_store_ops()[mips::op(w)];
        case opc::SQ:
        case opc::SB:
        case opc::SH:
        case opc::SWL:
        case opc::SW:
        case opc::SDL:
        case opc::SDR:
        case opc::SWR:
        case opc::SD: flags = kOpStore; return interp::load_store_ops()[mips::op(w)];
        case opc::CACHE:
        case opc::PREF: return op_nop;
        case opc::LWC1: flags = kOpLoad; return op_lwc1;
        case opc::SWC1: flags = kOpStore; return op_swc1;
        case opc::LQC2: flags = kOpLoad; return op_lqc2;
        case opc::SQC2: flags = kOpStore; return op_sqc2;
        default: flags = kOpEnd; return op_reserved;
    }
}

BlockCache::BlockCache() : table_(new Block[kEntries]) {}

void BlockCache::clear() {
    for (u32 i = 0; i < kEntries; ++i) {
        table_[i].pc = 0xFFFFFFFFu;
        table_[i].n = 0;
    }
}

void BlockCache::compile(Block& b, u32 pc, const u8* page) {
    b.pc = pc;
    b.n = 0;
    bool slot_next = false;
    for (u32 a = pc; b.n < kMaxOps; a += 4u) {
        u32 w;
        std::memcpy(&w, page + (a & 0xFFFu), sizeof w);
        DecodedOp& op = b.ops[b.n++];
        op.w = w;
        op.fn = decode_op(w, op.flags);
        op.run = 0;
        u32 dst = kOther;
        if (simple_op(w, dst)) {
            op.flags |= kOpSimple;
            if (dst == 0u) op.fn = op_nop;  // result discarded: gpr[0] is cleared after the step
        }
        if (slot_next || (op.flags & kOpEnd)) break;  // the delay slot, or a terminator
        if (op.flags & kOpBranch) slot_next = true;
        if (((a + 4u) & 0xFFFu) == 0u) break;  // next instruction is on another page
    }
    // run = length of the stretch of simple instructions starting here.
    for (u32 i = b.n; i-- > 0;) {
        DecodedOp& op = b.ops[i];
        if (op.flags & kOpSimple) op.run = static_cast<u8>(1u + (i + 1u < b.n ? b.ops[i + 1u].run : 0u));
    }
}

bool BlockCache::verify_from(EeCore& c, const Block& b, u32 from) {
    const u32 pc = b.pc + from * 4u;
    const PageEntry& e = c.bus->entry(pc);
    if (!e.host) return false;
    const u8* p = e.host + (pc & 0xFFFu);
    for (u32 i = from; i < b.n; ++i, p += 4) {
        u32 w;
        std::memcpy(&w, p, sizeof w);
        if (w != b.ops[i].w) return false;
    }
    return true;
}

const BlockCache::Block* BlockCache::get(EeCore& c, u32 pc) {
    if (pc & 3u) return nullptr;
    const PageEntry& e = c.bus->entry(pc);
    if (!e.host || (e.kind != PageKind::Ram && e.kind != PageKind::Bios)) return nullptr;
    Block& b = table_[(pc >> 2) & (kEntries - 1)];
    if (b.pc != pc || !verify_from(c, b, 0)) compile(b, pc, e.host);
    if (c.s.hook_pc != 0u && c.s.hook_pc - pc < b.n * 4u) return nullptr;
    return &b;
}

}  // namespace ps2::ee
