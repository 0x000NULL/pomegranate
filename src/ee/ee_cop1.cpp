// COP1: the EE FPU. Single precision only (fmt S plus CVT.S.W in fmt W);
// every arithmetic result goes through ps2float, the scalar hardware rules
// shared with the VU (MADD overflow dominance, MAX/MIN and compare
// orderings, SQRT/RSQRT on |x|) live in vu/vu_alu.h.
//
// FCR31 (hardware-recorded, ps2autotests cpu/ee_fpu/fcr.expected and
// transfer.expected):
//   bit 23      C     condition (C.cond writes it, BC1x reads it)
//   bits 17..14 I D O U  cause of the LAST arithmetic op (replaced per op)
//   bits 6..3   SI SD SO SU  sticky flags (OR'd; cleared only by CTC1)
//   bits 24, 0  read as 1
//   CTC1 keeps only C, the cause bits and the sticky bits:
//   fcr31 = (v & 0x0083C078) | 0x01000001. CFC1/CTC1 of fcr0..15 read
//   FCR0 = 0x00002E30 / are ignored; fcr16..30 alias fcr31.
//
// Which ops report which cause bits (fcr.expected / the plan): ADD SUB MUL
// ADDA SUBA MULA MADD MSUB MADDA MSUBA -> O and U; DIV -> D (x/0) and I
// (0/0); SQRT -> I (negative operand); RSQRT -> D (ft == 0) and I (ft < 0).
// ABS/NEG/MOV are bit operations (no sanitize, no flags); MAX/MIN and the
// compares set no cause bits; CVT.W.S saturates, CVT.S.W truncates.
#include "common/ps2float.h"
#include "ee/ee_interp.h"
#include "ee/ee_regs.h"
#include "vu/vu_alu.h"

namespace ps2::ee::interp {

namespace {

constexpr u32 kFcr0 = 0x00002E30u;
constexpr u32 kFcr31Fixed = 0x01000001u;
constexpr u32 kFcr31WriteMask = 0x0083C078u;
constexpr u32 kFcrC = 1u << 23;
constexpr u32 kFcrI = 1u << 17;
constexpr u32 kFcrD = 1u << 16;
constexpr u32 kFcrO = 1u << 15;
constexpr u32 kFcrU = 1u << 14;
constexpr u32 kFcrCauseMask = kFcrI | kFcrD | kFcrO | kFcrU;
/// Sticky bit = cause bit >> 11 (17 -> 6, 16 -> 5, 15 -> 4, 14 -> 3).
constexpr unsigned kStickyShift = 11;

/// Which ps2f flags an op family reports.
constexpr u8 kFlagsOU = static_cast<u8>(ps2f::O | ps2f::U);
constexpr u8 kFlagsDI = static_cast<u8>(ps2f::D | ps2f::I);
constexpr u8 kFlagsI = static_cast<u8>(ps2f::I);

/// Replaces the cause bits with `flags & mask` and ORs them into the
/// sticky bits.
void set_cause(EeCore& c, u8 flags, u8 mask) {
    const u8 f = static_cast<u8>(flags & mask);
    u32 cause = 0;
    if (f & ps2f::I) cause |= kFcrI;
    if (f & ps2f::D) cause |= kFcrD;
    if (f & ps2f::O) cause |= kFcrO;
    if (f & ps2f::U) cause |= kFcrU;
    u32& fcr = c.s.cop1.fcr31;
    fcr = (fcr & ~kFcrCauseMask) | cause | (cause >> kStickyShift);
}

inline ps2float fpr(const EeCore& c, u32 n) { return ps2float{c.s.cop1.fpr[n]}; }

void commit(EeCore& c, u32 fd, ps2f::Result r, u8 mask) {
    c.s.cop1.fpr[fd] = r.v.bits;
    set_cause(c, r.flags, mask);
}

void commit_acc(EeCore& c, ps2f::Result r, u8 mask) {
    c.s.cop1.acc = r.v.bits;
    set_cause(c, r.flags, mask);
}

void set_condition(EeCore& c, bool cond) {
    u32& fcr = c.s.cop1.fcr31;
    fcr = cond ? (fcr | kFcrC) : (fcr & ~kFcrC);
}

void exec_bc1(EeCore& c, u32 w) {
    if (!branch_allowed(c, w)) return;
    const u32 cond = mips::rt(w) & 3u;
    const bool want_true = (cond & 1u) != 0;
    const bool likely = (cond & 2u) != 0;
    const bool flag = (c.s.cop1.fcr31 & kFcrC) != 0;
    if (flag == want_true)
        take_branch(c, branch_target(c, w));
    else if (likely)
        skip_delay_slot(c);
}

void exec_fmt_s(EeCore& c, u32 w) {
    namespace f = opc::cop1::s;
    const u32 ft = opc::ft(w), fs = opc::fs(w), fd = opc::fd(w);
    const ps2float a = fpr(c, fs), b = fpr(c, ft);
    const ps2float acc{c.s.cop1.acc};
    switch (mips::funct(w)) {
        case f::ADD: commit(c, fd, ps2f::add(a, b), kFlagsOU); break;
        case f::SUB: commit(c, fd, ps2f::sub(a, b), kFlagsOU); break;
        case f::MUL: commit(c, fd, ps2f::mul(a, b), kFlagsOU); break;
        case f::DIV: commit(c, fd, ps2f::div(a, b), kFlagsDI); break;
        case f::SQRT: commit(c, fd, vu::fsqrt(b), kFlagsI); break;
        case f::ABS: c.s.cop1.fpr[fd] = a.bits & 0x7FFFFFFFu; break;
        case f::MOV: c.s.cop1.fpr[fd] = a.bits; break;
        case f::NEG: c.s.cop1.fpr[fd] = a.bits ^ ps2f::kSignBit; break;
        case f::RSQRT: commit(c, fd, vu::frsqrt(a, b), kFlagsDI); break;
        case f::ADDA: commit_acc(c, ps2f::add(a, b), kFlagsOU); break;
        case f::SUBA: commit_acc(c, ps2f::sub(a, b), kFlagsOU); break;
        case f::MULA: commit_acc(c, ps2f::mul(a, b), kFlagsOU); break;
        case f::MADD: commit(c, fd, vu::fmadd(acc, a, b), kFlagsOU); break;
        case f::MSUB: commit(c, fd, vu::fmsub(acc, a, b), kFlagsOU); break;
        case f::MADDA: commit_acc(c, vu::fmadd(acc, a, b), kFlagsOU); break;
        case f::MSUBA: commit_acc(c, vu::fmsub(acc, a, b), kFlagsOU); break;
        case f::CVT_W: c.s.cop1.fpr[fd] = static_cast<u32>(ps2f::ftoi(a, 0)); break;
        case f::MAX: c.s.cop1.fpr[fd] = vu::fmax_bits(a.bits, b.bits); break;
        case f::MIN: c.s.cop1.fpr[fd] = vu::fmin_bits(a.bits, b.bits); break;
        case f::C_F: set_condition(c, false); break;
        case f::C_EQ: set_condition(c, vu::feq_bits(a.bits, b.bits)); break;
        case f::C_LT: set_condition(c, vu::flt_bits(a.bits, b.bits)); break;
        case f::C_LE: set_condition(c, vu::fle_bits(a.bits, b.bits)); break;
        default: reserved_instruction(c, w); break;
    }
}

void exec_fmt_w(EeCore& c, u32 w) {
    switch (mips::funct(w)) {
        case opc::cop1::w::CVT_S: {
            const s32 i = static_cast<s32>(c.s.cop1.fpr[opc::fs(w)]);
            c.s.cop1.fpr[opc::fd(w)] = ps2f::itof(i, 0).bits;
            break;
        }
        default: reserved_instruction(c, w); break;
    }
}

}  // namespace

void exec_cop1(EeCore& c, u32 w) {
    namespace k = opc::cop1;
    const u32 rt = mips::rt(w), fs = opc::fs(w);
    switch (mips::rs(w)) {
        case k::MFC1: set_gpr32(c, rt, c.s.cop1.fpr[fs]); break;
        case k::CFC1: set_gpr32(c, rt, fs < 16 ? kFcr0 : c.s.cop1.fcr31); break;
        case k::MTC1: c.s.cop1.fpr[fs] = gpr32(c, rt); break;
        case k::CTC1:
            if (fs >= 16) c.s.cop1.fcr31 = (gpr32(c, rt) & kFcr31WriteMask) | kFcr31Fixed;
            break;
        case k::BC1: exec_bc1(c, w); break;
        case k::S: exec_fmt_s(c, w); break;
        case k::W: exec_fmt_w(c, w); break;
        default: reserved_instruction(c, w); break;
    }
}

void exec_lwc1_swc1(EeCore& c, u32 w, bool store) {
    const u32 addr = gpr32(c, mips::rs(w)) + static_cast<u32>(mips::simm(w));
    const u32 ft = mips::rt(w);
    if (addr & 3u) {
        c.raise(store ? cop0::exc::ADDRESS_ERROR_STORE : cop0::exc::ADDRESS_ERROR_LOAD, addr);
        return;
    }
    if (mem_fault(c, addr, store)) return;
    if (store)
        c.bus->write<u32>(addr, c.s.cop1.fpr[ft]);
    else
        c.s.cop1.fpr[ft] = c.bus->read<u32>(addr);
}

}  // namespace ps2::ee::interp
