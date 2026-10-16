// VU micro-instruction semantics (M5, lane O): pure per-instruction
// functions the Vu core (vu.h, lane V) calls once per pair, and that unit
// tests call directly. Encodings: ps2tek "VU instruction set" and
// ps2autotests tests/vu/assemble/encoding.h (ISC, an allowed corpus).
//
// Contract with the core (see vu.h "Pair semantics" / "Pipeline"):
//   1. The core asks `upper_regs` / `lower_regs` which VF registers the
//      pair reads and stalls until they are ready.
//   2. `exec_lower(vu, op, out)` runs FIRST and must not modify the VF / VI
//      registers, ACC, Q, P, R, flags or the pc: it reads the register file
//      (as the pair sees it: vu.regs(), vu.flags_visible(), vu.q_visible(),
//      vu.p_visible()) and describes its effects in `out`. Memory stores
//      (SQ/SQI/SQD/ISW/ISWR) go straight to vu.store_q (the upper op never
//      touches memory).
//   3. `exec_upper(vu, op, uout)` runs SECOND and writes VuRegs directly
//      through vu_alu.h (the one FMAC implementation shared with COP1/COP2
//      macro mode). It reports which VF register it wrote and whether it
//      changed the MAC/status or clip flags.
//   4. The core commits `out` (lower wins on the same VF register), records
//      flag history, starts pending Q/P, handles branches/XGKICK/WAIT*.
// The I bit is handled by the core (the lower word is an immediate, no
// exec_lower call); so are the E/M/D/T bits.
//
// No host floats: everything goes through vu_alu.h / common/ps2float.h.
#pragma once
#include "common/types.h"
#include "vu/vu_regs.h"

namespace ps2::vu {

class Vu;

/// What a word reads, for the hazard stall.
struct OpRegs {
    u32 vf_read = 0;  ///< bit i = reads vf[i] (vf0 never stalls)
    bool reads_acc = false;
};

struct UpperOut {
    int vf_written = -1;     ///< 1..31 when a VF register was written (kAcc/0: -1)
    bool acc_written = false;
    bool flags_written = false;  ///< MAC/status updated (FMAC ops)
    bool clip_written = false;   ///< CLIP
};

struct LowerOut {
    // VF write (LQ/LQI/LQD, MOVE, MR32, MFIR, MFP, RGET): lanes by dest.
    bool vf_write = false;
    unsigned vf = 0;
    unsigned dest = 0;
    u128 vf_value{};
    // VI write (integer ops, ILW/ILWR, LQI/LQD/SQI/SQD increments, MTIR,
    // FS/FM/FC* results, BAL/JALR link, XTOP/XITOP).
    bool vi_write = false;
    unsigned vi = 0;
    u16 vi_value = 0;
    // The VI write comes from an integer calculation op (IADD, ISUB, IADDI,
    // IADDIU, ISUBIU, IAND, IOR) or MTIR: a conditional branch in the next
    // pair still reads the old value (Vu::branch_vi).
    bool int_alu = false;
    // Branch / jump taken: target pair index (masked by the core).
    bool branch = false;
    u32 target = 0;
    // FDIV: start a pending Q (value already computed via vu_alu on a
    // scratch VuRegs) with its status D/I bits and latency.
    bool q_start = false;
    u32 q_value = 0;
    u32 q_status = 0;
    unsigned q_latency = 0;
    // EFU: start a pending P.
    bool p_start = false;
    u32 p_value = 0;
    unsigned p_latency = 0;
    bool wait_q = false;
    bool wait_p = false;
    // R register write (RINIT/RXOR/RNEXT; RGET writes VF).
    bool r_write = false;
    u32 r_value = 0;
    // Status sticky write (FSSET) / clip write (FCSET).
    bool status_write = false;
    u32 status_value = 0;
    bool clip_write = false;
    u32 clip_value = 0;
    // XGKICK (VU1): packet start quadword address.
    bool xgkick = false;
    u32 xgkick_qaddr = 0;
    // Unknown / invalid encoding (counted by the core, executes as NOP).
    bool invalid = false;
};

OpRegs upper_regs(u32 op);
OpRegs lower_regs(u32 op);

/// M9: an upper word decoded once, for the Vu's pair cache (vu.h). Its
/// fields are the private decoder's; only exec_upper reads them.
struct UpperDecoded {
    u8 kind = 0, src = 0, shift = 0;
    bool acc = false;
    bool nop = true;  ///< NOP or an unknown encoding: exec_upper does nothing
    u32 vf_read = 0;  ///< upper_regs(op).vf_read
};
UpperDecoded decode_upper(u32 op);
/// M9: a specialized handler for the upper word (the FMAC ADD/SUB/MUL/MADD/
/// MSUB forms with ft, bc, I or Q), the same effect as exec_upper; null for
/// every other op. Picked once per decoded pair (AVX-512 when
/// ps2f::avx512::enabled() at that time, else SSE2).
using UpperFn = void (*)(Vu& vu, u32 op, UpperOut& out);
UpperFn upper_fast_fn(const UpperDecoded& d);
/// Speed III (DECISIONS #104): an upper word's FMAC shape, for the JITs that
/// emit ADD/SUB/MUL/MADD/MSUB inline. ok is false for every other op.
struct FmacForm {
    enum Op : u8 { Add, Sub, Mul, Madd, Msub };
    enum B : u8 { Ft, Bc, I, Q };  ///< the second operand
    bool ok = false;
    Op op = Add;
    B b = Ft;
    u8 bc = 0;    ///< the broadcast lane (b == Bc)
    u8 fs = 0, ft = 0;
    u8 fd = 0;    ///< kAcc for the A forms
    u8 dest = 0;  ///< x = bit 3
};
FmacForm fmac_form(u32 w);
/// True if the lower word `op` has no effect at all (MOVE / MR32 to vf0 or
/// with an empty dest, which is how assemblers encode the lower NOP): the
/// core may skip exec_lower and commit_lower for it.
bool lower_is_nop(u32 op);

/// Upper (FMAC) word. Writes VuRegs through vu_alu.
void exec_upper(Vu& vu, u32 op, UpperOut& out);
/// The same with `d` = decode_upper(op).
void exec_upper(Vu& vu, u32 op, const UpperDecoded& d, UpperOut& out);
/// Lower word (not called for I-bit pairs). Must not write registers.
void exec_lower(Vu& vu, u32 op, LowerOut& out);

/// Disassembly for traces and test failure messages ("add.xyz vf1, vf2, vf3").
/// Writes at most `n` chars including the terminator.
void disasm_upper(u32 op, char* buf, unsigned n);
void disasm_lower(u32 op, char* buf, unsigned n);

}  // namespace ps2::vu
