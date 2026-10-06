// The VU FMAC emitted inline (Speed III, DECISIONS #104), for the VU1 block
// JIT and the EE JIT's COP2 macro ops. The generated code is the AVX-512
// kernel of common/ps2float_avx512_inl.h instruction for instruction: the
// same exponent tests pick the lanes the host cannot take, the same
// sanitize, one {rz-sae} add or multiply, the same flag rules. When any
// lane is unsafe it jumps to `cold` without having written anything, and
// the caller runs its C++ handler there (the integer kernels of
// ps2float_simd.h), so every result is the one the handler gives.
//
// Emit only when ps2f::avx512::enabled(). Registers: xmm0-xmm5 (volatile
// on SysV and Win64), `t` (the constant table, fmac_table(): loaded into
// rax by the emitted code when t is RAX, else the caller keeps it in t),
// and in emit_fmac_store rcx, rdx, r8-r11.
#pragma once
#include "ee/jit/x64_emitter.h"
#include "vu/vu_ops.h"
#include "vu/vu_regs.h"

namespace ps2::vu::jit {

/// xmm0 = fs and xmm1 = the second operand (already broadcast) in; out
/// xmm0 = the value, xmm5 = per-lane ps2f flags (Z 1, S 2, U 4; O never on
/// this path). Madd / Msub read the accumulator from `acc`. Jumps to `cold`
/// on an unsafe lane; `cold` must begin with vzeroupper (a product may
/// already be in a zmm). Ends with vzeroupper on the fast path.
void emit_fmac_fast(ee::jit::X64& a, FmacForm::Op op, const ee::jit::Mem& acc, ee::jit::X64::Label cold,
                    ee::jit::Reg t = ee::jit::RAX);

/// fmac_store4: MAC and status from xmm5's dest lanes (`mac`, `status`
/// the VuRegs fields) and, when `dst_ok`, xmm0's dest lanes to `dst`.
void emit_fmac_store(ee::jit::X64& a, unsigned dest, bool dst_ok, const ee::jit::Mem& dst,
                     const ee::jit::Mem& mac, const ee::jit::Mem& status, ee::jit::Reg t = ee::jit::RAX);

/// The constant table the emitted code addresses through `t`.
const void* fmac_table();

}  // namespace ps2::vu::jit
