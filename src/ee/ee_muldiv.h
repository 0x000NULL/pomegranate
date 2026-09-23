// R5900 integer divide rules shared by DIV/DIVU (pipes 0 and 1) and the MMI
// PDIVW/PDIVUW/PDIVBW lanes. Hardware-recorded (ps2autotests ee/muldiv,
// ee_simd/muldiv): the R5900 never traps on a divide; the results below
// are what the silicon produces and games rely on them.
//
//   DIV  rs, 0       -> q = rs >= 0 ? 0xFFFFFFFF : 1,  r = rs
//   DIV  INT_MIN, -1 -> q = 0x80000000,               r = 0
//   DIVU rs, 0       -> q = 0xFFFFFFFF,               r = rs
//   otherwise          truncating quotient / remainder with the sign of rs
//
// No host division by zero or INT_MIN/-1 ever happens (UBSan-clean).
#pragma once
#include "common/types.h"

namespace ps2::ee::interp {

struct DivResult {
    u32 q, r;
};

/// Signed 32-bit divide with the R5900 corner-case results.
constexpr DivResult div_s32(s32 a, s32 b) {
    if (b == 0) return {a >= 0 ? 0xFFFFFFFFu : 1u, static_cast<u32>(a)};
    if (a == static_cast<s32>(0x80000000u) && b == -1) return {0x80000000u, 0u};
    return {static_cast<u32>(a / b), static_cast<u32>(a % b)};
}

/// Unsigned 32-bit divide with the R5900 divide-by-zero result.
constexpr DivResult divu_u32(u32 a, u32 b) {
    if (b == 0) return {0xFFFFFFFFu, a};
    return {a / b, a % b};
}

}  // namespace ps2::ee::interp
