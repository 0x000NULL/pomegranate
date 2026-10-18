// SPU2 signal-processing primitives (pure, integer; unit-tested directly in
// tests/unit/spu2_dsp_test.cpp). Used by voice.cpp and reverb.cpp.
#pragma once
#include "common/types.h"

namespace ps2::iop::spu2dsp {

constexpr s32 sat16(s32 v) { return v > 32767 ? 32767 : v < -32768 ? -32768 : v; }
/// Q15 multiply (volume/coefficient): (a * b) >> 15, arithmetic shift.
constexpr s32 mul15(s32 a, s32 b) { return (a * b) >> 15; }

// --- ADPCM ---------------------------------------------------------------------
//
// A block is 16 bytes (ps2sdk tools/adpenc and tools/ps2adpcm): byte 0 =
// prediction filter << 4 | shift, byte 1 = loop flags (libsd-common.h
// ADPCM_LOOP_START 4, ADPCM_LOOP 2, ADPCM_LOOP_END 1), bytes 2..15 = 28
// 4-bit samples, low nibble first. The encoder's pack() defines the decoder
// it models: sample = (nibble << 12) >> shift, plus s[-1] * f0 + s[-2] * f1
// with the filter pairs (0, 0), (60, 0), (115, -52), (98, -55), (122, -60)
// / 64 (its table negated, since it subtracts the prediction).
inline constexpr unsigned kBlockBytes = 16;
inline constexpr unsigned kBlockHalfwords = 8;
inline constexpr unsigned kBlockSamples = 28;
inline constexpr u8 kFlagEnd = 1;
inline constexpr u8 kFlagRepeat = 2;
inline constexpr u8 kFlagStart = 4;
inline constexpr s32 kFilterPos[5] = {0, 60, 115, 98, 122};
inline constexpr s32 kFilterNeg[5] = {0, 0, -52, -55, -60};

/// Decode one block. `h1`/`h2` are the previous two output samples, updated.
/// PS1 lineage (the SPU-ADPCM block is the PS1's, decoded like XA-ADPCM):
/// psx-spx "CDROM XA Audio ADPCM Compression" gives the prediction
/// `(old*f0 + older*f1 + 32) / 64` and "reserved shift values 13..15 will
/// act same as shift=9". TODO(verify): filter 5..7 (treated as 4) and
/// whether the /64 floors (>> 6, used here) or truncates toward zero.
inline void decode_block(const u8* b, s32& h1, s32& h2, s16 out[kBlockSamples]) {
    u32 shift = b[0] & 0xFu;
    u32 filt = (b[0] >> 4) & 7u;
    if (shift > 12) shift = 9;
    if (filt > 4) filt = 4;
    for (unsigned i = 0; i < kBlockSamples; ++i) {
        const u8 byte = b[2 + i / 2];
        const u32 nib = (i & 1u) ? (byte >> 4) : (byte & 0xFu);
        s32 s = static_cast<s32>(static_cast<s16>(static_cast<u16>(nib << 12))) >> shift;
        s += (h1 * kFilterPos[filt] + h2 * kFilterNeg[filt] + 32) >> 6;
        s = sat16(s);
        h2 = h1;
        h1 = s;
        out[i] = static_cast<s16>(s);
    }
}

// --- envelope unit ---------------------------------------------------------------
//
// One unit drives ADSR phases and volume sweeps. Field layout is ps2sdk
// libsd-common.h (SD_SET_ADSR1/2); the rate law is the PS1's (psx-spx "SPU
// Volume and ADSR Generator", "Envelope Operation": AdsrCycles = 1 SHL
// Max(0, shift - 11), AdsrStep = step SHL Max(0, 11 - shift), x4 cycles for an
// exponential increase above 6000h, step * level / 8000h for an exponential
// decrease, level saturated to 0..7FFFh). TODO(verify): rate 0x7F never
// moving and the floor (>> 15) of the exponential decrease are not stated:
// rate r (7 bits) -> shift = r >> 2, step = 7 - (r & 3)
// increasing / -8 + (r & 3) decreasing; shift < 11: step << (11 - shift)
// every sample; shift >= 11: step every 1 << (shift - 11) samples;
// exponential increase is 4x slower above level 0x6000; exponential decrease
// scales the step by level / 0x8000; rate 0x7F never moves. Level 0..0x7FFF.
inline void env_step(u32 rate, bool exp, bool decrease, s32& level, u32& counter) {
    rate &= 0x7Fu;
    if (rate == 0x7F) return;
    const u32 shift = rate >> 2;
    s32 step = decrease ? -8 + static_cast<s32>(rate & 3u) : 7 - static_cast<s32>(rate & 3u);
    u32 cycles = 1;
    if (shift > 11)
        cycles = 1u << (shift - 11);
    else
        step *= 1 << (11 - shift);
    if (exp && !decrease && level > 0x6000) cycles *= 4;
    if (exp && decrease) step = (step * level) >> 15;
    if (++counter < cycles) return;
    counter = 0;
    level += step;
    if (level > 0x7FFF) level = 0x7FFF;
    if (level < 0) level = 0;
}

/// ADSR1/ADSR2 fields (libsd-common.h SD_SET_ADSR1/2).
struct Adsr {
    bool attack_exp;
    u32 attack_rate;   ///< 7 bits
    u32 decay_rate;    ///< 4 bits (used as rate << 2, exponential decrease)
    s32 sustain_level; ///< (SL + 1) * 0x800, capped at 0x7FFF
    bool sustain_exp;
    bool sustain_dec;
    u32 sustain_rate;  ///< 7 bits
    bool release_exp;
    u32 release_rate;  ///< 5 bits (used as rate << 2, decreasing)
};
constexpr Adsr unpack_adsr(u16 a1, u16 a2) {
    const s32 sl = ((a1 & 0xF) + 1) * 0x800;
    return Adsr{(a1 & 0x8000u) != 0,  (a1 >> 8) & 0x7Fu,    (a1 >> 4) & 0xFu,  sl > 0x7FFF ? 0x7FFF : sl,
                (a2 & 0x8000u) != 0,  (a2 & 0x4000u) != 0, (a2 >> 6) & 0x7Fu, (a2 & 0x20u) != 0,
                a2 & 0x1Fu};
}

}  // namespace ps2::iop::spu2dsp
