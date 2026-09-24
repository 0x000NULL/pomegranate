// SPU2 voices: KON/KOFF, ADPCM block fetch (with the IRQA check), loop
// flags and ENDX, pitch/PMON, interpolation, noise, ADSR and volume sweeps.
//
// Assumptions no allowed source states (TODO(verify) each):
//  - A voice fetches (and IRQ-checks) a block when it starts playing it; KON
//    fetches the SSA block at once (no KON latency is modelled).
//  - Interpolation is linear between the previous and the current decoded
//    sample on the 12-bit pitch fraction (ps2tek describes no filter; the
//    real unit is believed to use a 4-point table).
//  - Loop flags, handled when a block has been played out: END sets the
//    voice's ENDX bit; END+REPEAT jumps to LSA; END alone also jumps to LSA
//    but silences the voice (envelope 0, phase off) - it keeps fetching, so
//    IRQA still hits. A block with the START flag sets LSA to itself unless
//    software wrote LSAX since the last KON (libspu2's streaming rewrites
//    LSAX while voices run).
//  - NAX reads the address of the block being played.
//  - PMON: pitch * (0x8000 + previous voice's sample) >> 15, capped 0x3FFF.
//  - Noise: a 16-bit shift register with taps 15/12/11/10, clocked from
//    ATTR bits 13..8 (shift = clock >> 2, step = 4 + (clock & 3)).
//  - Volume registers: bit 15 clear = fixed volume (bits 14..0 << 1, signed);
//    bit 15 set = sweep (bit 14 exponential, bit 13 decrease, bit 12 negative
//    phase, bits 6..0 rate) on the envelope unit.
#include <cstring>

#include "common/log.h"
#include "iop/iop_regs.h"
#include "iop/spu2/spu2.h"
#include "iop/spu2/spu2_dsp.h"

namespace ps2::iop {

using namespace spu2dsp;

namespace {
constexpr u32 kAddrMask = Spu2::kRamHalfwords - 1u;
constexpr u32 kBlockSpan = kBlockSamples << 12;  ///< pitch counter per block
u32 voice_addr_off(unsigned v, u32 r) { return spu2::voice::ADDR_BLOCK_OFFSET + v * spu2::voice::ADDR_STRIDE + r; }
}  // namespace

void Spu2::key_on(unsigned c, u32 bits) {
    Core& k = core_[c];
    for (unsigned v = 0; v < kVoices; ++v) {
        if (!(bits & (1u << v))) continue;
        Voice& V = k.v[v];
        V.cur = addr_pair(c, voice_addr_off(v, spu2::voice::SSA_HI)) & kAddrMask;
        V.counter = 0;
        V.hist1 = V.hist2 = 0;
        V.tail = 0;
        V.phase = Phase::Attack;
        V.adsr = Env{};
        V.lsa_written = 0;
        V.running = 1;
        V.out = 0;
        k.endx &= ~(1u << v);
        load_block(c, v);
        ++keyons_;
    }
    LOG(spu2, "core %u KON %06x", c, bits);
}

void Spu2::key_off(unsigned c, u32 bits) {
    Core& k = core_[c];
    for (unsigned v = 0; v < kVoices; ++v) {
        if (!(bits & (1u << v))) continue;
        Voice& V = k.v[v];
        if (V.phase != Phase::Off) {
            V.phase = Phase::Release;
            V.adsr.counter = 0;
        }
    }
    LOG(spu2, "core %u KOFF %06x", c, bits);
}

void Spu2::load_block(unsigned c, unsigned v) {
    Voice& V = core_[c].v[v];
    u8 b[kBlockBytes];
    for (unsigned i = 0; i < kBlockHalfwords; ++i) {
        const u16 h = ram16(V.cur + i);
        b[2 * i] = static_cast<u8>(h);
        b[2 * i + 1] = static_cast<u8>(h >> 8);
    }
    check_irq(V.cur, kBlockHalfwords);
    V.flags = b[1];
    if ((V.flags & kFlagStart) && !V.lsa_written) V.lsa = V.cur;
    // A silent voice only walks its addresses (IRQ, flags); decoding restarts
    // cleanly at the next KON, which clears the history.
    if (V.phase != Phase::Off) decode_block(b, V.hist1, V.hist2, V.buf);
}

void Spu2::finish_block(unsigned c, unsigned v) {
    Core& k = core_[c];
    Voice& V = k.v[v];
    V.tail = V.buf[kBlockSamples - 1];
    if (V.flags & kFlagEnd) {
        k.endx |= 1u << v;
        V.cur = V.lsa & kAddrMask;
        if (!(V.flags & kFlagRepeat)) {
            V.phase = Phase::Off;
            V.adsr.level = 0;
        }
    } else {
        V.cur = (V.cur + kBlockHalfwords) & kAddrMask;
    }
    load_block(c, v);
}

void Spu2::adsr_tick(unsigned c, unsigned v) {
    Voice& V = core_[c].v[v];
    const Adsr a = unpack_adsr(vreg(c, v, spu2::voice::ADSR1), vreg(c, v, spu2::voice::ADSR2));
    switch (V.phase) {
        case Phase::Attack:
            env_step(a.attack_rate, a.attack_exp, false, V.adsr.level, V.adsr.counter);
            if (V.adsr.level >= 0x7FFF) {
                V.phase = Phase::Decay;
                V.adsr.counter = 0;
            }
            break;
        case Phase::Decay:
            // Checked before stepping: sustain level 15 (0x7FFF, capped)
            // goes straight to sustain without a decay step. TODO(verify).
            if (V.adsr.level > a.sustain_level) env_step(a.decay_rate << 2, true, true, V.adsr.level, V.adsr.counter);
            if (V.adsr.level <= a.sustain_level) {
                V.phase = Phase::Sustain;
                V.adsr.counter = 0;
            }
            break;
        case Phase::Sustain:
            env_step(a.sustain_rate, a.sustain_exp, a.sustain_dec, V.adsr.level, V.adsr.counter);
            break;
        case Phase::Release:
            env_step(a.release_rate << 2, a.release_exp, true, V.adsr.level, V.adsr.counter);
            if (V.adsr.level == 0) V.phase = Phase::Off;
            break;
        case Phase::Off: break;
    }
}

namespace {
/// One volume register (voice VOLL/VOLR or master MVOLL/MVOLR) through its
/// envelope unit; returns the signed volume for this sample.
s32 volume_step(u16 r, s32& level, u32& counter) {
    if (!(r & 0x8000u)) {
        level = static_cast<s16>(static_cast<u16>(r << 1));
        return level;
    }
    s32 mag = level < 0 ? -level : level;
    if (mag > 0x7FFF) mag = 0x7FFF;
    env_step(r & 0x7Fu, (r & 0x4000u) != 0, (r & 0x2000u) != 0, mag, counter);
    level = (r & 0x1000u) ? -mag : mag;
    return level;
}
}  // namespace

s32 Spu2::volume(unsigned c, unsigned v, unsigned lr) {
    Env& e = core_[c].v[v].vol[lr];
    return volume_step(vreg(c, v, lr ? spu2::voice::VOLR : spu2::voice::VOLL), e.level, e.counter);
}

s32 Spu2::master_volume(unsigned c, unsigned lr) {
    Env& e = core_[c].mvol[lr];
    return volume_step(volreg(c, lr ? spu2::vol::MVOLR : spu2::vol::MVOLL), e.level, e.counter);
}

void Spu2::noise_tick(Core& k, unsigned c) {
    const u32 clk = (creg(c, spu2::core::ATTR) & spu2::attr::NOISE_MASK) >> spu2::attr::NOISE_SHIFT;
    const u32 shift = clk >> 2;
    k.noise_timer -= static_cast<s32>(4 + (clk & 3u));
    if (k.noise_timer < 0) {
        k.noise_timer += static_cast<s32>(0x20000u >> shift);
        const u32 n = k.noise;
        const u32 parity = ((n >> 15) ^ (n >> 12) ^ (n >> 11) ^ (n >> 10) ^ 1u) & 1u;
        k.noise = ((n << 1) | parity) & 0xFFFFu;
    }
}

s32 Spu2::voice_tick(unsigned c, unsigned v, s32 prev_out, s32 noise) {
    Core& k = core_[c];
    Voice& V = k.v[v];
    u32 step = vreg(c, v, spu2::voice::PITCH);
    if (step > 0x3FFF) step = 0x3FFF;
    if (v > 0 && (mask24(c, spu2::core::PMON_HI) & (1u << v))) {
        step = static_cast<u32>((static_cast<s32>(step) * (prev_out + 0x8000)) >> 15);
        if (step > 0x3FFF) step = 0x3FFF;
    }
    s32 s = 0;
    if (V.phase != Phase::Off) {
        if (mask24(c, spu2::core::NON_HI) & (1u << v)) {
            s = noise;
        } else {
            const u32 idx = V.counter >> 12;
            const s32 frac = static_cast<s32>(V.counter & 0xFFFu);
            const s32 cur = V.buf[idx];
            const s32 prev = idx ? V.buf[idx - 1] : V.tail;
            s = prev + (((cur - prev) * frac) >> 12);
        }
        adsr_tick(c, v);
        s = mul15(s, V.adsr.level);
    }
    V.out = s;
    V.counter += step;
    while (V.counter >= kBlockSpan) {
        V.counter -= kBlockSpan;
        finish_block(c, v);
    }
    return s;
}

}  // namespace ps2::iop
