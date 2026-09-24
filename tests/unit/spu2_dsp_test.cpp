// SPU2 DSP primitives (lane S, M6): ADPCM block decode and the envelope unit,
// hand-computed vectors (rules in src/iop/spu2/spu2_dsp.h).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include "iop/spu2/spu2_dsp.h"

using namespace ps2;
using namespace ps2::iop::spu2dsp;

TEST_CASE("SPU2 dsp: ADPCM filter 0, shift 12 - nibbles low first, sign-extended") {
    u8 b[16] = {0x0C, 0x00, 0x21, 0xF0};  // samples 1, 2, 0, -1, then zeros
    s32 h1 = 0, h2 = 0;
    s16 out[28];
    decode_block(b, h1, h2, out);
    CHECK(out[0] == 1);
    CHECK(out[1] == 2);
    CHECK(out[2] == 0);
    CHECK(out[3] == -1);
    CHECK(out[4] == 0);
    CHECK(h1 == 0);   // last sample
    CHECK(h2 == 0);
}

TEST_CASE("SPU2 dsp: ADPCM filter 1 (60/64), shift 0 - rounding (+32) >> 6") {
    u8 b[16] = {0x10, 0x00, 0x01};  // nibble 1 then zeros
    s32 h1 = 0, h2 = 0;
    s16 out[28];
    decode_block(b, h1, h2, out);
    CHECK(out[0] == 4096);        // 1 << 12
    CHECK(out[1] == 3840);        // (4096*60 + 32) >> 6 = 245792 >> 6
    CHECK(out[2] == 3600);        // (3840*60 + 32) >> 6 = 230432 >> 6
}

TEST_CASE("SPU2 dsp: ADPCM filter 2 (115, -52) uses the carried history") {
    u8 b[16] = {0x20, 0x00};  // all nibbles 0: pure prediction
    s32 h1 = 100, h2 = 50;
    s16 out[28];
    decode_block(b, h1, h2, out);
    CHECK(out[0] == 139);  // (100*115 - 50*52 + 32) >> 6 = 8932 >> 6
    CHECK(out[1] == 169);  // (139*115 - 100*52 + 32) >> 6 = 10817 >> 6
}

TEST_CASE("SPU2 dsp: ADPCM saturates to 16 bits") {
    u8 b[16] = {0x40, 0x00, 0x07};  // filter 4, shift 0, nibble 7 = 28672
    s32 h1 = 32767, h2 = 0;
    s16 out[28];
    decode_block(b, h1, h2, out);
    CHECK(out[0] == 32767);  // 28672 + (32767*122 + 32) >> 6 overflows
}

TEST_CASE("SPU2 dsp: envelope rates - linear increase, slow rates, exponential forms") {
    s32 lv = 0;
    u32 cnt = 0;
    // Rate 0 increasing: step 7 << 11 every sample.
    env_step(0, false, false, lv, cnt);
    CHECK(lv == 14336);
    env_step(0, false, false, lv, cnt);
    CHECK(lv == 28672);
    env_step(0, false, false, lv, cnt);
    CHECK(lv == 0x7FFF);  // clamped
    // Rate 44 (shift 11): +7 every sample; rate 48 (shift 12): +7 every 2.
    lv = 0;
    cnt = 0;
    env_step(44, false, false, lv, cnt);
    CHECK(lv == 7);
    lv = 0;
    cnt = 0;
    env_step(48, false, false, lv, cnt);
    CHECK(lv == 0);
    env_step(48, false, false, lv, cnt);
    CHECK(lv == 7);
    // Exponential increase above 0x6000 is 4x slower.
    lv = 0x6001;
    cnt = 0;
    for (int i = 0; i < 3; ++i) env_step(44, true, false, lv, cnt);
    CHECK(lv == 0x6001);
    env_step(44, true, false, lv, cnt);
    CHECK(lv == 0x6008);
    // Exponential decrease: step scaled by level / 0x8000 (floor).
    lv = 0x7FFF;
    cnt = 0;
    env_step(0, true, true, lv, cnt);
    CHECK(lv == 16383);  // 32767 + (-16384*32767 >> 15)
    env_step(0, true, true, lv, cnt);
    CHECK(lv == 8191);   // 16383 + (-16384*16383 >> 15) = 16383 - 8192
    // Rate 0x7F never moves.
    lv = 1234;
    env_step(0x7F, false, true, lv, cnt);
    CHECK(lv == 1234);
}

TEST_CASE("SPU2 dsp: ADSR register fields (libsd-common.h SD_SET_ADSR1/2)") {
    // SD_SET_ADSR1(1, 0x55, 0xA, 3), SD_SET_ADSR2(SD_ADSR_SR_EXPd, 0x22, 1, 0x11)
    const u16 a1 = static_cast<u16>((1u << 15) | (0x55u << 8) | (0xAu << 4) | 3u);
    const u16 a2 = static_cast<u16>((6u << 13) | (0x22u << 6) | (1u << 5) | 0x11u);
    const Adsr a = unpack_adsr(a1, a2);
    CHECK(a.attack_exp);
    CHECK(a.attack_rate == 0x55u);
    CHECK(a.decay_rate == 0xAu);
    CHECK(a.sustain_level == 4 * 0x800);
    CHECK(a.sustain_exp);
    CHECK(a.sustain_dec);
    CHECK(a.sustain_rate == 0x22u);
    CHECK(a.release_exp);
    CHECK(a.release_rate == 0x11u);
    CHECK(unpack_adsr(0x000F, 0).sustain_level == 0x7FFF);  // (15 + 1) * 0x800 capped
}
