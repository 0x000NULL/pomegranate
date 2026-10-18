// SPU2 reverb (effect) unit, one per core.
//
// Registers and units are ps2sdk's: the work area runs from ESA to EEA
// (halfword addresses; EEA register = upper bits, end = EEA << 16 | 0xFFFF,
// freesd effect.c GetEEA/SetESA); the 22 offset registers at core + 0x2E4..
// 0x33B are halfword offsets from the moving work-area pointer (freesd
// SetEffectRegister stores PSX 8-byte units << 2); the ten coefficients at
// 0x774 + core * 0x28 are signed Q15. Their meaning comes from the names in
// ps2sdk spu2_mmio_hwport.h: apf1/apf2_size, same_l/r_dst/src,
// comb1..4_l/r_src, diff_l/r_dst/src, apf1/apf2_l/r_dst, iir_vol,
// comb1..4_vol, wall_vol, apf1/apf2_vol, in_coef_l/r.
//
// The algorithm is the PS1 reverb those names describe (PS1 lineage: the
// ps2sdk register names are psx-spx's dAPF1/mLSAME/vIIR/vWALL/vCOMB1..4/
// vAPF1/2/vLIN set, and psx-spx "SPU Reverb Formula" gives these equations;
// its "[mLSAME-2]" is the previous halfword):
//   Lin = in_coef_l * L
//   [same_l_dst] = (Lin + [same_l_src] * wall - [same_l_dst - 1]) * iir + [same_l_dst - 1]
//   [diff_l_dst] = (Lin + [diff_r_src] * wall - [diff_l_dst - 1]) * iir + [diff_l_dst - 1]
//   Lout = comb1 * [comb1_l_src] + comb2 * [comb2_l_src] + comb3 * [comb3_l_src] + comb4 * [comb4_l_src]
//   Lout -= apf1 * [apf1_l_dst - apf1_size]; [apf1_l_dst] = Lout; Lout = Lout * apf1 + [apf1_l_dst - apf1_size]
//   (same for apf2), and the mirror image for R (diff_r_dst reads diff_l_src).
// Every product is Q15 with 16-bit saturation of each stored value. The unit
// runs on every other 48 kHz sample on the mean of that pair of input
// samples, and its output is held for both (no real resampling filter is
// modelled - TODO(verify); psx-spx's PS1 unit runs at 22050 Hz, left on one
// 44.1 kHz cycle and right on the next); the pointer advances one
// halfword per run and wraps from EEA back to ESA. Effect RAM accesses do not
// take part in the IRQA check (TODO(verify); psx-spx "SPU Interrupt": on the
// PS1 "Reverb is also triggering interrupts if the IRQ address is located in
// the reverb buffer area", which this model does not do).
#include "iop/iop_regs.h"
#include "iop/spu2/spu2.h"
#include "iop/spu2/spu2_dsp.h"

namespace ps2::iop {

using namespace spu2dsp;

void Spu2::reverb_tick(unsigned c, s32 in_l, s32 in_r) {
    Reverb& r = core_[c].rev;
    r.phase ^= 1u;
    if (r.phase == 0) {
        r.in_l = static_cast<s16>(in_l);
        r.in_r = static_cast<s16>(in_r);
        return;
    }
    // The input of a run is the mean of the two samples of its period.
    in_l = (in_l + r.in_l) >> 1;
    in_r = (in_r + r.in_r) >> 1;

    const u32 esa = addr_pair(c, spu2::core::ESA_HI) & (kRamHalfwords - 1u);
    const u32 eea = ((static_cast<u32>(creg(c, spu2::core::EEA)) << 16) | 0xFFFFu) & (kRamHalfwords - 1u);
    if (eea <= esa) {
        r.out_l = r.out_r = 0;
        return;
    }
    const u32 size = eea - esa + 1u;
    if (r.cur < esa || r.cur > eea) r.cur = esa;
    const u32 rel = r.cur - esa;

    auto at = [&](u32 off) { return esa + (rel + off) % size; };
    auto rd = [&](u32 off) -> s32 { return static_cast<s16>(ram16(at(off))); };
    auto wr = [&](u32 off, s32 v) { wram16(at(off), static_cast<u16>(static_cast<s16>(sat16(v)))); };
    auto off = [&](u32 reg_off) { return addr_pair(c, reg_off) % size; };
    auto back = [&](u32 o, u32 d) { return (o + size - (d % size)) % size; };
    auto coef = [&](u32 vol_off) -> s32 { return static_cast<s16>(volreg(c, vol_off)); };

    using namespace spu2::reverb;
    const s32 v_iir = coef(spu2::vol::IIR_ALPHA);
    const s32 v_comb1 = coef(spu2::vol::ACC_COEF_A), v_comb2 = coef(spu2::vol::ACC_COEF_B);
    const s32 v_comb3 = coef(spu2::vol::ACC_COEF_C), v_comb4 = coef(spu2::vol::ACC_COEF_D);
    const s32 v_wall = coef(spu2::vol::IIR_COEF);
    const s32 v_apf1 = coef(spu2::vol::FB_ALPHA), v_apf2 = coef(spu2::vol::FB_X);
    const s32 lin = mul15(in_l, coef(spu2::vol::IN_COEF_L));
    const s32 rin = mul15(in_r, coef(spu2::vol::IN_COEF_R));
    const u32 apf1 = off(FB_SRC_A), apf2 = off(FB_SRC_B);

    // Same-side and cross ("diff") reflections.
    const u32 msl = off(IIR_DEST_A0), msr = off(IIR_DEST_A1);
    const u32 mdl = off(IIR_DEST_B0), mdr = off(IIR_DEST_B1);
    const s32 same_l = mul15(lin + mul15(rd(off(IIR_SRC_A0)), v_wall) - rd(back(msl, 1)), v_iir) + rd(back(msl, 1));
    const s32 same_r = mul15(rin + mul15(rd(off(IIR_SRC_A1)), v_wall) - rd(back(msr, 1)), v_iir) + rd(back(msr, 1));
    const s32 diff_l = mul15(lin + mul15(rd(off(IIR_SRC_B0)), v_wall) - rd(back(mdl, 1)), v_iir) + rd(back(mdl, 1));
    const s32 diff_r = mul15(rin + mul15(rd(off(IIR_SRC_B1)), v_wall) - rd(back(mdr, 1)), v_iir) + rd(back(mdr, 1));
    wr(msl, same_l);
    wr(msr, same_r);
    wr(mdl, diff_l);
    wr(mdr, diff_r);

    // Comb filters.
    s32 lo = mul15(rd(off(ACC_SRC_A0)), v_comb1) + mul15(rd(off(ACC_SRC_B0)), v_comb2) +
             mul15(rd(off(ACC_SRC_C0)), v_comb3) + mul15(rd(off(ACC_SRC_D0)), v_comb4);
    s32 ro = mul15(rd(off(ACC_SRC_A1)), v_comb1) + mul15(rd(off(ACC_SRC_B1)), v_comb2) +
             mul15(rd(off(ACC_SRC_C1)), v_comb3) + mul15(rd(off(ACC_SRC_D1)), v_comb4);
    lo = sat16(lo);
    ro = sat16(ro);

    // Two all-pass stages.
    auto allpass = [&](s32 x, u32 dst, u32 delay, s32 vol) {
        const s32 old = rd(back(dst, delay));
        const s32 y = sat16(x - mul15(vol, old));
        wr(dst, y);
        return sat16(mul15(y, vol) + old);
    };
    lo = allpass(lo, off(MIX_DEST_A0), apf1, v_apf1);
    ro = allpass(ro, off(MIX_DEST_A1), apf1, v_apf1);
    lo = allpass(lo, off(MIX_DEST_B0), apf2, v_apf2);
    ro = allpass(ro, off(MIX_DEST_B1), apf2, v_apf2);

    r.out_l = static_cast<s16>(lo);
    r.out_r = static_cast<s16>(ro);
    r.cur = esa + (rel + 1u) % size;
}

}  // namespace ps2::iop
