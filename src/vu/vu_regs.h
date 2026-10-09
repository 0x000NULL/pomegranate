// VU register file, shared by the COP2 macro path (M1) and the VU micro
// interpreters (M5). Pure data + a few bit-layout constants; the arithmetic
// lives in vu/vu_alu.h so both users call one implementation.
//
// Layout (ps2tek "VU registers"):
//   vf[0..31]  128-bit float registers, vf0 is the constant (0, 0, 0, 1.0)
//   vi[0..15]  16-bit integer registers, vi0 is the constant 0
//   acc        128-bit accumulator (ADDA/MADDA/... targets)
//   q, p, r, i special registers (R holds 23 mantissa bits + exponent 0x3F8
//              on read; I is the immediate loaded by the lower I-bit path)
//   status     12 flag bits: bits 0..5 current Z S U O I D, bits 6..11
//              sticky ZS SS US OS IS DS
//   mac        16 bits: per component c (0 = x .. 3 = w) Z at bit 3-c,
//              S at 7-c, U at 11-c, O at 15-c
//   clip       24 bits: 6 per CLIP op, newest in bits 5..0
//              (+x bit0, -x 1, +y 2, -y 3, +z 4, -z 5), older shifted left
//   control registers 16..31 as seen by CFC2/CTC2: 16 STATUS, 17 MAC,
//   18 CLIP, 20 R, 21 I, 22 Q, 23 P, 26 TPC, 27 CMSAR0, 28 FBRST,
//   29 VPU_STAT, 31 CMSAR1 (the rest read as 0 / reserved).
#pragma once
#include "common/savestate.h"
#include "common/types.h"

namespace ps2::vu {

/// `fd == kAcc` in the FMAC helpers means "write the accumulator".
inline constexpr unsigned kAcc = 32;

/// Destination mask bits, same order as the instruction word's dest field
/// (bit 3 = x, bit 2 = y, bit 1 = z, bit 0 = w).
enum Dest : u8 { DW = 1, DZ = 2, DY = 4, DX = 8, DXYZ = 14, DXYZW = 15 };

/// Broadcast component for the "bc" instruction forms.
enum class Bc : u8 { X = 0, Y = 1, Z = 2, W = 3 };

namespace mac {
constexpr u32 z_bit(unsigned c) { return 1u << (3u - c); }
constexpr u32 s_bit(unsigned c) { return 1u << (7u - c); }
constexpr u32 u_bit(unsigned c) { return 1u << (11u - c); }
constexpr u32 o_bit(unsigned c) { return 1u << (15u - c); }
}  // namespace mac

namespace stat {
inline constexpr u32 Z = 1u << 0;
inline constexpr u32 S = 1u << 1;
inline constexpr u32 U = 1u << 2;
inline constexpr u32 O = 1u << 3;
inline constexpr u32 I = 1u << 4;
inline constexpr u32 D = 1u << 5;
inline constexpr u32 ZS = 1u << 6;
inline constexpr u32 SS = 1u << 7;
inline constexpr u32 US = 1u << 8;
inline constexpr u32 OS = 1u << 9;
inline constexpr u32 IS = 1u << 10;
inline constexpr u32 DS = 1u << 11;
inline constexpr u32 CURRENT_MASK = 0x03F;
inline constexpr u32 STICKY_MASK = 0xFC0;
}  // namespace stat

/// Control register numbers (CFC2/CTC2 `fs` >= 16).
namespace ctrl {
inline constexpr unsigned STATUS = 16;
inline constexpr unsigned MAC = 17;
inline constexpr unsigned CLIP = 18;
inline constexpr unsigned R = 20;
inline constexpr unsigned I = 21;
inline constexpr unsigned Q = 22;
inline constexpr unsigned P = 23;
inline constexpr unsigned TPC = 26;
inline constexpr unsigned CMSAR0 = 27;
inline constexpr unsigned FBRST = 28;
inline constexpr unsigned VPU_STAT = 29;
inline constexpr unsigned CMSAR1 = 31;
}  // namespace ctrl

/// The constant vf0 value: (0, 0, 0, 1.0).
inline constexpr u32 kVf0W = 0x3F800000u;

struct VuRegs {
    // M12 S6: the scalars first, so the VU1 JIT reaches them - and vf0-vf9 -
    // with 8-bit displacements from its register-file base (vu_jit.cpp
    // kRegBias). Saved field by field, so the order is not in any state.
    u128 acc{};
    u32 q = 0, p = 0, r = 0, i = 0;
    u32 status = 0, mac = 0, clip = 0;
    u32 cmsar0 = 0, cmsar1 = 0, tpc = 0, fbrst = 0, vpu_stat = 0;
    u16 vi[16]{};
    u128 vf[32]{};

    /// Zeroes everything and restores the vf0 constant.
    void reset() {
        *this = VuRegs{};
        vf[0].w[3] = kVf0W;
    }

    /// One section, version 1; the tag is per instance ("VU0R"/"VU1R").
    void serialize(Stream& s, const char tag[4]) {
        if (!s.section_begin(tag, 1)) return;
        for (auto& v : vf) s.quad(v);
        s.array(vi);
        s.quad(acc);
        s.value(q);
        s.value(p);
        s.value(r);
        s.value(i);
        s.value(status);
        s.value(mac);
        s.value(clip);
        s.value(cmsar0);
        s.value(cmsar1);
        s.value(tpc);
        s.value(fbrst);
        s.value(vpu_stat);
        s.section_end();
        vf[0] = u128{};
        vf[0].w[3] = kVf0W;
        vi[0] = 0;
    }
};

}  // namespace ps2::vu
