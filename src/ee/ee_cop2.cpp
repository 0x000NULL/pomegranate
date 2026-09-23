// COP2: VU0 macro mode. QMFC2/QMTC2/CFC2/CTC2/BC2 plus every V* macro
// instruction, all operating on EeState::vu0 through the shared VU ALU
// (vu/vu_alu.h) so the M5 micro interpreter and this path cannot drift.
//
// Control registers as seen by CFC2/CTC2 (vu_regs.h ctrl::*), with the
// hardware write masks from ps2autotests cpu/vu0_macro/transfer.expected
// (CTC2 of 0xFFFFFFFF, then CFC2):
//   0        vi0        reads 0, writes ignored
//   1..15    vi1..15    0xFFFF
//   16 STATUS           only the sticky bits 0xFC0 are writable
//   17 MAC              read-only
//   18 CLIP             0xFFFFFF
//   19                  reads 0x00002E30, writes ignored
//   20 R                0x7FFFFF (reads the 23 mantissa bits, no exponent)
//   21 I, 22 Q          full 32 bits
//   23 P                read-only
//   24                  reads 0x00000C0C after a write of ~0; modelled as
//                       a constant. TODO(verify): may be a masked register.
//   25, 30              read 0
//   26 TPC              0xFFFF (M5: set by VU0 execution)
//   27 CMSAR0, 31 CMSAR1 0xFFFF
//   28 FBRST            write stored (its bits are self-clearing on the
//                       hardware: reads 0)
//   29 VPU_STAT         read-only (VU0 never "runs" at M1: reads 0)
//                       M5: read from the Cop2Host (bits 0..5 VU0,
//                       8..13 VU1) when one is attached
// CFC2 sign-extends into the 64-bit GPR (transfer.expected: cfc2 vi21 =
// ffffffff ffffffff after ctc2 ~0). QMTC2/LQC2 to vf0 are ignored.
//
// BC2F/T/FL/TL branch on "VU0 busy"; VU0 micro execution does not exist at
// M1, so the condition is always false. VCALLMS/VCALLMSR are counted
// (Cat::ee_op) and skipped until M5. The ".I" interlock bit is ignored.
//
// M5 (with a Cop2Host attached, ee_cop2_host.h): VCALLMS imm / VCALLMSR
// start VU0 at pair index imm / CMSAR0; CTC2 CMSAR1 starts VU1 at the value
// written; CTC2 FBRST goes to the host; CFC2 VPU_STAT reads it; BC2 tests
// "VU0 busy". Every COP2 instruction first syncs the VUs to the EE clock
// when VU0 is running. The interlock: the ".I" forms of QMFC2/QMTC2/CFC2/
// CTC2, every V* macro operation, VCALLMS/VCALLMSR and LQC2/SQC2 wait for
// VU0's program to end first (TODO(verify): the plain forms of the moves
// do not wait on hardware only while the M bit allows it; modelled as
// "never wait").
//
// VU0 data memory is host-mapped at 0x11004000 (4 KB): VLQI/VSQI/VLQD/
// VSQD/VILWR/VISWR go through the EE bus at 0x11004000 + ((vi * 16) & 0xFFF).
#include "common/ps2float.h"
#include "ee/ee_interp.h"
#include "vu/vu_alu.h"

namespace ps2::ee::interp {

namespace {

constexpr u32 kVu0DataBase = 0x11004000u;
constexpr u32 kVu0DataMask = 0xFFFu;
constexpr u32 kCtrl19 = 0x00002E30u;
constexpr u32 kCtrl24 = 0x00000C0Cu;

inline vu::VuRegs& vu0(EeCore& c) { return c.s.vu0; }

/// fsf (bits 22..21) / ftf (bits 24..23): the component the FDIV/MTIR/
/// RINIT/RXOR forms select from fs / ft.
constexpr unsigned fsf(u32 w) { return (w >> 21) & 3u; }
constexpr unsigned ftf(u32 w) { return (w >> 23) & 3u; }

/// VU0 data memory address of quadword vi.
constexpr u32 vu_addr(u16 vi) { return kVu0DataBase + ((static_cast<u32>(vi) * 16u) & kVu0DataMask); }

u32 ctrl_read(const vu::VuRegs& r, unsigned n) {
    if (n < 16) return r.vi[n];
    switch (n) {
        case vu::ctrl::STATUS: return r.status & 0xFFFu;
        case vu::ctrl::MAC: return r.mac & 0xFFFFu;
        case vu::ctrl::CLIP: return r.clip & 0xFFFFFFu;
        case 19: return kCtrl19;
        case vu::ctrl::R: return r.r & 0x7FFFFFu;
        case vu::ctrl::I: return r.i;
        case vu::ctrl::Q: return r.q;
        case vu::ctrl::P: return r.p;
        case 24: return kCtrl24;
        case vu::ctrl::TPC: return r.tpc & 0xFFFFu;
        case vu::ctrl::CMSAR0: return r.cmsar0 & 0xFFFFu;
        case vu::ctrl::FBRST: return 0;
        case vu::ctrl::VPU_STAT: return r.vpu_stat;
        case vu::ctrl::CMSAR1: return r.cmsar1 & 0xFFFFu;
        default: return 0;
    }
}

/// Catch the VUs up to the EE clock; `wait` also runs VU0 to the end of its
/// program (the interlock).
void vu_sync(EeCore& c, bool wait) {
    Cop2Host* h = c.cop2;
    if (!h || !h->vu0_busy()) return;
    h->sync(c.s.cycles);
    if (wait && h->vu0_busy()) h->vu0_wait();
}

void ctrl_write(vu::VuRegs& r, unsigned n, u32 v) {
    if (n == 0) return;
    if (n < 16) {
        r.vi[n] = static_cast<u16>(v & 0xFFFFu);
        return;
    }
    switch (n) {
        case vu::ctrl::STATUS: r.status = (r.status & vu::stat::CURRENT_MASK) | (v & vu::stat::STICKY_MASK); break;
        case vu::ctrl::CLIP: r.clip = v & 0xFFFFFFu; break;
        case vu::ctrl::R: r.r = v & 0x7FFFFFu; break;
        case vu::ctrl::I: r.i = v; break;
        case vu::ctrl::Q: r.q = v; break;
        case vu::ctrl::TPC: r.tpc = v & 0xFFFFu; break;
        case vu::ctrl::CMSAR0: r.cmsar0 = v & 0xFFFFu; break;
        case vu::ctrl::FBRST: r.fbrst = v; break;
        case vu::ctrl::CMSAR1: r.cmsar1 = v & 0xFFFFu; break;
        default: break;  // MAC, P, VPU_STAT, 19, 24, 25, 30: read-only / reserved
    }
}

void exec_bc2(EeCore& c, u32 w) {
    if (!branch_allowed(c, w)) return;
    const u32 cond = mips::rt(w) & 3u;
    const bool want_true = (cond & 1u) != 0;
    const bool likely = (cond & 2u) != 0;
    if (c.cop2) c.cop2->sync(c.s.cycles);
    const bool vu0_busy = c.cop2 != nullptr && c.cop2->vu0_busy();
    if (vu0_busy == want_true)
        take_branch(c, branch_target(c, w));
    else if (likely)
        skip_delay_slot(c);
}

void set_vi(vu::VuRegs& r, u32 n, u32 v) {
    if (n != 0) r.vi[n & 15u] = static_cast<u16>(v & 0xFFFFu);
}

/// VLQI/VLQD: vf[ft].dest = mem[vi[is]]; VSQI/VSQD: mem[vi[it]] = vf[fs].dest.
void exec_lq(EeCore& c, u32 w, bool pre_dec, bool post_inc) {
    vu::VuRegs& r = vu0(c);
    const u32 is = opc::vis(w);
    if (pre_dec) set_vi(r, is, static_cast<u32>(r.vi[is]) - 1u);
    u128 q{};
    c.bus->read128(vu_addr(r.vi[is]), q);
    const vu::Vec4 v{{ps2float{q.w[0]}, ps2float{q.w[1]}, ps2float{q.w[2]}, ps2float{q.w[3]}}};
    vu::write_vf(r, opc::ft(w), v, opc::vdest(w));
    if (post_inc) set_vi(r, is, static_cast<u32>(r.vi[is]) + 1u);
}

void exec_sq(EeCore& c, u32 w, bool pre_dec, bool post_inc) {
    vu::VuRegs& r = vu0(c);
    const u32 it = opc::vit(w);
    if (pre_dec) set_vi(r, it, static_cast<u32>(r.vi[it]) - 1u);
    const u32 addr = vu_addr(r.vi[it]);
    u128 q{};
    c.bus->read128(addr, q);
    const vu::Vec4 v = vu::read_vf(r, opc::fs(w));
    const u32 dest = opc::vdest(w);
    for (unsigned k = 0; k < 4; ++k)
        if (vu::dest_has(dest, k)) q.w[k] = v.c[k].bits;
    c.bus->write128(addr, q);
    if (post_inc) set_vi(r, it, static_cast<u32>(r.vi[it]) + 1u);
}

/// The lane an ILWR/ISWR dest field selects: the first set bit from x.
unsigned dest_lane(u32 dest) {
    for (unsigned k = 0; k < 4; ++k)
        if (vu::dest_has(dest, k)) return k;
    return 0;
}

void exec_special1(EeCore& c, u32 w) {
    namespace s1 = opc::cop2::s1;
    vu::VuRegs& r = vu0(c);
    const u32 funct = mips::funct(w);
    const u32 dest = opc::vdest(w);
    const u32 fd = opc::fd(w);
    const vu::Vec4 fs = vu::read_vf(r, opc::fs(w));
    const vu::Vec4 ft = vu::read_vf(r, opc::ft(w));
    const vu::Vec4 bc = vu::broadcast(ft, opc::vbc(w));
    const vu::Vec4 q = vu::splat(r.q);
    const vu::Vec4 i = vu::splat(r.i);

    if (funct < s1::VMULq) {
        switch (funct & 0x3Cu) {
            case s1::VADDbc: vu::fmac_add(r, fd, fs, bc, dest); break;
            case s1::VSUBbc: vu::fmac_sub(r, fd, fs, bc, dest); break;
            case s1::VMADDbc: vu::fmac_madd(r, fd, fs, bc, dest); break;
            case s1::VMSUBbc: vu::fmac_msub(r, fd, fs, bc, dest); break;
            case s1::VMAXbc: vu::fmac_max(r, fd, fs, bc, dest); break;
            case s1::VMINIbc: vu::fmac_mini(r, fd, fs, bc, dest); break;
            case s1::VMULbc: vu::fmac_mul(r, fd, fs, bc, dest); break;
            default: reserved_instruction(c, w); break;
        }
        return;
    }
    switch (funct) {
        case s1::VMULq: vu::fmac_mul(r, fd, fs, q, dest); break;
        case s1::VMAXi: vu::fmac_max(r, fd, fs, i, dest); break;
        case s1::VMULi: vu::fmac_mul(r, fd, fs, i, dest); break;
        case s1::VMINIi: vu::fmac_mini(r, fd, fs, i, dest); break;
        case s1::VADDq: vu::fmac_add(r, fd, fs, q, dest); break;
        case s1::VMADDq: vu::fmac_madd(r, fd, fs, q, dest); break;
        case s1::VADDi: vu::fmac_add(r, fd, fs, i, dest); break;
        case s1::VMADDi: vu::fmac_madd(r, fd, fs, i, dest); break;
        case s1::VSUBq: vu::fmac_sub(r, fd, fs, q, dest); break;
        case s1::VMSUBq: vu::fmac_msub(r, fd, fs, q, dest); break;
        case s1::VSUBi: vu::fmac_sub(r, fd, fs, i, dest); break;
        case s1::VMSUBi: vu::fmac_msub(r, fd, fs, i, dest); break;
        case s1::VADD: vu::fmac_add(r, fd, fs, ft, dest); break;
        case s1::VMADD: vu::fmac_madd(r, fd, fs, ft, dest); break;
        case s1::VMUL: vu::fmac_mul(r, fd, fs, ft, dest); break;
        case s1::VMAX: vu::fmac_max(r, fd, fs, ft, dest); break;
        case s1::VSUB: vu::fmac_sub(r, fd, fs, ft, dest); break;
        case s1::VMSUB: vu::fmac_msub(r, fd, fs, ft, dest); break;
        case s1::VOPMSUB: vu::fmac_opmsub(r, fd, fs, ft); break;
        case s1::VMINI: vu::fmac_mini(r, fd, fs, ft, dest); break;
        case s1::VIADD: set_vi(r, opc::vid(w), static_cast<u32>(r.vi[opc::vis(w)]) + r.vi[opc::vit(w)]); break;
        case s1::VISUB: set_vi(r, opc::vid(w), static_cast<u32>(r.vi[opc::vis(w)]) - r.vi[opc::vit(w)]); break;
        case s1::VIADDI: {
            const u32 imm5 = opc::vid(w);
            const u32 simm = (imm5 & 0x10u) ? (imm5 | 0xFFFFFFE0u) : imm5;
            set_vi(r, opc::vit(w), static_cast<u32>(r.vi[opc::vis(w)]) + simm);
            break;
        }
        case s1::VIAND: set_vi(r, opc::vid(w), static_cast<u32>(r.vi[opc::vis(w)] & r.vi[opc::vit(w)])); break;
        case s1::VIOR: set_vi(r, opc::vid(w), static_cast<u32>(r.vi[opc::vis(w)] | r.vi[opc::vit(w)])); break;
        case s1::VCALLMS:
            // Bring the (possibly idle, so unsynced) VUs to the EE clock
            // first, so the program starts "now".
            if (c.cop2) {
                c.cop2->sync(c.s.cycles);
                c.cop2->vu0_start((w >> 6) & 0x7FFFu);
            }
            else
                unimplemented(c, w, "VCALLMS");
            break;
        case s1::VCALLMSR:
            if (c.cop2) {
                c.cop2->sync(c.s.cycles);
                c.cop2->vu0_start(r.cmsar0 & 0xFFFFu);
            }
            else
                unimplemented(c, w, "VCALLMSR");
            break;
        default: reserved_instruction(c, w); break;
    }
}

void exec_special2(EeCore& c, u32 w) {
    namespace s2 = opc::cop2::s2;
    vu::VuRegs& r = vu0(c);
    const u32 idx = opc::special2_index(w);
    const u32 dest = opc::vdest(w);
    const u32 ftn = opc::ft(w);
    const vu::Vec4 fs = vu::read_vf(r, opc::fs(w));
    const vu::Vec4 ft = vu::read_vf(r, ftn);
    const vu::Vec4 bc = vu::broadcast(ft, opc::vbc(w));
    const vu::Vec4 q = vu::splat(r.q);
    const vu::Vec4 i = vu::splat(r.i);
    const unsigned acc = vu::kAcc;

    if (idx < s2::VITOF0) {
        switch (idx & 0x3Cu) {
            case s2::VADDAbc: vu::fmac_add(r, acc, fs, bc, dest); break;
            case s2::VSUBAbc: vu::fmac_sub(r, acc, fs, bc, dest); break;
            case s2::VMADDAbc: vu::fmac_madd(r, acc, fs, bc, dest); break;
            case s2::VMSUBAbc: vu::fmac_msub(r, acc, fs, bc, dest); break;
            default: reserved_instruction(c, w); break;
        }
        return;
    }
    if (idx >= s2::VMULAbc && idx < s2::VMULAq) {
        vu::fmac_mul(r, acc, fs, bc, dest);
        return;
    }
    switch (idx) {
        case s2::VITOF0: vu::conv_itof(r, ftn, fs, dest, 0); break;
        case s2::VITOF4: vu::conv_itof(r, ftn, fs, dest, 4); break;
        case s2::VITOF12: vu::conv_itof(r, ftn, fs, dest, 12); break;
        case s2::VITOF15: vu::conv_itof(r, ftn, fs, dest, 15); break;
        case s2::VFTOI0: vu::conv_ftoi(r, ftn, fs, dest, 0); break;
        case s2::VFTOI4: vu::conv_ftoi(r, ftn, fs, dest, 4); break;
        case s2::VFTOI12: vu::conv_ftoi(r, ftn, fs, dest, 12); break;
        case s2::VFTOI15: vu::conv_ftoi(r, ftn, fs, dest, 15); break;
        case s2::VMULAq: vu::fmac_mul(r, acc, fs, q, dest); break;
        case s2::VABS: vu::fmac_abs(r, ftn, fs, dest); break;
        case s2::VMULAi: vu::fmac_mul(r, acc, fs, i, dest); break;
        case s2::VCLIP: vu::clip(r, fs, ft.c[3]); break;
        case s2::VADDAq: vu::fmac_add(r, acc, fs, q, dest); break;
        case s2::VMADDAq: vu::fmac_madd(r, acc, fs, q, dest); break;
        case s2::VADDAi: vu::fmac_add(r, acc, fs, i, dest); break;
        case s2::VMADDAi: vu::fmac_madd(r, acc, fs, i, dest); break;
        case s2::VSUBAq: vu::fmac_sub(r, acc, fs, q, dest); break;
        case s2::VMSUBAq: vu::fmac_msub(r, acc, fs, q, dest); break;
        case s2::VSUBAi: vu::fmac_sub(r, acc, fs, i, dest); break;
        case s2::VMSUBAi: vu::fmac_msub(r, acc, fs, i, dest); break;
        case s2::VADDA: vu::fmac_add(r, acc, fs, ft, dest); break;
        case s2::VMADDA: vu::fmac_madd(r, acc, fs, ft, dest); break;
        case s2::VMULA: vu::fmac_mul(r, acc, fs, ft, dest); break;
        case s2::VSUBA: vu::fmac_sub(r, acc, fs, ft, dest); break;
        case s2::VMSUBA: vu::fmac_msub(r, acc, fs, ft, dest); break;
        case s2::VOPMULA: vu::fmac_opmula(r, fs, ft); break;
        case s2::VNOP: break;
        case s2::VMOVE: vu::move(r, ftn, fs, dest); break;
        case s2::VMR32: vu::mr32(r, ftn, fs, dest); break;
        case s2::VLQI: exec_lq(c, w, false, true); break;
        case s2::VSQI: exec_sq(c, w, false, true); break;
        case s2::VLQD: exec_lq(c, w, true, false); break;
        case s2::VSQD: exec_sq(c, w, true, false); break;
        case s2::VDIV: vu::fdiv_div(r, fs.c[fsf(w)], ft.c[ftf(w)]); break;
        case s2::VSQRT: vu::fdiv_sqrt(r, ft.c[ftf(w)]); break;
        case s2::VRSQRT: vu::fdiv_rsqrt(r, fs.c[fsf(w)], ft.c[ftf(w)]); break;
        case s2::VWAITQ: break;  // Q is written immediately: nothing to wait for
        case s2::VMTIR: set_vi(r, opc::vit(w), fs.c[fsf(w)].bits & 0xFFFFu); break;
        case s2::VMFIR: {
            const u32 v = static_cast<u32>(static_cast<s32>(static_cast<s16>(r.vi[opc::vis(w)])));
            vu::write_vf(r, ftn, vu::splat(v), dest);
            break;
        }
        case s2::VILWR: {
            const u32 addr = vu_addr(r.vi[opc::vis(w)]) + 4u * dest_lane(dest);
            set_vi(r, opc::vit(w), c.bus->read<u32>(addr));
            break;
        }
        case s2::VISWR: {
            const u32 base = vu_addr(r.vi[opc::vis(w)]);
            const u32 v = r.vi[opc::vit(w)];
            for (unsigned k = 0; k < 4; ++k)
                if (vu::dest_has(dest, k)) c.bus->write<u32>(base + 4u * k, v);
            break;
        }
        case s2::VRNEXT:
            vu::rnext(r);
            vu::rget(r, ftn, dest);
            break;
        case s2::VRGET: vu::rget(r, ftn, dest); break;
        case s2::VRINIT: vu::rinit(r, fs.c[fsf(w)]); break;
        case s2::VRXOR: vu::rxor(r, fs.c[fsf(w)]); break;
        default: reserved_instruction(c, w); break;
    }
}

}  // namespace

void exec_cop2(EeCore& c, u32 w) {
    namespace k = opc::cop2;
    const u32 rs = mips::rs(w);
    const u32 rt = mips::rt(w), fs = opc::fs(w);
    vu::VuRegs& r = vu0(c);
    if (rs >= k::SPECIAL_MIN) {
        vu_sync(c, true);
        if (mips::funct(w) >= k::s1::SPECIAL2_MIN)
            exec_special2(c, w);
        else
            exec_special1(c, w);
        return;
    }
    if (rs != k::BC2) vu_sync(c, (w & k::INTERLOCK) != 0);
    switch (rs) {
        case k::QMFC2: {
            const vu::Vec4 v = vu::read_vf(r, fs);
            u128 q{};
            for (unsigned i = 0; i < 4; ++i) q.w[i] = v.c[i].bits;
            set_gpr128(c, rt, q);
            break;
        }
        case k::CFC2:
            if (fs == vu::ctrl::VPU_STAT && c.cop2) {
                c.cop2->sync(c.s.cycles);
                set_gpr32(c, rt, c.cop2->vpu_stat());
            } else {
                set_gpr32(c, rt, ctrl_read(r, fs));
            }
            break;
        case k::QMTC2:
            if (fs != 0) r.vf[fs] = gpr128(c, rt);
            break;
        case k::CTC2: {
            const u32 v = gpr32(c, rt);
            ctrl_write(r, fs, v);
            if (c.cop2) {
                c.cop2->sync(c.s.cycles);
                if (fs == vu::ctrl::FBRST) c.cop2->write_fbrst(v);
                if (fs == vu::ctrl::CMSAR1) c.cop2->vu1_start(v & 0xFFFFu);
            }
            break;
        }
        case k::BC2: exec_bc2(c, w); break;
        default: reserved_instruction(c, w); break;
    }
}

void exec_lqc2_sqc2(EeCore& c, u32 w, bool store) {
    const u32 addr = gpr32(c, mips::rs(w)) + static_cast<u32>(mips::simm(w));
    const u32 ft = mips::rt(w);
    vu::VuRegs& r = vu0(c);
    vu_sync(c, true);
    if (store) {
        const vu::Vec4 v = vu::read_vf(r, ft);
        u128 q{};
        for (unsigned i = 0; i < 4; ++i) q.w[i] = v.c[i].bits;
        c.bus->write128(addr, q);
    } else {
        u128 q{};
        c.bus->read128(addr, q);
        if (ft != 0) r.vf[ft] = q;
    }
}

}  // namespace ps2::ee::interp
