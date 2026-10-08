#include "vu/jit/fmac_emit.h"

namespace ps2::vu::jit {

using namespace ::ps2::ee::jit;

namespace {

// Four equal lanes per constant, then the dest blend masks.
enum K : int {
    kZero, kFF, k253, k63, kSign, kMag, k1, k2, k5, k127, k380, k255,
    // M12 S5: FTOI's saturation thresholds (157 - shift) and the 2^shift
    // exponent steps (shift << 23) for shifts 4, 12, 15.
    k157, k153, k145, k142, kE4, kE12, kE15, kCount
};

struct alignas(16) Table {
    u32 c[kCount][4];
    u32 dest[16][4];  ///< lane c all ones when dest has bit 3 - c (x = bit 3)
};

constexpr Table make_table() {
    Table t{};
    const u32 v[kCount] = {0u,   0xFFu, 253u, 63u,  0x80000000u, 0x7FFFFFFFu, 1u,      2u,       5u,
                           127u, 380u,  255u, 157u, 153u,        145u,        142u,    4u << 23, 12u << 23,
                           15u << 23};
    for (int i = 0; i < kCount; ++i)
        for (int l = 0; l < 4; ++l) t.c[i][l] = v[i];
    for (u32 d = 0; d < 16; ++d)
        for (u32 l = 0; l < 4; ++l) t.dest[d][l] = (d & (8u >> l)) ? 0xFFFFFFFFu : 0u;
    return t;
}
const Table kTable = make_table();

Mem k(Reg t, int i) { return mem(t, 16 * i); }
Mem kdest(Reg t, unsigned d) { return mem(t, static_cast<s32>(offsetof(Table, dest) + 16u * (d & 15u))); }

/// d = the exponent fields of s (inl::expo).
void expo(X64& a, Reg t, Xmm d, Xmm s) {
    a.vshift(VPSRLD, d, s, 23);
    a.vop(VPAND, d, d, k(t, kFF));
}

/// x = exponent-0 lanes of x as signed zeros (inl::sanitize); e = expo(x).
/// Clobbers xmm4, xmm5.
void sanitize(X64& a, Reg t, Xmm x, Xmm e) {
    a.vop(VPCMPEQD, 4, e, k(t, kZero));
    a.vop(VPAND, 5, x, k(t, kSign));
    a.vpblendvb(x, x, 5, 4);
}

/// inl::add4 on xmm0, xmm1 (its fast path; unsafe -> cold).
void add_core(X64& a, Reg t, X64::Label cold) {
    expo(a, t, 2, 0);
    expo(a, t, 3, 1);
    // add_unsafe: (gap > 63 either way, both nonzero) or an exponent > 253.
    a.vop(VPSUBD, 4, 2, 3);
    a.vop(VPCMPGTD, 4, 4, k(t, k63));
    a.vop(VPSUBD, 5, 3, 2);
    a.vop(VPCMPGTD, 5, 5, k(t, k63));
    a.vop(VPOR, 4, 4, 5);
    a.vop(VPCMPEQD, 5, 2, k(t, kZero));
    a.vop(VPANDN, 4, 5, 4);
    a.vop(VPCMPEQD, 5, 3, k(t, kZero));
    a.vop(VPANDN, 4, 5, 4);
    a.vop(VPCMPGTD, 5, 2, k(t, k253));
    a.vop(VPOR, 4, 4, 5);
    a.vop(VPCMPGTD, 5, 3, k(t, k253));
    a.vop(VPOR, 4, 4, 5);
    a.vptest(4, 4);
    a.jcc(CC_NE, cold);
    sanitize(a, t, 0, 2);
    sanitize(a, t, 1, 3);
    a.vaddps_rz(0, 0, 1);
    // add_flags
    a.vop(VPAND, 1, 0, k(t, kSign));      // sign
    a.vshift(VPSRAD, 2, 0, 31);
    a.vop(VPAND, 2, 2, k(t, k2));         // sflag
    a.vop(VPAND, 3, 0, k(t, kMag));
    a.vop(VPCMPEQD, 3, 3, k(t, kZero));   // zero
    expo(a, t, 4, 0);
    a.vop(VPCMPEQD, 4, 4, k(t, kZero));
    a.vop(VPANDN, 4, 3, 4);            // denorm = exponent 0 and not zero
    a.vpblendvb(0, 0, 1, 4);           // denorm -> the signed zero
    a.vop(VPAND, 5, 3, k(t, k1));
    a.vop(VPOR, 5, 5, 2);              // zero -> sflag | Z, else sflag
    a.vop(VPAND, 1, 4, k(t, k5));
    a.vop(VPOR, 5, 5, 1);              // denorm -> sflag | U | Z
}

/// inl::mul4's product on xmm0, xmm1 into xmm0 (unsafe -> cold).
void mul_core(X64& a, Reg t, X64::Label cold) {
    expo(a, t, 2, 0);
    expo(a, t, 3, 1);
    // ok = (exponent sum in [128, 380]) or a zero exponent, and no 255.
    a.vop(VPADDD, 4, 2, 3);
    a.vop(VPCMPGTD, 5, 4, k(t, k380));
    a.vop(VPCMPGTD, 4, 4, k(t, k127));
    a.vop(VPANDN, 4, 5, 4);
    a.vop(VPCMPEQD, 5, 2, k(t, kZero));
    a.vop(VPOR, 4, 4, 5);
    a.vop(VPCMPEQD, 5, 3, k(t, kZero));
    a.vop(VPOR, 4, 4, 5);
    a.vop(VPCMPEQD, 5, 2, k(t, k255));
    a.vop(VPANDN, 4, 5, 4);
    a.vop(VPCMPEQD, 5, 3, k(t, k255));
    a.vop(VPANDN, 4, 5, 4);
    a.vop(VPCMPEQD, 5, 5, 5);  // all ones
    a.vptest(4, 5);            // CF = every lane ok
    a.jcc(CC_AE, cold);
    sanitize(a, t, 0, 2);
    sanitize(a, t, 1, 3);
    a.vmulps_rz(0, 0, 1);
}

}  // namespace

const void* fmac_table() { return &kTable; }

void emit_fmac_fast(X64& a, FmacForm::Op op, const Mem& acc, X64::Label cold, Reg t) {
    if (t == RAX) a.mov_imm64(RAX, reinterpret_cast<u64>(&kTable));
    switch (op) {
        case FmacForm::Sub:
            a.vop(VPXOR, 1, 1, k(t, kSign));
            [[fallthrough]];
        case FmacForm::Add: add_core(a, t, cold); break;
        case FmacForm::Mul:
            mul_core(a, t, cold);
            // mul_flags
            a.vshift(VPSRAD, 2, 0, 31);
            a.vop(VPAND, 2, 2, k(t, k2));
            a.vop(VPAND, 3, 0, k(t, kMag));
            a.vop(VPCMPEQD, 3, 3, k(t, kZero));
            a.vop(VPAND, 3, 3, k(t, k1));
            a.vop(VPOR, 5, 2, 3);
            break;
        default:  // Madd / Msub: acc +- the product (an exact product; the sum is add4)
            mul_core(a, t, cold);
            if (op == FmacForm::Msub) a.vop(VPXOR, 0, 0, k(t, kSign));
            a.vmovdqu_load(1, acc);
            add_core(a, t, cold);
            break;
    }
    a.vzeroupper();
}

void emit_fmac_store(X64& a, unsigned dest, bool dst_ok, const Mem& dst, const Mem& mac, const Mem& status,
                     Reg t) {
    dest &= 15u;
    if (dest != 0) {
        // Lanes reversed so a sign mask is in MAC order (x = bit 3).
        a.vpshufd(4, 5, 0x1B);
        a.vshift(VPSLLD, 3, 4, 31);
        a.vmovmskps(RCX, 3);
        a.alu_imm(AND, RCX, static_cast<s32>(dest), false);  // Z lanes
        a.vshift(VPSLLD, 3, 4, 30);
        a.vmovmskps(RDX, 3);
        a.alu_imm(AND, RDX, static_cast<s32>(dest), false);  // S lanes
        a.vshift(VPSLLD, 3, 4, 29);
        a.vmovmskps(R8, 3);
        a.alu_imm(AND, R8, static_cast<s32>(dest), false);  // U lanes
        a.mov32(R9, RDX);
        a.shift_imm(SHL, R9, 4, false);
        a.alu(OR, R9, RCX, false);
        a.mov32(R10, R8);
        a.shift_imm(SHL, R10, 8, false);
        a.alu(OR, R9, R10, false);
        a.store32(mac, R9);
        // cur = Z | S | U for any dest lane
        a.alu(XOR, R10, R10, false);
        a.test(RCX, RCX, false);
        a.setcc(CC_NE, R10);
        a.alu(XOR, R11, R11, false);
        a.test(RDX, RDX, false);
        a.setcc(CC_NE, R11);
        a.shift_imm(SHL, R11, 1, false);
        a.alu(OR, R10, R11, false);
        a.alu(XOR, R11, R11, false);
        a.test(R8, R8, false);
        a.setcc(CC_NE, R11);
        a.shift_imm(SHL, R11, 2, false);
        a.alu(OR, R10, R11, false);
        a.load32(R11, status);
        a.alu_imm(AND, R11, static_cast<s32>(~(stat::Z | stat::S | stat::U | stat::O)), false);
        a.alu(OR, R11, R10, false);
        a.shift_imm(SHL, R10, 6, false);
        a.alu(OR, R11, R10, false);
        a.store32(status, R11);
    } else {
        a.store32_imm(mac, 0);
        a.alu_imm(AND, status, static_cast<s32>(~(stat::Z | stat::S | stat::U | stat::O)), false);
    }
    if (!dst_ok || dest == 0) return;
    if (dest == 15u) {
        a.vmovdqu_store(dst, 0);
        return;
    }
    if (t == RAX) a.mov_imm64(RAX, reinterpret_cast<u64>(&kTable));
    a.vmovdqu_load(3, dst);
    a.vmovdqu_load(4, kdest(t, dest));
    a.vpblendvb(0, 3, 0, 4);
    a.vmovdqu_store(dst, 0);
}

namespace {
int thr(unsigned shift) { return shift == 0 ? k157 : shift == 4 ? k153 : shift == 12 ? k145 : k142; }
int step(unsigned shift) { return shift == 4 ? kE4 : shift == 12 ? kE12 : kE15; }
void table(X64& a, Reg t) {
    if (t == RAX) a.mov_imm64(RAX, reinterpret_cast<u64>(&kTable));
}
}  // namespace

void emit_ftoi(X64& a, unsigned shift, Reg t) {
    table(a, t);
    expo(a, t, 2, 0);                            // e
    a.vop(VPCMPEQD, 3, 2, k(t, kZero));          // zero: exponent 0
    a.vop(VPCMPGTD, 4, 2, k(t, thr(shift)));     // sat: e + shift > 157
    if (shift != 0)
        a.vop(VPADDD, 5, 0, k(t, step(shift)));  // x * 2^shift (exact on the kept lanes)
    else
        a.vmovdqa(5, 0);
    a.vop(VPOR, 2, 3, 4);
    a.vop(VPANDN, 2, 2, 5);                      // zero / sat lanes converted as 0.0
    a.vcvttps2dq(5, 2);
    a.vshift(VPSRAD, 2, 0, 31);
    a.vop(VPXOR, 2, 2, k(t, kMag));              // + -> INT_MAX, - -> INT_MIN
    a.vpblendvb(0, 5, 2, 4);                     // sat ? that : the conversion
    a.vop(VPANDN, 0, 3, 0);                      // exponent 0 -> 0
}

void emit_itof(X64& a, unsigned shift, Reg t) {
    table(a, t);
    a.vop(VPCMPEQD, 2, 0, k(t, kZero));          // i == 0 -> +0
    a.vcvtdq2ps_rz(1, 0);                        // xmm0's upper zmm lanes are 0 (VEX writes)
    a.vzeroupper();
    if (shift != 0) a.vop(VPSUBD, 1, 1, k(t, step(shift)));  // / 2^shift: the exponent only
    a.vop(VPANDN, 0, 2, 1);
}

void emit_abs(X64& a, Reg t) {
    table(a, t);
    a.vop(VPAND, 0, 0, k(t, kMag));
}

void emit_clip(X64& a, const Mem& clip, Reg t) {
    table(a, t);
    // kv = cmp_key4(fs): neg ? -mag : mag, exponent 0 -> 0.
    a.vop(VPAND, 2, 0, k(t, kMag));
    a.vshift(VPSRAD, 3, 0, 31);
    a.vop(VPXOR, 2, 2, 3);
    a.vop(VPSUBD, 2, 2, 3);
    expo(a, t, 3, 0);
    a.vop(VPCMPEQD, 3, 3, k(t, kZero));
    a.vop(VPANDN, 2, 3, 2);
    // kw = cmp_key4(|ft|), lane w broadcast.
    a.vop(VPAND, 1, 1, k(t, kMag));
    expo(a, t, 3, 1);
    a.vop(VPCMPEQD, 3, 3, k(t, kZero));
    a.vop(VPANDN, 1, 3, 1);
    a.vpshufd(1, 1, 0xFF);
    a.vop(VPCMPGTD, 3, 2, 1);                    // plus: kv > kw
    a.vop(VPXOR, 4, 4, 4);
    a.vop(VPSUBD, 4, 4, 1);                      // -kw
    a.vop(VPCMPGTD, 4, 4, 2);                    // minus: -kw > kv
    // f = spread(plus xyz) | spread(minus xyz) << 1 (bits 0, 2, 4 / 1, 3, 5).
    auto spread = [&](Reg m, Reg out) {
        a.mov32(out, m);
        a.alu_imm(AND, out, 1, false);
        a.mov32(R8, m);
        a.alu_imm(AND, R8, 2, false);
        a.shift_imm(SHL, R8, 1, false);
        a.alu(OR, out, R8, false);
        a.alu_imm(AND, m, 4, false);
        a.shift_imm(SHL, m, 2, false);
        a.alu(OR, out, m, false);
    };
    a.vmovmskps(RCX, 3);
    spread(RCX, RDX);
    a.vmovmskps(RCX, 4);
    spread(RCX, R9);
    a.shift_imm(SHL, R9, 1, false);
    a.alu(OR, RDX, R9, false);
    a.load32(R8, clip);
    a.shift_imm(SHL, R8, 6, false);
    a.alu(OR, R8, RDX, false);
    a.alu_imm(AND, R8, 0xFFFFFF, false);
    a.store32(clip, R8);
}

void emit_dest_store(X64& a, unsigned dest, const Mem& dst, Reg t) {
    dest &= 15u;
    if (dest == 0) return;
    if (dest == 15u) {
        a.vmovdqu_store(dst, 0);
        return;
    }
    table(a, t);
    a.vmovdqu_load(3, dst);
    a.vmovdqu_load(4, kdest(t, dest));
    a.vpblendvb(0, 3, 0, 4);
    a.vmovdqu_store(dst, 0);
}

}  // namespace ps2::vu::jit
