// VU micro instruction semantics (vu/vu_ops.h, M5 lane O): exec_upper /
// exec_lower / upper_regs / lower_regs / disasm called directly on a vu::Vu
// built over local buffers. Words are hand-encoded from ps2autotests
// tests/vu/assemble/{encoding.h,ops.cpp}; expected values are hand-computed
// or taken from the hardware-recorded ps2autotests vu/*.expected rows.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <string>
#include <vector>

#include "ee/ee_intc.h"
#include "vu/vu.h"
#include "vu/vu_alu.h"
#include "vu/vu_ops.h"

using namespace ps2;
using namespace ps2::vu;

namespace {

constexpr u32 ONE = 0x3F800000u, TWO = 0x40000000u, THREE = 0x40400000u, FOUR = 0x40800000u;
constexpr u32 FIVE = 0x40A00000u, SIX = 0x40C00000u, HALF = 0x3F000000u, NEGONE = 0xBF800000u;
constexpr u32 NEGTWO = 0xC0000000u, MAX = 0x7FFFFFFFu;

// --- encoders (ps2autotests assemble/ops.cpp field layout) ---------------------------

constexpr u32 u_bc(u32 op, u32 dest, u32 bc, u32 fd, u32 fs, u32 ft) {
    return (dest << 21) | (ft << 16) | (fs << 11) | (fd << 6) | (op << 2) | bc;
}
constexpr u32 u_t1(u32 op, u32 dest, u32 fd, u32 fs, u32 ft) {
    return (dest << 21) | (ft << 16) | (fs << 11) | (fd << 6) | op;
}
constexpr u32 u_t2(u32 op, u32 dest, u32 bc, u32 fs, u32 ft) {
    return (dest << 21) | (ft << 16) | (fs << 11) | (op << 2) | bc;
}
constexpr u32 u_t3(u32 op, u32 dest, u32 fs, u32 ft) { return (dest << 21) | (ft << 16) | (fs << 11) | op; }
constexpr u32 UNOP = 0x2FFu;

constexpr u32 l_t1(u32 op, u32 fd, u32 fs, u32 ft) {
    return 0x80000000u | (ft << 16) | (fs << 11) | (fd << 6) | op;
}
constexpr u32 l_t3(u32 op, u32 dest, u32 fs, u32 ft) {
    return 0x80000000u | (dest << 21) | (ft << 16) | (fs << 11) | op;
}
constexpr u32 l_t4(u32 op, u32 fsf, u32 fs, u32 ftf, u32 ft) {
    return 0x80000000u | (ftf << 23) | (fsf << 21) | (ft << 16) | (fs << 11) | op;
}
constexpr u32 l_iaddi(u32 t, u32 s, s32 imm) {
    return 0x80000000u | (t << 16) | (s << 11) | ((static_cast<u32>(imm) & 0x1Fu) << 6) | 0x32u;
}
constexpr u32 l_t7(u32 op, u32 dest, u32 fs, u32 ft, s32 imm) {
    return (op << 25) | (dest << 21) | (ft << 16) | (fs << 11) | (static_cast<u32>(imm) & 0x7FFu);
}
constexpr u32 l_t8(u32 op, u32 fs, u32 ft, u32 imm) {
    return (op << 25) | (ft << 16) | (fs << 11) | (imm & 0x7FFu) | ((imm & 0x7800u) << 10);
}
constexpr u32 l_t9(u32 op, u32 imm24) { return (op << 25) | imm24; }
constexpr u32 LNOP = 0x8000033Cu;

// --- fixture ---------------------------------------------------------------------------

struct Fx {
    VuRegs r{};
    std::vector<u8> micro = std::vector<u8>(0x4000);
    std::vector<u8> data = std::vector<u8>(0x4000);
    ee::Intc intc{ee::IrqLine{}};
    Vu vu;

    explicit Fx(unsigned n = 1) : vu(n, r, micro.data(), data.data(), intc, nullptr) { r.reset(); }

    void vf(unsigned n, u32 x, u32 y, u32 z, u32 w) {
        r.vf[n].w[0] = x;
        r.vf[n].w[1] = y;
        r.vf[n].w[2] = z;
        r.vf[n].w[3] = w;
    }
    bool vf_is(unsigned n, u32 x, u32 y, u32 z, u32 w) const {
        return r.vf[n].w[0] == x && r.vf[n].w[1] == y && r.vf[n].w[2] == z && r.vf[n].w[3] == w;
    }
    /// Make flags_visible() return (mac, status, clip) whatever the core's
    /// history model: the register file and every ring entry agree.
    void flags(u32 mac, u32 status, u32 clip) {
        r.mac = mac;
        r.status = status;
        r.clip = clip;
        for (auto& e : vu.flags_) e = Vu::FlagEntry{0, FlagSnapshot{mac, status, clip}};
    }
    u32 word(u32 qaddr, unsigned lane) const {
        u32 v = 0;
        std::memcpy(&v, data.data() + qaddr * 16u + 4u * lane, 4);
        return v;
    }
    void set_word(u32 qaddr, unsigned lane, u32 v) { std::memcpy(data.data() + qaddr * 16u + 4u * lane, &v, 4); }

    UpperOut up(u32 w) {
        UpperOut o{};
        exec_upper(vu, w, o);
        return o;
    }
    LowerOut lo(u32 w) {
        LowerOut o{};
        exec_lower(vu, w, o);
        return o;
    }
};

bool vi_out(const LowerOut& o, unsigned vi, u16 v) { return o.vi_write && o.vi == vi && o.vi_value == v; }

bool vf_out(const LowerOut& o, unsigned vf, unsigned dest, u32 x, u32 y, u32 z, u32 w) {
    return o.vf_write && o.vf == vf && o.dest == dest && o.vf_value.w[0] == x && o.vf_value.w[1] == y &&
           o.vf_value.w[2] == z && o.vf_value.w[3] == w;
}

/// Nothing but the named fields: a lower op that only writes a VI.
bool only_vi(const LowerOut& o) {
    return !o.vf_write && !o.branch && !o.q_start && !o.p_start && !o.r_write && !o.status_write &&
           !o.clip_write && !o.xgkick && !o.invalid && !o.wait_q && !o.wait_p;
}

std::string dis_u(u32 w) {
    char b[64];
    disasm_upper(w, b, sizeof b);
    return b;
}
std::string dis_l(u32 w) {
    char b[64];
    disasm_lower(w, b, sizeof b);
    return b;
}

// Opcodes.
namespace U {
constexpr u32 ADDbc = 0, SUBbc = 1, MADDbc = 2, MSUBbc = 3, MAXbc = 4, MINIbc = 5, MULbc = 6;
constexpr u32 MULq = 0x1C, MAXi = 0x1D, MULi = 0x1E, MINIi = 0x1F, ADDq = 0x20, MADDq = 0x21, ADDi = 0x22,
              MADDi = 0x23, SUBq = 0x24, MSUBq = 0x25, SUBi = 0x26, MSUBi = 0x27, ADD = 0x28, MADD = 0x29,
              MUL = 0x2A, MAX = 0x2B, SUB = 0x2C, MSUB = 0x2D, OPMSUB = 0x2E, MINI = 0x2F;
constexpr u32 ADDAbc = 0x0F, SUBAbc = 0x1F, MADDAbc = 0x2F, MSUBAbc = 0x3F, MULAbc = 0x6F;
constexpr u32 ITOF0 = 0x13C, ITOF4 = 0x13D, ITOF12 = 0x13E, ITOF15 = 0x13F, FTOI0 = 0x17C, FTOI4 = 0x17D,
              FTOI12 = 0x17E, FTOI15 = 0x17F, MULAq = 0x1FC, ABS = 0x1FD, MULAi = 0x1FE, CLIP = 0x1FF,
              ADDAq = 0x23C, MADDAq = 0x23D, ADDAi = 0x23E, MADDAi = 0x23F, SUBAq = 0x27C, MSUBAq = 0x27D,
              SUBAi = 0x27E, MSUBAi = 0x27F, ADDA = 0x2BC, MADDA = 0x2BD, MULA = 0x2BE, SUBA = 0x2FC,
              MSUBA = 0x2FD, OPMULA = 0x2FE;
}  // namespace U
namespace L {
constexpr u32 IADD = 0x30, ISUB = 0x31, IAND = 0x34, IOR = 0x35;
constexpr u32 MOVE = 0x33C, MR32 = 0x33D, LQI = 0x37C, SQI = 0x37D, LQD = 0x37E, SQD = 0x37F, DIV = 0x3BC,
              SQRT = 0x3BD, RSQRT = 0x3BE, WAITQ = 0x3BF, MTIR = 0x3FC, MFIR = 0x3FD, ILWR = 0x3FE,
              ISWR = 0x3FF, RNEXT = 0x43C, RGET = 0x43D, RINIT = 0x43E, RXOR = 0x43F, MFP = 0x67C,
              XTOP = 0x6BC, XITOP = 0x6BD, XGKICK = 0x6FC, ESADD = 0x73C, ERSADD = 0x73D, ELENG = 0x73E,
              ERLENG = 0x73F, EATANxy = 0x77C, EATANxz = 0x77D, ESUM = 0x77E, ESQRT = 0x7BC, ERSQRT = 0x7BD,
              ERCPR = 0x7BE, WAITP = 0x7BF, ESIN = 0x7FC, EATAN = 0x7FD, EEXP = 0x7FE;
constexpr u32 LQ = 0x00, SQ = 0x01, ILW = 0x04, ISW = 0x05, IADDIU = 0x08, ISUBIU = 0x09, FCEQ = 0x10,
              FCSET = 0x11, FCAND = 0x12, FCOR = 0x13, FSEQ = 0x14, FSSET = 0x15, FSAND = 0x16, FSOR = 0x17,
              FMEQ = 0x18, FMAND = 0x1A, FMOR = 0x1B, FCGET = 0x1C, B = 0x20, BAL = 0x21, JR = 0x24,
              JALR = 0x25, IBEQ = 0x28, IBNE = 0x29, IBLTZ = 0x2C, IBGTZ = 0x2D, IBLEZ = 0x2E, IBGEZ = 0x2F;
}  // namespace L

constexpr u32 X = 8, Y = 4, Z = 2, W = 1, XYZW = 15, XYZ = 14;

}  // namespace

// ============================================================================
// Decode helpers, regs, NOP
// ============================================================================

TEST_CASE("VU ops: NOP pair does nothing (upper 0x2FF, lower 0x8000033C)") {
    Fx f;
    f.vf(1, ONE, TWO, THREE, FOUR);
    const VuRegs before = f.r;
    const UpperOut u = f.up(UNOP);
    CHECK(u.vf_written == -1);
    CHECK_FALSE(u.flags_written);
    CHECK_FALSE(u.clip_written);
    CHECK_FALSE(u.acc_written);
    const LowerOut l = f.lo(LNOP);
    CHECK_FALSE(l.vf_write);
    CHECK_FALSE(l.invalid);
    CHECK(only_vi(l));
    CHECK_FALSE(l.vi_write);
    CHECK(std::memcmp(&before, &f.r, sizeof before) == 0);
    // IADD vi0, vi0, vi0 (the ps2autotests lower NOP) is also harmless.
    const LowerOut l2 = f.lo(0x80000030u);
    CHECK_FALSE(l2.vi_write);
    CHECK_FALSE(l2.invalid);
    CHECK(upper_regs(UNOP).vf_read == 0);
    CHECK(lower_regs(LNOP).vf_read == 0);
    CHECK(dis_u(UNOP) == "nop");
    CHECK(dis_u(UNOP | 0x40000000u) == "nop [e]");
}

TEST_CASE("VU ops: upper_regs reports fs/ft reads and ACC reads per form") {
    OpRegs o = upper_regs(u_t1(U::ADD, XYZW, 1, 2, 3));
    CHECK(o.vf_read == ((1u << 2) | (1u << 3)));
    CHECK_FALSE(o.reads_acc);
    o = upper_regs(u_t1(U::ADDi, XYZW, 1, 2, 0));
    CHECK(o.vf_read == (1u << 2));
    o = upper_regs(u_bc(U::MADDbc, XYZW, 1, 1, 4, 5));
    CHECK(o.vf_read == ((1u << 4) | (1u << 5)));
    CHECK(o.reads_acc);
    o = upper_regs(u_t3(U::MSUBAq, XYZW, 6, 0));
    CHECK(o.vf_read == (1u << 6));
    CHECK(o.reads_acc);
    o = upper_regs(u_t1(U::OPMSUB, XYZ, 1, 7, 8));
    CHECK(o.reads_acc);
    CHECK(o.vf_read == ((1u << 7) | (1u << 8)));
    o = upper_regs(u_t3(U::CLIP, XYZ, 9, 10));
    CHECK(o.vf_read == ((1u << 9) | (1u << 10)));
    o = upper_regs(u_t3(U::FTOI4, XYZW, 11, 12));
    CHECK(o.vf_read == (1u << 11));
    // vf0 never stalls.
    CHECK(upper_regs(u_t1(U::ADD, XYZW, 1, 0, 0)).vf_read == 0);
}

TEST_CASE("VU ops: lower_regs reports VF reads (SQ*, MOVE, MR32, MTIR, FDIV, R, EFU)") {
    CHECK(lower_regs(l_t7(L::SQ, XYZW, 5, 1, 0)).vf_read == (1u << 5));
    CHECK(lower_regs(l_t7(L::LQ, XYZW, 1, 5, 0)).vf_read == 0);
    CHECK(lower_regs(l_t3(L::SQI, XYZW, 6, 1)).vf_read == (1u << 6));
    CHECK(lower_regs(l_t3(L::SQD, XYZW, 7, 1)).vf_read == (1u << 7));
    CHECK(lower_regs(l_t3(L::MOVE, XYZW, 8, 9)).vf_read == (1u << 8));
    CHECK(lower_regs(l_t3(L::MR32, XYZW, 8, 9)).vf_read == (1u << 8));
    CHECK(lower_regs(l_t4(L::MTIR, 0, 3, 0, 1)).vf_read == (1u << 3));
    CHECK(lower_regs(l_t4(L::DIV, 0, 3, 1, 4)).vf_read == ((1u << 3) | (1u << 4)));
    CHECK(lower_regs(l_t4(L::RSQRT, 0, 3, 1, 4)).vf_read == ((1u << 3) | (1u << 4)));
    CHECK(lower_regs(l_t4(L::SQRT, 0, 0, 1, 4)).vf_read == (1u << 4));
    CHECK(lower_regs(l_t4(L::RINIT, 0, 12, 0, 0)).vf_read == (1u << 12));
    CHECK(lower_regs(l_t4(L::ESIN, 2, 13, 0, 0)).vf_read == (1u << 13));
    CHECK(lower_regs(l_t3(L::ELENG, XYZ, 14, 0)).vf_read == (1u << 14));
    CHECK(lower_regs(l_t1(L::IADD, 1, 2, 3)).vf_read == 0);
    CHECK(lower_regs(l_t3(L::MFIR, XYZW, 2, 3)).vf_read == 0);
}

TEST_CASE("VU ops: malformed lower encodings are invalid") {
    Fx f;
    CHECK(f.lo(0x80000033u).invalid);                 // special op6 0x33
    CHECK(f.lo(l_t3(0x0FC, 0, 0, 0)).invalid);
    CHECK(f.lo(0x06u << 25).invalid);   // op7 0x06
    CHECK(f.lo(0x3Fu << 25).invalid);   // op7 0x3F
    CHECK(f.lo(0x41u << 25).invalid);   // bit 31 set, not the special group
    CHECK(f.lo(0x7Fu << 25).invalid);
}

// ============================================================================
// Integer ops
// ============================================================================

TEST_CASE("VU ops: IADD / ISUB / IAND / IOR wrap at 16 bits, vi0 writes dropped") {
    Fx f;
    f.r.vi[2] = 0xFFFF;
    f.r.vi[3] = 0x0002;
    LowerOut o = f.lo(l_t1(L::IADD, 1, 2, 3));
    CHECK(vi_out(o, 1, 0x0001));
    CHECK(only_vi(o));
    o = f.lo(l_t1(L::ISUB, 1, 3, 2));
    CHECK(vi_out(o, 1, 0x0003));
    f.r.vi[2] = 0xDEAD;
    f.r.vi[3] = 0x0F0F;
    CHECK(vi_out(f.lo(l_t1(L::IAND, 4, 2, 3)), 4, 0x0E0D));
    CHECK(vi_out(f.lo(l_t1(L::IOR, 5, 2, 3)), 5, 0xDFAF));
    // Destination vi0: no write (integer.expected "iadd -> $0: 0000").
    CHECK_FALSE(f.lo(l_t1(L::IADD, 0, 2, 3)).vi_write);
    CHECK_FALSE(f.lo(l_t1(L::IOR, 0, 2, 3)).vi_write);
    // Register-file untouched (the core commits).
    CHECK(f.r.vi[1] == 0);
    CHECK(dis_l(l_t1(L::IADD, 1, 2, 3)) == "iadd vi1, vi2, vi3");
}

TEST_CASE("VU ops: IADDI (signed imm5), IADDIU / ISUBIU (imm15)") {
    Fx f;
    f.r.vi[2] = 1233;
    CHECK(vi_out(f.lo(l_iaddi(1, 2, 1)), 1, 1234));
    CHECK(vi_out(f.lo(l_iaddi(1, 0, 15)), 1, 15));
    CHECK(vi_out(f.lo(l_iaddi(1, 0, -16)), 1, 0xFFF0));
    CHECK(vi_out(f.lo(l_iaddi(1, 0, -1)), 1, 0xFFFF));
    CHECK_FALSE(f.lo(l_iaddi(0, 2, 7)).vi_write);
    f.r.vi[2] = 0xFFFF;
    CHECK(vi_out(f.lo(l_t8(L::IADDIU, 2, 1, 0x7FFF)), 1, 0x7FFE));
    CHECK(vi_out(f.lo(l_t8(L::IADDIU, 0, 1, 0x1337)), 1, 0x1337));
    // WrSetIntegerRegister(0x8000): IADDI -1 then ISUBIU 0x7FFF.
    f.r.vi[1] = 0xFFFF;
    CHECK(vi_out(f.lo(l_t8(L::ISUBIU, 1, 1, 0x7FFF)), 1, 0x8000));
    CHECK(vi_out(f.lo(l_t8(L::ISUBIU, 0, 3, 1)), 3, 0xFFFF));
    CHECK(dis_l(l_iaddi(1, 2, -3)) == "iaddi vi1, vi2, -3");
    CHECK(dis_l(l_t8(L::IADDIU, 2, 1, 0x7FFF)) == "iaddiu vi1, vi2, 0x7fff");
}

// ============================================================================
// Branches
// ============================================================================

TEST_CASE("VU ops: B / BAL targets and link are pair indices") {
    Fx f;
    f.vu.pc_ = 10;
    LowerOut o = f.lo(l_t7(L::B, 0, 0, 0, 5));
    CHECK(o.branch);
    CHECK(o.target == 16);
    CHECK_FALSE(o.vi_write);
    o = f.lo(l_t7(L::B, 0, 0, 0, -3));
    CHECK(o.target == 8);
    o = f.lo(l_t7(L::BAL, 0, 0, 15, 2));
    CHECK(o.branch);
    CHECK(o.target == 13);
    CHECK(vi_out(o, 15, 12));
    CHECK(dis_l(l_t7(L::BAL, 0, 0, 15, 2)) == "bal vi15, +2");
}

TEST_CASE("VU ops: JR / JALR (branch.expected: target read before link)") {
    Fx f;
    f.vu.pc_ = 2;
    f.r.vi[1] = 6;
    LowerOut o = f.lo(l_t7(L::JR, 0, 1, 0, 0));
    CHECK(o.branch);
    CHECK(o.target == 6);
    // JALR vi2, vi1 (different regs): jump to 6, link 4.
    o = f.lo(l_t7(L::JALR, 0, 1, 2, 0));
    CHECK(o.target == 6);
    CHECK(vi_out(o, 2, 4));
    // JALR vi1, vi1: jumps to the old vi1 (6), vi1 becomes 4.
    o = f.lo(l_t7(L::JALR, 0, 1, 1, 0));
    CHECK(o.target == 6);
    CHECK(vi_out(o, 1, 4));
}

TEST_CASE("VU ops: IBEQ / IBNE / IBLTZ / IBGTZ / IBLEZ / IBGEZ conditions (signed 16-bit)") {
    Fx f;
    f.vu.pc_ = 100;
    f.r.vi[1] = 5;
    f.r.vi[2] = 5;
    f.r.vi[3] = 0x8000;  // negative
    const auto taken = [&](u32 op, u32 s, u32 t) {
        const LowerOut o = f.lo(l_t7(op, 0, s, t, -4));
        if (o.branch) CHECK(o.target == 97);
        CHECK_FALSE(o.vi_write);
        return o.branch;
    };
    CHECK(taken(L::IBEQ, 1, 2));
    CHECK_FALSE(taken(L::IBEQ, 1, 3));
    CHECK(taken(L::IBNE, 1, 3));
    CHECK_FALSE(taken(L::IBNE, 1, 2));
    CHECK(taken(L::IBLTZ, 3, 0));
    CHECK_FALSE(taken(L::IBLTZ, 0, 0));
    CHECK_FALSE(taken(L::IBLTZ, 1, 0));
    CHECK(taken(L::IBGTZ, 1, 0));
    CHECK_FALSE(taken(L::IBGTZ, 0, 0));
    CHECK_FALSE(taken(L::IBGTZ, 3, 0));
    CHECK(taken(L::IBLEZ, 0, 0));
    CHECK(taken(L::IBLEZ, 3, 0));
    CHECK_FALSE(taken(L::IBLEZ, 1, 0));
    CHECK(taken(L::IBGEZ, 0, 0));
    CHECK(taken(L::IBGEZ, 1, 0));
    CHECK_FALSE(taken(L::IBGEZ, 3, 0));
    CHECK(dis_l(l_t7(L::IBNE, 0, 1, 3, -4)) == "ibne vi3, vi1, -4");
}

// ============================================================================
// Loads / stores / moves
// ============================================================================

TEST_CASE("VU ops: LQ / SQ with imm11 offsets and dest masks") {
    Fx f;
    for (unsigned c = 0; c < 4; ++c) f.set_word(0x12, c, 0x100u + c);
    f.r.vi[5] = 0x10;
    LowerOut o = f.lo(l_t7(L::LQ, X | Z, 5, 7, 2));
    CHECK(vf_out(o, 7, X | Z, 0x100, 0x101, 0x102, 0x103));
    CHECK_FALSE(o.vi_write);
    CHECK(f.r.vf[7].w[0] == 0);  // not committed by exec_lower
    // Negative offset.
    f.r.vi[5] = 0x14;
    o = f.lo(l_t7(L::LQ, XYZW, 5, 7, -2));
    CHECK(vf_out(o, 7, XYZW, 0x100, 0x101, 0x102, 0x103));
    // LQ to vf0: dropped.
    CHECK_FALSE(f.lo(l_t7(L::LQ, XYZW, 5, 0, -2)).vf_write);
    // SQ vf3.yw -> (vi6 + 1)
    f.vf(3, ONE, TWO, THREE, FOUR);
    f.r.vi[6] = 0x20;
    o = f.lo(l_t7(L::SQ, Y | W, 3, 6, 1));
    CHECK_FALSE(o.vf_write);
    CHECK(f.word(0x21, 0) == 0);
    CHECK(f.word(0x21, 1) == TWO);
    CHECK(f.word(0x21, 2) == 0);
    CHECK(f.word(0x21, 3) == FOUR);
    // SQ vf0 stores the constant.
    f.lo(l_t7(L::SQ, XYZW, 0, 0, 0x30));
    CHECK(f.word(0x30, 3) == ONE);
    CHECK(dis_l(l_t7(L::LQ, X | Z, 5, 7, 2)) == "lq.xz vf7, 2(vi5)");
    CHECK(dis_l(l_t7(L::SQ, Y | W, 3, 6, 1)) == "sq.yw vf3, 1(vi6)");
}

TEST_CASE("VU ops: LQI / LQD / SQI / SQD post-increment and pre-decrement") {
    Fx f;
    for (unsigned c = 0; c < 4; ++c) {
        f.set_word(0x40, c, 0xA0u + c);
        f.set_word(0x3F, c, 0xB0u + c);
    }
    f.r.vi[2] = 0x40;
    LowerOut o = f.lo(l_t3(L::LQI, XYZW, 2, 9));
    CHECK(vf_out(o, 9, XYZW, 0xA0, 0xA1, 0xA2, 0xA3));
    CHECK(vi_out(o, 2, 0x41));
    o = f.lo(l_t3(L::LQD, Y, 2, 9));
    CHECK(vf_out(o, 9, Y, 0xB0, 0xB1, 0xB2, 0xB3));
    CHECK(vi_out(o, 2, 0x3F));
    // vi0 base: address 0, no increment.
    o = f.lo(l_t3(L::LQI, XYZW, 0, 9));
    CHECK(o.vf_write);
    CHECK_FALSE(o.vi_write);
    f.vf(4, ONE, TWO, THREE, FOUR);
    f.r.vi[3] = 0x50;
    o = f.lo(l_t3(L::SQI, X | W, 4, 3));
    CHECK(vi_out(o, 3, 0x51));
    CHECK(f.word(0x50, 0) == ONE);
    CHECK(f.word(0x50, 1) == 0);
    CHECK(f.word(0x50, 3) == FOUR);
    o = f.lo(l_t3(L::SQD, XYZW, 4, 3));
    CHECK(vi_out(o, 3, 0x4F));
    CHECK(f.word(0x4F, 2) == THREE);
    // SQD from vi 0 wraps to 0xFFFF (store_q applies the unit wrap).
    f.r.vi[3] = 0;
    o = f.lo(l_t3(L::SQD, XYZW, 4, 3));
    CHECK(vi_out(o, 3, 0xFFFF));
    CHECK(dis_l(l_t3(L::LQI, XYZW, 2, 9)) == "lqi.xyzw vf9, (vi2++)");
    CHECK(dis_l(l_t3(L::SQD, XYZW, 4, 3)) == "sqd.xyzw vf4, (--vi3)");
}

TEST_CASE("VU ops: ILW / ISW / ILWR / ISWR (low 16 bits, first dest lane)") {
    Fx f;
    f.set_word(0x10, 0, 0x12345678u);
    f.set_word(0x10, 1, 0xFFFF8001u);
    f.set_word(0x10, 2, 0x0000BEEFu);
    f.r.vi[4] = 0x0F;
    CHECK(vi_out(f.lo(l_t7(L::ILW, X, 4, 1, 1)), 1, 0x5678));
    CHECK(vi_out(f.lo(l_t7(L::ILW, Y, 4, 1, 1)), 1, 0x8001));
    CHECK(vi_out(f.lo(l_t7(L::ILW, Z | W, 4, 1, 1)), 1, 0xBEEF));
    f.r.vi[4] = 0x10;
    CHECK(vi_out(f.lo(l_t3(L::ILWR, Y, 4, 2)), 2, 0x8001));
    f.r.vi[5] = 0xCAFE;
    f.lo(l_t7(L::ISW, X | Z, 4, 5, 2));
    CHECK(f.word(0x12, 0) == 0xCAFEu);
    CHECK(f.word(0x12, 1) == 0);
    CHECK(f.word(0x12, 2) == 0xCAFEu);
    f.lo(l_t3(L::ISWR, XYZW, 4, 5));
    for (unsigned c = 0; c < 4; ++c) CHECK(f.word(0x10, c) == 0xCAFEu);
    CHECK(dis_l(l_t7(L::ILW, X, 4, 1, 1)) == "ilw.x vi1, 1(vi4)");
}

TEST_CASE("VU ops: MOVE / MR32 / MFIR / MTIR / MFP") {
    Fx f;
    f.vf(2, ONE, TWO, THREE, FOUR);
    CHECK(vf_out(f.lo(l_t3(L::MOVE, X | W, 2, 5)), 5, X | W, ONE, TWO, THREE, FOUR));
    CHECK(vf_out(f.lo(l_t3(L::MR32, XYZW, 2, 5)), 5, XYZW, TWO, THREE, FOUR, ONE));
    // MOVE from vf0 reads the constant.
    CHECK(vf_out(f.lo(l_t3(L::MOVE, XYZW, 0, 5)), 5, XYZW, 0, 0, 0, ONE));
    f.r.vi[3] = 0xFFFE;
    CHECK(vf_out(f.lo(l_t3(L::MFIR, Y, 3, 6)), 6, Y, 0xFFFFFFFEu, 0xFFFFFFFEu, 0xFFFFFFFEu, 0xFFFFFFFEu));
    f.r.vi[3] = 0x7FFF;
    CHECK(vf_out(f.lo(l_t3(L::MFIR, XYZW, 3, 6)), 6, XYZW, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF));
    f.vf(4, 0x11112222u, 0x33334444u, 0x5555AAAAu, 0x77778888u);
    CHECK(vi_out(f.lo(l_t4(L::MTIR, 2, 4, 0, 7)), 7, 0xAAAA));
    CHECK(vi_out(f.lo(l_t4(L::MTIR, 0, 4, 0, 7)), 7, 0x2222));
    f.r.p = HALF;
    f.vu.p_ = Vu::Pending{};
    CHECK(vf_out(f.lo(l_t3(L::MFP, Z, 0, 8)), 8, Z, HALF, HALF, HALF, HALF));
    CHECK(dis_l(l_t3(L::MR32, XYZW, 2, 5)) == "mr32.xyzw vf5, vf2");
    CHECK(dis_l(l_t4(L::MTIR, 2, 4, 0, 7)) == "mtir vi7, vf4z");
}

// ============================================================================
// XGKICK / XTOP / XITOP / WAITQ / WAITP
// ============================================================================

TEST_CASE("VU ops: XGKICK (VU1 only), XTOP / XITOP, WAITQ / WAITP") {
    Fx f;
    f.r.vi[9] = 0x123;
    LowerOut o = f.lo(l_t3(L::XGKICK, 0, 9, 0));
    CHECK(o.xgkick);
    CHECK(o.xgkick_qaddr == 0x123);
    CHECK_FALSE(o.invalid);
    f.vu.set_vif_tops(0x2A0, 0x155);
    CHECK(vi_out(f.lo(l_t3(L::XTOP, 0, 0, 4)), 4, 0x2A0));
    CHECK(vi_out(f.lo(l_t3(L::XITOP, 0, 0, 4)), 4, 0x155));
    o = f.lo(l_t3(L::WAITQ, 0, 0, 0));
    CHECK(o.wait_q);
    CHECK_FALSE(o.wait_p);
    o = f.lo(l_t3(L::WAITP, 0, 0, 0));
    CHECK(o.wait_p);
    CHECK_FALSE(o.invalid);
    Fx f0(0);
    o = f0.lo(l_t3(L::XGKICK, 0, 9, 0));
    CHECK(o.invalid);
    CHECK_FALSE(o.xgkick);
    CHECK(dis_l(l_t3(L::XGKICK, 0, 9, 0)) == "xgkick vi9");
}

// ============================================================================
// FDIV
// ============================================================================

TEST_CASE("VU ops: DIV / SQRT / RSQRT start a pending Q with status bits and latency") {
    Fx f;
    f.vf(1, SIX, THREE, 0, FOUR);
    f.vf(2, TWO, 0, FOUR, 0x80000000u);
    f.r.q = 0x12345678u;
    f.r.status = 0xFFF;
    LowerOut o = f.lo(l_t4(L::DIV, 0, 1, 0, 2));  // 6 / 2
    CHECK(o.q_start);
    CHECK(o.q_value == THREE);
    CHECK(o.q_status == 0);
    CHECK(o.q_latency == kDivLatency);
    CHECK(f.r.q == 0x12345678u);   // not committed
    CHECK(f.r.status == 0xFFF);
    o = f.lo(l_t4(L::DIV, 1, 1, 1, 2));  // 3 / 0 -> +MAX, D
    CHECK(o.q_value == MAX);
    CHECK(o.q_status == stat::D);
    o = f.lo(l_t4(L::DIV, 1, 2, 1, 2));  // 0 / 0 -> I
    CHECK(o.q_status == stat::I);
    o = f.lo(l_t4(L::SQRT, 0, 0, 2, 2));  // sqrt(4)
    CHECK(o.q_value == TWO);
    CHECK(o.q_status == 0);
    CHECK(o.q_latency == kSqrtLatency);
    f.vf(3, 0xC0800000u, 0, 0, 0);
    o = f.lo(l_t4(L::SQRT, 0, 0, 0, 3));  // sqrt(-4) = 2, I
    CHECK(o.q_value == TWO);
    CHECK(o.q_status == stat::I);
    o = f.lo(l_t4(L::RSQRT, 3, 1, 2, 2));  // 4 / sqrt(4) = 2
    CHECK(o.q_value == TWO);
    CHECK(o.q_latency == kRsqrtLatency);
    o = f.lo(l_t4(L::RSQRT, 3, 1, 1, 2));  // 4 / sqrt(0) -> MAX, D
    CHECK(o.q_value == MAX);
    CHECK(o.q_status == stat::D);
    CHECK(dis_l(l_t4(L::DIV, 1, 1, 1, 2)) == "div q, vf1y, vf2y");
}

// ============================================================================
// Flag ops
// ============================================================================

TEST_CASE("VU ops: FSAND / FSEQ / FSOR / FSSET") {
    Fx f;
    f.flags(0, 0x0C3, 0);
    CHECK(vi_out(f.lo(l_t8(L::FSAND, 0, 1, 0x0FF)), 1, 0x0C3));
    CHECK(vi_out(f.lo(l_t8(L::FSAND, 0, 1, 0x002)), 1, 0x002));
    CHECK(vi_out(f.lo(l_t8(L::FSOR, 0, 1, 0x800)), 1, 0x8C3));
    CHECK(vi_out(f.lo(l_t8(L::FSOR, 0, 1, 0)), 1, 0x0C3));  // the test runner's status read
    CHECK(vi_out(f.lo(l_t8(L::FSEQ, 0, 1, 0x0C3)), 1, 1));
    CHECK(vi_out(f.lo(l_t8(L::FSEQ, 0, 1, 0x0C2)), 1, 0));
    const LowerOut o = f.lo(l_t8(L::FSSET, 0, 0, 0xFFF));
    CHECK(o.status_write);
    CHECK(o.status_value == 0xFC0);
    CHECK_FALSE(o.vi_write);
    CHECK(dis_l(l_t8(L::FSAND, 0, 1, 0x0FF)) == "fsand vi1, 0x0ff");
}

TEST_CASE("VU ops: FMAND / FMEQ / FMOR") {
    Fx f;
    f.flags(0x8421, 0, 0);
    f.r.vi[2] = 0x00FF;
    CHECK(vi_out(f.lo(l_t8(L::FMAND, 2, 1, 0)), 1, 0x0021));
    CHECK(vi_out(f.lo(l_t8(L::FMOR, 2, 1, 0)), 1, 0x84FF));
    CHECK(vi_out(f.lo(l_t8(L::FMOR, 0, 1, 0)), 1, 0x8421));  // the test runner's MAC read
    CHECK(vi_out(f.lo(l_t8(L::FMEQ, 2, 1, 0)), 1, 0));
    f.r.vi[2] = 0x8421;
    CHECK(vi_out(f.lo(l_t8(L::FMEQ, 2, 1, 0)), 1, 1));
}

TEST_CASE("VU ops: FCAND / FCEQ / FCOR / FCSET / FCGET") {
    Fx f;
    f.flags(0, 0, 0x00F0F0);
    CHECK(vi_out(f.lo(l_t9(L::FCAND, 0x000010)), 1, 1));
    CHECK(vi_out(f.lo(l_t9(L::FCAND, 0x000101)), 1, 0));
    CHECK(vi_out(f.lo(l_t9(L::FCEQ, 0x00F0F0)), 1, 1));
    CHECK(vi_out(f.lo(l_t9(L::FCEQ, 0x00F0F1)), 1, 0));
    CHECK(vi_out(f.lo(l_t9(L::FCOR, 0xFF0F0F)), 1, 1));
    CHECK(vi_out(f.lo(l_t9(L::FCOR, 0xFF0F0E)), 1, 0));
    CHECK(vi_out(f.lo(l_t8(L::FCGET, 0, 3, 0)), 3, 0x0F0));
    const LowerOut o = f.lo(l_t9(L::FCSET, 0xABCDEF));
    CHECK(o.clip_write);
    CHECK(o.clip_value == 0xABCDEF);
    CHECK_FALSE(o.vi_write);
    CHECK(dis_l(l_t9(L::FCSET, 0xABCDEF)) == "fcset 0xabcdef");
}

// ============================================================================
// R register
// ============================================================================

TEST_CASE("VU ops: RINIT / RGET / RXOR / RNEXT (random.expected rows)") {
    Fx f;
    f.vf(16, 0x01234567u, 0x89ABCDEFu, 0xFEDCBA98u, 0x76543210u);
    LowerOut o = f.lo(l_t4(L::RINIT, 0, 16, 0, 0));
    CHECK(o.r_write);
    CHECK(o.r_value == 0x234567u);
    CHECK_FALSE(o.vf_write);
    f.r.r = 0x234567u;
    CHECK(vf_out(f.lo(l_t3(L::RGET, XYZW, 0, 1)), 1, XYZW, 0x3FA34567u, 0x3FA34567u, 0x3FA34567u, 0x3FA34567u));
    // RXOR: R = 0x234567 ^ 0x89ABCDEF mantissa -> 0x3f888888.
    o = f.lo(l_t4(L::RXOR, 1, 16, 0, 0));
    CHECK(o.r_write);
    CHECK(o.r_value == 0x088888u);
    // RNEXT from 0x7FFFFF: 3ffffffe (and R advances).
    f.r.r = 0x7FFFFFu;
    o = f.lo(l_t3(L::RNEXT, XYZW, 0, 2));
    CHECK(o.r_write);
    CHECK(o.r_value == 0x7FFFFEu);
    CHECK(vf_out(o, 2, XYZW, 0x3FFFFFFEu, 0x3FFFFFFEu, 0x3FFFFFFEu, 0x3FFFFFFEu));
    CHECK(f.r.r == 0x7FFFFFu);  // not committed
    CHECK(dis_l(l_t4(L::RINIT, 0, 16, 0, 0)) == "rinit r, vf16x");
}

// ============================================================================
// Upper FMAC
// ============================================================================

TEST_CASE("VU ops: ADD / SUB / MUL plain, bc, i and q forms with dest masks") {
    Fx f;
    f.vf(1, ONE, TWO, THREE, FOUR);
    f.vf(2, TWO, TWO, ONE, HALF);
    UpperOut o = f.up(u_t1(U::ADD, XYZW, 3, 1, 2));
    CHECK(f.vf_is(3, THREE, FOUR, FOUR, 0x40900000u));
    CHECK(o.vf_written == 3);
    CHECK(o.flags_written);
    f.up(u_t1(U::SUB, X | Y, 4, 1, 2));
    CHECK(f.vf_is(4, NEGONE, 0, 0, 0));
    CHECK(f.r.mac == (mac::s_bit(0) | mac::z_bit(1)));
    f.up(u_t1(U::MUL, XYZW, 5, 1, 2));
    CHECK(f.vf_is(5, TWO, FOUR, THREE, TWO));
    // bc: vf6 = vf1 * vf2.w (0.5)
    f.up(u_bc(U::MULbc, XYZW, 3, 6, 1, 2));
    CHECK(f.vf_is(6, HALF, ONE, 0x3FC00000u, TWO));
    f.up(u_bc(U::ADDbc, Z, 0, 6, 1, 2));  // z = 3 + 2
    CHECK(f.r.vf[6].w[2] == FIVE);
    f.up(u_bc(U::SUBbc, W, 2, 6, 1, 2));  // w = 4 - 1
    CHECK(f.r.vf[6].w[3] == THREE);
    // i / q forms.
    f.r.i = TWO;
    f.up(u_t1(U::MULi, XYZW, 7, 1, 0));
    CHECK(f.vf_is(7, TWO, FOUR, SIX, 0x41000000u));
    f.up(u_t1(U::ADDi, X, 7, 1, 0));
    CHECK(f.r.vf[7].w[0] == THREE);
    f.up(u_t1(U::SUBi, Y, 7, 1, 0));
    CHECK(f.r.vf[7].w[1] == 0);
    f.r.q = HALF;
    f.vu.q_ = Vu::Pending{};
    f.up(u_t1(U::MULq, XYZW, 8, 1, 0));
    CHECK(f.vf_is(8, HALF, ONE, 0x3FC00000u, TWO));
    f.up(u_t1(U::ADDq, X, 8, 1, 0));
    CHECK(f.r.vf[8].w[0] == 0x3FC00000u);
    f.up(u_t1(U::SUBq, Y, 8, 1, 0));
    CHECK(f.r.vf[8].w[1] == 0x3FC00000u);
    // fd = vf0: nothing written but flags still update.
    o = f.up(u_t1(U::ADD, XYZW, 0, 1, 2));
    CHECK(o.vf_written == -1);
    CHECK(o.flags_written);
    CHECK(f.vf_is(0, 0, 0, 0, ONE));  // vf0 untouched
    CHECK(dis_u(u_t1(U::ADD, XYZW, 3, 1, 2)) == "add.xyzw vf3, vf1, vf2");
    CHECK(dis_u(u_bc(U::MULbc, XYZW, 3, 6, 1, 2)) == "mulw.xyzw vf6, vf1, vf2w");
    CHECK(dis_u(u_t1(U::MULi, XYZW, 7, 1, 0)) == "muli.xyzw vf7, vf1, i");
}

TEST_CASE("VU ops: MADD / MSUB forms read ACC; A forms write ACC") {
    Fx f;
    f.vf(1, ONE, TWO, THREE, FOUR);
    f.vf(2, TWO, TWO, TWO, TWO);
    UpperOut o = f.up(u_t3(U::MULA, XYZW, 1, 2));  // acc = 2,4,6,8
    CHECK(o.acc_written);
    CHECK(o.vf_written == -1);
    CHECK(o.flags_written);
    CHECK(f.r.acc.w[3] == 0x41000000u);
    f.up(u_t1(U::MADD, XYZW, 3, 1, 2));  // 2+2, 4+4, 6+6, 8+8
    CHECK(f.vf_is(3, FOUR, 0x41000000u, 0x41400000u, 0x41800000u));
    f.up(u_t1(U::MSUB, XYZW, 3, 1, 2));
    CHECK(f.vf_is(3, 0, 0, 0, 0));
    CHECK(f.r.mac == 0x000F);
    f.up(u_t3(U::ADDA, XYZW, 1, 2));  // acc = 3,4,5,6
    CHECK(f.r.acc.w[0] == THREE);
    f.up(u_t3(U::SUBA, X, 1, 2));
    CHECK(f.r.acc.w[0] == NEGONE);
    f.up(u_t3(U::MADDA, X, 1, 2));  // -1 + 2
    CHECK(f.r.acc.w[0] == ONE);
    f.up(u_t3(U::MSUBA, X, 1, 2));  // 1 - 2
    CHECK(f.r.acc.w[0] == NEGONE);
    // bc ACC forms (ft.x = 2).
    f.up(u_t2(U::MULAbc, XYZW, 0, 1, 2));
    CHECK(f.r.acc.w[1] == FOUR);
    f.up(u_t2(U::ADDAbc, Y, 0, 1, 2));
    CHECK(f.r.acc.w[1] == FOUR);
    f.up(u_t2(U::SUBAbc, Y, 0, 1, 2));
    CHECK(f.r.acc.w[1] == 0);
    f.up(u_t2(U::MADDAbc, Y, 0, 1, 2));  // 0 + 2*2
    CHECK(f.r.acc.w[1] == FOUR);
    f.up(u_t2(U::MSUBAbc, Y, 0, 1, 2));  // 4 - 4
    CHECK(f.r.acc.w[1] == 0);
    f.up(u_bc(U::MADDbc, Z, 0, 4, 1, 2));  // acc.z(6) + 3*2
    CHECK(f.r.vf[4].w[2] == 0x41400000u);
    f.up(u_bc(U::MSUBbc, Z, 0, 4, 1, 2));
    CHECK(f.r.vf[4].w[2] == 0);
    // i / q ACC and MADD/MSUB forms.
    f.r.i = TWO;
    f.r.q = HALF;
    f.vu.q_ = Vu::Pending{};
    f.up(u_t3(U::MULAi, X, 1, 0));
    CHECK(f.r.acc.w[0] == TWO);
    f.up(u_t3(U::ADDAi, X, 1, 0));
    CHECK(f.r.acc.w[0] == THREE);
    f.up(u_t3(U::SUBAi, X, 1, 0));
    CHECK(f.r.acc.w[0] == NEGONE);
    f.up(u_t3(U::MADDAi, X, 1, 0));  // -1 + 2
    CHECK(f.r.acc.w[0] == ONE);
    f.up(u_t3(U::MSUBAi, X, 1, 0));  // 1 - 2
    CHECK(f.r.acc.w[0] == NEGONE);
    f.up(u_t3(U::MULAq, X, 1, 0));
    CHECK(f.r.acc.w[0] == HALF);
    f.up(u_t3(U::ADDAq, X, 1, 0));
    CHECK(f.r.acc.w[0] == 0x3FC00000u);
    f.up(u_t3(U::SUBAq, X, 1, 0));
    CHECK(f.r.acc.w[0] == HALF);
    f.up(u_t3(U::MADDAq, X, 1, 0));  // 0.5 + 0.5
    CHECK(f.r.acc.w[0] == ONE);
    f.up(u_t3(U::MSUBAq, X, 1, 0));  // 1 - 0.5
    CHECK(f.r.acc.w[0] == HALF);
    f.up(u_t1(U::MADDi, X, 5, 1, 0));  // 0.5 + 2
    CHECK(f.r.vf[5].w[0] == 0x40200000u);
    f.up(u_t1(U::MSUBi, X, 5, 1, 0));  // 0.5 - 2
    CHECK(f.r.vf[5].w[0] == 0xBFC00000u);
    f.up(u_t1(U::MADDq, X, 5, 1, 0));  // 0.5 + 0.5
    CHECK(f.r.vf[5].w[0] == ONE);
    f.up(u_t1(U::MSUBq, X, 5, 1, 0));  // 0.5 - 0.5
    CHECK(f.r.vf[5].w[0] == 0);
    CHECK(dis_u(u_t3(U::MADDA, XYZW, 1, 2)) == "madda.xyzw acc, vf1, vf2");
    CHECK(dis_u(u_t2(U::MULAbc, XYZW, 0, 1, 2)) == "mulax.xyzw acc, vf1, vf2x");
}

TEST_CASE("VU ops: Q forms read q_visible, not a pending Q") {
    Fx f;
    f.vf(1, ONE, ONE, ONE, ONE);
    f.r.q = TWO;
    f.vu.q_ = Vu::Pending{};
    f.up(u_t1(U::MULq, X, 2, 1, 0));
    CHECK(f.r.vf[2].w[0] == f.vu.q_visible());
    CHECK(f.r.vf[2].w[0] == TWO);
}

TEST_CASE("VU ops: MAX / MINI (+bc, i) and ABS do not touch flags") {
    Fx f;
    f.vf(1, ONE, NEGTWO, 0x80000000u, FOUR);
    f.vf(2, TWO, NEGONE, 0, THREE);
    f.r.mac = 0x1234;
    f.r.status = 0x0AB;
    UpperOut o = f.up(u_t1(U::MAX, XYZW, 3, 1, 2));
    CHECK(f.vf_is(3, TWO, NEGONE, 0, FOUR));
    CHECK_FALSE(o.flags_written);
    CHECK(o.vf_written == 3);
    f.up(u_t1(U::MINI, XYZW, 3, 1, 2));
    CHECK(f.vf_is(3, ONE, NEGTWO, 0x80000000u, THREE));
    f.up(u_bc(U::MAXbc, XYZW, 0, 4, 1, 2));  // vs 2
    CHECK(f.vf_is(4, TWO, TWO, TWO, FOUR));
    f.up(u_bc(U::MINIbc, XYZW, 1, 4, 1, 2));  // vs -1
    CHECK(f.vf_is(4, NEGONE, NEGTWO, NEGONE, NEGONE));
    f.r.i = HALF;
    f.up(u_t1(U::MAXi, XYZW, 5, 1, 0));
    CHECK(f.vf_is(5, ONE, HALF, HALF, FOUR));
    f.up(u_t1(U::MINIi, XYZW, 5, 1, 0));
    CHECK(f.vf_is(5, HALF, NEGTWO, 0x80000000u, HALF));
    o = f.up(u_t3(U::ABS, X | Y | Z, 1, 6));
    CHECK(f.vf_is(6, ONE, TWO, 0, 0));
    CHECK(o.vf_written == 6);
    CHECK(f.r.mac == 0x1234);
    CHECK(f.r.status == 0x0AB);
    CHECK(dis_u(u_t3(U::ABS, XYZ, 1, 6)) == "abs.xyz vf6, vf1");
}

TEST_CASE("VU ops: OPMULA / OPMSUB cross product (dest ignored)") {
    Fx f;
    f.vf(1, ONE, 0, 0, FOUR);  // x axis
    f.vf(2, 0, ONE, 0, FOUR);  // y axis
    UpperOut o = f.up(u_t3(U::OPMULA, XYZ, 1, 2));
    CHECK(o.acc_written);
    CHECK(o.flags_written);
    // The usual cross-product idiom: opmula acc, a, b; opmsub d, b, a.
    o = f.up(u_t1(U::OPMSUB, XYZ, 3, 2, 1));
    CHECK(o.vf_written == 3);
    // x cross y = z; w untouched.
    CHECK(f.r.vf[3].w[0] == 0);
    CHECK(f.r.vf[3].w[1] == 0);
    CHECK(f.r.vf[3].w[2] == ONE);
    CHECK(f.r.vf[3].w[3] == 0);
    CHECK(dis_u(u_t3(U::OPMULA, XYZ, 1, 2)) == "opmula.xyz acc, vf1, vf2");
}

TEST_CASE("VU ops: ITOF0/4/12/15 and FTOI0/4/12/15 write ft") {
    Fx f;
    f.vf(1, 16, 0xFFFFFFF0u, 4096, 32768);
    f.up(u_t3(U::ITOF0, XYZW, 1, 2));
    CHECK(f.vf_is(2, 0x41800000u, 0xC1800000u, 0x45800000u, 0x47000000u));
    f.up(u_t3(U::ITOF4, X, 1, 3));
    CHECK(f.r.vf[3].w[0] == ONE);
    f.up(u_t3(U::ITOF12, Z, 1, 3));
    CHECK(f.r.vf[3].w[2] == ONE);
    UpperOut o = f.up(u_t3(U::ITOF15, W, 1, 3));
    CHECK(f.r.vf[3].w[3] == ONE);
    CHECK(o.vf_written == 3);
    CHECK_FALSE(o.flags_written);
    f.vf(4, 0x3FC00000u, 0xBFC00000u, MAX, 0xFFFFFFFFu);  // 1.5, -1.5, MAX, -MAX
    f.up(u_t3(U::FTOI0, XYZW, 4, 5));
    CHECK(f.vf_is(5, 1, 0xFFFFFFFFu, 0x7FFFFFFFu, 0x80000000u));
    f.up(u_t3(U::FTOI4, X, 4, 6));
    CHECK(f.r.vf[6].w[0] == 24);
    f.up(u_t3(U::FTOI12, X, 4, 6));
    CHECK(f.r.vf[6].w[0] == 6144);
    f.up(u_t3(U::FTOI15, X, 4, 6));
    CHECK(f.r.vf[6].w[0] == 49152);
    CHECK(dis_u(u_t3(U::FTOI4, X, 4, 6)) == "ftoi4.x vf6, vf4");
}

TEST_CASE("VU ops: CLIP shifts the clip register and reports clip_written") {
    Fx f;
    f.vf(1, TWO, NEGTWO, HALF, 0);
    f.vf(2, 0, 0, 0, NEGONE);  // |w| = 1
    f.r.clip = 0x3F;
    const UpperOut o = f.up(u_t3(U::CLIP, XYZ, 1, 2));
    CHECK(o.clip_written);
    CHECK_FALSE(o.flags_written);
    CHECK(o.vf_written == -1);
    // +x (bit 0), -y (bit 3).
    CHECK(f.r.clip == ((0x3Fu << 6) | 0x09u));
    CHECK(dis_u(u_t3(U::CLIP, XYZ, 1, 2)) == "clipw.xyz vf1, vf2");
}

TEST_CASE("VU ops: invalid upper encodings execute as NOP") {
    Fx f;
    f.vf(1, ONE, ONE, ONE, ONE);
    const VuRegs before = f.r;
    const UpperOut o = f.up(u_t1(0x30, XYZW, 2, 1, 1));
    CHECK(o.vf_written == -1);
    CHECK(std::memcmp(&before, &f.r, sizeof before) == 0);
    f.up(u_t3(0x33C, XYZW, 1, 2));  // unassigned 11-bit op
    CHECK(std::memcmp(&before, &f.r, sizeof before) == 0);
    CHECK(dis_u(u_t1(0x30, XYZW, 2, 1, 1)).rfind("upper?", 0) == 0);
    CHECK(upper_regs(u_t1(0x30, XYZW, 2, 1, 1)).vf_read == 0);
}

// ============================================================================
// EFU
// ============================================================================

namespace {

struct EfuRow {
    u32 x, y, z, w;
    u32 p;
};

/// Runs one EFU op on VU1 with vf1 = (x, y, z, w), scalar forms on the z
/// lane (efu.cpp uses FIELD_Z), and returns the P value.
u32 efu_p(u32 op11, bool scalar, const EfuRow& row, unsigned* latency = nullptr) {
    Fx f;
    f.vf(1, row.x, row.y, row.z, row.w);
    const u32 w = scalar ? l_t4(op11, 2, 1, 0, 0) : l_t3(op11, XYZW, 1, 0);
    LowerOut o{};
    exec_lower(f.vu, w, o);
    CHECK(o.p_start);
    CHECK_FALSE(o.invalid);
    if (latency) *latency = o.p_latency;
    return o.p_value;
}

}  // namespace

TEST_CASE("VU ops: EFU ops are VU1 only, report latencies from ps2tek") {
    Fx f0(0);
    f0.vf(1, ONE, ONE, ONE, ONE);
    CHECK(f0.lo(l_t4(L::ESQRT, 0, 1, 0, 0)).invalid);
    CHECK_FALSE(f0.lo(l_t4(L::ESQRT, 0, 1, 0, 0)).p_start);
    const EfuRow one{ONE, ONE, ONE, ONE, 0};
    unsigned lat = 0;
    efu_p(L::EATAN, true, one, &lat);
    CHECK(lat == 54);
    efu_p(L::EATANxy, false, one, &lat);
    CHECK(lat == 54);
    efu_p(L::EATANxz, false, one, &lat);
    CHECK(lat == 54);
    efu_p(L::EEXP, true, one, &lat);
    CHECK(lat == 44);
    efu_p(L::ELENG, false, one, &lat);
    CHECK(lat == 18);
    efu_p(L::ERCPR, true, one, &lat);
    CHECK(lat == 12);
    efu_p(L::ERLENG, false, one, &lat);
    CHECK(lat == 24);
    efu_p(L::ERSADD, false, one, &lat);
    CHECK(lat == 18);
    efu_p(L::ERSQRT, true, one, &lat);
    CHECK(lat == 18);
    efu_p(L::ESADD, false, one, &lat);
    CHECK(lat == 11);
    efu_p(L::ESIN, true, one, &lat);
    CHECK(lat == 29);
    efu_p(L::ESQRT, true, one, &lat);
    CHECK(lat == 12);
    efu_p(L::ESUM, false, one, &lat);
    CHECK(lat == 12);
    CHECK(dis_l(l_t4(L::ESIN, 2, 1, 0, 0)) == "esin p, vf1z");
    CHECK(dis_l(l_t3(L::ESUM, XYZW, 1, 0)) == "esum p, vf1");
}

TEST_CASE("VU ops: ESUM / ESADD (efu.expected rows)") {
    CHECK(efu_p(L::ESUM, false, {ONE, ONE, ONE, ONE, 0}) == FOUR);
    CHECK(efu_p(L::ESUM, false, {0x80000000u, 0x80000000u, 0x80000000u, 0x80000000u, 0}) == 0x80000000u);
    CHECK(efu_p(L::ESUM, false, {0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0}) == 0x40FFFFFEu);
    CHECK(efu_p(L::ESUM, false, {0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0}) == 0xDFADBEEEu);
    CHECK(efu_p(L::ESUM, false, {0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0}) == 0x41490FDAu);
    CHECK(efu_p(L::ESUM, false, {MAX, MAX, MAX, MAX, 0}) == MAX);
    CHECK(efu_p(L::ESADD, false, {ONE, TWO, THREE, FOUR, 0}) == 0x41600000u);
    CHECK(efu_p(L::ESADD, false, {0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0}) == 0x413FFFFEu);
    CHECK(efu_p(L::ESADD, false, {0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0}) == 0x7EB0E16Bu);
    CHECK(efu_p(L::ESADD, false, {0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0}) == 0x42853D5Au);
    CHECK(efu_p(L::ESADD, false, {MAX, MAX, MAX, MAX, 0}) == MAX);
}

namespace {

struct EfuOracleRow {
    u32 op;
    bool scalar;
    u32 x, y, z, w;
    u32 hw;     ///< efu.expected (hardware)
    u32 model;  ///< what our fitted model gives (== hw on 195 of 208 rows)
    const char* name;
};

// ps2autotests vu/lower/efu.expected, every row (scalar forms on the z lane).
const EfuOracleRow kEfuRows[] = {
    {L::EATAN, true, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x33E60000u, 0x34000000u, "EATAN CVF_ZERO"},
    {L::EATAN, true, 0x80000000u, 0x80000000u, 0x80000000u, 0x80000000u, 0x33E60000u, 0x34000000u, "EATAN CVF_NEGZERO"},
    {L::EATAN, true, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x3FC90FD9u, 0x3FC90FD9u, "EATAN CVF_MAX"},
    {L::EATAN, true, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x3FC90FD9u, 0x3FC90FD9u, "EATAN CVF_MIN"},
    {L::EATAN, true, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3F8DB70Bu, 0x3F8DB70Bu, "EATAN CVF_MAX_MANTISSA"},
    {L::EATAN, true, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x3FC90FD9u, 0x3FC90FD9u, "EATAN CVF_MAX_EXP"},
    {L::EATAN, true, 0x00000001u, 0x00000001u, 0x00000001u, 0x00000001u, 0x33E60000u, 0x34000000u, "EATAN CVF_MIN_EXP"},
    {L::EATAN, true, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F490FDAu, 0x3F490FDAu, "EATAN CVF_ONE"},
    {L::EATAN, true, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0xFFC90FD7u, 0xFFC90FD7u, "EATAN CVF_NEGONE"},
    {L::EATAN, true, 0x00001337u, 0x00001337u, 0x00001337u, 0x00001337u, 0x33E60000u, 0x34000000u, "EATAN CVF_GARBAGE1"},
    {L::EATAN, true, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0x3FC90FD9u, 0x3FC90FD9u, "EATAN CVF_GARBAGE2"},
    {L::EATAN, true, 0x3F800000u, 0x40000000u, 0x40400000u, 0x40800000u, 0x3F9FE0BAu, 0x3F9FE0BAu, "EATAN CVF_INCREASING"},
    {L::EATAN, true, 0x40800000u, 0x40400000u, 0x40000000u, 0x3F800000u, 0x3F8DB70Bu, 0x3F8DB70Bu, "EATAN CVF_DECREASING"},
    {L::EATAN, true, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3F807F4Cu, 0x3F807F4Cu, "EATAN CVF_PI_OVER2"},
    {L::EATAN, true, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x3FA19DC4u, 0x3FA19DC4u, "EATAN CVF_PI"},
    {L::EATAN, true, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x3FAE4BE7u, 0x3FAE4BE8u, "EATAN CVF_3PI_OVER2"},
    {L::EATANxy, false, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x7FC90FD7u, 0x7FC90FD7u, "EATANxy CVF_ZERO"},
    {L::EATANxy, false, 0x80000000u, 0x80000000u, 0x80000000u, 0x80000000u, 0xFFC90FD7u, 0xFFC90FD7u, "EATANxy CVF_NEGZERO"},
    {L::EATANxy, false, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x3F490FDAu, 0x3F490FDAu, "EATANxy CVF_MAX"},
    {L::EATANxy, false, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x3F490FDAu, 0x3F490FDAu, "EATANxy CVF_MIN"},
    {L::EATANxy, false, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3F490FDAu, 0x3F490FDAu, "EATANxy CVF_MAX_MANTISSA"},
    {L::EATANxy, false, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x3F490FDAu, 0x3F490FDAu, "EATANxy CVF_MAX_EXP"},
    {L::EATANxy, false, 0x00000001u, 0x00000001u, 0x00000001u, 0x00000001u, 0x7FC90FD7u, 0x7FC90FD7u, "EATANxy CVF_MIN_EXP"},
    {L::EATANxy, false, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F490FDAu, 0x3F490FDAu, "EATANxy CVF_ONE"},
    {L::EATANxy, false, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0x3F490FDAu, 0x3F490FDAu, "EATANxy CVF_NEGONE"},
    {L::EATANxy, false, 0x00001337u, 0x00001337u, 0x00001337u, 0x00001337u, 0x7FC90FD7u, 0x7FC90FD7u, "EATANxy CVF_GARBAGE1"},
    {L::EATANxy, false, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0x3F490FDAu, 0x3F490FDAu, "EATANxy CVF_GARBAGE2"},
    {L::EATANxy, false, 0x3F800000u, 0x40000000u, 0x40400000u, 0x40800000u, 0x3F8DB70Bu, 0x3F8DB70Bu, "EATANxy CVF_INCREASING"},
    {L::EATANxy, false, 0x40800000u, 0x40400000u, 0x40000000u, 0x3F800000u, 0x3F24BC7Du, 0x3F24BC7Du, "EATANxy CVF_DECREASING"},
    {L::EATANxy, false, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3F490FDAu, 0x3F490FDAu, "EATANxy CVF_PI_OVER2"},
    {L::EATANxy, false, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x3F490FDAu, 0x3F490FDAu, "EATANxy CVF_PI"},
    {L::EATANxy, false, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x3F490FDAu, 0x3F490FDAu, "EATANxy CVF_3PI_OVER2"},
    {L::EATANxz, false, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x7FC90FD7u, 0x7FC90FD7u, "EATANxz CVF_ZERO"},
    {L::EATANxz, false, 0x80000000u, 0x80000000u, 0x80000000u, 0x80000000u, 0xFFC90FD7u, 0xFFC90FD7u, "EATANxz CVF_NEGZERO"},
    {L::EATANxz, false, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x3F490FDAu, 0x3F490FDAu, "EATANxz CVF_MAX"},
    {L::EATANxz, false, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x3F490FDAu, 0x3F490FDAu, "EATANxz CVF_MIN"},
    {L::EATANxz, false, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3F490FDAu, 0x3F490FDAu, "EATANxz CVF_MAX_MANTISSA"},
    {L::EATANxz, false, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x3F490FDAu, 0x3F490FDAu, "EATANxz CVF_MAX_EXP"},
    {L::EATANxz, false, 0x00000001u, 0x00000001u, 0x00000001u, 0x00000001u, 0x7FC90FD7u, 0x7FC90FD7u, "EATANxz CVF_MIN_EXP"},
    {L::EATANxz, false, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F490FDAu, 0x3F490FDAu, "EATANxz CVF_ONE"},
    {L::EATANxz, false, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0x3F490FDAu, 0x3F490FDAu, "EATANxz CVF_NEGONE"},
    {L::EATANxz, false, 0x00001337u, 0x00001337u, 0x00001337u, 0x00001337u, 0x7FC90FD7u, 0x7FC90FD7u, "EATANxz CVF_GARBAGE1"},
    {L::EATANxz, false, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0x3F490FDAu, 0x3F490FDAu, "EATANxz CVF_GARBAGE2"},
    {L::EATANxz, false, 0x3F800000u, 0x40000000u, 0x40400000u, 0x40800000u, 0x3F9FE0BAu, 0x3F9FE0BAu, "EATANxz CVF_INCREASING"},
    {L::EATANxz, false, 0x40800000u, 0x40400000u, 0x40000000u, 0x3F800000u, 0x3EED6339u, 0x3EED6339u, "EATANxz CVF_DECREASING"},
    {L::EATANxz, false, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3F490FDAu, 0x3F490FDAu, "EATANxz CVF_PI_OVER2"},
    {L::EATANxz, false, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x3F490FDAu, 0x3F490FDAu, "EATANxz CVF_PI"},
    {L::EATANxz, false, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x3F490FDAu, 0x3F490FDAu, "EATANxz CVF_3PI_OVER2"},
    {L::EEXP, true, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x3F800000u, 0x3F800000u, "EEXP CVF_ZERO"},
    {L::EEXP, true, 0x80000000u, 0x80000000u, 0x80000000u, 0x80000000u, 0x3F800000u, 0x3F800000u, "EEXP CVF_NEGZERO"},
    {L::EEXP, true, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x00000000u, 0x00000000u, "EEXP CVF_MAX"},
    {L::EEXP, true, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u, 0x00000000u, "EEXP CVF_MIN"},
    {L::EEXP, true, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3E0A9554u, 0x3E0A9554u, "EEXP CVF_MAX_MANTISSA"},
    {L::EEXP, true, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x00000000u, 0x00000000u, "EEXP CVF_MAX_EXP"},
    {L::EEXP, true, 0x00000001u, 0x00000001u, 0x00000001u, 0x00000001u, 0x3F800000u, 0x3F800000u, "EEXP CVF_MIN_EXP"},
    {L::EEXP, true, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3EBC5ABFu, 0x3EBC5ABFu, "EEXP CVF_ONE"},
    {L::EEXP, true, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0x402DF0AAu, 0x402DF0AAu, "EEXP CVF_NEGONE"},
    {L::EEXP, true, 0x00001337u, 0x00001337u, 0x00001337u, 0x00001337u, 0x3F800000u, 0x3F800000u, "EEXP CVF_GARBAGE1"},
    {L::EEXP, true, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0x00000000u, 0x00000000u, "EEXP CVF_GARBAGE2"},
    {L::EEXP, true, 0x3F800000u, 0x40000000u, 0x40400000u, 0x40800000u, 0x3D4BED7Fu, 0x3D4BED7Fu, "EEXP CVF_INCREASING"},
    {L::EEXP, true, 0x40800000u, 0x40400000u, 0x40000000u, 0x3F800000u, 0x3E0A9554u, 0x3E0A9554u, "EEXP CVF_DECREASING"},
    {L::EEXP, true, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3E54DE73u, 0x3E54DE7Bu, "EEXP CVF_PI_OVER2"},
    {L::EEXP, true, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x3D310121u, 0x3D310121u, "EEXP CVF_PI"},
    {L::EEXP, true, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x3C132F25u, 0x3C132F25u, "EEXP CVF_3PI_OVER2"},
    {L::ELENG, false, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, "ELENG CVF_ZERO"},
    {L::ELENG, false, 0x80000000u, 0x80000000u, 0x80000000u, 0x80000000u, 0x00000000u, 0x00000000u, "ELENG CVF_NEGZERO"},
    {L::ELENG, false, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x5FB504F3u, 0x5FB504F3u, "ELENG CVF_MAX"},
    {L::ELENG, false, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x5FB504F3u, 0x5FB504F3u, "ELENG CVF_MIN"},
    {L::ELENG, false, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x405DB3D6u, 0x405DB3D6u, "ELENG CVF_MAX_MANTISSA"},
    {L::ELENG, false, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x5FB504F3u, 0x5FB504F3u, "ELENG CVF_MAX_EXP"},
    {L::ELENG, false, 0x00000001u, 0x00000001u, 0x00000001u, 0x00000001u, 0x00000000u, 0x00000000u, "ELENG CVF_MIN_EXP"},
    {L::ELENG, false, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3FDDB3D7u, 0x3FDDB3D7u, "ELENG CVF_ONE"},
    {L::ELENG, false, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0x3FDDB3D7u, 0x3FDDB3D7u, "ELENG CVF_NEGONE"},
    {L::ELENG, false, 0x00001337u, 0x00001337u, 0x00001337u, 0x00001337u, 0x00000000u, 0x00000000u, "ELENG CVF_GARBAGE1"},
    {L::ELENG, false, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0x5F1677E2u, 0x5F1677E2u, "ELENG CVF_GARBAGE2"},
    {L::ELENG, false, 0x3F800000u, 0x40000000u, 0x40400000u, 0x40800000u, 0x406F7750u, 0x406F7750u, "ELENG CVF_INCREASING"},
    {L::ELENG, false, 0x40800000u, 0x40400000u, 0x40000000u, 0x3F800000u, 0x40AC5345u, 0x40AC5345u, "ELENG CVF_DECREASING"},
    {L::ELENG, false, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x402E1FEFu, 0x402E1FEFu, "ELENG CVF_PI_OVER2"},
    {L::ELENG, false, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x40AE1FEFu, 0x40AE1FEFu, "ELENG CVF_PI"},
    {L::ELENG, false, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x410297F3u, 0x410297F3u, "ELENG CVF_3PI_OVER2"},
    {L::ERCPR, true, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x7FFFFFFFu, 0x7FFFFFFFu, "ERCPR CVF_ZERO"},
    {L::ERCPR, true, 0x80000000u, 0x80000000u, 0x80000000u, 0x80000000u, 0xFFFFFFFFu, 0xFFFFFFFFu, "ERCPR CVF_NEGZERO"},
    {L::ERCPR, true, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x00000000u, 0x00000000u, "ERCPR CVF_MAX"},
    {L::ERCPR, true, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x80000000u, 0x80000000u, "ERCPR CVF_MIN"},
    {L::ERCPR, true, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3F000001u, 0x3F000001u, "ERCPR CVF_MAX_MANTISSA"},
    {L::ERCPR, true, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x00000000u, 0x00000000u, "ERCPR CVF_MAX_EXP"},
    {L::ERCPR, true, 0x00000001u, 0x00000001u, 0x00000001u, 0x00000001u, 0x7FFFFFFFu, 0x7FFFFFFFu, "ERCPR CVF_MIN_EXP"},
    {L::ERCPR, true, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u, "ERCPR CVF_ONE"},
    {L::ERCPR, true, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0xBF800000u, "ERCPR CVF_NEGONE"},
    {L::ERCPR, true, 0x00001337u, 0x00001337u, 0x00001337u, 0x00001337u, 0x7FFFFFFFu, 0x7FFFFFFFu, "ERCPR CVF_GARBAGE1"},
    {L::ERCPR, true, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0xA03C98EBu, 0xA03C98EBu, "ERCPR CVF_GARBAGE2"},
    {L::ERCPR, true, 0x3F800000u, 0x40000000u, 0x40400000u, 0x40800000u, 0x3EAAAAABu, 0x3EAAAAABu, "ERCPR CVF_INCREASING"},
    {L::ERCPR, true, 0x40800000u, 0x40400000u, 0x40000000u, 0x3F800000u, 0x3F000000u, 0x3F000000u, "ERCPR CVF_DECREASING"},
    {L::ERCPR, true, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3F22F983u, 0x3F22F983u, "ERCPR CVF_PI_OVER2"},
    {L::ERCPR, true, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x3EA2F983u, 0x3EA2F983u, "ERCPR CVF_PI"},
    {L::ERCPR, true, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x3E594CB0u, 0x3E594CB0u, "ERCPR CVF_3PI_OVER2"},
    {L::ERLENG, false, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x7FFFFFFFu, 0x7FFFFFFFu, "ERLENG CVF_ZERO"},
    {L::ERLENG, false, 0x80000000u, 0x80000000u, 0x80000000u, 0x80000000u, 0x7FFFFFFFu, 0x7FFFFFFFu, "ERLENG CVF_NEGZERO"},
    {L::ERLENG, false, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x1F3504F3u, 0x1F3504F3u, "ERLENG CVF_MAX"},
    {L::ERLENG, false, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x1F3504F3u, 0x1F3504F3u, "ERLENG CVF_MIN"},
    {L::ERLENG, false, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3E93CD3Bu, 0x3E93CD3Bu, "ERLENG CVF_MAX_MANTISSA"},
    {L::ERLENG, false, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x1F3504F3u, 0x1F3504F3u, "ERLENG CVF_MAX_EXP"},
    {L::ERLENG, false, 0x00000001u, 0x00000001u, 0x00000001u, 0x00000001u, 0x7FFFFFFFu, 0x7FFFFFFFu, "ERLENG CVF_MIN_EXP"},
    {L::ERLENG, false, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F13CD3Au, 0x3F13CD3Au, "ERLENG CVF_ONE"},
    {L::ERLENG, false, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0x3F13CD3Au, 0x3F13CD3Au, "ERLENG CVF_NEGONE"},
    {L::ERLENG, false, 0x00001337u, 0x00001337u, 0x00001337u, 0x00001337u, 0x7FFFFFFFu, 0x7FFFFFFFu, "ERLENG CVF_GARBAGE1"},
    {L::ERLENG, false, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0x1FD9C601u, 0x1FD9C601u, "ERLENG CVF_GARBAGE2"},
    {L::ERLENG, false, 0x3F800000u, 0x40000000u, 0x40400000u, 0x40800000u, 0x3E88D677u, 0x3E88D677u, "ERLENG CVF_INCREASING"},
    {L::ERLENG, false, 0x40800000u, 0x40400000u, 0x40000000u, 0x3F800000u, 0x3E3E26EBu, 0x3E3E26EBu, "ERLENG CVF_DECREASING"},
    {L::ERLENG, false, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3EBC2FDAu, 0x3EBC2FDAu, "ERLENG CVF_PI_OVER2"},
    {L::ERLENG, false, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x3E3C2FDAu, 0x3E3C2FDAu, "ERLENG CVF_PI"},
    {L::ERLENG, false, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x3DFAEA7Au, 0x3DFAEA79u, "ERLENG CVF_3PI_OVER2"},
    {L::ERSADD, false, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x7FFFFFFFu, 0x7FFFFFFFu, "ERSADD CVF_ZERO"},
    {L::ERSADD, false, 0x80000000u, 0x80000000u, 0x80000000u, 0x80000000u, 0x7FFFFFFFu, 0x7FFFFFFFu, "ERSADD CVF_NEGZERO"},
    {L::ERSADD, false, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x00000000u, 0x00000000u, "ERSADD CVF_MAX"},
    {L::ERSADD, false, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u, 0x00000000u, "ERSADD CVF_MIN"},
    {L::ERSADD, false, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3DAAAAACu, 0x3DAAAAACu, "ERSADD CVF_MAX_MANTISSA"},
    {L::ERSADD, false, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x00000000u, 0x00000000u, "ERSADD CVF_MAX_EXP"},
    {L::ERSADD, false, 0x00000001u, 0x00000001u, 0x00000001u, 0x00000001u, 0x7FFFFFFFu, 0x7FFFFFFFu, "ERSADD CVF_MIN_EXP"},
    {L::ERSADD, false, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3EAAAAABu, 0x3EAAAAABu, "ERSADD CVF_ONE"},
    {L::ERSADD, false, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0x3EAAAAABu, 0x3EAAAAABu, "ERSADD CVF_NEGONE"},
    {L::ERSADD, false, 0x00001337u, 0x00001337u, 0x00001337u, 0x00001337u, 0x7FFFFFFFu, 0x7FFFFFFFu, "ERSADD CVF_GARBAGE1"},
    {L::ERSADD, false, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0x00000000u, 0x00000000u, "ERSADD CVF_GARBAGE2"},
    {L::ERSADD, false, 0x3F800000u, 0x40000000u, 0x40400000u, 0x40800000u, 0x3D924925u, 0x3D924925u, "ERSADD CVF_INCREASING"},
    {L::ERSADD, false, 0x40800000u, 0x40400000u, 0x40000000u, 0x3F800000u, 0x3D0D3DCBu, 0x3D0D3DCBu, "ERSADD CVF_DECREASING"},
    {L::ERSADD, false, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3E0A5652u, 0x3E0A5652u, "ERSADD CVF_PI_OVER2"},
    {L::ERSADD, false, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x3D0A5652u, 0x3D0A5652u, "ERSADD CVF_PI"},
    {L::ERSADD, false, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x3C75EECBu, 0x3C75EECBu, "ERSADD CVF_3PI_OVER2"},
    {L::ERSQRT, true, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x7FFFFFFFu, 0x7FFFFFFFu, "ERSQRT CVF_ZERO"},
    {L::ERSQRT, true, 0x80000000u, 0x80000000u, 0x80000000u, 0x80000000u, 0x7FFFFFFFu, 0x7FFFFFFFu, "ERSQRT CVF_NEGZERO"},
    {L::ERSQRT, true, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x1F3504F3u, 0x1F3504F3u, "ERSQRT CVF_MAX"},
    {L::ERSQRT, true, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x1F3504F3u, 0x1F3504F3u, "ERSQRT CVF_MIN"},
    {L::ERSQRT, true, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3F3504F3u, 0x3F3504F3u, "ERSQRT CVF_MAX_MANTISSA"},
    {L::ERSQRT, true, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x1F800000u, 0x1F800000u, "ERSQRT CVF_MAX_EXP"},
    {L::ERSQRT, true, 0x00000001u, 0x00000001u, 0x00000001u, 0x00000001u, 0x7FFFFFFFu, 0x7FFFFFFFu, "ERSQRT CVF_MIN_EXP"},
    {L::ERSQRT, true, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u, "ERSQRT CVF_ONE"},
    {L::ERSQRT, true, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0x3F800000u, 0x3F800000u, "ERSQRT CVF_NEGONE"},
    {L::ERSQRT, true, 0x00001337u, 0x00001337u, 0x00001337u, 0x00001337u, 0x7FFFFFFFu, 0x7FFFFFFFu, "ERSQRT CVF_GARBAGE1"},
    {L::ERSQRT, true, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0x2FDBBAACu, 0x2FDBBAACu, "ERSQRT CVF_GARBAGE2"},
    {L::ERSQRT, true, 0x3F800000u, 0x40000000u, 0x40400000u, 0x40800000u, 0x3F13CD3Au, 0x3F13CD3Au, "ERSQRT CVF_INCREASING"},
    {L::ERSQRT, true, 0x40800000u, 0x40400000u, 0x40000000u, 0x3F800000u, 0x3F3504F3u, 0x3F3504F3u, "ERSQRT CVF_DECREASING"},
    {L::ERSQRT, true, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3F4C4229u, 0x3F4C4229u, "ERSQRT CVF_PI_OVER2"},
    {L::ERSQRT, true, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x3F106EBBu, 0x3F106EBBu, "ERSQRT CVF_PI"},
    {L::ERSQRT, true, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x3EEBDB7Au, 0x3EEBDB7Au, "ERSQRT CVF_3PI_OVER2"},
    {L::ESADD, false, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, "ESADD CVF_ZERO"},
    {L::ESADD, false, 0x80000000u, 0x80000000u, 0x80000000u, 0x80000000u, 0x00000000u, 0x00000000u, "ESADD CVF_NEGZERO"},
    {L::ESADD, false, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, "ESADD CVF_MAX"},
    {L::ESADD, false, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, "ESADD CVF_MIN"},
    {L::ESADD, false, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x413FFFFEu, 0x413FFFFEu, "ESADD CVF_MAX_MANTISSA"},
    {L::ESADD, false, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x7FFFFFFFu, 0x7FFFFFFFu, "ESADD CVF_MAX_EXP"},
    {L::ESADD, false, 0x00000001u, 0x00000001u, 0x00000001u, 0x00000001u, 0x00000000u, 0x00000000u, "ESADD CVF_MIN_EXP"},
    {L::ESADD, false, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x40400000u, 0x40400000u, "ESADD CVF_ONE"},
    {L::ESADD, false, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0x40400000u, 0x40400000u, "ESADD CVF_NEGONE"},
    {L::ESADD, false, 0x00001337u, 0x00001337u, 0x00001337u, 0x00001337u, 0x00000000u, 0x00000000u, "ESADD CVF_GARBAGE1"},
    {L::ESADD, false, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0x7EB0E16Bu, 0x7EB0E16Bu, "ESADD CVF_GARBAGE2"},
    {L::ESADD, false, 0x3F800000u, 0x40000000u, 0x40400000u, 0x40800000u, 0x41600000u, 0x41600000u, "ESADD CVF_INCREASING"},
    {L::ESADD, false, 0x40800000u, 0x40400000u, 0x40000000u, 0x3F800000u, 0x41E80000u, 0x41E80000u, "ESADD CVF_DECREASING"},
    {L::ESADD, false, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x40ECDED9u, 0x40ECDED9u, "ESADD CVF_PI_OVER2"},
    {L::ESADD, false, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x41ECDED9u, 0x41ECDED9u, "ESADD CVF_PI"},
    {L::ESADD, false, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x42853D5Au, 0x42853D5Au, "ESADD CVF_3PI_OVER2"},
    {L::ESIN, true, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, "ESIN CVF_ZERO"},
    {L::ESIN, true, 0x80000000u, 0x80000000u, 0x80000000u, 0x80000000u, 0x00000000u, 0x00000000u, "ESIN CVF_NEGZERO"},
    {L::ESIN, true, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FD76AA2u, 0x7FD76AA2u, "ESIN CVF_MAX"},
    {L::ESIN, true, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFD76AA2u, 0xFFD76AA2u, "ESIN CVF_MIN"},
    {L::ESIN, true, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3F68C816u, 0x3F68C816u, "ESIN CVF_MAX_MANTISSA"},
    {L::ESIN, true, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x7F2ED54Bu, 0x7F2ED54Du, "ESIN CVF_MAX_EXP"},
    {L::ESIN, true, 0x00000001u, 0x00000001u, 0x00000001u, 0x00000001u, 0x00000000u, 0x00000000u, "ESIN CVF_MIN_EXP"},
    {L::ESIN, true, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F576AA4u, 0x3F576AA3u, "ESIN CVF_ONE"},
    {L::ESIN, true, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0xBF576AA4u, 0xBF576AA3u, "ESIN CVF_NEGONE"},
    {L::ESIN, true, 0x00001337u, 0x00001337u, 0x00001337u, 0x00001337u, 0x00000000u, 0x00000000u, "ESIN CVF_GARBAGE1"},
    {L::ESIN, true, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0x7EA2556Cu, 0x7EA2555Cu, "ESIN CVF_GARBAGE2"},
    {L::ESIN, true, 0x3F800000u, 0x40000000u, 0x40400000u, 0x40800000u, 0x3E126230u, 0x3E126228u, "ESIN CVF_INCREASING"},
    {L::ESIN, true, 0x40800000u, 0x40400000u, 0x40000000u, 0x3F800000u, 0x3F68C815u, 0x3F68C815u, "ESIN CVF_DECREASING"},
    {L::ESIN, true, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3F800000u, 0x3F800000u, "ESIN CVF_PI_OVER2"},
    {L::ESIN, true, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x3B565DE0u, 0x3B565DE0u, "ESIN CVF_PI"},
    {L::ESIN, true, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0xBF1A9934u, 0xBF1A99D4u, "ESIN CVF_3PI_OVER2"},
    {L::ESQRT, true, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, "ESQRT CVF_ZERO"},
    {L::ESQRT, true, 0x80000000u, 0x80000000u, 0x80000000u, 0x80000000u, 0x00000000u, 0x00000000u, "ESQRT CVF_NEGZERO"},
    {L::ESQRT, true, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x5FB504F3u, 0x5FB504F3u, "ESQRT CVF_MAX"},
    {L::ESQRT, true, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x5FB504F3u, 0x5FB504F3u, "ESQRT CVF_MIN"},
    {L::ESQRT, true, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FB504F3u, 0x3FB504F3u, "ESQRT CVF_MAX_MANTISSA"},
    {L::ESQRT, true, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x5F800000u, 0x5F800000u, "ESQRT CVF_MAX_EXP"},
    {L::ESQRT, true, 0x00000001u, 0x00000001u, 0x00000001u, 0x00000001u, 0x00000000u, 0x00000000u, "ESQRT CVF_MIN_EXP"},
    {L::ESQRT, true, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u, "ESQRT CVF_ONE"},
    {L::ESQRT, true, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0x3F800000u, 0x3F800000u, "ESQRT CVF_NEGONE"},
    {L::ESQRT, true, 0x00001337u, 0x00001337u, 0x00001337u, 0x00001337u, 0x00000000u, 0x00000000u, "ESQRT CVF_GARBAGE1"},
    {L::ESQRT, true, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0x4F152108u, 0x4F152108u, "ESQRT CVF_GARBAGE2"},
    {L::ESQRT, true, 0x3F800000u, 0x40000000u, 0x40400000u, 0x40800000u, 0x3FDDB3D7u, 0x3FDDB3D7u, "ESQRT CVF_INCREASING"},
    {L::ESQRT, true, 0x40800000u, 0x40400000u, 0x40000000u, 0x3F800000u, 0x3FB504F3u, 0x3FB504F3u, "ESQRT CVF_DECREASING"},
    {L::ESQRT, true, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FA06C99u, 0x3FA06C99u, "ESQRT CVF_PI_OVER2"},
    {L::ESQRT, true, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x3FE2DFC4u, 0x3FE2DFC4u, "ESQRT CVF_PI"},
    {L::ESQRT, true, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x400AEE73u, 0x400AEE73u, "ESQRT CVF_3PI_OVER2"},
    {L::ESUM, false, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, "ESUM CVF_ZERO"},
    {L::ESUM, false, 0x80000000u, 0x80000000u, 0x80000000u, 0x80000000u, 0x80000000u, 0x80000000u, "ESUM CVF_NEGZERO"},
    {L::ESUM, false, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, 0x7FFFFFFFu, "ESUM CVF_MAX"},
    {L::ESUM, false, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, "ESUM CVF_MIN"},
    {L::ESUM, false, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x3FFFFFFFu, 0x40FFFFFEu, 0x40FFFFFEu, "ESUM CVF_MAX_MANTISSA"},
    {L::ESUM, false, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x7F800001u, 0x7FFFFFFFu, 0x7FFFFFFFu, "ESUM CVF_MAX_EXP"},
    {L::ESUM, false, 0x00000001u, 0x00000001u, 0x00000001u, 0x00000001u, 0x00000000u, 0x00000000u, "ESUM CVF_MIN_EXP"},
    {L::ESUM, false, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x40800000u, 0x40800000u, "ESUM CVF_ONE"},
    {L::ESUM, false, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0xBF800000u, 0xC0800000u, 0xC0800000u, "ESUM CVF_NEGONE"},
    {L::ESUM, false, 0x00001337u, 0x00001337u, 0x00001337u, 0x00001337u, 0x00000000u, 0x00000000u, "ESUM CVF_GARBAGE1"},
    {L::ESUM, false, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0xDFADBEEEu, 0xDFADBEEEu, "ESUM CVF_GARBAGE2"},
    {L::ESUM, false, 0x3F800000u, 0x40000000u, 0x40400000u, 0x40800000u, 0x41200000u, 0x41200000u, "ESUM CVF_INCREASING"},
    {L::ESUM, false, 0x40800000u, 0x40400000u, 0x40000000u, 0x3F800000u, 0x41200000u, 0x41200000u, "ESUM CVF_DECREASING"},
    {L::ESUM, false, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x3FC90FDBu, 0x40C90FDAu, 0x40C90FDAu, "ESUM CVF_PI_OVER2"},
    {L::ESUM, false, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x40490FDBu, 0x41490FDAu, 0x41490FDAu, "ESUM CVF_PI"},
    {L::ESUM, false, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x4096CBE4u, 0x4196CBE4u, 0x4196CBE4u, "ESUM CVF_3PI_OVER2"},
};

}  // namespace

TEST_CASE("VU ops: EFU vs efu.expected - 195/208 rows exact, the rest pinned to the model") {
    unsigned exact = 0;
    for (const EfuOracleRow& r : kEfuRows) {
        const u32 p = efu_p(r.op, r.scalar, {r.x, r.y, r.z, r.w, 0});
        INFO(r.name);
        CHECK(p == r.model);
        if (p == r.hw) ++exact;
    }
    CHECK(exact == 195);
}

// M12 S5: the EFU's integer square root and top-bit search were replaced by
// faster exact ones; the bit-at-a-time originals are frozen here as the
// oracle for ESQRT / ERSQRT / ERCPR over a sweep of every exponent.
namespace {

namespace frozen_efu {
using u128i = unsigned __int128;
int top_bit(u128i v) {
    int p = -1;
    while (v) {
        v >>= 1;
        ++p;
    }
    return p;
}
u128i isqrt(u128i n) {
    u128i x = 0;
    u128i bit = u128i{1} << 126;
    while (bit > n) bit >>= 2;
    while (bit) {
        if (n >= x + bit) {
            n -= x + bit;
            x = (x >> 1) + bit;
        } else {
            x >>= 1;
        }
        bit >>= 2;
    }
    return x;
}
u32 make_biased(bool neg, u128i mag, s64 scale, u32 bias) {
    constexpr int kGuard = 16;
    const int p = top_bit(mag);
    u128i m = (p >= 23 + kGuard) ? (mag >> (p - 23 - kGuard)) : (mag << (23 + kGuard - p));
    s64 unbiased = static_cast<s64>(p) + scale;
    m += u128i{bias} << (kGuard - 8);
    if (m >> (24 + kGuard)) {
        m >>= 1;
        ++unbiased;
    }
    const u32 sign = neg ? 0x80000000u : 0u;
    const s64 biased = unbiased + 127;
    if (biased >= 256) return sign | 0x7FFFFFFFu;
    if (biased <= 0) return sign;
    return sign | (static_cast<u32>(biased) << 23) | (static_cast<u32>(m >> kGuard) & 0x7FFFFFu);
}
u32 rcp(u32 x, u32 bias) {
    const bool neg = (x & 0x80000000u) != 0;
    const u32 e = (x >> 23) & 0xFFu;
    if (e == 0) return (neg ? 0x80000000u : 0u) | 0x7FFFFFFFu;
    const u32 m = (x & 0x7FFFFFu) | 0x800000u;
    const u128i q = (u128i{1} << 64) / m;
    return make_biased(neg, q, 150 - static_cast<s64>(e) - 64, bias);
}
u32 sqrt_abs(u32 x, u32 bias) {
    const u32 e = (x >> 23) & 0xFFu;
    if (e == 0) return 0;
    u128i m = (x & 0x7FFFFFu) | 0x800000u;
    s64 E = static_cast<s64>(e) - 150;
    if (E & 1) {
        m <<= 1;
        E -= 1;
    }
    return make_biased(false, isqrt(m << 64), (E - 64) / 2, bias);
}
}  // namespace frozen_efu

}  // namespace

TEST_CASE("VU ops: ESQRT / ERSQRT / ERCPR match the frozen bit-loop reference") {
    Fx f;
    auto p_of = [&](u32 op11, u32 x) {
        f.vf(1, x, x, x, x);
        LowerOut o{};
        exec_lower(f.vu, l_t4(op11, 2, 1, 0, 0), o);
        return o.p_value;
    };
    unsigned n = 0;
    // Every exponent and sign, 1,031 mantissas each (stride 8,141 plus the
    // ends), so both parities of the exponent and the mantissa edges meet.
    for (u32 se = 0; se < 512; ++se) {
        for (u32 k = 0; k <= 1030; ++k) {
            const u32 mant = k == 1030 ? 0x7FFFFFu : (k * 8141u) & 0x7FFFFFu;
            const u32 x = (se << 23) | mant;
            const bool ok = p_of(L::ESQRT, x) == frozen_efu::sqrt_abs(x, 48) &&
                            p_of(L::ERSQRT, x) == frozen_efu::rcp(frozen_efu::sqrt_abs(x, 48), 64) &&
                            p_of(L::ERCPR, x) == frozen_efu::rcp(x, 212);
            if (!ok) {
                INFO("x = " << std::hex << x);
                CHECK(ok);
                if (++n > 10) return;
            }
        }
    }
    CHECK(n == 0);
}
