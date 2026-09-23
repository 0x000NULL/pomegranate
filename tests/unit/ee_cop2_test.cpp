// COP2 / VU0 macro mode. [hw] rows come from third_party/ps2autotests/
// tests/cpu/vu0_macro/{transfer,integer}.expected (hardware-recorded).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include "ee/ee_regs.h"
#include "support/ee_fixture.h"
#include "support/mips_asm.h"
#include "vu/vu_alu.h"

using namespace ps2;
using namespace ps2::ee;
using ps2::test::EeFixture;
namespace as = ps2::test::mips_asm;
namespace s1 = opc::cop2::s1;
namespace s2 = opc::cop2::s2;

namespace {

constexpr u32 ZERO = 0x00000000u;
constexpr u32 ONE = 0x3F800000u, NEGONE = 0xBF800000u, TWO = 0x40000000u, THREE = 0x40400000u;
constexpr u32 FOUR = 0x40800000u, FIVE = 0x40A00000u, SIX = 0x40C00000u, HALF = 0x3F000000u;
constexpr u32 TEN = 0x41200000u, TWENTY = 0x41A00000u, THIRTY = 0x41F00000u, FORTY = 0x42200000u;
constexpr u32 ELEVEN = 0x41300000u, TWENTYTWO = 0x41B00000u, THIRTYTHREE = 0x42040000u, FORTYFOUR = 0x42300000u;
constexpr u32 MAX = 0x7FFFFFFFu;
constexpr u32 kVu0Data = 0x11004000u;
constexpr u32 XYZW = vu::DXYZW;

vu::VuRegs& vu0(EeFixture& f) { return f.core.s.vu0; }

void set_vf(EeFixture& f, unsigned n, u32 x, u32 y, u32 z, u32 w) {
    vu0(f).vf[n].w[0] = x;
    vu0(f).vf[n].w[1] = y;
    vu0(f).vf[n].w[2] = z;
    vu0(f).vf[n].w[3] = w;
}

bool vf_is(EeFixture& f, unsigned n, u32 x, u32 y, u32 z, u32 w) {
    const u128& v = vu0(f).vf[n];
    return v.w[0] == x && v.w[1] == y && v.w[2] == z && v.w[3] == w;
}

void run1(EeFixture& f, u32 word) {
    f.load({word});
    REQUIRE(f.run(1) == StopReason::StepLimit);
}

/// ctc2 rt, ctrl; then cfc2 back: the round trip through the write mask.
u32 ctc2_cfc2(EeFixture& f, u32 reg, u32 v) {
    f.set64(8, v);
    f.load({as::ctc2(8, reg), as::cfc2(9, reg)});
    REQUIRE(f.run(2) == StopReason::StepLimit);
    return f.r32(9);
}

void write_qw(EeFixture& f, u32 addr, u32 a, u32 b, u32 c, u32 d) {
    u128 q{};
    q.w[0] = a;
    q.w[1] = b;
    q.w[2] = c;
    q.w[3] = d;
    f.bus.write128(addr, q);
}

bool qw_is(EeFixture& f, u32 addr, u32 a, u32 b, u32 c, u32 d) {
    u128 q{};
    f.bus.read128(addr, q);
    return q.w[0] == a && q.w[1] == b && q.w[2] == c && q.w[3] == d;
}

/// fsf/ftf forms put the component selects in the dest field: (ftf << 2) | fsf.
constexpr u32 sel(u32 fsf, u32 ftf) { return (ftf << 2) | fsf; }

}  // namespace

TEST_CASE("EE cpu: QMFC2/QMTC2 [hw transfer.expected]: vf0 reads (0,0,0,1.0) and is never written") {
    EeFixture f;
    f.set128(8, 0x1234567812345678ull, 0x1234567812345678ull);
    run1(f, as::qmfc2(8, 0));
    CHECK(f.r128(8).w[0] == 0);
    CHECK(f.r128(8).w[1] == 0);
    CHECK(f.r128(8).w[2] == 0);
    CHECK(f.r128(8).w[3] == 0x3F800000u);
    f.set128(0, 0, 0);
    run1(f, as::qmfc2(0, 0));
    CHECK(f.r64(0) == 0);
    CHECK(f.r128(0).d[1] == 0);

    f.set128(8, 0x1234567812345678ull, 0x1234567812345678ull);
    run1(f, as::qmtc2(8, 1));
    CHECK(vf_is(f, 1, 0x12345678u, 0x12345678u, 0x12345678u, 0x12345678u));
    run1(f, as::qmfc2(9, 1));
    CHECK(f.r128(9).d[0] == 0x1234567812345678ull);
    CHECK(f.r128(9).d[1] == 0x1234567812345678ull);
    run1(f, as::qmtc2(8, 0, true));  // .I form, ignored interlock
    CHECK(vf_is(f, 0, 0, 0, 0, 0x3F800000u));
    run1(f, as::qmfc2(9, 0));
    CHECK(f.r128(9).w[3] == 0x3F800000u);
    CHECK(f.r128(9).w[0] == 0);
}

TEST_CASE("EE cpu: LQC2/SQC2 with signed offsets [hw transfer.expected]; LQC2 to vf0 ignored") {
    EeFixture f;
    const u32 base = 0x00200000u;
    write_qw(f, base, 0x45678123u, 0x9ABCDEF0u, 0xDEADBEEFu, 0xC0DE1337u);
    write_qw(f, base + 16, 0x23456789u, 0xABCDEF01u, 0xBEEFDEADu, 0xC0DEC0DEu);
    write_qw(f, base + 32, 0x8899AABBu, 0xCCDDEEFFu, 0x00112233u, 0x44556677u);
    f.set64(8, base + 16);
    set_vf(f, 1, 0x01234567u, 0x01234567u, 0x01234567u, 0x01234567u);
    run1(f, as::lqc2(1, 8, 0));
    CHECK(vf_is(f, 1, 0x23456789u, 0xABCDEF01u, 0xBEEFDEADu, 0xC0DEC0DEu));
    run1(f, as::lqc2(1, 8, 16));
    CHECK(vf_is(f, 1, 0x8899AABBu, 0xCCDDEEFFu, 0x00112233u, 0x44556677u));
    run1(f, as::lqc2(1, 8, -16));
    CHECK(vf_is(f, 1, 0x45678123u, 0x9ABCDEF0u, 0xDEADBEEFu, 0xC0DE1337u));
    run1(f, as::lqc2(0, 8, 0));
    CHECK(vf_is(f, 0, 0, 0, 0, 0x3F800000u));

    set_vf(f, 2, 0x01234567u, 0x01234567u, 0x01234567u, 0x01234567u);
    run1(f, as::sqc2(2, 8, 0));
    CHECK(qw_is(f, base + 16, 0x01234567u, 0x01234567u, 0x01234567u, 0x01234567u));
    set_vf(f, 2, 0x89ABCDEFu, 0x89ABCDEFu, 0x89ABCDEFu, 0x89ABCDEFu);
    run1(f, as::sqc2(2, 8, 16));
    CHECK(qw_is(f, base + 32, 0x89ABCDEFu, 0x89ABCDEFu, 0x89ABCDEFu, 0x89ABCDEFu));
    set_vf(f, 2, 0x76543210u, 0x76543210u, 0x76543210u, 0x76543210u);
    run1(f, as::sqc2(2, 8, -16));
    CHECK(qw_is(f, base, 0x76543210u, 0x76543210u, 0x76543210u, 0x76543210u));
    // SQC2 of vf0 stores the constant; low address bits are ignored.
    f.set64(8, base + 16 + 4);
    run1(f, as::sqc2(0, 8, 0));
    CHECK(qw_is(f, base + 16, 0, 0, 0, 0x3F800000u));
}

TEST_CASE("EE cpu: CFC2 sign-extends into d[0], keeps d[1]; -> $0 stays 0 [hw transfer.expected]") {
    EeFixture f;
    f.set64(8, 0xFFFFFFFFu);
    run1(f, as::ctc2(8, 21));
    f.set128(9, 0x1234567812345678ull, 0x1234567812345678ull);
    run1(f, as::cfc2(9, 21));
    CHECK(f.r128(9).d[1] == 0x1234567812345678ull);
    CHECK(f.r64(9) == 0xFFFFFFFFFFFFFFFFull);
    run1(f, as::cfc2(0, 21));
    CHECK(f.r64(0) == 0);
    vu0(f).vi[3] = 0x8000u;
    run1(f, as::cfc2(9, 3));
    CHECK(f.r64(9) == 0x8000u);  // vi is 16-bit: no sign extension from bit 15
}

TEST_CASE("EE cpu: CTC2 write masks per control register [hw transfer.expected]") {
    EeFixture f;
    CHECK(ctc2_cfc2(f, 0, 0xFFFFFFFFu) == 0x00000000u);
    CHECK(vu0(f).vi[0] == 0);
    for (u32 n = 1; n < 16; ++n) CHECK(ctc2_cfc2(f, n, 0xFFFFFFFFu) == 0x0000FFFFu);
    vu0(f).status = 0x03Fu;  // current flags survive a status write; only sticky bits are written
    CHECK(ctc2_cfc2(f, 16, 0xFFFFFFFFu) == 0x00000FFFu);
    vu0(f).status = 0;
    CHECK(ctc2_cfc2(f, 16, 0xFFFFFFFFu) == 0x00000FC0u);
    CHECK(ctc2_cfc2(f, 16, 0) == 0);
    CHECK(ctc2_cfc2(f, 17, 0xFFFFFFFFu) == 0x00000000u);
    vu0(f).mac = 0xABCDu;
    CHECK(ctc2_cfc2(f, 17, 0) == 0xABCDu);
    CHECK(ctc2_cfc2(f, 18, 0xFFFFFFFFu) == 0x00FFFFFFu);
    CHECK(ctc2_cfc2(f, 19, 0xFFFFFFFFu) == 0x00002E30u);
    CHECK(ctc2_cfc2(f, 20, 0xFFFFFFFFu) == 0x007FFFFFu);
    CHECK(ctc2_cfc2(f, 21, 0xFFFFFFFFu) == 0xFFFFFFFFu);
    CHECK(ctc2_cfc2(f, 22, 0xFFFFFFFFu) == 0xFFFFFFFFu);
    CHECK(ctc2_cfc2(f, 23, 0xFFFFFFFFu) == 0x00000000u);
    CHECK(ctc2_cfc2(f, 24, 0xFFFFFFFFu) == 0x00000C0Cu);
    CHECK(ctc2_cfc2(f, 25, 0xFFFFFFFFu) == 0x00000000u);
    CHECK(ctc2_cfc2(f, 27, 0xFFFFFFFFu) == 0x0000FFFFu);
    CHECK(ctc2_cfc2(f, 28, 0xFFFFFFFFu) == 0x00000000u);
    CHECK(vu0(f).fbrst == 0xFFFFFFFFu);  // stored for the VU0 reset logic
    CHECK(ctc2_cfc2(f, 29, 0xFFFFFFFFu) == 0x00000000u);
    CHECK(ctc2_cfc2(f, 30, 0xFFFFFFFFu) == 0x00000000u);
    CHECK(ctc2_cfc2(f, 31, 0xFFFFFFFFu) == 0x0000FFFFu);
    CHECK(ctc2_cfc2(f, 26, 0xFFFFFFFFu) == 0x0000FFFFu);
}

TEST_CASE("EE cpu: VIADD/VISUB/VIAND/VIOR are 16-bit, vi0 is never written, no flag changes [hw integer.expected]") {
    EeFixture f;
    struct Row { u32 s, t, add, sub, and_, or_; };
    const Row rows[] = {
        {0, 0, 0x0000, 0x0000, 0x0000, 0x0000},           {0, 1, 0x0001, 0xFFFF, 0x0000, 0x0001},
        {1, 1, 0x0002, 0x0000, 0x0001, 0x0001},           {1, 0, 0x0001, 0x0001, 0x0000, 0x0001},
        {2, 2, 0x0004, 0x0000, 0x0002, 0x0002},           {0xFFFFFFFFu, 1, 0x0000, 0xFFFE, 0x0001, 0xFFFF},
        {0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFE, 0x0000, 0xFFFF, 0xFFFF},
        {0xDEAD, 0xFFFF, 0xDEAC, 0xDEAE, 0xDEAD, 0xFFFF},  {0xDEAD, 0x0F0F, 0xEDBC, 0xCF9E, 0x0E0D, 0xDFAF},
        {0x7FFF, 0x7FFF, 0xFFFE, 0x0000, 0x7FFF, 0x7FFF},  {0xFFFF8000u, 0xFFFF8000u, 0x0000, 0x0000, 0x8000, 0x8000},
        {0x7FFFFFFFu, 0x7FFFFFFFu, 0xFFFE, 0x0000, 0xFFFF, 0xFFFF},
        {0x1337, 0xDEADBEEFu, 0xD226, 0x5448, 0x1227, 0xBFFF},
    };
    for (const Row& r : rows) {
        CAPTURE(r.s);
        CAPTURE(r.t);
        vu0(f).status = 0x123u;
        vu0(f).mac = 0x4567u;
        vu0(f).clip = 0x89ABCDu;
        f.set64(8, 0x1337);
        f.set64(9, r.s);
        f.set64(10, r.t);
        f.load({as::ctc2(8, 1), as::ctc2(9, 2), as::ctc2(10, 3), as::cop2_s1(s1::VIADD, 0, 3, 2, 1)});
        REQUIRE(f.run(4) == StopReason::StepLimit);
        CHECK(vu0(f).vi[1] == r.add);
        run1(f, as::cop2_s1(s1::VISUB, 0, 3, 2, 1));
        CHECK(vu0(f).vi[1] == r.sub);
        run1(f, as::cop2_s1(s1::VIAND, 0, 3, 2, 1));
        CHECK(vu0(f).vi[1] == r.and_);
        run1(f, as::cop2_s1(s1::VIOR, 0, 3, 2, 1));
        CHECK(vu0(f).vi[1] == r.or_);
        CHECK(vu0(f).status == 0x123u);
        CHECK(vu0(f).mac == 0x4567u);
        CHECK(vu0(f).clip == 0x89ABCDu);
    }
    // "-> $0": id = vi0 stays 0.
    vu0(f).vi[2] = 0xDEADu;
    vu0(f).vi[3] = 0x7331u;
    run1(f, as::cop2_s1(s1::VIADD, 0, 3, 2, 0));
    CHECK(vu0(f).vi[0] == 0);
    run1(f, as::cop2_s1(s1::VIOR, 0, 0, 0, 1));
    CHECK(vu0(f).vi[1] == 0);
}

TEST_CASE("EE cpu: VIADDI adds a sign-extended imm5 [hw integer.expected]") {
    EeFixture f;
    struct Row { u32 s; s32 imm; u32 out; };
    const Row rows[] = {
        {0, 0, 0x0000}, {1, 1, 0x0002}, {0, 15, 0x000F}, {0, -16, 0xFFF0}, {1233, 1, 0x04D2},
        {1, -1, 0x0000}, {0x7FFF, 15, 0x800E}, {0x8000, -16, 0x7FF0}, {0xFFFF, 15, 0x000E},
        {0xFFFF, -15, 0xFFF0}, {0x1337, 3, 0x133A}, {0x8000, -15, 0x7FF1},
    };
    for (const Row& r : rows) {
        CAPTURE(r.s);
        CAPTURE(r.imm);
        vu0(f).vi[1] = 0x1337u;
        vu0(f).vi[2] = static_cast<u16>(r.s);
        run1(f, as::cop2_s1(s1::VIADDI, 0, 1, 2, static_cast<u32>(r.imm) & 0x1Fu));
        CHECK(vu0(f).vi[1] == r.out);
    }
    vu0(f).vi[2] = 5;
    run1(f, as::cop2_s1(s1::VIADDI, 0, 0, 2, 4));
    CHECK(vu0(f).vi[0] == 0);
}

TEST_CASE("EE cpu: VILWR loads the selected lane's low 16 bits, VISWR stores to every selected lane [hw integer.expected]") {
    EeFixture f;
    write_qw(f, kVu0Data + 0x30, 0x7FFFFFFFu, 0, 0, 0);          // CVI_S32_MAX
    write_qw(f, kVu0Data + 0x90, 0x1337u, 0x1338u, 0x1339u, 0x133Au);  // CVI_GARBAGE1
    vu0(f).vi[2] = 3;
    run1(f, as::cop2_s2(s2::VILWR, vu::DX, 2, 2));  // vilwr.x vi2, (vi2)
    CHECK(vu0(f).vi[2] == 0xFFFFu);
    vu0(f).vi[1] = 9;
    run1(f, as::cop2_s2(s2::VILWR, vu::DY, 1, 1));
    CHECK(vu0(f).vi[1] == 0x1338u);
    vu0(f).vi[1] = 9;
    run1(f, as::cop2_s2(s2::VILWR, vu::DZ, 1, 1));
    CHECK(vu0(f).vi[1] == 0x1339u);
    vu0(f).vi[1] = 9;
    run1(f, as::cop2_s2(s2::VILWR, vu::DW, 1, 1));
    CHECK(vu0(f).vi[1] == 0x133Au);
    // vi0 as destination is ignored; the address wraps inside the 4 KB.
    vu0(f).vi[1] = 9 + 256;
    run1(f, as::cop2_s2(s2::VILWR, vu::DX, 0, 1));
    CHECK(vu0(f).vi[0] == 0);
    run1(f, as::cop2_s2(s2::VILWR, vu::DX, 1, 1));
    CHECK(vu0(f).vi[1] == 0x1337u);

    vu0(f).vi[4] = 0xBEEFu;
    vu0(f).vi[5] = 2;
    run1(f, as::cop2_s2(s2::VISWR, vu::DY | vu::DW, 4, 5));  // viswr.yw vi4, (vi5)
    CHECK(qw_is(f, kVu0Data + 0x20, 0, 0xBEEFu, 0, 0xBEEFu));
}

TEST_CASE("EE cpu: VADD with a dest mask end to end, MAC/status follow the written lanes") {
    EeFixture f;
    set_vf(f, 1, ONE, TWO, THREE, FOUR);
    set_vf(f, 2, TEN, TWENTY, THIRTY, FORTY);
    set_vf(f, 3, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu);
    run1(f, as::cop2_s1(s1::VADD, vu::DX | vu::DZ, 2, 1, 3));  // vadd.xz vf3, vf1, vf2
    CHECK(vf_is(f, 3, ELEVEN, 0xDEADBEEFu, THIRTYTHREE, 0xDEADBEEFu));
    CHECK(vu0(f).mac == 0);
    CHECK(vu0(f).status == 0);
    run1(f, as::cop2_s1(s1::VADD, XYZW, 2, 1, 3));
    CHECK(vf_is(f, 3, ELEVEN, TWENTYTWO, THIRTYTHREE, FORTYFOUR));
    // vsub.xyzw vf4, vf1, vf1 -> zeros: MAC Z bits for all lanes, status Z + ZS.
    run1(f, as::cop2_s1(s1::VSUB, XYZW, 1, 1, 4));
    CHECK(vf_is(f, 4, ZERO, ZERO, ZERO, ZERO));
    CHECK(vu0(f).mac == 0x000Fu);
    CHECK(vu0(f).status == (vu::stat::Z | vu::stat::ZS));
    // vmul.w vf5, vf1, vf2 -> only w written and flagged.
    set_vf(f, 5, 1, 2, 3, 4);
    set_vf(f, 6, ONE, ONE, ONE, NEGONE);
    run1(f, as::cop2_s1(s1::VMUL, vu::DW, 6, 1, 5));
    CHECK(vf_is(f, 5, 1, 2, 3, 0xC0800000u));
    CHECK(vu0(f).mac == vu::mac::s_bit(3));
    CHECK(vu0(f).status == (vu::stat::S | vu::stat::ZS | vu::stat::SS));
    // Writing vf0 is ignored but the flags update.
    run1(f, as::cop2_s1(s1::VSUB, XYZW, 1, 1, 0));
    CHECK(vf_is(f, 0, 0, 0, 0, 0x3F800000u));
    CHECK(vu0(f).mac == 0x000Fu);
}

TEST_CASE("EE cpu: VADDbc/VMULbc broadcast ft's component; VADDq/VMULi use Q and I") {
    EeFixture f;
    set_vf(f, 1, ONE, TWO, THREE, FOUR);
    set_vf(f, 2, TEN, TWENTY, THIRTY, FORTY);
    run1(f, as::cop2_s1(s1::VADDbc | 0, XYZW, 2, 1, 3));  // vaddx
    CHECK(vf_is(f, 3, ELEVEN, 0x41400000u, 0x41500000u, 0x41600000u));
    run1(f, as::cop2_s1(s1::VMULbc | 3, XYZW, 2, 1, 3));  // vmulw: * 40
    CHECK(vf_is(f, 3, FORTY, 0x42A00000u, 0x42F00000u, 0x43200000u));
    run1(f, as::cop2_s1(s1::VMAXbc | 1, XYZW, 2, 1, 3));  // vmaxy: max(vf1, 20)
    CHECK(vf_is(f, 3, TWENTY, TWENTY, TWENTY, TWENTY));
    run1(f, as::cop2_s1(s1::VMINIbc | 2, XYZW, 2, 1, 3));  // vminiz: min(vf1, 30)
    CHECK(vf_is(f, 3, ONE, TWO, THREE, FOUR));
    vu0(f).q = TWO;
    vu0(f).i = THREE;
    run1(f, as::cop2_s1(s1::VADDq, XYZW, 0, 1, 3));
    CHECK(vf_is(f, 3, THREE, FOUR, FIVE, SIX));
    run1(f, as::cop2_s1(s1::VMULi, XYZW, 0, 1, 3));
    CHECK(vf_is(f, 3, THREE, SIX, 0x41100000u, 0x41400000u));
    run1(f, as::cop2_s1(s1::VMULq, XYZW, 0, 1, 3));
    CHECK(vf_is(f, 3, TWO, FOUR, SIX, 0x41000000u));
    run1(f, as::cop2_s1(s1::VSUBi, XYZW, 0, 1, 3));
    CHECK(vf_is(f, 3, 0xC0000000u, NEGONE, ZERO, ONE));
    run1(f, as::cop2_s1(s1::VMAXi, XYZW, 0, 1, 3));
    CHECK(vf_is(f, 3, THREE, THREE, THREE, FOUR));
    run1(f, as::cop2_s1(s1::VMINIi, XYZW, 0, 1, 3));
    CHECK(vf_is(f, 3, ONE, TWO, THREE, THREE));
}

TEST_CASE("EE cpu: ACC forms (VADDA/VMADDA/VMULA/VSUBA) and VMADD/VMSUB/VOPMULA/VOPMSUB") {
    EeFixture f;
    set_vf(f, 1, ONE, TWO, THREE, FOUR);
    set_vf(f, 2, TWO, TWO, TWO, TWO);
    run1(f, as::cop2_s2(s2::VADDA, XYZW, 2, 1));  // acc = vf1 + vf2
    CHECK(vu0(f).acc.w[0] == THREE);
    CHECK(vu0(f).acc.w[3] == SIX);
    run1(f, as::cop2_s1(s1::VMADD, XYZW, 2, 1, 3));  // vf3 = acc + vf1*vf2
    CHECK(vf_is(f, 3, FIVE, 0x41000000u, 0x41300000u, 0x41600000u));
    run1(f, as::cop2_s1(s1::VMSUB, XYZW, 2, 1, 3));  // vf3 = acc - vf1*vf2
    CHECK(vf_is(f, 3, ONE, ZERO, NEGONE, 0xC0000000u));
    run1(f, as::cop2_s2(s2::VMULA, XYZW, 2, 1));  // acc = vf1 * vf2
    CHECK(vu0(f).acc.w[2] == SIX);
    run1(f, as::cop2_s2(s2::VMADDA, vu::DX, 2, 1));  // acc.x += vf1.x * vf2.x
    CHECK(vu0(f).acc.w[0] == FOUR);
    CHECK(vu0(f).acc.w[1] == FOUR);
    run1(f, as::cop2_s2(s2::VSUBA, XYZW, 1, 2));  // acc = vf2 - vf1
    CHECK(vu0(f).acc.w[0] == ONE);
    CHECK(vu0(f).acc.w[3] == 0xC0000000u);
    run1(f, as::cop2_s2(s2::VMSUBAbc | 0, XYZW, 2, 1));  // acc -= vf1 * vf2.x
    CHECK(vu0(f).acc.w[0] == NEGONE);
    run1(f, as::cop2_s2(s2::VADDAbc | 3, XYZW, 0, 0));  // acc = vf0 + vf0.w = (1,1,1,2)
    CHECK(vu0(f).acc.w[0] == ONE);
    CHECK(vu0(f).acc.w[3] == TWO);
    run1(f, as::cop2_s2(s2::VMADDAq, XYZW, 0, 1));  // acc += vf1 * q (q = 0 at reset)
    CHECK(vu0(f).acc.w[0] == ONE);
    vu0(f).i = TEN;
    run1(f, as::cop2_s2(s2::VMULAi, XYZW, 0, 1));  // acc = vf1 * 10
    CHECK(vu0(f).acc.w[1] == TWENTY);
    // Outer product: (1,0,0) x (0,1,0) = (0,0,1).
    set_vf(f, 4, ONE, ZERO, ZERO, ZERO);
    set_vf(f, 5, ZERO, ONE, ZERO, ZERO);
    vu0(f).acc.w[3] = 0x77777777u;
    run1(f, as::cop2_s2(s2::VOPMULA, vu::DXYZ, 5, 4));
    CHECK(vu0(f).acc.w[3] == 0x77777777u);
    run1(f, as::cop2_s1(s1::VOPMSUB, vu::DXYZ, 4, 5, 6));
    CHECK(vf_is(f, 6, ZERO, ZERO, ONE, 0));
}

TEST_CASE("EE cpu: VLQI/VSQI post-increment and VLQD/VSQD pre-decrement through VU0 data memory") {
    EeFixture f;
    write_qw(f, kVu0Data + 0x20, 1, 2, 3, 4);
    write_qw(f, kVu0Data + 0x30, 5, 6, 7, 8);
    vu0(f).vi[1] = 2;
    run1(f, as::cop2_s2(s2::VLQI, XYZW, 4, 1));  // vlqi.xyzw vf4, (vi1++)
    CHECK(vf_is(f, 4, 1, 2, 3, 4));
    CHECK(vu0(f).vi[1] == 3);
    set_vf(f, 4, 9, 9, 9, 9);
    run1(f, as::cop2_s2(s2::VLQI, vu::DY | vu::DW, 4, 1));
    CHECK(vf_is(f, 4, 9, 6, 9, 8));
    CHECK(vu0(f).vi[1] == 4);
    run1(f, as::cop2_s2(s2::VLQD, XYZW, 4, 1));  // vlqd.xyzw vf4, (--vi1)
    CHECK(vf_is(f, 4, 5, 6, 7, 8));
    CHECK(vu0(f).vi[1] == 3);
    run1(f, as::cop2_s2(s2::VLQD, XYZW, 0, 1));  // vf0 stays constant, vi still moves
    CHECK(vf_is(f, 0, 0, 0, 0, 0x3F800000u));
    CHECK(vu0(f).vi[1] == 2);

    set_vf(f, 7, 0xA, 0xB, 0xC, 0xD);
    vu0(f).vi[2] = 5;
    run1(f, as::cop2_s2(s2::VSQI, XYZW, 2, 7));  // vsqi.xyzw vf7, (vi2++)
    CHECK(qw_is(f, kVu0Data + 0x50, 0xA, 0xB, 0xC, 0xD));
    CHECK(vu0(f).vi[2] == 6);
    write_qw(f, kVu0Data + 0x60, 1, 1, 1, 1);
    run1(f, as::cop2_s2(s2::VSQI, vu::DX | vu::DZ, 2, 7));
    CHECK(qw_is(f, kVu0Data + 0x60, 0xA, 1, 0xC, 1));
    CHECK(vu0(f).vi[2] == 7);
    run1(f, as::cop2_s2(s2::VSQD, XYZW, 2, 0));  // vsqd vf0, (--vi2)
    CHECK(qw_is(f, kVu0Data + 0x60, 0, 0, 0, 0x3F800000u));
    CHECK(vu0(f).vi[2] == 6);
    // Addresses wrap inside the 4 KB data memory and vi0 never increments.
    vu0(f).vi[3] = 0x102;
    run1(f, as::cop2_s2(s2::VLQI, XYZW, 8, 3));
    CHECK(vf_is(f, 8, 1, 2, 3, 4));
    run1(f, as::cop2_s2(s2::VLQI, XYZW, 8, 0));
    CHECK(vu0(f).vi[0] == 0);
}

TEST_CASE("EE cpu: VDIV/VSQRT/VRSQRT select fsf/ftf components, write Q and the status I/D bits; VWAITQ is a no-op") {
    EeFixture f;
    set_vf(f, 1, SIX, ZERO, 0xC0800000u, ONE);
    set_vf(f, 2, TWO, THREE, 0x41C80000u, ZERO);
    run1(f, as::cop2_s2(s2::VDIV, sel(0, 0), 2, 1));  // q = vf1.x / vf2.x = 3
    CHECK(vu0(f).q == THREE);
    CHECK(vu0(f).status == 0);
    run1(f, as::cop2_s2(s2::VDIV, sel(0, 3), 2, 1));  // 6 / 0 -> D
    CHECK(vu0(f).q == MAX);
    CHECK(vu0(f).status == (vu::stat::D | vu::stat::DS));
    run1(f, as::cop2_s2(s2::VDIV, sel(1, 3), 2, 1));  // 0 / 0 -> I
    CHECK(vu0(f).q == MAX);
    CHECK(vu0(f).status == (vu::stat::I | vu::stat::IS | vu::stat::DS));
    run1(f, as::cop2_s2(s2::VSQRT, sel(0, 2), 2, 1));  // sqrt(vf2.z = 25) = 5
    CHECK(vu0(f).q == FIVE);
    CHECK(vu0(f).status == (vu::stat::IS | vu::stat::DS));
    run1(f, as::cop2_s2(s2::VRSQRT, sel(3, 2), 2, 1));  // vf1.w / sqrt(vf2.z) = 0.2 (exact truncation)
    CHECK(vu0(f).q == 0x3E4CCCCCu);
    run1(f, as::cop2_s2(s2::VRSQRT, sel(2, 1), 2, 1));  // -4 / sqrt(3): no flags, negative
    CHECK((vu0(f).q & 0x80000000u) != 0);
    CHECK(vu0(f).status == (vu::stat::IS | vu::stat::DS));
    run1(f, as::cop2_s2(s2::VWAITQ, 0, 0, 0));
    CHECK(vu0(f).status == (vu::stat::IS | vu::stat::DS));
    run1(f, as::cop2_s2(s2::VNOP, 0, 0, 0));
    f.set64(8, 0xFFFFFFFFu);
    run1(f, as::ctc2(8, 16));  // sticky bits writable, current kept
    CHECK(vu0(f).status == 0xFC0u);
    run1(f, as::cfc2(9, 22));
    CHECK((f.r32(9) & 0x80000000u) != 0);
}

TEST_CASE("EE cpu: VFTOI/VITOF, VABS, VMOVE, VMR32 macro forms write ft") {
    EeFixture f;
    set_vf(f, 1, ONE, 0xBFC00000u, HALF, MAX);
    run1(f, as::cop2_s2(s2::VFTOI4, XYZW, 2, 1));  // vftoi4 vf2, vf1
    CHECK(vf_is(f, 2, 16, 0xFFFFFFE8u, 8, 0x7FFFFFFFu));
    run1(f, as::cop2_s2(s2::VFTOI0, XYZW, 2, 1));
    CHECK(vf_is(f, 2, 1, 0xFFFFFFFFu, 0, 0x7FFFFFFFu));
    run1(f, as::cop2_s2(s2::VFTOI12, vu::DX, 2, 1));
    CHECK(vf_is(f, 2, 4096, 0xFFFFFFFFu, 0, 0x7FFFFFFFu));
    run1(f, as::cop2_s2(s2::VFTOI15, vu::DX, 2, 1));
    CHECK(vf_is(f, 2, 32768, 0xFFFFFFFFu, 0, 0x7FFFFFFFu));
    set_vf(f, 3, 16, 0xFFFFFFF0u, 8, 0);
    run1(f, as::cop2_s2(s2::VITOF4, XYZW, 4, 3));
    CHECK(vf_is(f, 4, ONE, NEGONE, HALF, ZERO));
    run1(f, as::cop2_s2(s2::VITOF0, vu::DX, 4, 3));
    CHECK(vf_is(f, 4, 0x41800000u, NEGONE, HALF, ZERO));
    set_vf(f, 3, 4096, 32768, 0, 0);
    run1(f, as::cop2_s2(s2::VITOF12, vu::DX, 4, 3));
    run1(f, as::cop2_s2(s2::VITOF15, vu::DY, 4, 3));
    CHECK(vf_is(f, 4, ONE, ONE, HALF, ZERO));
    run1(f, as::cop2_s2(s2::VABS, XYZW, 5, 1));
    CHECK(vf_is(f, 5, ONE, 0x3FC00000u, HALF, MAX));
    run1(f, as::cop2_s2(s2::VMOVE, XYZW, 6, 1));
    CHECK(vf_is(f, 6, ONE, 0xBFC00000u, HALF, MAX));
    run1(f, as::cop2_s2(s2::VMR32, XYZW, 7, 1));
    CHECK(vf_is(f, 7, 0xBFC00000u, HALF, MAX, ONE));
    CHECK(vu0(f).mac == 0);
}

TEST_CASE("EE cpu: VMTIR/VMFIR move between vf components and vi") {
    EeFixture f;
    set_vf(f, 1, 0x12345678u, 0x9ABCDEF0u, 0xFFFF8001u, 0x00007FFFu);
    run1(f, as::cop2_s2(s2::VMTIR, sel(1, 0), 3, 1));  // vmtir vi3, vf1y
    CHECK(vu0(f).vi[3] == 0xDEF0u);
    run1(f, as::cop2_s2(s2::VMTIR, sel(3, 0), 0, 1));  // vi0 stays 0
    CHECK(vu0(f).vi[0] == 0);
    vu0(f).vi[4] = 0x8001u;
    set_vf(f, 2, 7, 7, 7, 7);
    run1(f, as::cop2_s2(s2::VMFIR, vu::DX | vu::DW, 2, 4));  // vmfir.xw vf2, vi4
    CHECK(vf_is(f, 2, 0xFFFF8001u, 7, 7, 0xFFFF8001u));
    vu0(f).vi[4] = 0x7FFFu;
    run1(f, as::cop2_s2(s2::VMFIR, XYZW, 2, 4));
    CHECK(vf_is(f, 2, 0x7FFFu, 0x7FFFu, 0x7FFFu, 0x7FFFu));
}

TEST_CASE("EE cpu: VRINIT/VRXOR/VRGET/VRNEXT drive the R register (CFC2 reads 23 bits)") {
    EeFixture f;
    set_vf(f, 1, 0x3F8ABCDEu, 0x3F800001u, 0, 0);
    run1(f, as::cop2_s2(s2::VRINIT, sel(0, 0), 0, 1));  // R = vf1.x mantissa
    run1(f, as::cfc2(9, 20));
    CHECK(f.r32(9) == 0x0ABCDEu);
    run1(f, as::cop2_s2(s2::VRXOR, sel(1, 0), 0, 1));
    CHECK(vu0(f).r == 0x0ABCDFu);
    set_vf(f, 2, 1, 2, 3, 4);
    run1(f, as::cop2_s2(s2::VRGET, vu::DX | vu::DY, 2, 0));
    CHECK(vf_is(f, 2, 0x3F8ABCDFu, 0x3F8ABCDFu, 3, 4));
    vu0(f).r = 0x10;
    run1(f, as::cop2_s2(s2::VRNEXT, XYZW, 2, 0));
    CHECK(vu0(f).r == 0x21u);
    CHECK(vf_is(f, 2, 0x3F800021u, 0x3F800021u, 0x3F800021u, 0x3F800021u));
}

TEST_CASE("EE cpu: VCLIP against |ft.w| shifts into the clip register (CFC2/CTC2 18)") {
    EeFixture f;
    set_vf(f, 1, TWO, 0xC0000000u, HALF, 0);
    set_vf(f, 2, 0, 0, 0, NEGONE);
    f.set64(8, 0x123456u);
    run1(f, as::ctc2(8, 18));
    run1(f, as::cop2_s2(s2::VCLIP, vu::DXYZ, 2, 1));  // vclipw.xyz vf1, vf2
    run1(f, as::cfc2(9, 18));
    CHECK(f.r32(9) == (((0x123456u << 6) | 0x09u) & 0xFFFFFFu));
}

TEST_CASE("EE cpu: BC2F/BC2T/BC2FL/BC2TL: VU0 is never busy at M1") {
    namespace k = opc::cop2;
    struct Row { u32 cond; u32 expect; };
    // +0: bc2x +3 ; +4: slot ori 1 ; +8: ori 2 ; +12: ori 4 ; +16: target ori 8 ; +20: nop
    const Row rows[] = {{k::BC2F, 9u}, {k::BC2FL, 9u}, {k::BC2T, 7u}, {k::BC2TL, 14u}};
    for (const Row& r : rows) {
        CAPTURE(r.cond);
        EeFixture f;
        f.load({as::bc2(r.cond, 3), as::ori(2, 2, 1), as::ori(2, 2, 2), as::ori(2, 2, 4), as::ori(2, 2, 8), as::nop()});
        REQUIRE(f.run(4) == StopReason::StepLimit);
        CHECK(f.r32(2) == r.expect);
    }
}

TEST_CASE("EE cpu: VCALLMS/VCALLMSR count under Cat::ee_op and continue") {
    EeFixture f;
    const u32 callms = as::cop2_s1(s1::VCALLMS, 0, 0, 0, 0) | (0x20u << 6);
    const u32 callmsr = as::cop2_s1(s1::VCALLMSR, 0, 0, 0, 0);
    f.load({callms, callms, callmsr, as::ori(2, 0, 5)});
    REQUIRE(f.run(4) == StopReason::StepLimit);
    CHECK_FALSE(f.core.s.halted);
    CHECK(f.r32(2) == 5);
    CHECK(g_counters.get(Cat::ee_op, op_signature(callms)) == 2);
    CHECK(g_counters.get(Cat::ee_op, op_signature(callmsr)) == 1);
    CHECK(g_counters.any_unimpl());
}

TEST_CASE("EE cpu: reserved COP2 encodings raise RI (fatal)") {
    {
        EeFixture f;
        f.load({as::cop2_s1(0x33u, 0, 0, 0, 0)});  // special1 hole
        CHECK(f.run(1) == StopReason::Fatal);
        CHECK(((f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT) ==
              cop0::exc::RESERVED_INSTRUCTION);
    }
    {
        EeFixture f;
        f.load({as::cop2_s2(0x44u, 0, 0, 0)});  // special2 beyond VRXOR
        CHECK(f.run(1) == StopReason::Fatal);
    }
    {
        EeFixture f;
        f.load({as::r(opc::COP2, 0x03u, 1, 2, 0, 0)});  // rs 3: not a COP2 move
        CHECK(f.run(1) == StopReason::Fatal);
    }
}
