// Loads and stores. The memory image and register inputs mirror
// third_party/ps2autotests/tests/cpu/ee/lsu.cpp so rows marked [hw] are
// direct reproductions of lsu.expected lines (printed d[1] hi, d[1] lo,
// d[0] hi, d[0] lo; stores print the quadword at the destination):
//   C_PATTERN[1] at kData, [0] at kData-16, [2] at kData+16
//   "I" rows: rt = SET_U32<0xABCD4321> = 0xFFFFFFFFABCD4321 (lui/ori)
//   "M" rows: rt = C_GARBAGE1 = {0x1337, 0x1338, 0x1339, 0x133A}
// The unaligned families are additionally swept over every offset against
// an independent byte-level model.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>

#include "ee/ee_regs.h"
#include "support/ee_fixture.h"
#include "support/mips_asm.h"

using namespace ps2;
using namespace ps2::ee;
using ps2::test::EeFixture;
namespace as = ps2::test::mips_asm;

namespace {

constexpr u32 kData = 0x00200000u;
constexpr u32 kPattern[3][4] = {
    {0x45678123u, 0x9ABCDEF0u, 0xDEADBEEFu, 0xC0DE1337u},
    {0x23456789u, 0xABCDEF01u, 0xBEEFDEADu, 0xC0DEC0DEu},
    {0x8899AABBu, 0xCCDDEEFFu, 0x00112233u, 0x44556677u},
};
constexpr u64 kGarbHi = 0x0000133A00001339ull;
constexpr u64 kGarbLo = 0x0000133800001337ull;
constexpr u64 kImmHi = kGarbHi;  // the "I" rows started from C_GARBAGE1 too
constexpr u64 kImmLo = 0xFFFFFFFFABCD4321ull;
constexpr u32 kRt = 7, kBase = 8;

void write_pattern(EeFixture& f) {
    for (u32 i = 0; i < 3; ++i)
        for (u32 j = 0; j < 4; ++j) f.bus.write<u32>(kData - 16u + i * 16u + j * 4u, kPattern[i][j]);
}

u32 exccode(const EeFixture& f) {
    return (f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT;
}

/// Runs `words` with r8 = kData and r7 = {hi, lo}; returns r7 afterwards.
u128 run_loads(EeFixture& f, std::initializer_list<u32> words, u64 rt_hi, u64 rt_lo) {
    write_pattern(f);
    f.load(words);
    f.set64(kBase, kData);
    f.set128(kRt, rt_hi, rt_lo);
    CHECK(f.run(static_cast<u64>(words.size())) == StopReason::StepLimit);
    return f.r128(kRt);
}

/// Runs `words` (stores) with the same inputs; returns the quadword at
/// kData + qw_off.
u128 run_stores(EeFixture& f, std::initializer_list<u32> words, u64 rt_hi, u64 rt_lo, s32 qw_off) {
    write_pattern(f);
    f.load(words);
    f.set64(kBase, kData);
    f.set128(kRt, rt_hi, rt_lo);
    CHECK(f.run(static_cast<u64>(words.size())) == StopReason::StepLimit);
    u128 q;
    f.bus.read128(kData + static_cast<u32>(qw_off), q);
    return q;
}

void CHECK_Q(const u128& q, u64 hi, u64 lo) {
    CHECK(q.d[1] == hi);
    CHECK(q.d[0] == lo);
}

// --- independent byte-level models of the unaligned families -------------------
// Little-endian. k = addr & (W-1). LWL/LDL load the k+1 bytes at
// [aligned, addr] into the TOP k+1 register bytes (reg[W-1-i] = mem[addr-i]);
// LWR/LDR load the W-k bytes at [addr, aligned+W) into the LOW register
// bytes (reg[i] = mem[addr+i]). Stores are the mirror images.
template <unsigned W>
u64 model_left_load(u64 old, const u8* aligned, unsigned k) {
    u8 b[W];
    std::memcpy(b, &old, W);
    for (unsigned i = 0; i <= k; ++i) b[W - 1 - i] = aligned[k - i];
    u64 r = 0;
    std::memcpy(&r, b, W);
    return r;
}
template <unsigned W>
u64 model_right_load(u64 old, const u8* aligned, unsigned k) {
    u8 b[W];
    std::memcpy(b, &old, W);
    for (unsigned i = 0; i + k < W; ++i) b[i] = aligned[k + i];
    u64 r = 0;
    std::memcpy(&r, b, W);
    return r;
}
template <unsigned W>
void model_left_store(u64 val, u8* aligned, unsigned k) {
    u8 b[W];
    std::memcpy(b, &val, W);
    for (unsigned i = 0; i <= k; ++i) aligned[k - i] = b[W - 1 - i];
}
template <unsigned W>
void model_right_store(u64 val, u8* aligned, unsigned k) {
    u8 b[W];
    std::memcpy(b, &val, W);
    for (unsigned i = 0; i + k < W; ++i) aligned[k + i] = b[i];
}

constexpr u64 sext32(u32 v) { return static_cast<u64>(static_cast<s64>(static_cast<s32>(v))); }

}  // namespace

// --- aligned loads ----------------------------------------------------------------

TEST_CASE("EE cpu: loadstore LB / LBU [hw]") {
    EeFixture f;
    CHECK_Q(run_loads(f, {as::lb(kRt, kBase, 0)}, kGarbHi, kGarbLo), kGarbHi, 0xFFFFFFFFFFFFFF89ull);
    CHECK_Q(run_loads(f, {as::lb(kRt, kBase, 16)}, kGarbHi, kGarbLo), kGarbHi, 0xFFFFFFFFFFFFFFBBull);
    CHECK_Q(run_loads(f, {as::lb(kRt, kBase, -16)}, kGarbHi, kGarbLo), kGarbHi, 0x23ull);
    CHECK_Q(run_loads(f, {as::lbu(kRt, kBase, 0)}, kGarbHi, kGarbLo), kGarbHi, 0x89ull);
    CHECK_Q(run_loads(f, {as::lbu(kRt, kBase, 16)}, kGarbHi, kGarbLo), kGarbHi, 0xBBull);
    CHECK_Q(run_loads(f, {as::lbu(kRt, kBase, -16)}, kGarbHi, kGarbLo), kGarbHi, 0x23ull);
    CHECK_Q(run_loads(f, {as::lb(kRt, kBase, 3)}, kGarbHi, kGarbLo), kGarbHi, 0x23ull);  // byte 3 of the word
}

TEST_CASE("EE cpu: loadstore LH / LHU [hw]") {
    EeFixture f;
    CHECK_Q(run_loads(f, {as::lh(kRt, kBase, 0)}, kGarbHi, kGarbLo), kGarbHi, 0x6789ull);
    CHECK_Q(run_loads(f, {as::lh(kRt, kBase, 16)}, kGarbHi, kGarbLo), kGarbHi, 0xFFFFFFFFFFFFAABBull);
    CHECK_Q(run_loads(f, {as::lh(kRt, kBase, -16)}, kGarbHi, kGarbLo), kGarbHi, 0xFFFFFFFFFFFF8123ull);
    CHECK_Q(run_loads(f, {as::lhu(kRt, kBase, 0)}, kGarbHi, kGarbLo), kGarbHi, 0x6789ull);
    CHECK_Q(run_loads(f, {as::lhu(kRt, kBase, 16)}, kGarbHi, kGarbLo), kGarbHi, 0xAABBull);
    CHECK_Q(run_loads(f, {as::lhu(kRt, kBase, -16)}, kGarbHi, kGarbLo), kGarbHi, 0x8123ull);
    CHECK_Q(run_loads(f, {as::lh(kRt, kBase, 2)}, kGarbHi, kGarbLo), kGarbHi, 0x2345ull);
}

TEST_CASE("EE cpu: loadstore LW sign-extends, LWU zero-extends to 64 bits [hw]") {
    EeFixture f;
    CHECK_Q(run_loads(f, {as::lw(kRt, kBase, 0)}, kGarbHi, kGarbLo), kGarbHi, 0x23456789ull);
    CHECK_Q(run_loads(f, {as::lw(kRt, kBase, 16)}, kGarbHi, kGarbLo), kGarbHi, 0xFFFFFFFF8899AABBull);
    CHECK_Q(run_loads(f, {as::lw(kRt, kBase, -16)}, kGarbHi, kGarbLo), kGarbHi, 0x45678123ull);
    CHECK_Q(run_loads(f, {as::lwu(kRt, kBase, 0)}, kGarbHi, kGarbLo), kGarbHi, 0x23456789ull);
    CHECK_Q(run_loads(f, {as::lwu(kRt, kBase, 16)}, kGarbHi, kGarbLo), kGarbHi, 0x8899AABBull);
    CHECK_Q(run_loads(f, {as::lwu(kRt, kBase, -16)}, kGarbHi, kGarbLo), kGarbHi, 0x45678123ull);
    CHECK_Q(run_loads(f, {as::lw(kRt, kBase, 4)}, kGarbHi, kGarbLo), kGarbHi, 0xFFFFFFFFABCDEF01ull);
}

TEST_CASE("EE cpu: loadstore LD [hw]") {
    EeFixture f;
    CHECK_Q(run_loads(f, {as::ld(kRt, kBase, 0)}, kGarbHi, kGarbLo), kGarbHi, 0xABCDEF0123456789ull);
    CHECK_Q(run_loads(f, {as::ld(kRt, kBase, 16)}, kGarbHi, kGarbLo), kGarbHi, 0xCCDDEEFF8899AABBull);
    CHECK_Q(run_loads(f, {as::ld(kRt, kBase, -16)}, kGarbHi, kGarbLo), kGarbHi, 0x9ABCDEF045678123ull);
    CHECK_Q(run_loads(f, {as::ld(kRt, kBase, 8)}, kGarbHi, kGarbLo), kGarbHi, 0xC0DEC0DEBEEFDEADull);
}

TEST_CASE("EE cpu: loadstore there is no load delay slot [hw]") {
    // lsudelay.expected: "lw: 13371337"
    EeFixture f;
    f.bus.write<u32>(kData, 0x13371337u);
    f.load({as::lw(kRt, kBase, 0), as::or_(9, 0, kRt)});
    f.set64(kBase, kData);
    f.set64(kRt, 0x11223344ull);
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.r64(9) == 0x13371337ull);
}

TEST_CASE("EE cpu: loadstore effective address is rs.w[0] + simm with 32-bit wrap") {
    EeFixture f;
    f.bus.write<u32>(0x10u, 0xCAFEBABEu);
    f.load({as::lw(kRt, kBase, 0x20)});
    f.set64(kBase, 0xFFFFFFFFFFFFFFF0ull);  // upper bits ignored; low word wraps to 0x10
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r64(kRt) == 0xFFFFFFFFCAFEBABEull);
}

// --- unaligned loads ------------------------------------------------------------

TEST_CASE("EE cpu: loadstore LWL / LWR hardware rows [hw]") {
    EeFixture f;
    // I rows (rt = 0xFFFFFFFFABCD4321)
    CHECK_Q(run_loads(f, {as::lwl(kRt, kBase, 0)}, kImmHi, kImmLo), kImmHi, 0xFFFFFFFF89CD4321ull);
    CHECK_Q(run_loads(f, {as::lwr(kRt, kBase, 0)}, kImmHi, kImmLo), kImmHi, 0x0000000023456789ull);
    CHECK_Q(run_loads(f, {as::lwl(kRt, kBase, 1)}, kImmHi, kImmLo), kImmHi, 0x0000000067894321ull);
    CHECK_Q(run_loads(f, {as::lwr(kRt, kBase, 1)}, kImmHi, kImmLo), kImmHi, 0xFFFFFFFFAB234567ull);
    CHECK_Q(run_loads(f, {as::lwl(kRt, kBase, 0), as::lwr(kRt, kBase, 3)}, kImmHi, kImmLo), kImmHi,
            0xFFFFFFFF89CD4323ull);
    // M rows (rt = C_GARBAGE1)
    CHECK_Q(run_loads(f, {as::lwl(kRt, kBase, 0)}, kGarbHi, kGarbLo), kGarbHi, 0xFFFFFFFF89001337ull);
    CHECK_Q(run_loads(f, {as::lwr(kRt, kBase, 0)}, kGarbHi, kGarbLo), kGarbHi, 0x0000000023456789ull);
    CHECK_Q(run_loads(f, {as::lwl(kRt, kBase, 1)}, kGarbHi, kGarbLo), kGarbHi, 0x0000000067891337ull);
    // Partial LWR keeps the upper 32 bits of d[0] (the MIPS64 "unpredictable" case).
    CHECK_Q(run_loads(f, {as::lwr(kRt, kBase, 1)}, kGarbHi, kGarbLo), kGarbHi, 0x0000133800234567ull);
    CHECK_Q(run_loads(f, {as::lwl(kRt, kBase, 0), as::lwr(kRt, kBase, 3)}, kGarbHi, kGarbLo), kGarbHi,
            0xFFFFFFFF89001323ull);
}

TEST_CASE("EE cpu: loadstore LWL / LWR every offset against the byte model") {
    const u64 olds[] = {0xFFFFFFFFABCD4321ull, kGarbLo, 0, 0xFFFFFFFFFFFFFFFFull};
    u8 mem[4];
    std::memcpy(mem, &kPattern[1][0], 4);
    for (u64 old : olds) {
        for (unsigned k = 0; k < 4; ++k) {
            EeFixture f;
            CAPTURE(old);
            CAPTURE(k);
            const u32 lwl_r = static_cast<u32>(model_left_load<4>(old, mem, k));
            CHECK(run_loads(f, {as::lwl(kRt, kBase, static_cast<s32>(k))}, kGarbHi, old).d[0] == sext32(lwl_r));
            const u32 lwr_r = static_cast<u32>(model_right_load<4>(old, mem, k));
            const u64 expect = (k == 0) ? sext32(lwr_r) : ((old & 0xFFFFFFFF00000000ull) | lwr_r);
            CHECK(run_loads(f, {as::lwr(kRt, kBase, static_cast<s32>(k))}, kGarbHi, old).d[0] == expect);
            // The pair reassembles the unaligned word at kData + k.
            u32 unaligned = 0;
            std::memcpy(&unaligned, reinterpret_cast<const u8*>(&kPattern[1][0]) + k, 4);
            const u128 pair = run_loads(f, {as::lwl(kRt, kBase, static_cast<s32>(k) + 3), as::lwr(kRt, kBase, static_cast<s32>(k))},
                                        kGarbHi, old);
            CHECK(static_cast<u32>(pair.d[0]) == unaligned);
        }
    }
}

TEST_CASE("EE cpu: loadstore LDL / LDR hardware rows [hw]") {
    EeFixture f;
    CHECK_Q(run_loads(f, {as::ldl(kRt, kBase, 0)}, kImmHi, kImmLo), kImmHi, 0x89FFFFFFABCD4321ull);
    CHECK_Q(run_loads(f, {as::ldr(kRt, kBase, 0)}, kImmHi, kImmLo), kImmHi, 0xABCDEF0123456789ull);
    CHECK_Q(run_loads(f, {as::ldl(kRt, kBase, 1)}, kImmHi, kImmLo), kImmHi, 0x6789FFFFABCD4321ull);
    CHECK_Q(run_loads(f, {as::ldr(kRt, kBase, 1)}, kImmHi, kImmLo), kImmHi, 0xFFABCDEF01234567ull);
    CHECK_Q(run_loads(f, {as::ldl(kRt, kBase, 0), as::ldr(kRt, kBase, 7)}, kImmHi, kImmLo), kImmHi,
            0x89FFFFFFABCD43ABull);
    CHECK_Q(run_loads(f, {as::ldl(kRt, kBase, 0)}, kGarbHi, kGarbLo), kGarbHi, 0x8900133800001337ull);
    CHECK_Q(run_loads(f, {as::ldr(kRt, kBase, 0)}, kGarbHi, kGarbLo), kGarbHi, 0xABCDEF0123456789ull);
    CHECK_Q(run_loads(f, {as::ldl(kRt, kBase, 1)}, kGarbHi, kGarbLo), kGarbHi, 0x6789133800001337ull);
    CHECK_Q(run_loads(f, {as::ldr(kRt, kBase, 1)}, kGarbHi, kGarbLo), kGarbHi, 0x00ABCDEF01234567ull);
    CHECK_Q(run_loads(f, {as::ldl(kRt, kBase, 0), as::ldr(kRt, kBase, 7)}, kGarbHi, kGarbLo), kGarbHi,
            0x89001338000013ABull);
}

TEST_CASE("EE cpu: loadstore LDL / LDR every offset against the byte model") {
    const u64 olds[] = {0xFFFFFFFFABCD4321ull, kGarbLo, 0x0123456789ABCDEFull};
    u8 mem[8];
    std::memcpy(mem, &kPattern[1][0], 8);
    for (u64 old : olds) {
        for (unsigned k = 0; k < 8; ++k) {
            EeFixture f;
            CAPTURE(old);
            CAPTURE(k);
            CHECK(run_loads(f, {as::ldl(kRt, kBase, static_cast<s32>(k))}, kGarbHi, old).d[0] ==
                  model_left_load<8>(old, mem, k));
            CHECK(run_loads(f, {as::ldr(kRt, kBase, static_cast<s32>(k))}, kGarbHi, old).d[0] ==
                  model_right_load<8>(old, mem, k));
            u64 unaligned = 0;
            std::memcpy(&unaligned, reinterpret_cast<const u8*>(&kPattern[1][0]) + k, 8);
            const u128 pair = run_loads(f, {as::ldl(kRt, kBase, static_cast<s32>(k) + 7), as::ldr(kRt, kBase, static_cast<s32>(k))},
                                        kGarbHi, old);
            CHECK(pair.d[0] == unaligned);
        }
    }
}

// --- LQ / SQ ---------------------------------------------------------------------------

TEST_CASE("EE cpu: loadstore LQ moves 128 bits and ignores the low 4 address bits [hw]") {
    EeFixture f;
    CHECK_Q(run_loads(f, {as::lq(kRt, kBase, 0)}, kGarbHi, kGarbLo), 0xC0DEC0DEBEEFDEADull, 0xABCDEF0123456789ull);
    CHECK_Q(run_loads(f, {as::lq(kRt, kBase, 16)}, kGarbHi, kGarbLo), 0x4455667700112233ull, 0xCCDDEEFF8899AABBull);
    CHECK_Q(run_loads(f, {as::lq(kRt, kBase, -16)}, kGarbHi, kGarbLo), 0xC0DE1337DEADBEEFull, 0x9ABCDEF045678123ull);
    CHECK_Q(run_loads(f, {as::lq(kRt, kBase, 11)}, kGarbHi, kGarbLo), 0xC0DEC0DEBEEFDEADull, 0xABCDEF0123456789ull);
    CHECK_Q(run_loads(f, {as::lq(kRt, kBase, 15)}, kImmHi, kImmLo), 0xC0DEC0DEBEEFDEADull, 0xABCDEF0123456789ull);
    CHECK_FALSE(f.core.s.halted);  // never traps
}

TEST_CASE("EE cpu: loadstore SQ stores all 128 bits at the aligned quadword [hw]") {
    EeFixture f;
    CHECK_Q(run_stores(f, {as::sq(kRt, kBase, 0)}, kImmHi, kImmLo, 0), kGarbHi, 0xFFFFFFFFABCD4321ull);
    CHECK_Q(run_stores(f, {as::sq(kRt, kBase, 16)}, kImmHi, kImmLo, 16), kGarbHi, 0xFFFFFFFFABCD4321ull);
    CHECK_Q(run_stores(f, {as::sq(kRt, kBase, -16)}, kImmHi, kImmLo, -16), kGarbHi, 0xFFFFFFFFABCD4321ull);
    CHECK_Q(run_stores(f, {as::sq(kRt, kBase, 11)}, kImmHi, kImmLo, 0), kGarbHi, 0xFFFFFFFFABCD4321ull);
    CHECK_Q(run_stores(f, {as::sq(kRt, kBase, 11)}, kGarbHi, kGarbLo, 0), kGarbHi, kGarbLo);
    // Neighbouring quadwords untouched by the +11 store.
    u128 q;
    f.bus.read128(kData + 16, q);
    CHECK_Q(q, 0x4455667700112233ull, 0xCCDDEEFF8899AABBull);
    f.bus.read128(kData - 16, q);
    CHECK_Q(q, 0xC0DE1337DEADBEEFull, 0x9ABCDEF045678123ull);
}

// --- aligned stores ------------------------------------------------------------------

TEST_CASE("EE cpu: loadstore SB / SH / SW / SD [hw]") {
    EeFixture f;
    CHECK_Q(run_stores(f, {as::sb(kRt, kBase, 0)}, kImmHi, kImmLo, 0), 0xC0DEC0DEBEEFDEADull, 0xABCDEF0123456721ull);
    CHECK_Q(run_stores(f, {as::sb(kRt, kBase, 16)}, kImmHi, kImmLo, 16), 0x4455667700112233ull, 0xCCDDEEFF8899AA21ull);
    CHECK_Q(run_stores(f, {as::sb(kRt, kBase, -16)}, kGarbHi, kGarbLo, -16), 0xC0DE1337DEADBEEFull, 0x9ABCDEF045678137ull);
    CHECK_Q(run_stores(f, {as::sh(kRt, kBase, 0)}, kImmHi, kImmLo, 0), 0xC0DEC0DEBEEFDEADull, 0xABCDEF0123454321ull);
    CHECK_Q(run_stores(f, {as::sh(kRt, kBase, -16)}, kGarbHi, kGarbLo, -16), 0xC0DE1337DEADBEEFull, 0x9ABCDEF045671337ull);
    CHECK_Q(run_stores(f, {as::sw(kRt, kBase, 0)}, kImmHi, kImmLo, 0), 0xC0DEC0DEBEEFDEADull, 0xABCDEF01ABCD4321ull);
    CHECK_Q(run_stores(f, {as::sw(kRt, kBase, 16)}, kGarbHi, kGarbLo, 16), 0x4455667700112233ull, 0xCCDDEEFF00001337ull);
    CHECK_Q(run_stores(f, {as::sd(kRt, kBase, 0)}, kImmHi, kImmLo, 0), 0xC0DEC0DEBEEFDEADull, 0xFFFFFFFFABCD4321ull);
    CHECK_Q(run_stores(f, {as::sd(kRt, kBase, 16)}, kGarbHi, kGarbLo, 16), 0x4455667700112233ull, 0x0000133800001337ull);
    CHECK_Q(run_stores(f, {as::sd(kRt, kBase, 8)}, kGarbHi, kGarbLo, 0), 0x0000133800001337ull, 0xABCDEF0123456789ull);
}

// --- unaligned stores ----------------------------------------------------------------

TEST_CASE("EE cpu: loadstore SWL / SWR merge into the aligned word [hw]") {
    EeFixture f;
    constexpr u64 hi = 0xC0DEC0DEBEEFDEADull;
    CHECK_Q(run_stores(f, {as::swl(kRt, kBase, 0)}, kImmHi, kImmLo, 0), hi, 0xABCDEF01234567ABull);
    CHECK_Q(run_stores(f, {as::swr(kRt, kBase, 0)}, kImmHi, kImmLo, 0), hi, 0xABCDEF01ABCD4321ull);
    CHECK_Q(run_stores(f, {as::swl(kRt, kBase, 1)}, kImmHi, kImmLo, 0), hi, 0xABCDEF012345ABCDull);
    CHECK_Q(run_stores(f, {as::swr(kRt, kBase, 1)}, kImmHi, kImmLo, 0), hi, 0xABCDEF01CD432189ull);
    CHECK_Q(run_stores(f, {as::swl(kRt, kBase, 0), as::swr(kRt, kBase, 3)}, kImmHi, kImmLo, 0), hi, 0xABCDEF01214567ABull);
    CHECK_Q(run_stores(f, {as::swl(kRt, kBase, 0)}, kGarbHi, kGarbLo, 0), hi, 0xABCDEF0123456700ull);
    CHECK_Q(run_stores(f, {as::swr(kRt, kBase, 0)}, kGarbHi, kGarbLo, 0), hi, 0xABCDEF0100001337ull);
    CHECK_Q(run_stores(f, {as::swl(kRt, kBase, 1)}, kGarbHi, kGarbLo, 0), hi, 0xABCDEF0123450000ull);
    CHECK_Q(run_stores(f, {as::swr(kRt, kBase, 1)}, kGarbHi, kGarbLo, 0), hi, 0xABCDEF0100133789ull);
    CHECK_Q(run_stores(f, {as::swl(kRt, kBase, 0), as::swr(kRt, kBase, 3)}, kGarbHi, kGarbLo, 0), hi, 0xABCDEF0137456700ull);
}

TEST_CASE("EE cpu: loadstore SDL / SDR merge into the aligned doubleword [hw]") {
    EeFixture f;
    constexpr u64 hi = 0xC0DEC0DEBEEFDEADull;
    CHECK_Q(run_stores(f, {as::sdl(kRt, kBase, 0)}, kImmHi, kImmLo, 0), hi, 0xABCDEF01234567FFull);
    CHECK_Q(run_stores(f, {as::sdr(kRt, kBase, 0)}, kImmHi, kImmLo, 0), hi, 0xFFFFFFFFABCD4321ull);
    CHECK_Q(run_stores(f, {as::sdl(kRt, kBase, 1)}, kImmHi, kImmLo, 0), hi, 0xABCDEF012345FFFFull);
    CHECK_Q(run_stores(f, {as::sdr(kRt, kBase, 1)}, kImmHi, kImmLo, 0), hi, 0xFFFFFFABCD432189ull);
    CHECK_Q(run_stores(f, {as::sdl(kRt, kBase, 0), as::sdr(kRt, kBase, 7)}, kImmHi, kImmLo, 0), hi, 0x21CDEF01234567FFull);
    CHECK_Q(run_stores(f, {as::sdl(kRt, kBase, 0)}, kGarbHi, kGarbLo, 0), hi, 0xABCDEF0123456700ull);
    CHECK_Q(run_stores(f, {as::sdr(kRt, kBase, 0)}, kGarbHi, kGarbLo, 0), hi, 0x0000133800001337ull);
    CHECK_Q(run_stores(f, {as::sdl(kRt, kBase, 1)}, kGarbHi, kGarbLo, 0), hi, 0xABCDEF0123450000ull);
    CHECK_Q(run_stores(f, {as::sdr(kRt, kBase, 1)}, kGarbHi, kGarbLo, 0), hi, 0x0013380000133789ull);
    CHECK_Q(run_stores(f, {as::sdl(kRt, kBase, 0), as::sdr(kRt, kBase, 7)}, kGarbHi, kGarbLo, 0), hi, 0x37CDEF0123456700ull);
}

TEST_CASE("EE cpu: loadstore SWL / SWR / SDL / SDR every offset against the byte model") {
    const u64 val = 0x0123456789ABCDEFull;
    for (unsigned k = 0; k < 8; ++k) {
        CAPTURE(k);
        u8 mem[16];
        std::memcpy(mem, &kPattern[1][0], 16);
        if (k < 4) {
            EeFixture f;
            u8 expect[4];
            std::memcpy(expect, mem, 4);
            model_left_store<4>(val, expect, k);
            u32 e;
            std::memcpy(&e, expect, 4);
            CHECK(static_cast<u32>(run_stores(f, {as::swl(kRt, kBase, static_cast<s32>(k))}, kGarbHi, val, 0).d[0]) == e);
            std::memcpy(expect, mem, 4);
            model_right_store<4>(val, expect, k);
            std::memcpy(&e, expect, 4);
            CHECK(static_cast<u32>(run_stores(f, {as::swr(kRt, kBase, static_cast<s32>(k))}, kGarbHi, val, 0).d[0]) == e);
            // swl at k+3 / swr at k writes the unaligned word at kData + k.
            const u128 q = run_stores(f, {as::swl(kRt, kBase, static_cast<s32>(k) + 3), as::swr(kRt, kBase, static_cast<s32>(k))}, kGarbHi, val, 0);
            u8 got[16];
            std::memcpy(got, &q, 16);
            u32 stored;
            std::memcpy(&stored, got + k, 4);
            CHECK(stored == static_cast<u32>(val));
        }
        EeFixture g;
        u8 expect8[8];
        std::memcpy(expect8, mem, 8);
        model_left_store<8>(val, expect8, k);
        u64 e8;
        std::memcpy(&e8, expect8, 8);
        CHECK(run_stores(g, {as::sdl(kRt, kBase, static_cast<s32>(k))}, kGarbHi, val, 0).d[0] == e8);
        std::memcpy(expect8, mem, 8);
        model_right_store<8>(val, expect8, k);
        std::memcpy(&e8, expect8, 8);
        CHECK(run_stores(g, {as::sdr(kRt, kBase, static_cast<s32>(k))}, kGarbHi, val, 0).d[0] == e8);
        const u128 q = run_stores(g, {as::sdl(kRt, kBase, static_cast<s32>(k) + 7), as::sdr(kRt, kBase, static_cast<s32>(k))}, kGarbHi, val, 0);
        u8 got[16];
        std::memcpy(got, &q, 16);
        u64 stored;
        std::memcpy(&stored, got + k, 8);
        CHECK(stored == val);
    }
}

// --- alignment traps ------------------------------------------------------------------

TEST_CASE("EE cpu: loadstore misaligned loads raise Address Error (load) with BadVAddr, rt untouched") {
    struct Row {
        u32 word;
        u32 off;
    };
    const Row rows[] = {
        {as::lh(kRt, kBase, 1), 1},  {as::lhu(kRt, kBase, 3), 3}, {as::lw(kRt, kBase, 2), 2},
        {as::lwu(kRt, kBase, 1), 1}, {as::ld(kRt, kBase, 4), 4},  {as::ld(kRt, kBase, 1), 1},
    };
    for (const Row& r : rows) {
        EeFixture f;
        write_pattern(f);
        f.load({r.word});
        f.set64(kBase, kData);
        f.set128(kRt, kGarbHi, kGarbLo);
        CAPTURE(r.word);
        CHECK(f.run(1) == StopReason::Fatal);
        CHECK(exccode(f) == cop0::exc::ADDRESS_ERROR_LOAD);
        CHECK(f.cop0(cop0::BADVADDR) == kData + r.off);
        CHECK(f.cop0(cop0::EPC) == EeFixture::kBase);
        CHECK(f.r128(kRt).d[0] == kGarbLo);
        CHECK(f.r128(kRt).d[1] == kGarbHi);
    }
}

TEST_CASE("EE cpu: loadstore misaligned stores raise Address Error (store) and leave memory alone") {
    struct Row {
        u32 word;
        u32 off;
    };
    const Row rows[] = {
        {as::sh(kRt, kBase, 1), 1}, {as::sw(kRt, kBase, 2), 2}, {as::sw(kRt, kBase, 1), 1}, {as::sd(kRt, kBase, 4), 4},
    };
    for (const Row& r : rows) {
        EeFixture f;
        write_pattern(f);
        f.load({r.word});
        f.set64(kBase, kData);
        f.set128(kRt, kImmHi, kImmLo);
        CAPTURE(r.word);
        CHECK(f.run(1) == StopReason::Fatal);
        CHECK(exccode(f) == cop0::exc::ADDRESS_ERROR_STORE);
        CHECK(f.cop0(cop0::BADVADDR) == kData + r.off);
        u128 q;
        f.bus.read128(kData, q);
        CHECK_Q(q, 0xC0DEC0DEBEEFDEADull, 0xABCDEF0123456789ull);
    }
}

TEST_CASE("EE cpu: loadstore LB / SB / LWL / LWR / LDL / LDR never trap on any offset") {
    for (u32 k = 0; k < 8; ++k) {
        EeFixture f;
        write_pattern(f);
        f.load({as::lb(kRt, kBase, static_cast<s32>(k)), as::lbu(kRt, kBase, static_cast<s32>(k)),
                as::lwl(kRt, kBase, static_cast<s32>(k)), as::lwr(kRt, kBase, static_cast<s32>(k)),
                as::ldl(kRt, kBase, static_cast<s32>(k)), as::ldr(kRt, kBase, static_cast<s32>(k)),
                as::sb(kRt, kBase, static_cast<s32>(k)), as::swl(kRt, kBase, static_cast<s32>(k)),
                as::swr(kRt, kBase, static_cast<s32>(k)), as::sdl(kRt, kBase, static_cast<s32>(k)),
                as::sdr(kRt, kBase, static_cast<s32>(k)), as::lq(kRt, kBase, static_cast<s32>(k)),
                as::sq(kRt, kBase, static_cast<s32>(k))});
        f.set64(kBase, kData);
        CAPTURE(k);
        CHECK(f.run(13) == StopReason::StepLimit);
        CHECK_FALSE(f.core.s.halted);
    }
}
