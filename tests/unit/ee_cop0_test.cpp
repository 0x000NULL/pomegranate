// COP0: MFC0/MTC0 register semantics (virtual Count, Cause merge, Status
// write mask, Compare acknowledging IP7), BC0 on CPCOND0, the TLB scratch
// ops, ERET, EI and DI.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include "ee/ee_regs.h"
#include "support/ee_fixture.h"
#include "support/mips_asm.h"

using namespace ps2;
using namespace ps2::ee;
using ps2::test::EeFixture;
namespace as = ps2::test::mips_asm;

namespace {

constexpr u32 B = EeFixture::kBase;
constexpr u64 kHi = 0x1122334455667788ull;

u32 exccode(const EeFixture& f) {
    return (f.cop0(cop0::CAUSE) & cop0::cause::EXCCODE_MASK) >> cop0::cause::EXCCODE_SHIFT;
}

constexpr u32 tlbr() { return as::cop0_co(opc::cop0::co::TLBR); }
constexpr u32 tlbwr() { return as::cop0_co(opc::cop0::co::TLBWR); }
constexpr u32 tlbp() { return as::cop0_co(opc::cop0::co::TLBP); }

/// Same layout as the branch harness: branch at B+0 with offset +3, slot
/// writes r1, fall-through writes r2/r3, target (B+16) writes r4.
enum class Outcome { Taken, NotTaken, NotTakenSlotSkipped, Bad };
Outcome run_bc0(EeFixture& f, u32 cond, bool cpcond0) {
    f.load({as::bc0(cond, 3), as::addiu(1, 0, 1), as::addiu(2, 0, 2), as::addiu(3, 0, 3), as::addiu(4, 0, 4)});
    for (unsigned r = 1; r <= 4; ++r) f.set64(r, 0);  // registers persist across calls
    f.core.s.cpcond0 = cpcond0;
    if (f.run(3) != StopReason::StepLimit) return Outcome::Bad;
    const u64 r1 = f.r64(1), r2 = f.r64(2), r3 = f.r64(3), r4 = f.r64(4);
    if (r1 == 1 && r2 == 0 && r3 == 0 && r4 == 4 && f.pc() == B + 20) return Outcome::Taken;
    if (r1 == 1 && r2 == 2 && r3 == 0 && r4 == 0 && f.pc() == B + 12) return Outcome::NotTaken;
    if (r1 == 0 && r2 == 2 && r3 == 3 && r4 == 0 && f.pc() == B + 16) return Outcome::NotTakenSlotSkipped;
    return Outcome::Bad;
}

}  // namespace

// --- MFC0 / MTC0 ------------------------------------------------------------------

TEST_CASE("EE cpu: cop0 MFC0 Count is virtual and MTC0 Count rebases it") {
    EeFixture f;
    std::vector<u32> prog(5, as::nop());
    prog.push_back(as::mfc0(1, cop0::COUNT));
    prog.push_back(as::addiu(2, 0, 1000));
    prog.push_back(as::mtc0(2, cop0::COUNT));
    prog.push_back(as::mfc0(3, cop0::COUNT));
    f.load(prog);
    f.set128(1, kHi, 0);
    CHECK(f.run(6) == StopReason::StepLimit);
    CHECK(f.r64(1) == 5);  // five instructions had retired when MFC0 executed
    CHECK(f.r128(1).d[1] == kHi);
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r64(3) == 1001);  // Count was 1000 at the MTC0, one cycle later 1001
    CHECK(f.core.cop0_count() == 1002);
    CHECK(f.core.s.cop0.r[cop0::COUNT] == 0);  // the raw slot is never used
    // MTC0 Count alone requests an interrupt recheck.
    f.load({as::mtc0(2, cop0::COUNT)});
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.core.s.irq_recheck);
}

TEST_CASE("EE cpu: cop0 MFC0 sign-extends the 32-bit register and preserves d[1]") {
    EeFixture f;
    f.load({as::mfc0(1, cop0::STATUS), as::mfc0(2, cop0::PRID), as::mfc0(3, cop0::CONFIG)});
    f.set_cop0(cop0::STATUS, 0xF0C39C1Fu);
    f.set128(1, kHi, 0);
    f.set128(2, kHi, 0);
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.r64(1) == 0xFFFFFFFFF0C39C1Full);
    CHECK(f.r128(1).d[1] == kHi);
    CHECK(f.r64(2) == cop0::PRID_R5900);
    CHECK(f.r64(3) == cop0::CONFIG_BOOT);
}

TEST_CASE("EE cpu: cop0 MTC0 Status keeps only the writable bits and requests an interrupt recheck") {
    EeFixture f;
    f.load({as::mtc0(1, cop0::STATUS), as::nop()});
    f.set64(1, 0xFFFFFFFFull);
    CHECK(f.run(1) == StopReason::StepLimit);
    using namespace cop0::status;
    const u32 writable = CU_MASK | BEV | DEV | EDI | EIE | IM7 | IM3 | IM2 | BEM | KSU_MASK | ERL | EXL | IE;
    CHECK(writable == 0xF0C39C1Fu);
    CHECK(f.cop0(cop0::STATUS) == writable);
    CHECK((f.cop0(cop0::STATUS) & CH) == 0);
    CHECK(f.core.s.irq_recheck);
    // A NOP does not request a recheck (run_steps consumed the previous one).
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK_FALSE(f.core.s.irq_recheck);
    // Clearing IE masks a line raised afterwards.
    f.load({as::mtc0(1, cop0::STATUS), as::nop(), as::nop()});
    f.set64(1, cop0::STATUS_BOOT & ~IE);
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.cop0(cop0::STATUS) == (cop0::STATUS_BOOT & ~IE));
    f.core.set_int_line(0, true);
    CHECK_FALSE(f.core.interrupt_deliverable());
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.hook.interrupts_seen == 0);
}

TEST_CASE("EE cpu: cop0 MTC0 Cause writes only the software IP0/IP1 bits") {
    EeFixture f;
    f.load({as::mtc0(1, cop0::CAUSE), as::mfc0(2, cop0::CAUSE)});
    f.set_cop0(cop0::CAUSE, (cop0::exc::SYSCALL << cop0::cause::EXCCODE_SHIFT) | cop0::cause::BD);
    f.set64(1, 0xFFFFFFFFull);
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.cop0(cop0::CAUSE) == ((cop0::exc::SYSCALL << cop0::cause::EXCCODE_SHIFT) | cop0::cause::BD | 0x300u));
    CHECK(f.r64(2) == 0xFFFFFFFF80000320ull);  // MFC0 reads the same (sign-extended)
    // MFC0 Cause merges the live INT0/INT1 lines.
    f.load({as::mfc0(2, cop0::CAUSE)});
    f.core.set_int_line(1, true);
    f.set_cop0(cop0::STATUS, cop0::STATUS_BOOT & ~cop0::status::IE);  // keep it from being taken
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK((f.r64(2) & cop0::cause::IP3) != 0);
    CHECK((f.cop0(cop0::CAUSE) & cop0::cause::IP3) == 0);  // never stored
}

TEST_CASE("EE cpu: cop0 MTC0 Compare stores the value and clears the pending IP7") {
    EeFixture f;
    f.load({as::mtc0(1, cop0::COMPARE), as::mfc0(2, cop0::COMPARE)});
    f.set_cop0(cop0::CAUSE, cop0::cause::IP7);
    f.set64(1, 0x1234ull);
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.cop0(cop0::COMPARE) == 0x1234u);
    CHECK((f.cop0(cop0::CAUSE) & cop0::cause::IP7) == 0);
    CHECK(f.r64(2) == 0x1234ull);
    // A timer interrupt that fires is acknowledged by a Compare write.
    std::vector<u32> prog(20, as::nop());
    prog[10] = as::mtc0(1, cop0::COMPARE);
    f.load(prog);
    f.set_cop0(cop0::COMPARE, static_cast<u32>(f.core.s.cycles) + 4);
    f.set64(1, 0xFFFFFFFFull);
    CHECK(f.run(6) == StopReason::StepLimit);
    CHECK((f.cop0(cop0::CAUSE) & cop0::cause::IP7) != 0);
    CHECK(f.run(5) == StopReason::StepLimit);  // executes prog[10]
    CHECK((f.cop0(cop0::CAUSE) & cop0::cause::IP7) == 0);
    CHECK(f.hook.interrupts_seen == 0);  // IM7 clear at boot
}

TEST_CASE("EE cpu: cop0 MTC0 stores EPC / ErrorEPC / BadVAddr / TLB registers raw and ignores PRId") {
    EeFixture f;
    f.load({as::mtc0(1, cop0::EPC), as::mtc0(2, cop0::ERROREPC), as::mtc0(3, cop0::BADVADDR), as::mtc0(4, cop0::INDEX),
            as::mtc0(5, cop0::ENTRYHI), as::mtc0(6, cop0::WIRED), as::mtc0(7, cop0::PRID)});
    f.set64(1, 0x80001234ull);
    f.set64(2, 0x80005678ull);
    f.set64(3, 0xDEADBEEFull);
    f.set64(4, 0x12345678ull);
    f.set64(5, 0xFFFFFFFFull);
    f.set64(6, 9);
    f.set64(7, 0x77);
    CHECK(f.run(7) == StopReason::StepLimit);
    CHECK(f.cop0(cop0::EPC) == 0x80001234u);
    CHECK(f.cop0(cop0::ERROREPC) == 0x80005678u);
    CHECK(f.cop0(cop0::BADVADDR) == 0xDEADBEEFu);
    CHECK(f.cop0(cop0::INDEX) == 0x12345678u);
    CHECK(f.cop0(cop0::ENTRYHI) == 0xFFFFFFFFu);
    CHECK(f.cop0(cop0::WIRED) == 9u);
    CHECK(f.cop0(cop0::PRID) == cop0::PRID_R5900);
}

// --- BC0 -----------------------------------------------------------------------------------

TEST_CASE("EE cpu: cop0 BC0T / BC0F / BC0TL / BC0FL branch on CPCOND0") {
    EeFixture f;
    CHECK(run_bc0(f, opc::cop0::BC0T, true) == Outcome::Taken);
    CHECK(run_bc0(f, opc::cop0::BC0T, false) == Outcome::NotTaken);
    CHECK(run_bc0(f, opc::cop0::BC0F, true) == Outcome::NotTaken);
    CHECK(run_bc0(f, opc::cop0::BC0F, false) == Outcome::Taken);
    CHECK(run_bc0(f, opc::cop0::BC0TL, true) == Outcome::Taken);
    CHECK(run_bc0(f, opc::cop0::BC0TL, false) == Outcome::NotTakenSlotSkipped);
    CHECK(run_bc0(f, opc::cop0::BC0FL, false) == Outcome::Taken);
    CHECK(run_bc0(f, opc::cop0::BC0FL, true) == Outcome::NotTakenSlotSkipped);
    // CPCOND0 resets true.
    EeFixture g;
    CHECK(g.core.s.cpcond0);
}

// --- ERET / EI / DI --------------------------------------------------------------------

TEST_CASE("EE cpu: cop0 ERET returns to EPC, clears EXL and has no delay slot") {
    EeFixture f;
    f.load({as::addiu(1, 0, 1)}, B + 0x40);
    f.load({as::eret(), as::addiu(2, 0, 2)});
    f.set_cop0(cop0::EPC, B + 0x40);
    f.set_cop0(cop0::STATUS, cop0::STATUS_BOOT | cop0::status::EXL);
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.pc() == B + 0x40);
    CHECK((f.cop0(cop0::STATUS) & cop0::status::EXL) == 0);
    CHECK(f.core.s.irq_recheck);
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r64(1) == 1);
    CHECK(f.r64(2) == 0);  // the word after ERET never executed
}

TEST_CASE("EE cpu: cop0 ERET with ERL set returns to ErrorEPC and clears ERL only") {
    EeFixture f;
    f.load({as::addiu(1, 0, 1)}, B + 0x80);
    f.load({as::eret(), as::addiu(2, 0, 2)});
    f.set_cop0(cop0::EPC, B + 0x40);
    f.set_cop0(cop0::ERROREPC, B + 0x80);
    f.set_cop0(cop0::STATUS, cop0::STATUS_BOOT | cop0::status::EXL | cop0::status::ERL);
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.r64(1) == 1);
    CHECK(f.r64(2) == 0);
    CHECK((f.cop0(cop0::STATUS) & cop0::status::ERL) == 0);
    CHECK((f.cop0(cop0::STATUS) & cop0::status::EXL) != 0);
}

TEST_CASE("EE cpu: cop0 ERET after a taken exception resumes at the faulting instruction's successor") {
    // SYSCALL handled by the hook does not vector; use the interrupt path
    // instead: vector, ERET back, continue.
    EeFixture f;
    std::vector<u32> prog(8, as::nop());
    prog[4] = as::addiu(1, 0, 1);
    f.load(prog);
    f.bus.write<u32>(cop0::VEC_INTERRUPT, as::eret());
    f.core.set_int_line(0, true);
    CHECK(f.run(1) == StopReason::StepLimit);  // interrupt taken before B+0; ran the ERET at the vector
    CHECK(f.cop0(cop0::EPC) == B);
    CHECK(f.pc() == B);
    CHECK((f.cop0(cop0::STATUS) & cop0::status::EXL) == 0);
    f.core.set_int_line(0, false);
    CHECK(f.run(5) == StopReason::StepLimit);
    CHECK(f.r64(1) == 1);
    CHECK(f.hook.interrupts_seen == 1);
}

TEST_CASE("EE cpu: cop0 EI / DI set and clear Status.EIE") {
    EeFixture f;
    f.load({as::di(), as::nop(), as::ei()});
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK((f.cop0(cop0::STATUS) & cop0::status::EIE) == 0);
    CHECK(f.core.s.irq_recheck);
    CHECK(f.cop0(cop0::STATUS) == (cop0::STATUS_BOOT & ~cop0::status::EIE));  // nothing else changed
    // A pending line is not delivered while EIE is clear ...
    f.core.set_int_line(0, true);
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.hook.interrupts_seen == 0);
    // ... and is delivered right after EI.
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK((f.cop0(cop0::STATUS) & cop0::status::EIE) != 0);
    CHECK(f.core.s.irq_recheck);
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.hook.interrupts_seen == 1);
    CHECK(f.cop0(cop0::EPC) == B + 12);
}

// --- TLB scratch -----------------------------------------------------------------------

TEST_CASE("EE cpu: cop0 TLBWI / TLBR round trip through the scratch table") {
    EeFixture f;
    f.load({as::tlbwi(), as::mtc0(0, cop0::ENTRYHI), as::mtc0(0, cop0::ENTRYLO0), as::mtc0(0, cop0::ENTRYLO1),
            as::mtc0(0, cop0::PAGEMASK), tlbr()});
    f.set_cop0(cop0::INDEX, 5);
    f.set_cop0(cop0::ENTRYHI, 0x00400003u);
    f.set_cop0(cop0::ENTRYLO0, 0x00001234u);
    f.set_cop0(cop0::ENTRYLO1, 0x00005678u);
    f.set_cop0(cop0::PAGEMASK, 0x01FFE000u);
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.core.s.cop0.tlb[5].entry_hi == 0x00400003u);
    CHECK(f.core.s.cop0.tlb[5].entry_lo0 == 0x00001234u);
    CHECK(f.core.s.cop0.tlb[5].entry_lo1 == 0x00005678u);
    CHECK(f.core.s.cop0.tlb[5].page_mask == 0x01FFE000u);
    CHECK(f.core.s.cop0.tlb[4].entry_hi == 0);
    CHECK(f.core.s.cop0.tlb[6].entry_hi == 0);
    CHECK(f.run(4) == StopReason::StepLimit);
    CHECK(f.cop0(cop0::ENTRYHI) == 0);
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.cop0(cop0::ENTRYHI) == 0x00400003u);
    CHECK(f.cop0(cop0::ENTRYLO0) == 0x00001234u);
    CHECK(f.cop0(cop0::ENTRYLO1) == 0x00005678u);
    CHECK(f.cop0(cop0::PAGEMASK) == 0x01FFE000u);
    // Both halves are invalid (V = 0): the bus map is untouched.
    CHECK(f.bus.read<u32>(B) == as::tlbwi());
    // Index >= 48 is ignored on both sides.
    f.load({as::tlbwi(), tlbr()});
    f.set_cop0(cop0::INDEX, 50);
    f.set_cop0(cop0::ENTRYHI, 0xABCDE000u);
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.cop0(cop0::ENTRYHI) == 0xABCDE000u);
    for (const TlbEntry& e : f.core.s.cop0.tlb) CHECK(e.entry_hi != 0xABCDE000u);
}

TEST_CASE("EE cpu: cop0 TLBP finds a matching VPN2 or sets Index.P") {
    EeFixture f;
    f.load({as::tlbwi(), as::mtc0(1, cop0::ENTRYHI), tlbp(), as::mtc0(2, cop0::ENTRYHI), tlbp()});
    f.set_cop0(cop0::INDEX, 7);
    f.set_cop0(cop0::ENTRYHI, 0x00400003u);
    f.set64(1, 0x00400009ull);  // same VPN2, different ASID: VPN2 match is what M1 records
    f.set64(2, 0x00402000ull);  // next VPN2
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.cop0(cop0::INDEX) == 7u);
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK((f.cop0(cop0::INDEX) & 0x80000000u) != 0);
    // With a page mask the covered bits are ignored.
    f.load({as::tlbwi(), as::mtc0(2, cop0::ENTRYHI), tlbp()});
    f.set_cop0(cop0::INDEX, 9);
    f.set_cop0(cop0::ENTRYHI, 0x00400000u);
    f.set_cop0(cop0::PAGEMASK, 0x00006000u);  // 16 KB pages: bits 14..13 ignored
    CHECK(f.run(3) == StopReason::StepLimit);
    CHECK(f.cop0(cop0::INDEX) == 9u);
}

TEST_CASE("EE cpu: cop0 TLBWR writes at a deterministic index in [Wired, 47]") {
    EeFixture f;
    f.load({tlbwr()});
    f.set_cop0(cop0::WIRED, 8);
    f.set_cop0(cop0::ENTRYHI, 0x00800000u);
    CHECK(f.run(1) == StopReason::StepLimit);
    unsigned hits = 0, where = 0;
    for (unsigned i = 0; i < 48; ++i) {
        if (f.core.s.cop0.tlb[i].entry_hi == 0x00800000u) {
            ++hits;
            where = i;
        }
    }
    CHECK(hits == 1);
    CHECK(where >= 8);
    // Same state, same index (determinism), and instruction count picks it.
    EeFixture g;
    g.load({tlbwr()});
    g.set_cop0(cop0::WIRED, 8);
    g.set_cop0(cop0::ENTRYHI, 0x00800000u);
    CHECK(g.run(1) == StopReason::StepLimit);
    CHECK(g.core.s.cop0.tlb[where].entry_hi == 0x00800000u);
    // Wired beyond the table still lands inside it.
    EeFixture h;
    h.load({tlbwr()});
    h.set_cop0(cop0::WIRED, 63);
    h.set_cop0(cop0::ENTRYHI, 0x00C00000u);
    CHECK(h.run(1) == StopReason::StepLimit);
    CHECK(h.core.s.cop0.tlb[47].entry_hi == 0x00C00000u);
}

// --- performance counters (MFPS/MTPS/MFPC/MTPC) ------------------------------------------
//
// Encodings verified with the ps2dev objdump of ps2autotests' performance.elf:
//   4002c800 mfps v0,0   4002c83e mfps v0,31   4002c801 mfpc v0,0   4002c803 mfpc v0,1
//   4084c800 mtps a0,0   4084c81e mtps a0,15   4084c801 mtpc a0,0   4084c83d mtpc a0,30
// i.e. MFC0/MTC0 with rd = 25, bits 5..1 = specifier, bit 0 = 1 for PCR.

namespace {

constexpr u32 mfps(u32 rt_, u32 n) { return as::r(opc::COP0, opc::cop0::MFC0, rt_, cop0::PERF, 0, (n << 1)); }
constexpr u32 mfpc(u32 rt_, u32 n) { return as::r(opc::COP0, opc::cop0::MFC0, rt_, cop0::PERF, 0, (n << 1) | 1u); }
constexpr u32 mtps(u32 rt_, u32 n) { return as::r(opc::COP0, opc::cop0::MTC0, rt_, cop0::PERF, 0, (n << 1)); }
constexpr u32 mtpc(u32 rt_, u32 n) { return as::r(opc::COP0, opc::cop0::MTC0, rt_, cop0::PERF, 0, (n << 1) | 1u); }

static_assert(mfps(2, 0) == 0x4002c800u);
static_assert(mfps(2, 31) == 0x4002c83eu);
static_assert(mfpc(2, 0) == 0x4002c801u);
static_assert(mfpc(2, 1) == 0x4002c803u);
static_assert(mtps(4, 0) == 0x4084c800u);
static_assert(mtps(4, 15) == 0x4084c81eu);
static_assert(mtpc(4, 0) == 0x4084c801u);
static_assert(mtpc(4, 30) == 0x4084c83du);
static_assert(mtpc(4, 31) == 0x4084c83fu);

// PCCR bits (ps2autotests performance.cpp).
constexpr u32 kExl0 = 1u << 1, kK0 = 1u << 2, kS0 = 1u << 3, kU0 = 1u << 4;
constexpr u32 kEvent0Cycles = 1u << 5;
constexpr u32 kExl1 = 1u << 11, kK1 = 1u << 12, kS1 = 1u << 13, kU1 = 1u << 14;
constexpr u32 kEvent1Cycles = 1u << 15;
constexpr u32 kCte = 1u << 31;
constexpr u32 kAllModes0 = kExl0 | kK0 | kS0 | kU0;
constexpr u32 kAllModes1 = kExl1 | kK1 | kS1 | kU1;

/// Runs: mtps 0 <= r1 (pccr), 16 nops, mtps 0 <= r0 (stop), mfpc 0 -> r3, mfpc 1 -> r4.
void run_counting(EeFixture& f, u32 pccr) {
    std::vector<u32> prog;
    prog.push_back(mtpc(0, 0));  // pcr0 = 0
    prog.push_back(mtpc(0, 1));  // pcr1 = 0
    prog.push_back(mtps(1, 0));
    for (int i = 0; i < 16; ++i) prog.push_back(as::nop());
    prog.push_back(mtps(0, 0));
    prog.push_back(mfpc(3, 0));
    prog.push_back(mfpc(4, 1));
    f.load(prog);
    f.set64(1, pccr);
    f.set64(3, 0xDEAD);
    f.set64(4, 0xDEAD);
    REQUIRE(f.run(prog.size()) == StopReason::StepLimit);
}

}  // namespace

TEST_CASE("EE cpu: cop0 MTPC / MFPC round trip while the counters are disabled") {
    // hardware: "setting pcr0: 89abcdef", "setting pcr1: 01234567"
    EeFixture f;
    f.load({mtps(0, 0), mtpc(1, 0), mfpc(2, 0), mtpc(3, 1), mfpc(4, 1)});
    f.set64(1, 0x89ABCDEFull);
    f.set64(3, 0x01234567ull);
    f.set128(2, kHi, 0);
    CHECK(f.run(5) == StopReason::StepLimit);
    CHECK(f.r64(2) == 0xFFFFFFFF89ABCDEFull);  // sign-extended like every MFC0
    CHECK(f.r128(2).d[1] == kHi);
    CHECK(f.r64(4) == 0x01234567ull);
    CHECK(f.core.s.cop0.pcr[0] == 0x89ABCDEFu);
    CHECK(f.core.s.cop0.pcr[1] == 0x01234567u);
    CHECK(f.core.s.cop0.r[cop0::PERF] == 0);  // the raw slot is never used
}

TEST_CASE("EE cpu: cop0 even / odd PCR specifiers map to pcr0 / pcr1") {
    // hardware: reading 0..31 prints 1212...; writing through 30/31 then reading prints 4545...
    EeFixture f;
    std::vector<u32> prog{mtpc(1, 0), mtpc(2, 1)};
    for (u32 n = 0; n < 32; ++n) prog.push_back(mfpc(8 + (n & 7), n));  // r8..r15 rotate
    f.load(prog);
    f.set64(1, 1);
    f.set64(2, 2);
    CHECK(f.run(2) == StopReason::StepLimit);
    for (u32 n = 0; n < 32; ++n) {
        CHECK(f.run(1) == StopReason::StepLimit);
        CHECK(f.r64(8 + (n & 7)) == ((n & 1) ? 2u : 1u));
    }
    f.load({mtpc(1, 30), mtpc(2, 31), mfpc(3, 0), mfpc(4, 1), mfpc(5, 2), mfpc(6, 3)});
    f.set64(1, 4);
    f.set64(2, 5);
    CHECK(f.run(6) == StopReason::StepLimit);
    CHECK(f.r64(3) == 4);
    CHECK(f.r64(4) == 5);
    CHECK(f.r64(5) == 4);
    CHECK(f.r64(6) == 5);
}

TEST_CASE("EE cpu: cop0 MTPS keeps the PCCR writable mask; any specifier reads PCCR; non-zero specifier writes are no-ops") {
    // hardware: "setting pccr: 000ffbfe" for 0x7FFFFFFF; mfps 31 after
    // mtps 0 <- 0x8020 reads 00008020; mtps 15 <- 0x80200 leaves 0.
    EeFixture f;
    f.load({mtps(1, 0), mfps(2, 0), mtps(3, 0), mfps(4, 31), mtps(0, 0), mtps(5, 15), mfps(6, 0), mfps(7, 7)});
    f.set64(1, 0x7FFFFFFFull);
    f.set64(3, kEvent0Cycles | kEvent1Cycles);
    f.set64(5, (16u << 5) | (16u << 15));
    f.set64(6, 0xDEAD);
    f.set64(7, 0xDEAD);
    CHECK(f.run(8) == StopReason::StepLimit);
    CHECK(f.r64(2) == 0x000FFBFEull);
    CHECK(f.r64(4) == 0x00008020ull);
    CHECK(f.r64(6) == 0);
    CHECK(f.r64(7) == 0);
    CHECK(f.core.s.cop0.pccr == 0);
    // CTE (bit 31) is writable: it is what starts the counters.
    f.load({mtps(1, 0), mfps(2, 5)});
    f.set64(1, kCte | kAllModes0 | kEvent0Cycles);
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.r64(2) == 0xFFFFFFFF8000003Eull);
    // A plain MFC0 $25 is MFPS 0 (the objdump shows 4002c800 for both).
    f.load({as::mfc0(3, cop0::PERF)});
    CHECK(f.run(1) == StopReason::StepLimit);
    CHECK(f.r32(3) == (kCte | kAllModes0 | kEvent0Cycles));
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("EE cpu: cop0 the processor-cycle event counts only with CTE and a mode bit set [hw]") {
    // The four hardware rows of performance.expected.
    EeFixture f;
    run_counting(f, kCte | kAllModes0 | kEvent0Cycles);
    CHECK(f.r64(3) != 0);  // pcr0 -> changed
    CHECK(f.r64(4) == 0);  // pcr1 -> unchanged
    // 16 nops + the stopping MTPS run between the two writes: 17 or 18 cycles
    // depending on where the first MTPS itself lands (one cycle per instruction).
    CHECK(f.r64(3) >= 16);
    CHECK(f.r64(3) <= 18);

    run_counting(f, kCte | kAllModes1 | kEvent1Cycles);
    CHECK(f.r64(3) == 0);
    CHECK(f.r64(4) != 0);

    run_counting(f, kCte | kAllModes0 | kEvent0Cycles | kAllModes1 | kEvent1Cycles);
    CHECK(f.r64(3) != 0);
    CHECK(f.r64(4) != 0);
    CHECK(f.r64(3) == f.r64(4));

    run_counting(f, kCte | kEvent0Cycles | kEvent1Cycles);  // no modes
    CHECK(f.r64(3) == 0);
    CHECK(f.r64(4) == 0);

    run_counting(f, kAllModes0 | kEvent0Cycles);  // CTE clear
    CHECK(f.r64(3) == 0);
    CHECK(f.r64(4) == 0);

    // A single mode bit is enough at M2 (kernel mode + EXL are the modes
    // the emulator runs in; TODO(verify) per-mode gating).
    run_counting(f, kCte | kK0 | kEvent0Cycles);
    CHECK(f.r64(3) != 0);
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("EE cpu: cop0 a counter keeps its frozen value across a stop and resumes from a written value") {
    EeFixture f;
    std::vector<u32> prog{mtpc(0, 0), mtps(1, 0)};
    for (int i = 0; i < 8; ++i) prog.push_back(as::nop());
    prog.push_back(mtps(0, 0));  // stop: freeze
    for (int i = 0; i < 8; ++i) prog.push_back(as::nop());
    prog.push_back(mfpc(2, 0));  // frozen value
    prog.push_back(mtpc(3, 0));  // pcr0 = 1000 while stopped
    prog.push_back(mfpc(4, 0));
    prog.push_back(mtps(1, 0));  // start again from 1000
    for (int i = 0; i < 4; ++i) prog.push_back(as::nop());
    prog.push_back(mfpc(5, 0));
    f.load(prog);
    f.set64(1, kCte | kAllModes0 | kEvent0Cycles);
    f.set64(3, 1000);
    CHECK(f.run(prog.size()) == StopReason::StepLimit);
    CHECK(f.r64(2) >= 8);
    CHECK(f.r64(2) <= 10);
    CHECK(f.r64(4) == 1000);
    CHECK(f.r64(5) >= 1004);
    CHECK(f.r64(5) <= 1006);
    // An MTPC while counting rebases: reading right after gives the value (+ elapsed).
    f.load({mtpc(3, 1), mfpc(6, 1)});
    f.core.s.cop0.pccr = kCte | kAllModes1 | kEvent1Cycles;
    f.core.s.cop0.pcr_base[1] = f.core.s.cycles;
    CHECK(f.run(2) == StopReason::StepLimit);
    CHECK(f.r64(6) >= 1000);
    CHECK(f.r64(6) <= 1002);
}

TEST_CASE("EE cpu: cop0 perf events other than processor cycles count nothing and are stubbed once") {
    EeFixture f;
    run_counting(f, kCte | kAllModes0 | (2u << 5));  // event 2
    CHECK(f.r64(3) == 0);
    CHECK(f.r64(4) == 0);
    CHECK(g_counters.total(Cat::stub) >= 1);
    CHECK(!g_counters.any_unimpl());
    // Event 0 / 16 ("no event") are not stubs.
    g_counters.clear();
    run_counting(f, kCte | kAllModes0 | (16u << 5) | kAllModes1);
    CHECK(f.r64(3) == 0);
    CHECK(f.r64(4) == 0);
    CHECK(g_counters.total(Cat::stub) == 0);
}

// --- reserved forms ----------------------------------------------------------------------

TEST_CASE("EE cpu: cop0 unknown rs / CO function forms are fatal Reserved Instruction") {
    EeFixture f;
    f.load({as::r(opc::COP0, 0x02, 1, 12, 0, 0)});  // no CFC0 on the R5900
    CHECK(f.run(1) == StopReason::Fatal);
    CHECK(exccode(f) == cop0::exc::RESERVED_INSTRUCTION);
    EeFixture g;
    g.load({as::cop0_co(0x20)});
    CHECK(g.run(1) == StopReason::Fatal);
    CHECK(exccode(g) == cop0::exc::RESERVED_INSTRUCTION);
    EeFixture h;
    h.load({as::bc0(0x1F, 3)});
    CHECK(h.run(1) == StopReason::Fatal);
    CHECK(exccode(h) == cop0::exc::RESERVED_INSTRUCTION);
}
