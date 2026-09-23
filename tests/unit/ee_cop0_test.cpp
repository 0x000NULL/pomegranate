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
    // The bus map is untouched: RAM at kBase still reads back.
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
