// R5900 COP0 (system control coprocessor) instructions: MFC0/MTC0, the
// BC0 branches on CPCOND0, the CO group (TLB ops, ERET, EI, DI) and the
// performance-counter forms MFPS/MTPS/MFPC/MTPC (MFC0/MTC0 with rd = 25).
//
// Register model (ee_state.h Cop0State): the raw file r[32] holds every
// register except Count, which is virtual (EeCore::cop0_count(), derived
// from cycles - count_base) and Cause, whose IP2/IP3 bits are merged live
// from the interrupt lines by EeCore::cop0_cause(). Every write that can
// change interrupt deliverability sets s.irq_recheck so the run loop
// re-evaluates before the next instruction.
//
// TLB instructions only maintain the 48-entry scratch table: the bus is a
// fixed page map (DECISIONS.md M0 #7), so TLBWI/TLBWR/TLBR/TLBP record and
// look up entries but never change address translation. Register bit
// layouts: ee_regs.h (ps2tek "EE COP0 Registers").
#include "common/log.h"
#include "ee/ee_interp.h"
#include "ee/ee_regs.h"

namespace ps2::ee::interp {

namespace {

using namespace cop0;

/// Status bits software may write; everything else (CH and the reserved
/// bits) reads back as zero.
constexpr u32 kStatusWritable = status::CU_MASK | status::BEV | status::DEV | status::EDI | status::EIE |
                                status::IM7 | status::IM3 | status::IM2 | status::BEM | status::KSU_MASK |
                                status::ERL | status::EXL | status::IE;
/// Cause: only the software interrupt-pending bits IP0/IP1 are writable.
constexpr u32 kCauseWritable = 3u << 8;
constexpr u32 kTlbEntries = 48;
constexpr u32 kIndexMask = 0x3Fu;
/// EntryHi: VPN2 = bits 31..13, ASID = bits 7..0. PageMask: bits 24..13.
constexpr u32 kVpn2Mask = 0xFFFFE000u;
constexpr u32 kPageMaskBits = 0x01FFE000u;
/// Index bit 31 = P: set by TLBP when no entry matched.
constexpr u32 kIndexProbeFail = 0x80000000u;

inline void tlb_note() { LOG_ONCE(ee_cpu, "TLB ops only record entries; the fixed page map is unchanged"); }

// --- performance counters (COP0 register 25) ------------------------------------
//
// MFPS/MTPS/MFPC/MTPC are MFC0/MTC0 with rd = 25 and the low six bits as a
// sub-selector (ps2dev objdump of ps2autotests' performance.elf, ISC):
//   4002c800  mfps v0,0     4002c83e  mfps v0,31    bit 0 = 0: PCCR
//   4002c801  mfpc v0,0     4002c803  mfpc v0,1     bit 0 = 1: PCR, bits 5..1 = n
//   4084c800  mtps a0,0     4084c81e  mtps a0,15
//   4084c801  mtpc a0,0     4084c83d  mtpc a0,30    (30 -> pcr0, 31 -> pcr1)
// Hardware rows (cpu/ee_cop0/performance.expected): the PCCR read-back
// mask is 0x000FFBFE (plus CTE, bit 31, which the test sets to count);
// any even/odd PCR specifier maps to pcr0/pcr1; any PCCR specifier reads
// PCCR; writing PCCR through a non-zero specifier is a no-op; a counter
// with event "processor cycle" changes only when CTE and at least one of
// its mode bits are set.
//
// PCCR layout (ps2autotests performance.cpp enum, the same bit numbers the
// hardware rows confirm):
//   bit 1 EXL0, 2 K0, 3 S0, 4 U0, bits 9..5 EVENT0
//   bit 11 EXL1, 12 K1, 13 S1, 14 U1, bits 19..15 EVENT1
//   bit 31 CTE (counter enable)
// Event 1 = processor cycles: counted lazily like Count (pcr[i] +
// (cycles - pcr_base[i]) while counting). Event 0 and 16 = no event. Every
// other event counts nothing and is a STUB (there is no pipeline model to
// derive them from). Mode bits: the emulator runs the guest in kernel mode
// with EXL clear, so at M2 "any mode bit set" enables counting
// (TODO(verify): a counter programmed for user mode only would count on
// hardware only while KSU = user; no test in the corpus depends on it).
constexpr u32 kPccrCte = 0x80000000u;
constexpr u32 kPccrWritable = 0x000FFBFEu | kPccrCte;
constexpr u32 kPerfEventCycles = 1;
constexpr u32 kPerfEventNone = 16;

inline u32 pccr_event(u32 pccr, unsigned i) { return (pccr >> (i == 0 ? 5 : 15)) & 0x1Fu; }
inline u32 pccr_modes(u32 pccr, unsigned i) { return (pccr >> (i == 0 ? 1 : 11)) & 0xFu; }

/// Whether counter i is advancing under `pccr`.
bool perf_counting(u32 pccr, unsigned i) {
    return (pccr & kPccrCte) != 0 && pccr_event(pccr, i) == kPerfEventCycles && pccr_modes(pccr, i) != 0;
}

u32 perf_value(const EeCore& c, unsigned i) {
    const Cop0State& k = c.s.cop0;
    if (perf_counting(k.pccr, i)) return k.pcr[i] + static_cast<u32>(c.s.cycles - k.pcr_base[i]);
    return k.pcr[i];
}

/// PCCR write: freeze both counters at their current values, then
/// re-anchor the ones that count under the new value.
void perf_set_pccr(EeCore& c, u32 v) {
    Cop0State& k = c.s.cop0;
    for (unsigned i = 0; i < 2; ++i) k.pcr[i] = perf_value(c, i);
    k.pccr = v & kPccrWritable;
    for (unsigned i = 0; i < 2; ++i) {
        k.pcr_base[i] = c.s.cycles;
        if (k.pccr & kPccrCte) {
            const u32 ev = pccr_event(k.pccr, i);
            if (ev != kPerfEventCycles && ev != 0 && ev != kPerfEventNone && pccr_modes(k.pccr, i) != 0) {
                STUB("ee.cop0", "perf counter event other than processor cycles counts nothing");
                LOG_ONCE(ee_cpu, "PCCR: counter %u event %u is not modelled (counts nothing)", i, ev);
            }
        }
    }
}

/// MFPS / MFPC (rd == PERF). Low bit 0 = PCCR, 1 = PCR; bits 5..1 = n.
u32 perf_read(const EeCore& c, u32 w) {
    if (w & 1u) return perf_value(c, (w >> 1) & 1u);  // even/odd specifier -> pcr0/pcr1
    return c.s.cop0.pccr;                              // any PCCR specifier reads PCCR
}

/// MTPS / MTPC (rd == PERF).
void perf_write(EeCore& c, u32 w, u32 v) {
    if (w & 1u) {
        const unsigned i = (w >> 1) & 1u;
        c.s.cop0.pcr[i] = v;
        c.s.cop0.pcr_base[i] = c.s.cycles;
        return;
    }
    if (((w >> 1) & 0x1Fu) != 0) return;  // MTPS with a non-zero specifier is a no-op
    perf_set_pccr(c, v);
}

void mfc0(EeCore& c, u32 w) {
    const u32 reg = mips::rd(w);
    u32 v;
    switch (reg) {
        case COUNT: v = c.cop0_count(); break;
        case CAUSE: v = c.cop0_cause(); break;
        case PERF: v = perf_read(c, w); break;
        default: v = c.s.cop0.r[reg]; break;
    }
    set_gpr32(c, mips::rt(w), v);
}

void mtc0(EeCore& c, u32 w) {
    const u32 reg = mips::rd(w);
    const u32 v = gpr32(c, mips::rt(w));
    u32* r = c.s.cop0.r;
    switch (reg) {
        case PERF: perf_write(c, w, v); break;
        case STATUS:
            r[STATUS] = v & kStatusWritable;
            c.s.irq_recheck = true;
            break;
        case CAUSE:
            r[CAUSE] = (r[CAUSE] & ~kCauseWritable) | (v & kCauseWritable);
            c.s.irq_recheck = true;
            break;
        case COMPARE:
            r[COMPARE] = v;
            r[CAUSE] &= ~cause::IP7;  // writing Compare acknowledges the timer interrupt
            c.s.irq_recheck = true;
            break;
        case COUNT:
            // Count == u32(cycles - count_base): make it read `v` now.
            c.s.cop0.count_base = c.s.cycles - static_cast<Cycles>(v);
            c.s.irq_recheck = true;
            break;
        case PRID: break;  // read-only
        default: r[reg] = v; break;
    }
}

void bc0(EeCore& c, u32 w) {
    if (!branch_allowed(c, w)) return;
    bool taken;
    bool likely;
    switch (mips::rt(w)) {
        case opc::cop0::BC0F: taken = !c.s.cpcond0; likely = false; break;
        case opc::cop0::BC0T: taken = c.s.cpcond0; likely = false; break;
        case opc::cop0::BC0FL: taken = !c.s.cpcond0; likely = true; break;
        case opc::cop0::BC0TL: taken = c.s.cpcond0; likely = true; break;
        default: reserved_instruction(c, w); return;
    }
    if (taken)
        take_branch(c, branch_target(c, w));
    else if (likely)
        skip_delay_slot(c);
}

void tlb_write(EeCore& c, u32 index) {
    tlb_note();
    if (index >= kTlbEntries) return;
    const u32* r = c.s.cop0.r;
    TlbEntry& e = c.s.cop0.tlb[index];
    e.entry_hi = r[ENTRYHI];
    e.entry_lo0 = r[ENTRYLO0];
    e.entry_lo1 = r[ENTRYLO1];
    e.page_mask = r[PAGEMASK] & kPageMaskBits;
}

void tlb_read(EeCore& c) {
    tlb_note();
    const u32 index = c.s.cop0.r[INDEX] & kIndexMask;
    if (index >= kTlbEntries) return;
    u32* r = c.s.cop0.r;
    const TlbEntry& e = c.s.cop0.tlb[index];
    r[ENTRYHI] = e.entry_hi;
    r[ENTRYLO0] = e.entry_lo0;
    r[ENTRYLO1] = e.entry_lo1;
    r[PAGEMASK] = e.page_mask;
}

void tlb_probe(EeCore& c) {
    tlb_note();
    u32* r = c.s.cop0.r;
    const u32 want = r[ENTRYHI];
    for (u32 i = 0; i < kTlbEntries; ++i) {
        const TlbEntry& e = c.s.cop0.tlb[i];
        // VPN2 compare ignores the bits covered by the entry's page mask.
        const u32 vpn_mask = kVpn2Mask & ~e.page_mask;
        if (((e.entry_hi ^ want) & vpn_mask) == 0u) {
            r[INDEX] = i;
            return;
        }
    }
    r[INDEX] = kIndexProbeFail;
}

/// TLBWR picks a "random" index in [Wired, 47]. Deterministic: derived from
/// the instruction count, never from a host clock (PS2EMU_PROMPT.md rule 6).
u32 tlb_random_index(const EeCore& c) {
    u32 wired = c.s.cop0.r[WIRED] & kIndexMask;
    if (wired >= kTlbEntries) wired = kTlbEntries - 1u;
    const u64 range = kTlbEntries - wired;  // >= 1
    return wired + static_cast<u32>(c.s.instructions % range);
}

void eret(EeCore& c) {
    u32* r = c.s.cop0.r;
    if (r[STATUS] & status::ERL) {
        c.s.next_pc = r[ERROREPC];
        r[STATUS] &= ~status::ERL;
    } else {
        c.s.next_pc = r[EPC];
        r[STATUS] &= ~status::EXL;
    }
    // ERET has no delay slot: whatever was pending is discarded.
    c.s.branch_pending = false;
    c.s.irq_recheck = true;
}

void cop0_co(EeCore& c, u32 w) {
    switch (mips::funct(w)) {
        case opc::cop0::co::TLBR: tlb_read(c); break;
        case opc::cop0::co::TLBWI: tlb_write(c, c.s.cop0.r[INDEX] & kIndexMask); break;
        case opc::cop0::co::TLBWR: tlb_write(c, tlb_random_index(c)); break;
        case opc::cop0::co::TLBP: tlb_probe(c); break;
        case opc::cop0::co::ERET: eret(c); break;
        case opc::cop0::co::EI:
            c.s.cop0.r[STATUS] |= status::EIE;
            c.s.irq_recheck = true;
            break;
        case opc::cop0::co::DI:
            c.s.cop0.r[STATUS] &= ~status::EIE;
            c.s.irq_recheck = true;
            break;
        default: reserved_instruction(c, w); break;
    }
}

}  // namespace

void exec_cop0(EeCore& c, u32 w) {
    const u32 rs = mips::rs(w);
    switch (rs) {
        case opc::cop0::MFC0: mfc0(c, w); break;
        case opc::cop0::MTC0: mtc0(c, w); break;
        case opc::cop0::BC0: bc0(c, w); break;
        default:
            // rs bit 4 (instruction bit 25) is the CO bit; the function
            // field selects the operation.
            if (rs & opc::cop0::CO)
                cop0_co(c, w);
            else
                reserved_instruction(c, w);
            break;
    }
}

}  // namespace ps2::ee::interp
