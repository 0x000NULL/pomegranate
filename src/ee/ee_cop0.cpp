// R5900 COP0 (system control coprocessor) instructions: MFC0/MTC0, the
// BC0 branches on CPCOND0, and the CO group (TLB ops, ERET, EI, DI).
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

void mfc0(EeCore& c, u32 w) {
    const u32 reg = mips::rd(w);
    u32 v;
    switch (reg) {
        case COUNT: v = c.cop0_count(); break;
        case CAUSE: v = c.cop0_cause(); break;
        default: v = c.s.cop0.r[reg]; break;
    }
    set_gpr32(c, mips::rt(w), v);
}

void mtc0(EeCore& c, u32 w) {
    const u32 reg = mips::rd(w);
    const u32 v = gpr32(c, mips::rt(w));
    u32* r = c.s.cop0.r;
    switch (reg) {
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
