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
// TLB instructions (M6) maintain the 48-entry table and its overlay on the
// fixed page map (ee_cop0.h has the model; the mechanism is EeBus::tlb_*).
// Register bit layouts: ee_regs.h / ee_cop0.h (ps2tek "EE COP0 Registers",
// "EE TLB").
#include "ee/ee_cop0.h"

#include <algorithm>

#include "common/counters.h"
#include "common/log.h"
#include "ee/ee_interp.h"
#include "ee/ee_regs.h"

namespace ps2::ee {

// --- TLB table and bus overlay -----------------------------------------------------

namespace {

/// EntryHi: VPN2 = bits 31..13, ASID = bits 7..0. PageMask: bits 24..13.
constexpr u32 kVpn2Mask = 0xFFFFE000u;
constexpr u32 kPageMaskBits = 0x01FFE000u;
constexpr u32 kIndexMask = 0x3Fu;
/// EntryLo bits.
constexpr u32 kLoG = 1u << 0;
constexpr u32 kLoV = 1u << 1;
constexpr u32 kLoD = 1u << 2;
constexpr u32 kLoS = 1u << 31;
constexpr u32 kPfnMask = 0x000FFFFFu;  // bits 25..6, after >> 6
constexpr u32 kSprBytes = 0x4000u;
/// Direct-mapped kseg0/kseg1: the TLB is never consulted there.
constexpr u64 kUnmappedLo = 0x80000000u;
constexpr u64 kUnmappedHi = 0xC0000000u;
constexpr u64 kAddrEnd = 0x100000000ull;

/// A PageMask with every bit below its highest set bit filled, so a
/// malformed mask still yields a power-of-two page. TODO(verify): what the
/// hardware does with a non-contiguous mask (ps2tek lists only the legal
/// values 4 KB..16 MB).
u32 canonical_mask(u32 m) {
    m &= kPageMaskBits;
    for (u32 b = 1u << 24; b >= (1u << 13); b >>= 1) {
        if (m & b) return m | ((b - 1u) & kPageMaskBits);
    }
    return 0;
}

/// One entry decoded into what it maps.
struct Decoded {
    bool governed = false;  // lies in a TLB-mapped segment
    bool spr = false;       // S bit: the even VPN maps the 16 KB scratchpad
    u32 half = 0;           // bytes per even/odd page
    u32 vbase[2]{};
    u32 pbase[2]{};
    u32 lo[2]{};
    u64 win_lo = 0, win_hi = 0;  // every address the entry can map
};

Decoded decode(const TlbEntry& e) {
    Decoded d;
    const u32 mask = canonical_mask(e.page_mask);
    const u32 span = (mask | 0x1FFFu) + 1u;  // even + odd page, <= 32 MB
    d.half = span >> 1;
    const u32 even = e.entry_hi & kVpn2Mask & ~(span - 1u);
    d.vbase[0] = even;
    d.vbase[1] = even + d.half;
    d.lo[0] = e.entry_lo0;
    d.lo[1] = e.entry_lo1;
    for (unsigned k = 0; k < 2; ++k) d.pbase[k] = (((d.lo[k] >> 6) & kPfnMask) << 12) & ~(d.half - 1u);
    d.spr = (e.entry_lo0 & kLoS) != 0;
    d.win_lo = even;
    d.win_hi = static_cast<u64>(even) + span;
    if (d.spr) {
        // TODO(verify): the S bit maps the whole 16 KB scratchpad at the
        // 16 KB-aligned even VPN whatever the page mask, and EntryLo1 is
        // unused. Evidence: the kernel's own entry 0 is {PageMask 0,
        // EntryHi 0x70000000, EntryLo0 0x80000007, EntryLo1 7} and its
        // ExpandScratchPad adds a separate entry at 0x70004000 (ps2sdk
        // ee/kernel/src/tlbfunc.c, tlbsrc.c), so SPR's 16 KB come from the
        // first entry alone.
        const u64 base = even & ~(kSprBytes - 1u);
        d.win_lo = std::min<u64>(d.win_lo, base);
        d.win_hi = std::max<u64>(d.win_hi, base + kSprBytes);
    }
    // Entries are aligned to their span (<= 32 MB), so an entry never
    // straddles a segment boundary.
    d.governed = !(d.win_lo >= kUnmappedLo && d.win_lo < kUnmappedHi);
    return d;
}

bool overlaps(const Decoded& d, u64 lo, u64 hi) { return d.governed && d.win_lo < hi && lo < d.win_hi; }

/// Installs `d`'s valid halves, clipped to [clip_lo, clip_hi). `note`
/// counts the not-modelled bits (only for the entry a guest just wrote).
void apply(EeBus& bus, const Decoded& d, u64 clip_lo, u64 clip_hi, bool note) {
    if (!d.governed) return;
    if (d.spr) {
        const u32 base = d.vbase[0] & ~(kSprBytes - 1u);
        if (base < clip_hi && clip_lo < static_cast<u64>(base) + kSprBytes) bus.tlb_map_spr(base);
        return;
    }
    // A fully invalid entry is the normal "unused" state (reset, the
    // kernel's spare entries): it leaves the fixed map alone, like an
    // uncovered address (ee_cop0.h).
    if (((d.lo[0] | d.lo[1]) & kLoV) == 0u) return;
    for (unsigned k = 0; k < 2; ++k) {
        const u32 lo = d.lo[k];
        const u64 v0 = std::max<u64>(d.vbase[k], clip_lo);
        const u64 v1 = std::min<u64>(static_cast<u64>(d.vbase[k]) + d.half, clip_hi);
        if (v0 >= v1) continue;
        if (!(lo & kLoV)) {
            // ps2tek "EE TLB": V clear = "not mapped"; every access raises
            // TLB Invalid (tlb_fault).
            bus.tlb_map_invalid(static_cast<u32>(v0), static_cast<u32>(v1 - v0));
            continue;
        }
        if (note && !(lo & kLoG)) STUB("ee.tlb", "G=0 entry treated as global (ASID ignored)");
        const u32 off = static_cast<u32>(v0 - d.vbase[k]);
        // ps2tek "EE TLB": D clear = "writes cause an exception" (TLB Modified).
        bus.tlb_map(static_cast<u32>(v0), static_cast<u32>(v1 - v0), d.pbase[k] + off, (lo & kLoD) != 0);
    }
}

/// Puts the fixed map back over `d`'s window, then re-installs every entry
/// that overlaps it. Priority on overlap: the lower index wins (applied
/// last). TODO(verify): hardware behaviour with several matching entries is
/// undefined; the kernel layout and the games seen never overlap.
void refresh_window(EeCore& c, const Decoded& d, s32 noted_index) {
    if (!d.governed) return;
    c.bus->tlb_unmap(static_cast<u32>(d.win_lo), static_cast<u32>(d.win_hi - d.win_lo));
    for (s32 j = static_cast<s32>(kTlbEntries) - 1; j >= 0; --j) {
        const Decoded dj = decode(c.s.cop0.tlb[j]);
        if (overlaps(dj, d.win_lo, d.win_hi)) apply(*c.bus, dj, d.win_lo, d.win_hi, j == noted_index);
    }
}

/// The Sony kernel's standard TLB layout: kernel entries 0..12 (scratchpad,
/// the kseg3 kernel pages, MMIO, VU memory, GS, the 0x1E000000 window),
/// default entries 13..30 (RAM at kuseg and the 0x20000000 uncached
/// window), extended entries 31..38 (the 0x30000000 uncached-accelerated
/// window); 39..47 are invalid; Wired = 31. Source: ps2sdk
/// ee/kernel/src/tlbfunc.c (InitTLB32MB's tables, which print "# TLB
/// spad=0 kernel=1:12 default=13:30 extended=31:38" - the line Star Wars
/// Battlefront prints when it reinstalls them). TODO(verify): that the ROM
/// kernel leaves exactly this layout when it starts a game.
/// Field order: {entry_hi, entry_lo0, entry_lo1, page_mask}.
constexpr TlbEntry kKernelTlb[] = {
    {0x70000000, 0x80000007, 0x00000007, 0x00000000}, {0xFFFF8000, 0x00001E1F, 0x00001F1F, 0x00006000},
    {0x10000000, 0x00400017, 0x00400053, 0x00000000}, {0x10002000, 0x00400097, 0x004000D7, 0x00000000},
    {0x10004000, 0x00400117, 0x00400157, 0x00000000}, {0x10006000, 0x00400197, 0x004001D7, 0x00000000},
    {0x10008000, 0x00400217, 0x00400257, 0x00000000}, {0x1000A000, 0x00400297, 0x004002D7, 0x00000000},
    {0x1000C000, 0x00400313, 0x00400357, 0x00000000}, {0x1000E000, 0x00400397, 0x004003D7, 0x00000000},
    {0x11000000, 0x00440017, 0x00440415, 0x0001E000}, {0x12000000, 0x00480017, 0x00480415, 0x0001E000},
    {0x1E000000, 0x00780017, 0x007C0017, 0x01FFE000},
    // default
    {0x00080000, 0x0000201F, 0x0000301F, 0x0007E000}, {0x00100000, 0x0000401F, 0x0000501F, 0x0007E000},
    {0x00180000, 0x0000601F, 0x0000701F, 0x0007E000}, {0x00200000, 0x0000801F, 0x0000C01F, 0x001FE000},
    {0x00400000, 0x0001001F, 0x0001401F, 0x001FE000}, {0x00600000, 0x0001801F, 0x0001C01F, 0x001FE000},
    {0x00800000, 0x0002001F, 0x0003001F, 0x007FE000}, {0x01000000, 0x0004001F, 0x0005001F, 0x007FE000},
    {0x01800000, 0x0006001F, 0x0007001F, 0x007FE000}, {0x20080000, 0x00002017, 0x00003017, 0x0007E000},
    {0x20100000, 0x00004017, 0x00005017, 0x0007E000}, {0x20180000, 0x00006017, 0x00007017, 0x0007E000},
    {0x20200000, 0x00008017, 0x0000C017, 0x001FE000}, {0x20400000, 0x00010017, 0x00014017, 0x001FE000},
    {0x20600000, 0x00018017, 0x0001C017, 0x001FE000}, {0x20800000, 0x00020017, 0x00030017, 0x007FE000},
    {0x21000000, 0x00040017, 0x00050017, 0x007FE000}, {0x21800000, 0x00060017, 0x00070017, 0x007FE000},
    // extended
    {0x30100000, 0x0000403F, 0x0000503F, 0x0007E000}, {0x30180000, 0x0000603F, 0x0000703F, 0x0007E000},
    {0x30200000, 0x0000803F, 0x0000C03F, 0x001FE000}, {0x30400000, 0x0001003F, 0x0001403F, 0x001FE000},
    {0x30600000, 0x0001803F, 0x0001C03F, 0x001FE000}, {0x30800000, 0x0002003F, 0x0003003F, 0x007FE000},
    {0x31000000, 0x0004003F, 0x0005003F, 0x007FE000}, {0x31800000, 0x0006003F, 0x0007003F, 0x007FE000},
};
constexpr u32 kKernelTlbCount = sizeof(kKernelTlb) / sizeof(kKernelTlb[0]);
static_assert(kKernelTlbCount == 39);
constexpr u32 kKernelWired = 31;

}  // namespace

void tlb_write_entry(EeCore& c, u32 index, const TlbEntry& e) {
    if (index >= kTlbEntries) return;
    TlbEntry& slot = c.s.cop0.tlb[index];
    const TlbEntry old = slot;
    slot = e;
    slot.page_mask &= kPageMaskBits;
    LOG(ee_cpu, "TLB[%u] <- mask %08x hi %08x lo0 %08x lo1 %08x (was hi %08x)", index, slot.page_mask, slot.entry_hi,
        slot.entry_lo0, slot.entry_lo1, old.entry_hi);
    if (!c.bus) return;
    refresh_window(c, decode(old), -1);
    refresh_window(c, decode(slot), static_cast<s32>(index));
}

u32 tlb_random_index(const EeCore& c) {
    u32 wired = c.s.cop0.r[cop0::WIRED] & kIndexMask;
    if (wired >= kTlbEntries) wired = kTlbEntries - 1u;
    const u64 range = kTlbEntries - wired;  // >= 1
    return wired + static_cast<u32>(c.s.instructions % range);
}

s32 tlb_probe_index(const EeCore& c, u32 entry_hi) {
    for (u32 i = 0; i < kTlbEntries; ++i) {
        const TlbEntry& e = c.s.cop0.tlb[i];
        // VPN2 compare ignores the bits covered by the entry's page mask.
        const u32 vpn_mask = kVpn2Mask & ~e.page_mask;
        if (((e.entry_hi ^ entry_hi) & vpn_mask) == 0u) return static_cast<s32>(i);
    }
    return -1;
}

void tlb_rebuild(EeCore& c) {
    if (!c.bus) return;
    c.bus->tlb_clear();
    for (s32 j = static_cast<s32>(kTlbEntries) - 1; j >= 0; --j) apply(*c.bus, decode(c.s.cop0.tlb[j]), 0, kAddrEnd, false);
}

u32 tlb_fault(const EeCore& c, u32 vaddr, bool store, bool& refill) {
    refill = false;
    const PageEntry& pe = c.bus->entry(vaddr);
    if (store && (pe.flags & PF_TLB_RO)) return cop0::exc::TLB_MODIFIED;
    if (pe.host || pe.kind != PageKind::Unmapped) return 0;
    if (vaddr >= kUnmappedLo && vaddr < kUnmappedHi) return 0;
    const u32 code = store ? cop0::exc::TLB_REFILL_STORE : cop0::exc::TLB_REFILL_LOAD;
    for (u32 i = 0; i < kTlbEntries; ++i) {
        const Decoded d = decode(c.s.cop0.tlb[i]);
        if (vaddr < d.win_lo || vaddr >= d.win_hi) continue;
        if (d.spr) return 0;
        const unsigned k = vaddr >= d.vbase[1] ? 1u : 0u;
        // A valid half that lands on a hole of the physical map is a bus
        // error on hardware; not modelled (the access stays a counted
        // unmapped one).
        return (d.lo[k] & kLoV) ? 0u : code;  // V = 0: TLB Invalid
    }
    refill = true;
    return code;
}

void tlb_seed_kernel_layout(EeCore& c) {
    for (u32 i = 0; i < kTlbEntries; ++i) {
        TlbEntry e{};
        if (i < kKernelTlbCount) {
            e = kKernelTlb[i];
        } else {
            // Unused entries: invalid, at distinct kseg3 VPNs so TLBP never
            // finds two matches (tlbfunc.c: 0xE0000000 + (i << 13)).
            e.entry_hi = 0xE0000000u + (i << 13);
        }
        c.s.cop0.tlb[i] = e;
    }
    c.s.cop0.r[cop0::WIRED] = kKernelWired;
    tlb_rebuild(c);
}

namespace interp {

namespace {

using namespace cop0;

/// Status bits software may write; everything else (CH and the reserved
/// bits) reads back as zero.
constexpr u32 kStatusWritable = status::CU_MASK | status::BEV | status::DEV | status::EDI | status::EIE |
                                status::IM7 | status::IM3 | status::IM2 | status::BEM | status::KSU_MASK |
                                status::ERL | status::EXL | status::IE;
/// Cause: only the software interrupt-pending bits IP0/IP1 are writable.
constexpr u32 kCauseWritable = 3u << 8;
/// Index bit 31 = P: set by TLBP when no entry matched.
constexpr u32 kIndexProbeFail = 0x80000000u;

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
        case RANDOM: v = tlb_random_index(c); break;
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
    const u32* r = c.s.cop0.r;
    TlbEntry e;
    e.entry_hi = r[ENTRYHI];
    e.entry_lo0 = r[ENTRYLO0];
    e.entry_lo1 = r[ENTRYLO1];
    e.page_mask = r[PAGEMASK];
    tlb_write_entry(c, index, e);
}

void tlb_read(EeCore& c) {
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
    const s32 i = tlb_probe_index(c, c.s.cop0.r[ENTRYHI]);
    c.s.cop0.r[INDEX] = i >= 0 ? static_cast<u32>(i) : kIndexProbeFail;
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

}  // namespace interp
}  // namespace ps2::ee
