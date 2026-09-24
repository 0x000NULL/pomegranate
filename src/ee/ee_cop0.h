// EE TLB (M6): the 48-entry COP0 table and its overlay on the EE page table.
//
// Register/entry layouts (ps2tek "EE TLB", "EE COP0 Registers"):
//   EntryHi   bits 31..13 VPN2 (virtual page number / 2), bits 7..0 ASID
//   EntryLo   bit 0 G, bit 1 V, bit 2 D, bits 5..3 C (cache mode),
//             bits 25..6 PFN; bit 31 S (scratchpad, EntryLo0 only)
//   PageMask  bits 24..13: 0 = 4 KB, 0x6000 = 16 KB, 0x1E000 = 64 KB,
//             0x7E000 = 256 KB, 0x1FE000 = 1 MB, 0x7FE000 = 4 MB,
//             0x1FFE000 = 16 MB per even/odd page
//   Segments  kuseg 0x00000000-0x7FFFFFFF, ksseg 0xC0000000-0xDFFFFFFF and
//             kseg3 0xE0000000-0xFFFFFFFF are TLB-mapped; kseg0/kseg1
//             (0x80000000-0xBFFFFFFF) are direct-mapped and never looked up.
//
// Model (DECISIONS proposal "EE TLB"): the fixed page map (DECISIONS M0 #7)
// stays the translation of every address no valid TLB half covers, so no
// TLB refill exception is ever raised; an entry's valid halves overwrite
// the page-table entries they cover with the fixed map's entries for the
// physical target (EeBus::tlb_map), and overwriting/removing the entry puts
// the fixed entries back. Page tables change only on TLB writes and state
// loads - never per access. Not modelled, each a counted STUB:
//   - V = 0 halves keep the fixed-map default (no TLB invalid exception);
//   - D = 0 halves stay writable (no TLB modified exception);
//   - G = 0 / ASID: every entry acts as global (TLBP ignores ASID, #31);
//   - C (cache mode) is ignored (no caches are emulated).
#pragma once
#include "common/types.h"
#include "ee/ee_state.h"

namespace ps2::ee {

class EeCore;

inline constexpr u32 kTlbEntries = 48;

/// TLBWI semantics for `index` (< 48, else ignored): stores `e` (PageMask
/// masked to bits 24..13) and updates the bus overlay.
void tlb_write_entry(EeCore& c, u32 index, const TlbEntry& e);
/// TLBWR's index: Wired + (instructions % (48 - Wired)), deterministic
/// (DECISIONS #31). Also what MFC0 Random reads.
u32 tlb_random_index(const EeCore& c);
/// TLBP's search: the first entry whose VPN2 matches `entry_hi` under its
/// PageMask (ASID ignored), or -1.
s32 tlb_probe_index(const EeCore& c, u32 entry_hi);
/// Rebuilds the whole bus overlay from the table (state load, reset).
void tlb_rebuild(EeCore& c);
/// Writes the kernel's standard 48-entry layout and Wired = 31, the state
/// the Sony kernel leaves before it jumps to a game (HLE boot).
void tlb_seed_kernel_layout(EeCore& c);

}  // namespace ps2::ee
