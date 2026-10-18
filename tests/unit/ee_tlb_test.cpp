// EE TLB (M6): the COP0 table as an overlay on the fixed page map
// (ee/ee_cop0.h, EeBus::tlb_*). Mapping and unmapping at several page
// sizes, even/odd halves, V = 0 / D = 0 / refill faults, the S bit, kseg3, the ungoverned kseg0/1,
// overwriting an entry, TLBWI/TLBR/TLBP through real instructions, the
// kernel layout seed, reset, and the rebuild after a state load.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include "common/counters.h"
#include "common/savestate.h"
#include "ee/ee_cop0.h"
#include "ee/ee_regs.h"
#include "support/ee_fixture.h"
#include "support/mips_asm.h"

using namespace ps2;
using namespace ps2::ee;
using ps2::test::EeFixture;
namespace as = ps2::test::mips_asm;

namespace {

constexpr u32 kV = 1u << 1, kD = 1u << 2, kG = 1u << 0;
constexpr u32 kC3 = 3u << 3;
constexpr u32 kS = 1u << 31;

/// EntryLo for physical `pa`, valid/dirty/global, cached.
constexpr u32 lo(u32 pa, u32 flags = kV | kD | kG | kC3) { return ((pa >> 12) << 6) | flags; }

constexpr u32 kMask4K = 0x00000000u;
constexpr u32 kMask16K = 0x00006000u;
constexpr u32 kMask64K = 0x0001E000u;
constexpr u32 kMask1M = 0x001FE000u;
constexpr u32 kMask16M = 0x01FFE000u;

/// Writes a distinct word at the start of physical RAM page `pa` (through
/// kseg1, which the TLB never touches) and returns it.
u32 tag(EeFixture& f, u32 pa) {
    const u32 v = 0x5A000000u | (pa >> 12);
    f.bus.write<u32>(0xA0000000u | pa, v);
    return v;
}

}  // namespace

TEST_CASE("EE tlb: a 4 KB entry maps its even and odd pages; overwriting it restores the fixed map") {
    EeFixture f;
    const u32 even = tag(f, 0x00100000u), odd = tag(f, 0x00300000u), dflt = tag(f, 0x00400000u);
    tag(f, 0x00401000u);
    CHECK(f.bus.read<u32>(0x00400000u) == dflt);  // fixed map: identity
    tlb_write_entry(f.core, 7, TlbEntry{0x00400000u, lo(0x00100000u), lo(0x00300000u), kMask4K});
    CHECK(f.bus.read<u32>(0x00400000u) == even);
    CHECK(f.bus.read<u32>(0x00401000u) == odd);
    CHECK(f.bus.read<u32>(0x00402000u) == 0);  // next page (RAM 0x402000) untouched and zero
    CHECK(f.bus.tlb_overlay_pages() == 2);
    // Writes go through too.
    f.bus.write<u32>(0x00400004u, 0x12345678u);
    CHECK(f.bus.read<u32>(0xA0100004u) == 0x12345678u);
    // Rewrite index 7 elsewhere: 0x00400000 is the fixed RAM page again.
    tlb_write_entry(f.core, 7, TlbEntry{0x00600000u, lo(0x00100000u), 0, kMask4K});
    CHECK(f.bus.read<u32>(0x00400000u) == dflt);
    CHECK(f.bus.read<u32>(0x00600000u) == even);
    CHECK(f.bus.tlb_overlay_pages() == 2);  // and the V = 0 odd page 0x00601000, now unmapped
    // An entry pointing a page at itself costs nothing.
    tlb_write_entry(f.core, 7, TlbEntry{0x00400000u, lo(0x00400000u), lo(0x00401000u), kMask4K});
    CHECK(f.bus.tlb_overlay_pages() == 0);
    CHECK(f.bus.read<u32>(0x00400000u) == dflt);
    CHECK(f.bus.read<u32>(0x00600000u) == 0);
}

TEST_CASE("EE tlb: page sizes 16 KB, 64 KB, 1 MB and 16 MB in an unmapped kuseg window") {
    struct Case {
        u32 mask, half;
    };
    const Case cases[] = {{kMask16K, 0x4000u}, {kMask64K, 0x10000u}, {kMask1M, 0x100000u}, {kMask16M, 0x1000000u}};
    for (const Case& c : cases) {
        EeFixture f;
        const u32 va = 0x40000000u;  // nothing in the fixed map
        const u32 pe = 0, po = c.half;  // even -> RAM 0, odd -> RAM half
        CHECK(f.bus.read<u32>(va) == 0);
        tlb_write_entry(f.core, 3, TlbEntry{va, lo(pe), lo(po), c.mask});
        CHECK(f.bus.tlb_overlay_pages() == (2u * c.half) / 0x1000u);
        f.bus.write<u32>(0xA0000000u + pe + c.half - 4, 0x11110000u | (c.half >> 12));
        f.bus.write<u32>(0xA0000000u + po + 8, 0x22220000u | (c.half >> 12));
        CHECK(f.bus.read<u32>(va + c.half - 4) == (0x11110000u | (c.half >> 12)));  // last word of the even page
        CHECK(f.bus.read<u32>(va + c.half + 8) == (0x22220000u | (c.half >> 12)));  // odd page
        CHECK(f.bus.read<u32>(va + 2 * c.half) == 0);  // past the entry: unmapped
        // The low VPN2 bits under the mask are ignored: the same entry.
        tlb_write_entry(f.core, 3, TlbEntry{va + c.half, lo(pe), lo(po), c.mask});
        CHECK(f.bus.read<u32>(va + c.half + 8) == (0x22220000u | (c.half >> 12)));
        // Invalidate: back to unmapped.
        tlb_write_entry(f.core, 3, TlbEntry{va, 0, 0, c.mask});
        CHECK(f.bus.tlb_overlay_pages() == 0);
        CHECK(f.bus.read<u32>(va + 8) == 0);
    }
}

TEST_CASE("EE tlb: a V=0 half raises TLB Invalid, a D=0 half TLB Modified, an uncovered hole TLB Refill") {
    EeFixture f;
    tag(f, 0x00801000u);
    const u32 even = tag(f, 0x00100000u);
    tlb_write_entry(f.core, 2, TlbEntry{0x00800000u, lo(0x00100000u, kV | kG), lo(0x00300000u, kD | kG), kMask4K});
    bool refill = true;
    // Even half: valid, clean - reads map, a store raises TLB Modified.
    CHECK(f.bus.read<u32>(0x00800000u) == even);
    CHECK(tlb_fault(f.core, 0x00800000u, false, refill) == 0u);
    CHECK(tlb_fault(f.core, 0x00800010u, true, refill) == cop0::exc::TLB_MODIFIED);
    CHECK(!refill);
    CHECK((f.bus.entry(0x00800000u).flags & PF_WRITE) == 0);
    // Odd half: V = 0 over a fixed RAM page - unmapped, TLB Invalid.
    CHECK(f.bus.entry(0x00801000u).host == nullptr);
    CHECK(tlb_fault(f.core, 0x00801000u, false, refill) == cop0::exc::TLB_REFILL_LOAD);
    CHECK(!refill);
    CHECK(tlb_fault(f.core, 0x00801004u, true, refill) == cop0::exc::TLB_REFILL_STORE);
    CHECK(!refill);
    // No entry and nothing in the fixed map: TLB Refill.
    CHECK(tlb_fault(f.core, 0x0A000000u, false, refill) == cop0::exc::TLB_REFILL_LOAD);
    CHECK(refill);
    // kseg1 is never translated; a plain RAM page never faults.
    CHECK(tlb_fault(f.core, 0xA0801000u, true, refill) == 0u);
    CHECK(tlb_fault(f.core, 0x00400000u, true, refill) == 0u);
    // Overwriting the entry puts the fixed RAM pages back.
    tlb_write_entry(f.core, 2, TlbEntry{0xE0004000u, 0, 0, kMask4K});
    CHECK(f.bus.entry(0x00801000u).host != nullptr);
    CHECK((f.bus.entry(0x00800000u).flags & PF_WRITE) != 0);
}

TEST_CASE("EE tlb: the S bit maps the 16 KB scratchpad whatever the page mask") {
    EeFixture f;
    f.bus.write<u32>(0x70000000u, 0x5B000000u);
    f.bus.write<u32>(0x70003FFCu, 0x5B003FFCu);
    tlb_write_entry(f.core, 0, TlbEntry{0x50000000u, kS | kV | kD | kG, kV | kG, kMask4K});
    CHECK(f.bus.read<u32>(0x50000000u) == 0x5B000000u);
    CHECK(f.bus.read<u32>(0x50003FFCu) == 0x5B003FFCu);
    CHECK(f.bus.read<u32>(0x50004000u) == 0);
    f.bus.write<u32>(0x50001000u, 0x77u);
    CHECK(f.bus.read<u32>(0x70001000u) == 0x77u);
    // Removing it unmaps 0x50000000 again; SPR itself stays at 0x70000000.
    tlb_write_entry(f.core, 0, TlbEntry{});
    CHECK(f.bus.read<u32>(0x50000000u) == 0);
    CHECK(f.bus.read<u32>(0x70000000u) == 0x5B000000u);
}

TEST_CASE("EE tlb: kseg3 is mapped, kseg0/kseg1 are never translated, physical >= 512 MB is unmapped") {
    EeFixture f;
    const u32 a = tag(f, 0x00078000u), b = tag(f, 0x0007C000u);
    tlb_write_entry(f.core, 1, TlbEntry{0xFFFF8000u, lo(0x00078000u), lo(0x0007C000u), kMask16K});
    CHECK(f.bus.read<u32>(0xFFFF8000u) == a);
    CHECK(f.bus.read<u32>(0xFFFFC000u) == b);
    CHECK(f.bus.read<u32>(0xFFFFFFFCu) == f.bus.read<u32>(0xA007FFFCu));
    // An entry in kseg0 does nothing.
    const u32 k0 = f.bus.read<u32>(0x80100000u);
    tlb_write_entry(f.core, 2, TlbEntry{0x80100000u, lo(0x00300000u), lo(0x00300000u), kMask4K});
    CHECK(f.bus.read<u32>(0x80100000u) == k0);
    CHECK(f.bus.tlb_overlay_pages() == 8);  // only the kseg3 entry's pages (2 x 16 KB)
    // A PFN beyond the fixed map's physical view reads as unmapped.
    tag(f, 0x00500000u);
    tlb_write_entry(f.core, 3, TlbEntry{0x00500000u, (0x20000000u >> 6) | kV | kD | kG, 0, kMask4K});
    CHECK(f.bus.read<u32>(0x00500000u) == 0);
    // MMIO seen through an identity entry is the fixed MMIO page.
    tlb_write_entry(f.core, 4, TlbEntry{0x10000000u, lo(0x10000000u), lo(0x10001000u), kMask4K});
    CHECK(f.bus.entry(0x10000000u).kind == PageKind::Mmio);
}

TEST_CASE("EE tlb: TLBWI / TLBR / TLBP through instructions change and read the mapping") {
    EeFixture f;
    const u32 even = tag(f, 0x00100000u);
    // mtc0 r1,EntryHi; mtc0 r2,EntryLo0; mtc0 r3,EntryLo1; mtc0 r0,PageMask;
    // mtc0 r4,Index; tlbwi; mtc0 r0,EntryHi; mtc0 r5,EntryHi; tlbp;
    // mfc0 r6,Index; mtc0 r0,EntryLo0; tlbr; mfc0 r7,EntryLo0
    f.load({as::mtc0(1, cop0::ENTRYHI), as::mtc0(2, cop0::ENTRYLO0), as::mtc0(3, cop0::ENTRYLO1),
            as::mtc0(0, cop0::PAGEMASK), as::mtc0(4, cop0::INDEX), as::tlbwi(), as::mtc0(0, cop0::ENTRYHI),
            as::mtc0(5, cop0::ENTRYHI), as::cop0_co(opc::cop0::co::TLBP), as::mfc0(6, cop0::INDEX),
            as::mtc0(0, cop0::ENTRYLO0), as::cop0_co(opc::cop0::co::TLBR), as::mfc0(7, cop0::ENTRYLO0)},
           0x80100400u);
    f.set64(1, 0x40000000u);
    f.set64(2, lo(0x00100000u));
    f.set64(3, 0);
    f.set64(4, 11);
    f.set64(5, 0x40000000u);
    CHECK(f.run(13) == StopReason::StepLimit);
    CHECK(f.bus.read<u32>(0x40000000u) == even);
    CHECK(f.r32(6) == 11u);
    CHECK(f.r32(7) == lo(0x00100000u));
    CHECK(tlb_probe_index(f.core, 0x40000000u) == 11);
    CHECK(tlb_probe_index(f.core, 0x40002000u) != 11);
}

TEST_CASE("EE tlb: the kernel layout seed matches the fixed map and adds kseg3; reset drops the overlay") {
    EeFixture f;
    const u32 ram = tag(f, 0x00100000u);
    tag(f, 0x00078000u);
    tlb_seed_kernel_layout(f.core);
    CHECK(f.core.s.cop0.r[cop0::WIRED] == 31u);
    CHECK(f.core.s.cop0.tlb[13].entry_hi == 0x00080000u);
    CHECK(f.core.s.cop0.tlb[39].entry_hi == 0xE004E000u);
    CHECK(f.core.s.cop0.tlb[39].entry_lo0 == 0);
    // Everything the kernel entries map is already mapped the same way
    // but the 16 KB kernel page pair at 0xFFFF8000 (new) and the two clean
    // (D = 0) register pages 0x10001000 and 0x1000C000 (read-only).
    CHECK(f.bus.tlb_overlay_pages() == 10);
    CHECK((f.bus.entry(0x10001000u).flags & PF_TLB_RO) != 0);
    CHECK((f.bus.entry(0x1000C000u).flags & PF_TLB_RO) != 0);
    CHECK(f.bus.read<u32>(0x00100000u) == ram);
    CHECK(f.bus.read<u32>(0x20100000u) == ram);
    CHECK(f.bus.read<u32>(0x30100000u) == ram);
    CHECK(f.bus.read<u32>(0xFFFF8000u) == f.bus.read<u32>(0xA0078000u));
    CHECK(f.bus.entry(0x10003000u).kind == PageKind::Mmio);
    CHECK(tlb_probe_index(f.core, 0x70000000u) == 0);
    CHECK(tlb_probe_index(f.core, 0x01800000u) == 21);
    CHECK(g_counters.total(Cat::stub) == 0);  // seeding counts nothing
    f.core.reset(EeFixture::kBase);
    CHECK(f.bus.tlb_overlay_pages() == 0);
    CHECK(f.bus.read<u32>(0xFFFF8000u) == 0);
}

TEST_CASE("EE tlb: a state load rebuilds the overlay from the saved table") {
    EeFixture a;
    tlb_write_entry(a.core, 9, TlbEntry{0x40000000u, lo(0x00100000u), lo(0x00200000u), kMask64K});
    MemoryStream save;
    a.core.serialize(save);
    REQUIRE(save.ok());

    EeFixture b;
    const u32 even = tag(b, 0x00100000u), odd = tag(b, 0x00200000u);
    // b has an unrelated mapping that the load must drop.
    tlb_write_entry(b.core, 2, TlbEntry{0x50000000u, lo(0x00300000u), 0, kMask4K});
    CHECK(b.bus.tlb_overlay_pages() == 1);
    MemoryStream load(save.data());
    b.core.serialize(load);
    REQUIRE(load.ok());
    CHECK(b.bus.read<u32>(0x40000000u) == even);
    CHECK(b.bus.read<u32>(0x40010000u) == odd);
    CHECK(b.bus.read<u32>(0x50000000u) == 0);
    CHECK(b.bus.tlb_overlay_pages() == 32);
}

TEST_CASE("EE tlb: overlapping entries - the lower index wins, and removing one uncovers the other") {
    EeFixture f;
    const u32 p1 = tag(f, 0x00100000u), p2 = tag(f, 0x00200000u);
    tlb_write_entry(f.core, 20, TlbEntry{0x40000000u, lo(0x00200000u), 0, kMask4K});
    tlb_write_entry(f.core, 10, TlbEntry{0x40000000u, lo(0x00100000u), 0, kMask4K});
    CHECK(f.bus.read<u32>(0x40000000u) == p1);
    tlb_write_entry(f.core, 10, TlbEntry{});
    CHECK(f.bus.read<u32>(0x40000000u) == p2);
    tlb_write_entry(f.core, 20, TlbEntry{});
    CHECK(f.bus.read<u32>(0x40000000u) == 0);
    CHECK(f.bus.tlb_overlay_pages() == 0);
}
