// Bus: a flat-virtual-address page table of direct host pointers, with an
// out-of-line MMIO dispatch path for device registers.
//
// This is not a real MMU: there is no physical-address translation. Every
// address a CPU core issues (kuseg/kseg0/kseg1/uncached/... form) is looked
// up directly in a table indexed by page number; RAM/SPR/VU-mem/BIOS aliases
// are simply the same host buffer mapped at several virtual bases. See
// ps2tek for the canonical memory maps this mirrors.
//
// Hot path: PageTable::read<T>/write<T> inline a single branch
// ("is this page host-backed") before touching guest memory; everything
// else (MMIO dispatch, unmapped access bookkeeping) is out-of-line so it
// never bloats a CPU core's inner loop.
#pragma once
#include <algorithm>
#include <array>
#include <cstring>
#include <span>
#include <unordered_map>
#include <vector>

#include "common/counters.h"
#include "common/log.h"
#include "common/types.h"

namespace ps2 {

/// What backs a mapped page.
enum class PageKind : u8 {
    Unmapped,
    Ram,
    Spr,
    IopRam,
    VuMem,
    Bios,
    Mmio,
};

/// Page permission bits (PageEntry::flags).
constexpr u8 PF_WRITE = 1u << 0;
constexpr u8 PF_EXEC = 1u << 1;

/// One page table entry. 16 bytes so the table stays a flat, cache-friendly
/// array (EE: 2^20 entries = 16 MB; IOP: 2^17 entries = 2 MB).
///
/// `host` is the direct pointer to byte 0 of this page in guest memory, or
/// null if the page must go through the slow (MMIO/unmapped) path.
/// `aux` means different things by `kind`: for a host-backed kind it is a
/// region id (pages from the same map_host() call share one id, used by
/// host_span() to refuse to hand out a pointer that crosses two unrelated
/// buffers); for PageKind::Mmio it is an index into the table's side array
/// of per-page MmioRange lists.
struct PageEntry {
    u8* host = nullptr;
    PageKind kind = PageKind::Unmapped;
    u8 flags = 0;
    u16 reserved = 0;
    u32 aux = 0;
};
static_assert(sizeof(PageEntry) == 16);

/// A memory-mapped device register block. The bus never inlines a device
/// access; every MMIO read/write is a virtual call reached through the slow
/// path only, so this is the one place in the bus that uses virtual
/// dispatch (explicitly allowed - see PS2EMU_PROMPT.md 4.2).
class MmioHandler {
public:
    virtual ~MmioHandler();

    /// `bytes` is 1, 2, 4 or 8. `phys` is the full address exactly as the
    /// core issued it (whichever kuseg/kseg0/kseg1 alias was used) - the bus
    /// does no physical-address translation, so handlers that care about the
    /// alias (none should) see it verbatim.
    virtual u64 read(u32 phys, unsigned bytes) = 0;
    virtual void write(u32 phys, unsigned bytes, u64 value) = 0;

    /// LQ/SQ-width accesses. Default = two 64-bit accesses, lo at `phys`,
    /// hi at `phys + 8`; override when a device needs true 128-bit atomicity
    /// (none currently do).
    virtual void read128(u32 phys, u128& out);
    virtual void write128(u32 phys, const u128& v);

    virtual const char* name() const = 0;
};

/// A registered `[base, base+size)` sub-range within one MMIO page, and the
/// handler that owns it. Several independent devices can share a page (e.g.
/// EE page 0x1000F000 hosts INTC, SIO and SIF/SBUS registers side by side).
struct MmioRange {
    u32 base = 0;
    u32 size = 0;
    MmioHandler* h = nullptr;
};

/// Up to this many independent MmioRanges may share one 4 KB page.
constexpr unsigned kMaxMmioRangesPerPage = 8;

/// A flat page table over a `VBits`-wide virtual address space (EE: 32,
/// IOP: 29 - the IOP's kseg0/kseg1/kuseg are plain aliases of the low 512 MB,
/// so masking the address to 29 bits before lookup makes them alias for
/// free; the EE cannot do this because its uncached-accelerated window at
/// 0x30000000 would collide with MMIO at 0x10000000 under a 29-bit mask, so
/// EE aliases are installed as separate, explicit page table entries).
template <unsigned VBits>
class PageTable {
public:
    static constexpr unsigned kPageBits = 12;
    static constexpr unsigned kIndexBits = VBits - kPageBits;
    static constexpr size_t kNumPages = size_t(1) << kIndexBits;
    static constexpr u32 kAddrMask = (VBits >= 32) ? 0xFFFFFFFFu : ((1u << VBits) - 1u);

    PageTable() : table_(kNumPages) {}

    /// Maps `size` bytes (a multiple of 4 KB) of `host` starting at `vbase`.
    /// Every page in the range gets the same `kind`/`flags` and a fresh
    /// region id (see PageEntry::aux).
    void map_host(u32 vbase, u32 size, u8* host, PageKind kind, u8 flags) {
        const u32 region = next_region_id_++;
        const u32 pages = (size + 0xFFFu) >> kPageBits;
        for (u32 i = 0; i < pages; ++i) {
            const u32 va = vbase + (i << kPageBits);
            PageEntry& e = table_[page_index(va)];
            e.host = host + (static_cast<size_t>(i) << kPageBits);
            e.kind = kind;
            e.flags = flags;
            e.reserved = 0;
            e.aux = region;
        }
    }

    /// Marks `[vbase, vbase+size)` (any granularity >= 16 B) as MMIO,
    /// appending a dispatch range on every page it touches. `h == nullptr`
    /// just marks the page(s) as PageKind::Mmio with no range (a "no
    /// handler yet" placeholder some fixed maps install up front; the real
    /// device registers its range with a later map_mmio() call). Asserts if
    /// a page would need a 9th simultaneous range.
    void map_mmio(u32 vbase, u32 size, MmioHandler* h) {
        const u32 first_page = vbase >> kPageBits;
        const u32 last_page = (vbase + size - 1) >> kPageBits;
        for (u32 p = first_page; p <= last_page; ++p) {
            const u32 va = p << kPageBits;
            PageEntry& e = table_[page_index(va)];
            if (e.kind != PageKind::Mmio) {
                e.host = nullptr;
                e.kind = PageKind::Mmio;
                e.flags = 0;
                e.reserved = 0;
                e.aux = static_cast<u32>(mmio_pages_.size());
                mmio_pages_.push_back(MmioPageRanges{});
            }
            if (h) {
                MmioPageRanges& mp = mmio_pages_[e.aux];
                PS2_ASSERT(mp.count < kMaxMmioRangesPerPage);
                if (mp.count < kMaxMmioRangesPerPage) {
                    mp.ranges[mp.count] = MmioRange{vbase, size, h};
                    ++mp.count;
                }
            }
        }
    }

    /// Resets `[vbase, vbase+size)` to unmapped (does not reclaim MMIO
    /// range storage; reset_maps() is the way to fully rebuild a table).
    void unmap(u32 vbase, u32 size) {
        const u32 pages = (size + 0xFFFu) >> kPageBits;
        for (u32 i = 0; i < pages; ++i) {
            const u32 va = vbase + (i << kPageBits);
            table_[page_index(va)] = PageEntry{};
        }
    }

    /// Drops every mapping. Host memories are never touched or freed here -
    /// call install_fixed_map() again to rebuild.
    void reset_maps() {
        std::fill(table_.begin(), table_.end(), PageEntry{});
        mmio_pages_.clear();
        next_region_id_ = 1;
    }

    const PageEntry& entry(u32 vaddr) const { return table_[page_index(vaddr)]; }

    template <class T>
    T read(u32 vaddr) {
        const PageEntry& e = entry(vaddr);
        if (e.host) {
            T v;
            std::memcpy(&v, e.host + (vaddr & 0xFFFu), sizeof(T));
            return v;
        }
        return read_slow<T>(vaddr, e);
    }

    template <class T>
    void write(u32 vaddr, T v) {
        const PageEntry& e = entry(vaddr);
        if (e.host && (e.flags & PF_WRITE)) {
            std::memcpy(e.host + (vaddr & 0xFFFu), &v, sizeof(T));
            return;
        }
        write_slow<T>(vaddr, v, e);
    }

    /// LQ-style 128-bit read; the low 4 address bits are ignored (hardware
    /// semantics - LQ/SQ always access a naturally-aligned quadword).
    void read128(u32 vaddr, u128& out) {
        vaddr &= ~static_cast<u32>(0xF);
        const PageEntry& e = entry(vaddr);
        if (e.host) {
            std::memcpy(&out, e.host + (vaddr & 0xFFFu), sizeof(u128));
            return;
        }
        read128_slow(vaddr, e, out);
    }

    /// SQ-style 128-bit write; low 4 address bits ignored.
    void write128(u32 vaddr, const u128& v) {
        vaddr &= ~static_cast<u32>(0xF);
        const PageEntry& e = entry(vaddr);
        if (e.host && (e.flags & PF_WRITE)) {
            std::memcpy(e.host + (vaddr & 0xFFFu), &v, sizeof(u128));
            return;
        }
        write128_slow(vaddr, v, e);
    }

    /// Instruction fetch through the same table. Unmapped -> 0 and a
    /// Cat::unmapped bump, exactly like a data read; there is no separate
    /// exec-permission trap (the core, not the bus, is where "this address
    /// should never be fetched from" would be diagnosed - see
    /// PS2EMU_PROMPT.md 4.3, "no trap ever" at the bus layer).
    u32 fetch32(u32 pc) { return read<u32>(pc); }

    /// A host pointer to `bytes` contiguous guest bytes at `vaddr`, or an
    /// empty span if any byte in the range is not host-backed, or if the
    /// range crosses from one host region into a different one (see
    /// PageEntry::aux).
    std::span<u8> host_span(u32 vaddr, u32 bytes) {
        if (bytes == 0) return {};
        const PageEntry& first = entry(vaddr);
        if (!first.host) return {};
        const PageEntry& last = entry(vaddr + bytes - 1);
        if (!last.host || last.kind != first.kind || last.aux != first.aux) return {};
        return std::span<u8>(first.host + (vaddr & 0xFFFu), bytes);
    }

    /// host_span for a write: empty as well when either end lacks PF_WRITE
    /// (M12 S6: VU1 micro memory, whose stores must go through write_slow).
    std::span<u8> host_span_w(u32 vaddr, u32 bytes) {
        const std::span<u8> s = host_span(vaddr, bytes);
        if (s.empty()) return s;
        if (!(entry(vaddr).flags & PF_WRITE) || !(entry(vaddr + bytes - 1).flags & PF_WRITE)) return {};
        return s;
    }

    /// M12 S6: called after every store to a host-backed VuMem page without
    /// PF_WRITE (VU1 micro memory), with the address and size written.
    using VuMemHook = void (*)(void* self, u32 vaddr, u32 bytes);
    void set_vumem_write_hook(VuMemHook fn, void* self) {
        vumem_hook_ = fn;
        vumem_self_ = self;
    }

    /// A raw host pointer at `vaddr`, or null if the page isn't host-backed.
    u8* host_ptr(u32 vaddr) {
        const PageEntry& e = entry(vaddr);
        return e.host ? e.host + (vaddr & 0xFFFu) : nullptr;
    }

    /// Number of accesses that took the slow (MMIO/unmapped/read-only)
    /// path so far; wraps. The EE block cache compares it around a load to
    /// learn whether a device handler ran (M7). Host-side, not state.
    u32 slow_accesses() const { return slow_accesses_; }

    /// The MMIO handler owning `vaddr`, or null (not an MMIO page, or no
    /// registered range covers it). Pure lookup, no bookkeeping; the EE
    /// idle-loop fast-forward uses it to vet a polled register (M7).
    MmioHandler* mmio_handler(u32 vaddr) const {
        const PageEntry& e = entry(vaddr);
        return e.kind == PageKind::Mmio ? find_handler(e, vaddr) : nullptr;
    }

protected:
    size_t page_index(u32 vaddr) const { return (static_cast<size_t>(vaddr & kAddrMask)) >> kPageBits; }
    /// Mutable entry access and a fresh region id, for the EE TLB overlay.
    PageEntry& entry_ref(u32 vaddr) { return table_[page_index(vaddr)]; }
    u32 alloc_region_id() { return next_region_id_++; }

private:
    struct MmioPageRanges {
        unsigned count = 0;
        MmioRange ranges[kMaxMmioRangesPerPage]{};
    };

    MmioHandler* find_handler(const PageEntry& e, u32 vaddr) const {
        // Compare in the table's address space: on the IOP (29 bits) a kseg1
        // access such as 0xBF801070 must find the range registered at
        // 0x1F801070, exactly as the page lookup already aliased it.
        const u32 a = vaddr & kAddrMask;
        const MmioPageRanges& mp = mmio_pages_[e.aux];
        for (unsigned i = 0; i < mp.count; ++i) {
            const MmioRange& r = mp.ranges[i];
            const u32 base = r.base & kAddrMask;
            if (a >= base && a < base + r.size) return r.h;
        }
        return nullptr;
    }

    void log_unmapped_read(u32 vaddr) {
        LOG_ONCE(bus, "unmapped read at %08x (first occurrence; further hits are only counted)", vaddr);
        g_counters.bump(Cat::unmapped, vaddr >> kPageBits, "unmapped read");
    }
    void log_unmapped_write(u32 vaddr) {
        LOG_ONCE(bus, "unmapped write at %08x (first occurrence; further hits are only counted)", vaddr);
        g_counters.bump(Cat::unmapped, vaddr >> kPageBits, "unmapped write");
    }
    void log_readonly_write(u32 vaddr) {
        (void)vaddr;
        LOG_ONCE(bus, "write to a read-only page, e.g. BIOS (first occurrence; further hits are only counted)");
        g_counters.bump(Cat::unmapped, fnv1a32("readonly write"), "readonly write");
    }

    template <class T>
    __attribute__((noinline)) T read_slow(u32 vaddr, const PageEntry& e) {
        ++slow_accesses_;
        if (e.kind == PageKind::Mmio) {
            if (MmioHandler* h = find_handler(e, vaddr)) return static_cast<T>(h->read(vaddr, static_cast<unsigned>(sizeof(T))));
            log_unmapped_read(vaddr);
            return T{0};
        }
        log_unmapped_read(vaddr);
        return T{0};
    }

    template <class T>
    __attribute__((noinline)) void write_slow(u32 vaddr, T v, const PageEntry& e) {
        ++slow_accesses_;
        if (e.kind == PageKind::Mmio) {
            if (MmioHandler* h = find_handler(e, vaddr)) {
                h->write(vaddr, static_cast<unsigned>(sizeof(T)), static_cast<u64>(v));
                return;
            }
            log_unmapped_write(vaddr);
            return;
        }
        if (e.host) {
            if (e.kind == PageKind::VuMem) {  // M12 S6: VU1 micro memory, written here so the hook sees it
                std::memcpy(e.host + (vaddr & 0xFFFu), &v, sizeof(T));
                if (vumem_hook_) vumem_hook_(vumem_self_, vaddr, static_cast<u32>(sizeof(T)));
                return;
            }
            // Host-backed but not writable: PF_WRITE is missing (BIOS).
            log_readonly_write(vaddr);
            return;
        }
        log_unmapped_write(vaddr);
    }

    __attribute__((noinline)) void read128_slow(u32 vaddr, const PageEntry& e, u128& out) {
        ++slow_accesses_;
        if (e.kind == PageKind::Mmio) {
            if (MmioHandler* h = find_handler(e, vaddr)) {
                h->read128(vaddr, out);
                return;
            }
        }
        log_unmapped_read(vaddr);
        out = u128{};
    }

    __attribute__((noinline)) void write128_slow(u32 vaddr, const u128& v, const PageEntry& e) {
        ++slow_accesses_;
        if (e.kind == PageKind::Mmio) {
            if (MmioHandler* h = find_handler(e, vaddr)) {
                h->write128(vaddr, v);
                return;
            }
            log_unmapped_write(vaddr);
            return;
        }
        if (e.host) {
            if (e.kind == PageKind::VuMem) {  // M12 S6: see write_slow
                std::memcpy(e.host + (vaddr & 0xFFFu), &v, sizeof(u128));
                if (vumem_hook_) vumem_hook_(vumem_self_, vaddr, 16);
                return;
            }
            log_readonly_write(vaddr);
            return;
        }
        log_unmapped_write(vaddr);
    }

    std::vector<PageEntry> table_;
    u32 slow_accesses_ = 0;
    VuMemHook vumem_hook_ = nullptr;  ///< M12 S6
    void* vumem_self_ = nullptr;
    std::vector<MmioPageRanges> mmio_pages_;
    u32 next_region_id_ = 1;
};

struct EeMemory;
struct IopMemory;

/// The EE main bus: a 32-bit flat virtual address space.
class EeBus : public PageTable<32> {
public:
    /// Trampoline table for "call guest code from HLE" (PS2EMU_PROMPT.md
    /// 4.4): 256 slots of 16 bytes at BIOS page 0x1FC10000. Slot n holds
    /// `BREAK 0x1000+n` followed by three NOPs; the EE HLE kernel sets $ra
    /// to trampoline_addr(slot) before jumping into guest code and the
    /// interpreter recognises a fetch from this page as "guest call
    /// returned" instead of a real break exception.
    static constexpr u32 kTrampolineBase = 0x1FC10000u;
    static constexpr u32 kTrampolineSlots = 256;
    static constexpr u32 trampoline_addr(u32 slot) { return 0x9FC10000u + slot * 16u; }

    /// Installs every fixed EE mapping (RAM/SPR/VU-mem/BIOS aliases, the
    /// MMIO/GS-privileged placeholder pages) and writes the trampoline table
    /// into the BIOS buffer. `iop` supplies the host buffer for the EE-side
    /// IOP RAM window at 0x1C000000 (+aliases) - PS2EMU_PROMPT.md 4.2 lists
    /// this window under the EE map, but it can only be backed by IopMemory,
    /// which install_fixed_map(EeMemory&) alone has no access to; taking
    /// both memories here is the one deliberate signature deviation from
    /// the interface spec (documented at the call site and in STATUS.md).
    void install_fixed_map(EeMemory& ee, IopMemory& iop);

    // --- TLB overlay (M6, DECISIONS proposal "EE TLB") ----------------------
    //
    // The fixed map stays the default everywhere; a TLB entry only rewrites
    // the page-table entries its valid halves cover, and removing it puts the
    // fixed-map entries back. The overlay is page-granular and is changed
    // only by these calls (TLBWI/TLBWR, state load), so the access hot path
    // is unchanged. Policy (which entry wins, which segments are governed,
    // V/D/G/S decoding) lives in ee/ee_cop0.cpp; this is only the mechanism.
    //
    // "Physical" here means the fixed map's kuseg view below 512 MB: for
    // phys < 0x20000000 the kuseg, kseg0 and kseg1 fixed entries are the
    // same (RAM, VU memory, IOP RAM window, BIOS, MMIO), so the fixed kuseg
    // entry of page `phys` is what a TLB entry pointing there maps to.

    /// Maps the 4 KB pages of `[vbase, vbase+size)` onto physical
    /// `[pbase, pbase+size)` (both 4 KB aligned). Physical pages at or above
    /// 512 MB (or holes in the fixed map) map as unmapped. A page whose
    /// target equals its current fixed entry is left alone (identity
    /// mappings cost nothing); a remapped page gets a fresh region id per
    /// call so host_span() never joins it with unrelated neighbours.
    void tlb_map(u32 vbase, u32 size, u32 pbase);
    /// Maps the 16 KB at `vbase` onto the scratchpad (the fixed entries of
    /// 0x70000000..0x70003FFF).
    void tlb_map_spr(u32 vbase);
    /// Puts the fixed-map entries back for `[vbase, vbase+size)`.
    void tlb_unmap(u32 vbase, u32 size);
    /// Puts back every page the overlay changed.
    void tlb_clear();
    /// Number of pages the overlay currently changes (tests, diagnostics).
    size_t tlb_overlay_pages() const { return tlb_saved_.size(); }

private:
    /// The fixed-map entry of the page holding `vaddr`, whether or not the
    /// overlay currently replaces it.
    PageEntry fixed_entry(u32 vaddr);
    /// Replaces one page's entry, remembering the fixed one the first time.
    void overlay_set(u32 vaddr, const PageEntry& e);

    /// Page number -> the fixed-map entry the overlay replaced. Host-side
    /// cache of the fixed map, not state: it is rebuilt from the COP0 TLB
    /// table after a state load (ee::tlb_rebuild) and dropped by
    /// install_fixed_map().
    std::unordered_map<u32, PageEntry> tlb_saved_;
};

/// The IOP bus: a 29-bit flat virtual address space. kuseg/kseg0/kseg1 are
/// plain address-mask aliases here (PageTable<29>::kAddrMask), so
/// install_fixed_map only needs to install each mapping once.
class IopBus : public PageTable<29> {
public:
    /// IOP HLE trampoline page (DECISIONS.md "M3 interface amendments"):
    /// 256 slots of `BREAK 0x2000+n; nop; nop; nop` at BIOS page 0x1FC20000,
    /// disjoint from the EE's page 0x1FC10000 in the shared ROM buffer. The
    /// IOP HLE kernel sets $ra = trampoline_addr(slot) before calling guest
    /// code; the core hands the BREAK to IopKernelHook::on_trampoline.
    static constexpr u32 kTrampolineBase = 0x1FC20000u;
    static constexpr u32 kTrampolineSlots = 256;
    static constexpr u32 trampoline_addr(u32 slot) { return 0x9FC20000u + slot * 16u; }

    /// Installs every fixed IOP mapping and writes the IOP trampoline table
    /// into `bios`, the (shared) ROM chip image/HLE window backing store -
    /// owned by whoever constructs the machine, not by IopMemory, since the
    /// EE and IOP see the same chip.
    void install_fixed_map(IopMemory& iop, u8* bios);

private:
    /// IOP scratchpad is only 1 KB of real hardware inside its 4 KB page;
    /// mapping the whole page host-backed to `spr` would let a stray access
    /// past 0x3FF quietly hit real memory instead of behaving as unmapped,
    /// so the page is MMIO-backed and this handler enforces the boundary.
    class SprHandler final : public MmioHandler {
    public:
        void bind(u8* spr) { spr_ = spr; }
        u64 read(u32 phys, unsigned bytes) override;
        void write(u32 phys, unsigned bytes, u64 value) override;
        const char* name() const override { return "iop.spr"; }

    private:
        u8* spr_ = nullptr;
    };

    SprHandler spr_handler_;
};

}  // namespace ps2
