#include "common/bus.h"

#include <cstring>

#include "common/memory.h"

namespace ps2 {

MmioHandler::~MmioHandler() = default;

void MmioHandler::read128(u32 phys, u128& out) {
    out.d[0] = read(phys, 8);
    out.d[1] = read(phys + 8, 8);
}

void MmioHandler::write128(u32 phys, const u128& v) {
    write(phys, 8, v.d[0]);
    write(phys + 8, 8, v.d[1]);
}

namespace {

/// MIPS BREAK: 6 bits opcode(0) | 20 bits code | 6 bits funct(0x0D).
constexpr u32 encode_break(u32 code) { return (code << 6) | 0x0Du; }
constexpr u32 kNop = 0u;

}  // namespace

void EeBus::install_fixed_map(EeMemory& ee, IopMemory& iop) {
    reset_maps();
    tlb_saved_.clear();

    // RAM: kuseg, the uncached and uncached-accelerated windows, and the
    // kseg0/kseg1 mirrors. All five are the same 32 MB host buffer.
    constexpr u8 kRamFlags = PF_WRITE | PF_EXEC;
    map_host(0x00000000u, EeMemory::kRamSize, ee.ram, PageKind::Ram, kRamFlags);
    map_host(0x20000000u, EeMemory::kRamSize, ee.ram, PageKind::Ram, kRamFlags);
    map_host(0x30000000u, EeMemory::kRamSize, ee.ram, PageKind::Ram, kRamFlags);
    map_host(0x80000000u, EeMemory::kRamSize, ee.ram, PageKind::Ram, kRamFlags);
    map_host(0xA0000000u, EeMemory::kRamSize, ee.ram, PageKind::Ram, kRamFlags);

    // Scratchpad: 16 KB at 0x70000000, kuseg only.
    map_host(0x70000000u, EeMemory::kSprSize, ee.spr, PageKind::Spr, PF_WRITE);

    // MMIO placeholder pages (timers/IPU/GIF/VIF/FIFOs/DMAC/INTC/SIO/SIF/
    // D_ENABLE, and the GS privileged registers): no handler yet, devices
    // register their sub-ranges later via map_mmio(). Present at kuseg,
    // kseg0 and kseg1.
    const auto alias3_mmio = [this](u32 base, u32 size) {
        map_mmio(base, size, nullptr);
        map_mmio(base + 0x80000000u, size, nullptr);
        map_mmio(base + 0xA0000000u, size, nullptr);
    };
    alias3_mmio(0x10000000u, 0x10000u);
    alias3_mmio(0x12000000u, 0x2000u);

    // Host-backed regions that repeat at kuseg/kseg0/kseg1.
    const auto alias3_host = [this](u32 base, u32 size, u8* host, PageKind kind, u8 flags) {
        map_host(base, size, host, kind, flags);
        map_host(base + 0x80000000u, size, host, kind, flags);
        map_host(base + 0xA0000000u, size, host, kind, flags);
    };

    // VU memory.
    alias3_host(0x11000000u, EeMemory::kVu0MicroSize, ee.vu0_micro, PageKind::VuMem, PF_WRITE);
    alias3_host(0x11004000u, EeMemory::kVu0DataSize, ee.vu0_data, PageKind::VuMem, PF_WRITE);
    // M12 S6: VU1 micro memory stays host-backed for reads but takes no
    // PF_WRITE, so every EE store lands in write_slow, which writes it and
    // tells the VU1 JIT (vumem_write_hook: Vu::micro_written).
    alias3_host(0x11008000u, EeMemory::kVu1MicroSize, ee.vu1_micro, PageKind::VuMem, 0);
    alias3_host(0x1100C000u, EeMemory::kVu1DataSize, ee.vu1_data, PageKind::VuMem, PF_WRITE);

    // EE-side window onto IOP RAM (the original spec 4.2). This is why
    // install_fixed_map takes an IopMemory& too - see bus.h for why.
    alias3_host(0x1C000000u, IopMemory::kRamSize, iop.ram, PageKind::IopRam, PF_WRITE);

    // BIOS: read/exec only (no PF_WRITE), so writes take the slow,
    // logged-and-dropped path.
    alias3_host(0x1FC00000u, EeMemory::kBiosSize, ee.bios, PageKind::Bios, PF_EXEC);

    // HLE call trampoline: 256 slots of `BREAK 0x1000+n; nop; nop; nop` at
    // BIOS page 0x1FC10000 (exactly one 4 KB page: 256 * 16 = 4096).
    u8* page = ee.bios + (kTrampolineBase - 0x1FC00000u);
    for (u32 slot = 0; slot < kTrampolineSlots; ++slot) {
        const u32 words[4] = {encode_break(0x1000u + slot), kNop, kNop, kNop};
        std::memcpy(page + slot * 16u, words, sizeof(words));
    }
}

// --- TLB overlay -----------------------------------------------------------------

namespace {
constexpr u32 kPage = 0x1000u;
constexpr u32 kPhysLimit = 0x20000000u;  // the fixed map's physical view is kuseg below 512 MB
constexpr u32 kSprBase = 0x70000000u;
constexpr u32 kSprBytes = 0x4000u;

bool same_target(const PageEntry& a, const PageEntry& b) {
    return a.host == b.host && a.kind == b.kind && a.flags == b.flags && (a.kind != PageKind::Mmio || a.aux == b.aux);
}
}  // namespace

PageEntry EeBus::fixed_entry(u32 vaddr) {
    const auto it = tlb_saved_.find(vaddr >> kPageBits);
    return it != tlb_saved_.end() ? it->second : entry_ref(vaddr);
}

void EeBus::overlay_set(u32 vaddr, const PageEntry& e) {
    PageEntry& cur = entry_ref(vaddr);
    const u32 page = vaddr >> kPageBits;
    const auto it = tlb_saved_.find(page);
    const PageEntry fixed = it != tlb_saved_.end() ? it->second : cur;
    if (same_target(e, fixed)) {
        // Back to (an equivalent of) the fixed entry: nothing to remember.
        cur = fixed;
        if (it != tlb_saved_.end()) tlb_saved_.erase(it);
        return;
    }
    if (it == tlb_saved_.end()) tlb_saved_.emplace(page, cur);
    cur = e;
}

void EeBus::tlb_map(u32 vbase, u32 size, u32 pbase, bool dirty) {
    const u32 pages = size / kPage;
    u32 region = 0;  // allocated lazily: only remapped host pages need one
    for (u32 i = 0; i < pages; ++i) {
        const u32 va = vbase + i * kPage;
        const u64 pa = static_cast<u64>(pbase) + static_cast<u64>(i) * kPage;
        PageEntry e{};
        if (pa < kPhysLimit) e = fixed_entry(static_cast<u32>(pa));
        if (e.kind == PageKind::Mmio && (va >> kPageBits) != (pa >> kPageBits)) {
            // Device ranges are registered per alias and matched against the
            // address the core issued, so a register page moved to another
            // virtual address finds no handler (reads 0, counted unmapped).
            STUB("ee.tlb", "MMIO page mapped at a non-identity virtual address");
        }
        if (e.host && (va >> kPageBits) != (pa >> kPageBits)) {
            // A host-backed page seen at a different virtual address: its
            // neighbours in this range are contiguous physical pages, but
            // the fixed neighbours of `va` are not, so it gets its own id.
            // (The kseg-alias ids of the fixed map are left untouched when
            // the target equals the fixed entry; overlay_set skips those.)
            if (!same_target(e, fixed_entry(va))) {
                if (region == 0) region = alloc_region_id();
                e.aux = region;
            }
        }
        if (!dirty) e.flags = static_cast<u8>((e.flags & ~PF_WRITE) | PF_TLB_RO);
        overlay_set(va, e);
    }
}

void EeBus::tlb_map_invalid(u32 vbase, u32 size) {
    for (u32 off = 0; off < size; off += kPage) overlay_set(vbase + off, PageEntry{});
}

void EeBus::tlb_map_spr(u32 vbase) {
    u32 region = 0;
    for (u32 off = 0; off < kSprBytes; off += kPage) {
        PageEntry e = fixed_entry(kSprBase + off);
        if (vbase != kSprBase && !same_target(e, fixed_entry(vbase + off))) {
            if (region == 0) region = alloc_region_id();
            e.aux = region;
        }
        overlay_set(vbase + off, e);
    }
}

void EeBus::tlb_unmap(u32 vbase, u32 size) {
    const u32 pages = size / kPage;
    for (u32 i = 0; i < pages; ++i) {
        const u32 va = vbase + i * kPage;
        const auto it = tlb_saved_.find(va >> kPageBits);
        if (it == tlb_saved_.end()) continue;
        entry_ref(va) = it->second;
        tlb_saved_.erase(it);
    }
}

void EeBus::tlb_clear() {
    for (const auto& [page, e] : tlb_saved_) entry_ref(page << kPageBits) = e;
    tlb_saved_.clear();
}

u64 IopBus::SprHandler::read(u32 phys, unsigned bytes) {
    const u32 offset = phys - 0x1F800000u;
    if (offset + bytes > IopMemory::kSprSize) {
        LOG_ONCE(bus, "IOP scratchpad access past 1 KB (first occurrence; further hits are only counted)");
        g_counters.bump(Cat::unmapped, phys >> 12, "unmapped read");
        return 0;
    }
    u64 v = 0;
    std::memcpy(&v, spr_ + offset, bytes);
    return v;
}

void IopBus::SprHandler::write(u32 phys, unsigned bytes, u64 value) {
    const u32 offset = phys - 0x1F800000u;
    if (offset + bytes > IopMemory::kSprSize) {
        LOG_ONCE(bus, "IOP scratchpad access past 1 KB (first occurrence; further hits are only counted)");
        g_counters.bump(Cat::unmapped, phys >> 12, "unmapped write");
        return;
    }
    std::memcpy(spr_ + offset, &value, bytes);
}

void IopBus::install_fixed_map(IopMemory& iop, u8* bios) {
    reset_maps();

    // RAM: 2 MB real; the address decode mirrors it every 2 MB up to 8 MB.
    // kseg0/kseg1 (0x8.../0xA...) alias for free via the 29-bit address
    // mask, so only the low 8 MB needs explicit mapping.
    for (u32 m = 0; m < 4; ++m) {
        map_host(m * IopMemory::kRamSize, IopMemory::kRamSize, iop.ram, PageKind::IopRam, PF_WRITE | PF_EXEC);
    }

    // Scratchpad: only the low 1 KB of the page is real hardware.
    spr_handler_.bind(iop.spr);
    map_mmio(0x1F800000u, 0x1000u, &spr_handler_);

    // Hardware register windows: no handlers yet (devices register their
    // sub-ranges later via map_mmio()).
    map_mmio(0x1F801000u, 0xF000u, nullptr);  // DMA/INTC/timers/SIO2 (0x1F808000 is inside this range)
    map_mmio(0x1F402000u, 0x1000u, nullptr);  // CDVD
    map_mmio(0x1F900000u, 0x800u, nullptr);   // SPU2
    map_mmio(0x1D000000u, 0x1000u, nullptr);  // SIF

    // BIOS: the IOP's own view of the same ROM chip the EE sees; read/exec
    // only.
    map_host(0x1FC00000u, EeMemory::kBiosSize, bios, PageKind::Bios, PF_EXEC);

    // IOP HLE call trampoline: 256 slots of `BREAK 0x2000+n; nop; nop; nop`
    // at BIOS page 0x1FC20000 (one 4 KB page).
    u8* page = bios + (kTrampolineBase - 0x1FC00000u);
    for (u32 slot = 0; slot < kTrampolineSlots; ++slot) {
        const u32 words[4] = {encode_break(0x2000u + slot), kNop, kNop, kNop};
        std::memcpy(page + slot * 16u, words, sizeof(words));
    }
}

}  // namespace ps2
