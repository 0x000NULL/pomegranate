// Host-backed guest memory buffers for the EE and IOP.
//
// These are plain, 4 KB-aligned host allocations that the bus page table
// (bus.h) points directly at. They own no address-space knowledge: mapping
// a buffer into a virtual address range is the bus's job, not this file's.
#pragma once
#include "common/types.h"

namespace ps2 {

class Stream;  // common/savestate.h

/// EE-side host buffers. Sizes match the real hardware:
///   ram        32 MB  main RAM (kernel reserves the first 1 MB)
///   spr        16 KB  scratchpad RAM (0x70000000, kuseg only)
///   vu0_micro   4 KB  VU0 micro-program memory
///   vu0_data    4 KB  VU0 data memory
///   vu1_micro  16 KB  VU1 micro-program memory
///   vu1_data   16 KB  VU1 data memory
///   bios        4 MB  BIOS ROM window (0x1FC00000); with no BIOS dump this
///                     is the HLE trampoline/ROMDIR window (bus.h fills the
///                     trampoline table into it via EeBus::install_fixed_map).
/// All buffers are 4 KB-aligned and zero-initialised. Non-copyable (each
/// instance owns real host allocations); movable.
struct EeMemory {
    static constexpr u32 kRamSize = 32u * 1024 * 1024;
    static constexpr u32 kSprSize = 16u * 1024;
    static constexpr u32 kVu0MicroSize = 4u * 1024;
    static constexpr u32 kVu0DataSize = 4u * 1024;
    static constexpr u32 kVu1MicroSize = 16u * 1024;
    static constexpr u32 kVu1DataSize = 16u * 1024;
    static constexpr u32 kBiosSize = 4u * 1024 * 1024;

    u8* ram = nullptr;
    u8* spr = nullptr;
    u8* vu0_micro = nullptr;
    u8* vu0_data = nullptr;
    u8* vu1_micro = nullptr;
    u8* vu1_data = nullptr;
    u8* bios = nullptr;

    EeMemory();
    ~EeMemory();

    EeMemory(const EeMemory&) = delete;
    EeMemory& operator=(const EeMemory&) = delete;
    EeMemory(EeMemory&& o) noexcept;
    EeMemory& operator=(EeMemory&& o) noexcept;

    /// Writes/reads all buffers as blobs inside one section ("EEMM", v1).
    void serialize(Stream& s);
};

/// IOP-side host buffers.
///   ram   2 MB  main RAM
///   spr   1 KB  scratchpad (0x1F800000; only the low 1 KB is real hardware -
///               bus.h maps this page through an MMIO handler, not directly,
///               so a full page is still allocated here for 4 KB alignment).
struct IopMemory {
    static constexpr u32 kRamSize = 2u * 1024 * 1024;
    static constexpr u32 kSprSize = 1u * 1024;

    u8* ram = nullptr;
    u8* spr = nullptr;

    IopMemory();
    ~IopMemory();

    IopMemory(const IopMemory&) = delete;
    IopMemory& operator=(const IopMemory&) = delete;
    IopMemory(IopMemory&& o) noexcept;
    IopMemory& operator=(IopMemory&& o) noexcept;

    /// Writes/reads all buffers as blobs inside one section ("IOMM", v1).
    void serialize(Stream& s);
};

}  // namespace ps2
