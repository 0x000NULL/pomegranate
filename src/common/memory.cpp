#include "common/memory.h"

#include <cstdlib>
#ifdef _WIN32
#include <malloc.h>
#endif
#include <cstring>
#include <utility>

#include "common/savestate.h"
#include "common/types.h"

namespace ps2 {

namespace {

constexpr size_t kPageAlign = 4096;

/// Allocates `bytes` (rounded up to a 4 KB multiple) 4 KB-aligned and
/// zero-initialised. `bytes == 0` still returns a real (unused) allocation
/// so every buffer pointer is non-null and independently freeable.
u8* alloc_pages(size_t bytes) {
    size_t rounded = (bytes + (kPageAlign - 1)) & ~(kPageAlign - 1);
    if (rounded == 0) rounded = kPageAlign;
#ifdef _WIN32
    // The Windows CRT has no aligned_alloc (its free() cannot release an
    // over-aligned block); _aligned_malloc pairs with _aligned_free.
    void* p = _aligned_malloc(rounded, kPageAlign);
#else
    void* p = std::aligned_alloc(kPageAlign, rounded);
#endif
    PS2_ASSERT(p != nullptr);
    if (!p) return nullptr;
    std::memset(p, 0, rounded);
    return static_cast<u8*>(p);
}

void free_pages(void* p) {
#ifdef _WIN32
    _aligned_free(p);
#else
    std::free(p);
#endif
}

}  // namespace

EeMemory::EeMemory()
    : ram(alloc_pages(kRamSize)),
      spr(alloc_pages(kSprSize)),
      vu0_micro(alloc_pages(kVu0MicroSize)),
      vu0_data(alloc_pages(kVu0DataSize)),
      vu1_micro(alloc_pages(kVu1MicroSize)),
      vu1_data(alloc_pages(kVu1DataSize)),
      bios(alloc_pages(kBiosSize)) {}

EeMemory::~EeMemory() {
    free_pages(ram);
    free_pages(spr);
    free_pages(vu0_micro);
    free_pages(vu0_data);
    free_pages(vu1_micro);
    free_pages(vu1_data);
    free_pages(bios);
}

EeMemory::EeMemory(EeMemory&& o) noexcept
    : ram(std::exchange(o.ram, nullptr)),
      spr(std::exchange(o.spr, nullptr)),
      vu0_micro(std::exchange(o.vu0_micro, nullptr)),
      vu0_data(std::exchange(o.vu0_data, nullptr)),
      vu1_micro(std::exchange(o.vu1_micro, nullptr)),
      vu1_data(std::exchange(o.vu1_data, nullptr)),
      bios(std::exchange(o.bios, nullptr)) {}

EeMemory& EeMemory::operator=(EeMemory&& o) noexcept {
    if (this == &o) return *this;
    free_pages(ram);
    free_pages(spr);
    free_pages(vu0_micro);
    free_pages(vu0_data);
    free_pages(vu1_micro);
    free_pages(vu1_data);
    free_pages(bios);
    ram = std::exchange(o.ram, nullptr);
    spr = std::exchange(o.spr, nullptr);
    vu0_micro = std::exchange(o.vu0_micro, nullptr);
    vu0_data = std::exchange(o.vu0_data, nullptr);
    vu1_micro = std::exchange(o.vu1_micro, nullptr);
    vu1_data = std::exchange(o.vu1_data, nullptr);
    bios = std::exchange(o.bios, nullptr);
    return *this;
}

void EeMemory::serialize(Stream& s) {
    if (!s.section_begin("EEMM", 1)) return;
    s.blob(ram, kRamSize);
    s.blob(spr, kSprSize);
    s.blob(vu0_micro, kVu0MicroSize);
    s.blob(vu0_data, kVu0DataSize);
    s.blob(vu1_micro, kVu1MicroSize);
    s.blob(vu1_data, kVu1DataSize);
    s.blob(bios, kBiosSize);
    s.section_end();
}

IopMemory::IopMemory() : ram(alloc_pages(kRamSize)), spr(alloc_pages(kSprSize)) {}

IopMemory::~IopMemory() {
    free_pages(ram);
    free_pages(spr);
}

IopMemory::IopMemory(IopMemory&& o) noexcept : ram(std::exchange(o.ram, nullptr)), spr(std::exchange(o.spr, nullptr)) {}

IopMemory& IopMemory::operator=(IopMemory&& o) noexcept {
    if (this == &o) return *this;
    free_pages(ram);
    free_pages(spr);
    ram = std::exchange(o.ram, nullptr);
    spr = std::exchange(o.spr, nullptr);
    return *this;
}

void IopMemory::serialize(Stream& s) {
    if (!s.section_begin("IOMM", 1)) return;
    s.blob(ram, kRamSize);
    s.blob(spr, kSprSize);
    s.section_end();
}

}  // namespace ps2
