#include "iop/iop_io_hub.h"

namespace ps2::iop {

namespace {
constexpr u32 kPhysMask = 0x1FFFFFFFu;

constexpr bool in(u32 a, u32 lo, u32 hi) { return a >= lo && a <= hi; }
}  // namespace

void IopIoHub::attach(IopBus& bus) {
    bus.map_mmio(0x1F801000u, 0x1000u, this);
    bus.map_mmio(0x1F808000u, 0x1000u, this);
    bus.map_mmio(0x1F80F000u, 0x1000u, this);
    bus.map_mmio(0x1F900000u, 0x800u, this);
    bus.map_mmio(0x1D000000u, 0x1000u, this);
    bus.map_mmio(0x1F402000u, 0x1000u, this);
}

IopDevice* IopIoHub::route(u32 phys) const {
    const u32 a = phys & kPhysMask;
    if (in(a, 0x1F801070u, 0x1F80107Fu)) return devs_.intc;
    if (in(a, 0x1F801080u, 0x1F8010FFu)) return devs_.dmac;
    if (in(a, 0x1F801100u, 0x1F80112Fu)) return devs_.timers;
    if (in(a, 0x1F801480u, 0x1F8014AFu)) return devs_.timers;
    if (in(a, 0x1F801500u, 0x1F80157Fu)) return devs_.dmac;
    if (in(a, 0x1F801600u, 0x1F8016FFu)) return devs_.usb;
    if (in(a, 0x1F808200u, 0x1F8082FFu)) return devs_.sio2;
    if (in(a, 0x1F900000u, 0x1F9007FFu)) return devs_.spu2;
    if (in(a, 0x1D000000u, 0x1D00006Fu)) return devs_.sif;
    if (in(a, 0x1F80FFF0u, 0x1F80FFF3u)) return devs_.exit;
    if (in(a, 0x1F402000u, 0x1F402FFFu)) return devs_.cdvd;
    return nullptr;
}

u64 IopIoHub::read(u32 phys, unsigned bytes) {
    const u32 a = phys & kPhysMask;
    if (bytes > 4) {
        // No 64-bit accesses on MIPS I; keep the width contract anyway.
        const u64 lo = read(a, 4);
        const u64 hi = read(a + 4u, 4);
        return lo | (hi << 32);
    }
    if (IopDevice* d = route(a)) return d->read(a, bytes);
    return IopDevice::unimpl_read(a);
}

void IopIoHub::write(u32 phys, unsigned bytes, u64 v) {
    const u32 a = phys & kPhysMask;
    if (bytes > 4) {
        write(a, 4, v & 0xFFFFFFFFu);
        write(a + 4u, 4, v >> 32);
        return;
    }
    if (IopDevice* d = route(a)) {
        d->write(a, bytes, static_cast<u32>(v));
        return;
    }
    IopDevice::unimpl_write(a, static_cast<u32>(v));
}

}  // namespace ps2::iop
