#include "ee/ee_io_hub.h"

namespace ps2::ee {

namespace {
constexpr u32 kPhysMask = 0x1FFFFFFFu;
}  // namespace

EeIoHub::EeIoHub(IoDevice& timers, IoDevice& intc, IoDevice& sio, IoDevice& dmac, IoDevice& sif, IoDevice& exit) {
    route_.fill(nullptr);
    for (unsigned b = 0x00; b <= 0x1F; ++b) route_[b] = &timers;
    static constexpr unsigned kDmacBlocks[] = {0x80, 0x90, 0xA0, 0xB0, 0xB4, 0xC0, 0xC4, 0xC8, 0xD0, 0xD4, 0xE0, 0xF5};
    for (unsigned b : kDmacBlocks) route_[b] = &dmac;
    route_[0xF0] = &intc;
    route_[0xF1] = &sio;
    route_[0xF2] = &sif;
    route_[0xFF] = &exit;
}

void EeIoHub::set_route(unsigned first, unsigned last, IoDevice* dev) {
    for (unsigned b = first; b <= last && b < route_.size(); ++b) route_[b] = dev;
}

void EeIoHub::read128(u32 phys, u128& out) {
    const u32 a = phys & kPhysMask & ~0xFu;
    if (IoDevice* dev = route(a)) {
        dev->read128(a, out);
        return;
    }
    out.d[0] = out.d[1] = 0;
    IoDevice::unimpl_read(a);
}

void EeIoHub::write128(u32 phys, const u128& v) {
    const u32 a = phys & kPhysMask & ~0xFu;
    if (IoDevice* dev = route(a)) {
        dev->write128(a, v);
        return;
    }
    IoDevice::unimpl_write(a, v.w[0]);
}

void EeIoHub::attach(EeBus& bus) {
    bus.map_mmio(kWindowBase, kWindowSize, this);
    bus.map_mmio(kWindowBase | 0x80000000u, kWindowSize, this);
    bus.map_mmio(kWindowBase | 0xA0000000u, kWindowSize, this);
}

u32 EeIoHub::read_word(u32 a) {
    if (IoDevice* dev = route(a)) return dev->read32(a);
    return IoDevice::unimpl_read(a);
}

void EeIoHub::write_word(u32 a, u32 v) {
    if (IoDevice* dev = route(a)) {
        dev->write32(a, v);
        return;
    }
    IoDevice::unimpl_write(a, v);
}

u64 EeIoHub::read(u32 phys, unsigned bytes) {
    const u32 a = phys & kPhysMask;
    switch (bytes) {
        case 1:
        case 2: {
            const u32 word = read_word(a & ~3u);
            const unsigned shift = (a & 3u) * 8u;
            const u32 mask = bytes == 1 ? 0xFFu : 0xFFFFu;
            return (word >> shift) & mask;
        }
        case 4:
            return read_word(a & ~3u);
        default: {
            // 8 (LD): two words. An unrouted block is counted once, at the
            // register address, not once per half.
            const u32 base = a & ~7u;
            if (!route(base)) return static_cast<u64>(IoDevice::unimpl_read(base));
            const u64 lo = read_word(base);
            const u64 hi = read_word(base + 4u);
            return lo | (hi << 32);
        }
    }
}

void EeIoHub::write(u32 phys, unsigned bytes, u64 v) {
    const u32 a = phys & kPhysMask;
    switch (bytes) {
        case 1:
        case 2: {
            const u32 mask = bytes == 1 ? 0xFFu : 0xFFFFu;
            const u32 val = static_cast<u32>(v) & mask;
            if (IoDevice* dev = route(a)) {
                dev->write_narrow(a, bytes, val);
                return;
            }
            IoDevice::unimpl_write(a & ~3u, val);  // keyed by the containing register
            return;
        }
        case 4:
            write_word(a & ~3u, static_cast<u32>(v));
            return;
        default: {
            const u32 base = a & ~7u;
            if (!route(base)) {
                IoDevice::unimpl_write(base, static_cast<u32>(v));
                return;
            }
            write_word(base, static_cast<u32>(v));
            write_word(base + 4u, static_cast<u32>(v >> 32));
            return;
        }
    }
}

}  // namespace ps2::ee
