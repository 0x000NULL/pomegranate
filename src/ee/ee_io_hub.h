// EE register window hub (DECISIONS.md 27): one MmioHandler registered over
// the whole 64 KB window at each of the kuseg/kseg0/kseg1 aliases (3 ranges
// per page, under the 8-range limit), routing by masked 256-byte block to
// IoDevice objects and adapting access width to their 32-bit interface.
//
//   blocks 0x00-0x1F  timers
//   0x80,0x90,0xA0,0xB0,0xB4,0xC0,0xC4,0xC8,0xD0,0xD4  EE DMAC channels
//   0xE0  EE DMAC control (D_CTRL..D_STADR)
//   0xF0 INTC      0xF1 SIO      0xF2 SIF (sif::Sif's EE view)
//   0xF5  EE DMAC D_ENABLER/D_ENABLEW
//   0xFF debug exit
//   anything else -> IoDevice::unimpl_read/write (Cat::unmapped keyed by the
//   register address, reads 0) so a polled-but-unrouted register shows up by
//   name in the ranked counter table and trips --stop-on-unimpl.
//
// M4 adds (set_route, Machine wiring): 0x30 GIF, 0x38-0x3B VIF0, 0x3C-0x3F
// VIF1, 0x40 VIF0 FIFO, 0x50 VIF1 FIFO, 0x60 GIF FIFO.
// M5 (lane I): 0x20 IPU (CMD/CTRL/BP/TOP), 0x70 IPU FIFOs (out 0x10007000,
// in 0x10007010).
//
// Width policy: 4 -> read32/write32; 8 -> two words (a, a+4), lo | hi << 32;
// 1/2 -> lane extract from read32(a & ~3) / IoDevice::write_narrow; 16 ->
// IoDevice::write128/read128 (the FIFO ports take whole quadwords).
#pragma once
#include <array>

#include "common/bus.h"
#include "common/types.h"
#include "ee/io_device.h"

namespace ps2::ee {

class EeIoHub final : public MmioHandler {
public:
    static constexpr u32 kWindowBase = 0x10000000u;
    static constexpr u32 kWindowSize = 0x10000u;

    EeIoHub(IoDevice& timers, IoDevice& intc, IoDevice& sio, IoDevice& dmac, IoDevice& sif, IoDevice& exit);

    /// Three map_mmio(0x10000000 | seg, 0x10000, this) for seg in
    /// {0, 0x80000000, 0xA0000000}.
    void attach(EeBus& bus);

    /// Routes the 256-byte blocks [first, last] (0x00..0xFF) to `dev`.
    void set_route(unsigned first, unsigned last, IoDevice* dev);

    u64 read(u32 phys, unsigned bytes) override;
    void write(u32 phys, unsigned bytes, u64 v) override;
    void read128(u32 phys, u128& out) override;
    void write128(u32 phys, const u128& v) override;
    const char* name() const override { return "ee.io"; }

    /// The device owning physical address `phys` (alias bits ignored), or
    /// null if the block is unrouted.
    IoDevice* route(u32 phys) const { return route_[(phys & 0xFFFFu) >> 8]; }

private:
    u32 read_word(u32 a);
    void write_word(u32 a, u32 v);

    std::array<IoDevice*, 256> route_{};
};

}  // namespace ps2::ee
