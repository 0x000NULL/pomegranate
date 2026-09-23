// IOP register hub: one MmioHandler registered over the IOP's hardware
// pages, routing by physical address range to IopDevice objects
// (DECISIONS.md "M3 interface amendments"). Anything unrouted goes to
// IopDevice::unimpl_read/write (Cat::unmapped keyed by address, reads 0).
//
//   0x1F801070-0x1F80107F  INTC           0x1F801080-0x1F8010FF  DMAC ch0-6 + DPCR/DICR
//   0x1F801100-0x1F80112F  timers 0-2     0x1F801480-0x1F8014AF  timers 3-5
//   0x1F801500-0x1F80157F  DMAC ch7-13    0x1F801600-0x1F8016FF  USB OHCI
//   0x1F808200-0x1F8082FF  SIO2           0x1F900000-0x1F9007FF  SPU2
//   0x1D000000-0x1D00006F  SIF            0x1F80FFF0-0x1F80FFF3  debug exit port
//   0x1F402000-0x1F402FFF  CDVD (no device at M3: cdvdman is HLE)
//   0x1F801000-0x1F80101F, 0x1F801400-0x1F80141F  SSBUS config (stored, M5)
//
// Widths: 1/2/4 pass through to the device (IopDevice sees the width);
// an 8-byte access never happens on the IOP (MIPS I).
#pragma once
#include <cstring>

#include "common/bus.h"
#include "common/types.h"
#include "iop/iop_device.h"

namespace ps2 {
class Stream;
}

namespace ps2::iop {

struct IopDevices {
    IopDevice* intc = nullptr;
    IopDevice* dmac = nullptr;
    IopDevice* timers = nullptr;
    IopDevice* usb = nullptr;
    IopDevice* sio2 = nullptr;
    IopDevice* spu2 = nullptr;
    IopDevice* sif = nullptr;
    IopDevice* exit = nullptr;
    IopDevice* cdvd = nullptr;  ///< null at M3 -> counted unimplemented
};

class IopIoHub final : public MmioHandler {
public:
    explicit IopIoHub(const IopDevices& devs) : devs_(devs) {}

    /// map_mmio over 0x1F801000 (4 KB), 0x1F808000 (4 KB), 0x1F80F000
    /// (4 KB), 0x1F900000 (2 KB), 0x1D000000 (4 KB) and 0x1F402000 (4 KB).
    void attach(IopBus& bus);

    /// The device owning physical address `phys`, or null.
    IopDevice* route(u32 phys) const;

    u64 read(u32 phys, unsigned bytes) override;
    void write(u32 phys, unsigned bytes, u64 v) override;
    const char* name() const override { return "iop.io"; }

    /// SSBUS configuration registers (ps2tek "IOP memory map": 0x1F801000..
    /// 0x1F80101F expansion base/delay, 0x1F801400..0x1F80141F SPU2/DEV9/...
    /// base and delay): plain read/write storage, no bus effect modelled
    /// (M5: Fantavision's sound driver programs the SPU2 ones).
    void reset() { std::memset(ssbus_, 0, sizeof ssbus_); }
    void serialize(Stream& s);  ///< "SSBS" v1

private:
    IopDevices devs_;
    u32 ssbus_[16]{};  ///< [0..7] 0x1F801000.., [8..15] 0x1F801400..
};

}  // namespace ps2::iop
