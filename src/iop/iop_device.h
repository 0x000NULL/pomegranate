// IOP-side memory-mapped device interface. The IopIoHub (iop_io_hub.h) owns
// the bus registration and address masking; a device sees the physical
// address (`addr & 0x1FFFFFFF`) and the access width (1, 2 or 4 bytes).
// Unlike the EE's 32-bit-only IoDevice, IOP devices get the width because
// SPU2 and parts of SIO2/CDVD are 8/16-bit register files.
#pragma once
#include "common/counters.h"
#include "common/log.h"
#include "common/types.h"

namespace ps2::iop {

class IopDevice {
public:
    virtual ~IopDevice() = default;

    /// `bytes` is 1, 2 or 4; `addr` is aligned to `bytes`. Reserved offsets
    /// inside a device's block read 0 and ignore writes without counting.
    virtual u32 read(u32 addr, unsigned bytes) = 0;
    virtual void write(u32 addr, unsigned bytes, u32 value) = 0;

    virtual const char* name() const = 0;

    /// For registers that exist on hardware but have no device yet: counted
    /// under Cat::unmapped keyed by the register address, reads 0.
    static u32 unimpl_read(u32 addr) {
        LOG_ONCE(bus, "unimplemented IOP register read (first: %08x; further hits only counted)", addr);
        g_counters.bump(Cat::unmapped, addr, "iop.io read");
        return 0;
    }
    static void unimpl_write(u32 addr, u32 value) {
        LOG_ONCE(bus, "unimplemented IOP register write (first: %08x <- %08x; further hits only counted)", addr, value);
        g_counters.bump(Cat::unmapped, addr, "iop.io write");
    }
};

}  // namespace ps2::iop
