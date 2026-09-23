// EE-side memory-mapped device interface. Devices in the 0x10000000 register
// window implement 32-bit register access; the EeIoHub (ee_io_hub.h) owns
// the bus registration, address masking and width adaptation, so a device
// only ever sees `addr & 0x1FFFFFFF` and 4-byte-aligned offsets.
#pragma once
#include <cstdio>

#include "common/counters.h"
#include "common/log.h"
#include "common/types.h"

namespace ps2::ee {

class IoDevice {
public:
    virtual ~IoDevice() = default;

    /// `addr` is the physical address (alias bits already masked off),
    /// 4-byte aligned. Reserved offsets inside a device's block read 0 and
    /// ignore writes without counting: 64-bit loads of a 32-bit register
    /// legitimately touch the +4 word.
    virtual u32 read32(u32 addr) = 0;
    virtual void write32(u32 addr, u32 value) = 0;

    /// 1- or 2-byte store at an arbitrary (unaligned-to-4) address.
    /// Default: shift into the containing word's lane and call write32
    /// (right for write-only FIFO ports such as SIO TX; devices with
    /// read-modify-write semantics override).
    virtual void write_narrow(u32 addr, unsigned bytes, u32 value) {
        (void)bytes;
        write32(addr & ~3u, value << ((addr & 3u) * 8u));
    }

    /// 128-bit store (SQ) at a 16-byte-aligned address. Default: four
    /// write32 calls, low word first (right for plain registers); the FIFO
    /// ports (VIF0/VIF1/GIF at 0x10004000/5000/6000) override it.
    virtual void write128(u32 addr, const u128& v) {
        for (unsigned i = 0; i < 4; ++i) write32(addr + 4u * i, v.w[i]);
    }
    /// 128-bit load (LQ). Default: four read32 calls.
    virtual void read128(u32 addr, u128& out) {
        for (unsigned i = 0; i < 4; ++i) out.w[i] = read32(addr + 4u * i);
    }

    virtual const char* name() const = 0;

    /// For registers that exist on hardware but have no device yet: counted
    /// under Cat::unmapped (so --stop-on-unimpl and print_ranked see them),
    /// keyed by the register address so the ranked table names the exact
    /// register a game polls.
    static u32 unimpl_read(u32 addr) {
        LOG_ONCE(bus, "unimplemented EE register read (first: %08x; further hits only counted)", addr);
        g_counters.bump(Cat::unmapped, addr, "ee.io read");
        return 0;
    }
    static void unimpl_write(u32 addr, u32 value) {
        LOG_ONCE(bus, "unimplemented EE register write (first: %08x <- %08x; further hits only counted)", addr, value);
        g_counters.bump(Cat::unmapped, addr, "ee.io write");
    }
};

}  // namespace ps2::ee
