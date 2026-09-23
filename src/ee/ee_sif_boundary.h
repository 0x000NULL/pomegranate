// SIF boundary device: the EE-side SIF/SBUS register block (0x1000F200 ..
// 0x1000F2FF: MSCOM, SMCOM, MSFLG, SMFLG, CTRL, BD6). No SIF semantics live
// here - the IOP side is M3 - so every access is counted under Cat::unmapped
// keyed by the register address, exactly like an unrouted hub block, and
// reads return 0. What the device adds is the *observation*: the first
// access is reported to a sink (Machine) so `ps2emu run` can stop at the M2
// exit criterion, "the EE reached its first SIF interaction".
#pragma once
#include "common/types.h"
#include "ee/io_device.h"

namespace ps2 {
class Stream;
}

namespace ps2::ee {

/// Called once, on the first SIF register access, with the physical
/// register address (4-byte aligned) and whether it was a write.
struct SifSink {
    void* self = nullptr;
    void (*fn)(void*, u32 addr, bool write) = nullptr;
};

class SifBoundary final : public IoDevice {
public:
    static constexpr u32 kBase = 0x1000F200u;
    static constexpr u32 kSize = 0x100u;

    explicit SifBoundary(SifSink sink);

    void reset();
    /// True once any register in the block was touched (counted either way).
    bool hit() const { return hit_; }
    u32 first_addr() const { return first_addr_; }
    bool first_was_write() const { return first_write_; }

    u32 read32(u32 addr) override;
    void write32(u32 addr, u32 v) override;
    const char* name() const override { return "ee.sif"; }

    void serialize(Stream& s);  ///< "SIFB" v1

    /// Register name for the log/summary line: "SIF_MSCOM" .. "SIF_BD6",
    /// or "SIF+0xNN" for the undocumented offsets.
    static const char* register_name(u32 addr);

private:
    void note(u32 addr, bool write);

    SifSink sink_;
    bool hit_ = false;
    bool first_write_ = false;
    u32 first_addr_ = 0;
};

}  // namespace ps2::ee
