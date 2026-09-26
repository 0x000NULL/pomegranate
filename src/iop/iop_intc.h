// IOP INTC (ps2tek "IOP Interrupts"): I_STAT 0x1F801070, I_MASK 0x1F801074,
// I_CTRL 0x1F801078. Sources latch their line into I_STAT (raise); the
// output to the core (Cause.IP2) is I_CTRL && (I_STAT & I_MASK).
//
// Register rules (lane I pins them in iop_devices_test.cpp from ps2tek):
// I_STAT write acknowledges (stat &= value: write 0 to clear a bit);
// I_MASK read/write; I_CTRL reads return the current value and clear it
// (ps2sdk intrman's CpuSuspendIntr/CpuResumeIntr use it as a global gate).
// Line numbers: iop_regs.h namespace intc.
#pragma once
#include "common/triage.h"
#include "common/types.h"
#include "iop/iop_device.h"

namespace ps2 {
class Stream;
}

namespace ps2::iop {

/// Output level to the core. `fn` receives the new level on change.
struct CoreLine {
    void* self = nullptr;
    void (*fn)(void*, bool level) = nullptr;
    void set(bool l) const {
        if (fn) fn(self, l);
    }
};

class IopIntc final : public IopDevice {
public:
    explicit IopIntc(CoreLine out);

    void reset();                 ///< stat = mask = 0, ctrl = 1, line low
    void raise(unsigned line);    ///< stat |= bit (LOG(intc)), recompute
    void ack(unsigned line);      ///< stat &= ~bit (what the HLE dispatcher does)
    u32 stat() const { return stat_; }
    u32 mask() const { return mask_; }
    u32 ctrl() const { return ctrl_; }
    void set_mask(u32 m);         ///< HLE EnableIntr/DisableIntr
    void set_ctrl(u32 c);         ///< HLE CpuSuspendIntr/CpuResumeIntr
    bool level() const { return ctrl_ != 0 && (stat_ & mask_) != 0; }
    void sync();                  ///< push the level unconditionally (after load)

    u32 read(u32 addr, unsigned bytes) override;
    void write(u32 addr, unsigned bytes, u32 value) override;
    const char* name() const override { return "iop.intc"; }

    void serialize(Stream& s);    ///< "IINT" v1

    /// M8 hang triage: per-line raise / acknowledge counts and times
    /// (common/triage.h). Diagnostic only: not saved, not hashed, never read
    /// by emulation; reset() clears it. `clock` = the IOP core's cycle
    /// counter (EE cycles).
    void set_diag_clock(const Cycles* clock) { diag_.clock = clock; }
    const triage::IrqLineStats& diag() const { return diag_; }

private:
    void recompute();

    CoreLine out_;
    u32 stat_ = 0;
    u32 mask_ = 0;
    u32 ctrl_ = 1;
    bool level_ = false;
    triage::IrqLineStats diag_;  ///< diagnostic only (not serialized)
};

}  // namespace ps2::iop
