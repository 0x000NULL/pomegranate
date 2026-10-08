// EE INTC: the 15-line interrupt controller behind INT0 (COP0 Cause.IP2).
//
// I_STAT (0x1000F000): read = pending lines; write 1 = acknowledge (W1C).
// I_MASK (0x1000F010): read = enabled lines; write 1 = TOGGLE the bit
// (ps2tek: "write 1 to reverse"; consistent with ps2sdk _EnableIntc, which
// writes the bit only when it is currently clear). TODO(verify) against the
// intc.c guest test once the core runs it.
// INT0 level = (stat & mask) != 0, pushed to the IrqLine only on change.
// Sources: ps2tek "INTC"; ps2sdk ee/kernel/include/kernel.h (line numbers).
#pragma once
#include "common/scheduler.h"
#include "common/triage.h"
#include "common/types.h"
#include "ee/io_device.h"

namespace ps2 {
class Stream;
}

namespace ps2::ee {

/// Level-sensitive output line. `fn` receives the new level whenever it
/// changes (and on sync()). A null `fn` is a valid "nobody listening".
struct IrqLine {
    void* self = nullptr;
    void (*fn)(void*, bool level) = nullptr;
    void set(bool l) const {
        if (fn) fn(self, l);
    }
};

class Intc final : public IoDevice {
public:
    explicit Intc(IrqLine int0);

    void reset();                   ///< stat = mask = 0, line low
    void raise(unsigned line);      ///< stat |= bit; LOG(intc); recompute level
    void ack(unsigned line);        ///< stat &= ~bit (what the kernel's dispatcher does)
    void enable(unsigned line);     ///< mask |= bit (HLE _EnableIntc)
    void disable(unsigned line);    ///< mask &= ~bit (HLE _DisableIntc)
    bool enabled(unsigned line) const;
    bool pending(unsigned line) const;
    u32 stat() const { return stat_; }
    u32 mask() const { return mask_; }
    bool int0_level() const { return (stat_ & mask_) != 0; }
    /// Pushes the current level to the IrqLine unconditionally (after
    /// load_state, or when the listener is attached late).
    void sync();

    u32 read32(u32 addr) override;
    void write32(u32 addr, u32 v) override;
    const char* name() const override { return "ee.intc"; }

    void serialize(Stream& s);      ///< "INTC" v1

    /// M12 S4 (DECISIONS #125): while VU1 runs ahead of the EE in a slice
    /// (Machine::run), a raise becomes an EventKind::IntcRaise at `s`'s
    /// now() - VU1's clock - so the EE sees the line when VU1 raised it, not
    /// at the slice start. nullptr: raise at once. Transient, never saved.
    void set_defer(Scheduler* s) { defer_ = s; }

    /// M8 hang triage: per-line raise / acknowledge counts and times
    /// (common/triage.h). Diagnostic only: not saved, not hashed, never read
    /// by emulation; reset() clears it. `clock` = the EE cycle counter.
    void set_diag_clock(const Cycles* clock) { diag_.clock = clock; }
    const triage::IrqLineStats& diag() const { return diag_; }

private:
    void recompute();

    IrqLine line_;
    u32 stat_ = 0;
    u32 mask_ = 0;
    bool level_ = false;            ///< last level pushed to line_
    Scheduler* defer_ = nullptr;    ///< set_defer
    triage::IrqLineStats diag_;     ///< diagnostic only (not serialized)
};

}  // namespace ps2::ee
