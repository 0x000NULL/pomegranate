// A memory card slot (M6, lane P): always "no card inserted", answered the
// way ps2sdk iop/memorycard/mcman's probe expects an empty slot to answer,
// so libmc / mcserv report "no card" (ps2sdk libmc's no-card result) instead
// of timing out. A virtual card file is later work.
#pragma once
#include "iop/sio2_peripheral.h"

namespace ps2::iop {

class MemCardPort final : public Sio2Peripheral {
public:
    bool exchange(std::span<const u8> in, std::span<u8> out) override;
    void reset() override;
    void serialize(Stream& s) override;  ///< "MCRD" v1
    /// Commands that reached this (empty) slot.
    u64 probes() const { return probes_; }

private:
    u64 probes_ = 0;
};

}  // namespace ps2::iop
