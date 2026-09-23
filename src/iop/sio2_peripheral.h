// A device on one SIO2 port (M6). One call per queued SIO2 command: `in`
// holds the command bytes the driver sent (first byte = peripheral id,
// iop_regs.h sio2::device), `out` (same length) receives the reply bytes.
// Returns false when nothing answers on that port ("no device": the SIO2
// then fills the reply with 0xFF and reports the port disconnected in RECV1).
#pragma once
#include <span>

#include "common/types.h"

namespace ps2 {
class Stream;
}

namespace ps2::iop {

class Sio2Peripheral {
public:
    virtual ~Sio2Peripheral() = default;
    virtual bool exchange(std::span<const u8> in, std::span<u8> out) = 0;
    virtual void reset() = 0;
    virtual void serialize(Stream& s) = 0;
};

}  // namespace ps2::iop
