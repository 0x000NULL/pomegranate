#include "iop/memcard_port.h"

#include <cstring>

#include "common/savestate.h"

namespace ps2::iop {

// M6 step 0: stub - an empty slot that answers nothing (lane P: the
// protocol-level "no card" reply per ps2sdk mcman).

bool MemCardPort::exchange(std::span<const u8>, std::span<u8> out) {
    ++probes_;
    std::memset(out.data(), 0xFF, out.size());
    return false;
}

void MemCardPort::reset() { probes_ = 0; }

void MemCardPort::serialize(Stream& s) {
    if (s.section_begin("MCRD", 1)) {
        s.value(probes_);
        s.section_end();
    }
}

}  // namespace ps2::iop
