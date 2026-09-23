#include "iop/ds2pad.h"

#include <cstring>

#include "common/savestate.h"
#include "iop/iop_regs.h"

namespace ps2::iop {

// M6 step 0: stub - nothing answers yet (lane P implements the protocol).

Ds2Pad::Ds2Pad() { reset(); }

bool Ds2Pad::exchange(std::span<const u8>, std::span<u8> out) {
    std::memset(out.data(), 0xFF, out.size());
    return false;
}

void Ds2Pad::reset() {
    mode_ = sio2::pad::MODE_DIGITAL;
    config_ = false;
    locked_ = false;
    std::memset(act_map_, 0xFF, sizeof act_map_);
    press_mask_ = 0;
    polls_ = 0;
}

void Ds2Pad::serialize(Stream& s) {
    if (s.section_begin("DS2P", 1)) {
        s.value(state_.buttons);
        s.value(state_.rx);
        s.value(state_.ry);
        s.value(state_.lx);
        s.value(state_.ly);
        s.array(state_.pressure);
        u8 c = state_.connected ? 1 : 0, cf = config_ ? 1 : 0, lk = locked_ ? 1 : 0;
        s.value(c);
        s.value(mode_);
        s.value(cf);
        s.value(lk);
        s.array(act_map_);
        s.value(press_mask_);
        s.value(polls_);
        s.section_end();
        if (s.loading()) {
            state_.connected = c != 0;
            config_ = cf != 0;
            locked_ = lk != 0;
        }
    }
}

}  // namespace ps2::iop
