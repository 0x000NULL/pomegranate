// DualShock 2 on a controller port (M6, lane P). Protocol per ps2sdk
// iop/input/padman (the host side of every command) and ps2tek's controller
// section (iop_regs.h namespace sio2::pad): digital/analog/DS2 pressure
// modes, config mode (43h), main-mode set/lock (44h), model/actuator/
// combination/mode queries (45h/46h/47h/4Ch), actuator map (4Dh), pressure
// mask (4Fh), poll (42h). Button/stick state comes from set_state(), which
// the Machine calls once per vblank from its InputSource.
#pragma once
#include "common/input.h"
#include "iop/sio2_peripheral.h"

namespace ps2::iop {

class Ds2Pad final : public Sio2Peripheral {
public:
    Ds2Pad();
    bool exchange(std::span<const u8> in, std::span<u8> out) override;
    void reset() override;
    void serialize(Stream& s) override;  ///< "DS2P" v1 (both pads in order)

    void set_state(const input::PadState& st) { state_ = st; }
    const input::PadState& state() const { return state_; }
    /// Current reply mode byte (sio2::pad::MODE_*).
    u8 mode() const { return mode_; }
    u64 polls() const { return polls_; }

private:
    input::PadState state_;
    u8 mode_ = 0;           ///< sio2::pad::MODE_DIGITAL after reset
    bool config_ = false;   ///< in config mode (43h 01)
    bool locked_ = false;   ///< 44h lock
    u8 act_map_[6]{};       ///< 4Dh actuator map
    u32 press_mask_ = 0;    ///< 4Fh
    u64 polls_ = 0;
};

}  // namespace ps2::iop
