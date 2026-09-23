// Pad input (M6): the one source every consumer reads - `--input FILE`,
// tests/regress/<id>/input.txt, own test programs' `input=` rows and the SDL
// window's live keyboard/gamepad all produce a PadState per (frame, port).
//
// The Machine samples its InputSource once per vblank (at VblankStart, before
// the frame sink runs) and hands the state to the SIO2 pads, so what a game
// sees depends only on the frame index: runs stay deterministic, and a
// recorded live session replays to the same CRCs.
//
// Script grammar (one event per line, '#' starts a comment, blank lines
// ignored; frames ascending per port):
//
//   <frame> <port> <state>
//
//   <state> is `none` (release everything) or a '+'-joined list of button
//   names and analog settings, e.g. `start`, `cross+up`, `lx=0+ly=128`.
//   Buttons: select l3 r3 start up right down left l2 r2 l1 r1 triangle
//   circle cross square. Axes: lx ly rx ry (0..255, 128 = centre).
//   `unplug` / `plug` disconnect / reconnect the pad on that port.
//
// A state holds from its frame until the next event for the same port
// (frames before the first event: nothing pressed, sticks centred).
// Ports are 0 and 1 (controller ports 1 and 2).
#pragma once
#include <string>
#include <string_view>
#include <vector>

#include "common/types.h"

namespace ps2::input {

inline constexpr unsigned kPorts = 2;

/// Wire-level pad state. `buttons` is active-low like the DS2 reply (bit set
/// = released; bit numbers = iop_regs.h sio2::pad::button). Pressure bytes
/// follow the DS2 order (right, left, up, down, triangle, circle, cross,
/// square, L1, R1, L2, R2); 0xFF = fully pressed.
struct PadState {
    u16 buttons = 0xFFFF;
    u8 rx = 0x80, ry = 0x80, lx = 0x80, ly = 0x80;
    u8 pressure[12]{};
    bool connected = true;

    bool pressed(u16 bit) const { return (buttons & bit) == 0; }
    /// Pressure bytes derived from `buttons` (0xFF pressed, 0 released).
    void derive_pressure();
    bool operator==(const PadState& o) const;
};

class InputSource {
public:
    virtual ~InputSource() = default;
    virtual PadState at(u64 frame, unsigned port) const = 0;
};

/// A parsed script. Deterministic, immutable after parse().
class InputScript final : public InputSource {
public:
    struct Event {
        u64 frame = 0;
        unsigned port = 0;
        PadState state;
    };

    /// Replaces the current contents. On error `err` is "line N: why" and the
    /// script is left empty.
    bool parse(std::string_view text, std::string* err);
    PadState at(u64 frame, unsigned port) const override;
    const std::vector<Event>& events() const { return events_; }

    /// Button bit for a script name ("cross" -> sio2::pad::button::CROSS),
    /// 0 if unknown.
    static u16 button_bit(std::string_view name);
    /// One script line for `st` (used by --record-input), without newline.
    static std::string format(u64 frame, unsigned port, const PadState& st);

private:
    std::vector<Event> events_;  ///< sorted by (port, frame)
};

/// A mutable "current state" source (the SDL window's live input) that can
/// log every change as script lines.
class LiveInput final : public InputSource {
public:
    void set(unsigned port, const PadState& st, u64 frame);
    PadState at(u64 frame, unsigned port) const override;
    /// Script text of every change so far (replays through InputScript).
    const std::string& recording() const { return rec_; }

private:
    PadState cur_[kPorts];
    std::string rec_;
};

}  // namespace ps2::input
