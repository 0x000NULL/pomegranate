#include "iop/ds2pad.h"

#include <algorithm>
#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "iop/iop_regs.h"

namespace ps2::iop {

namespace pad = sio2::pad;

namespace {
/// Longest reply payload: 2 button bytes + 4 stick bytes + 12 pressures.
constexpr unsigned kMaxPayload = 2 + 4 + pad::PRESSURE_BYTES;
/// Payload after FF F3 5A of a config-mode command (9-byte packets).
constexpr unsigned kConfigPayload = 6;

/// Constant config-mode tables (ps2tek controller section; ps2sdk padman
/// reads QueryAct/QueryComb data from bytes 5..8 and QueryMode's table
/// entry from bytes 5..6).
constexpr u8 kAct0[kConfigPayload] = {0x00, 0x00, 0x01, 0x02, 0x00, 0x0A};
constexpr u8 kAct1[kConfigPayload] = {0x00, 0x00, 0x01, 0x01, 0x01, 0x14};
constexpr u8 kComb0[kConfigPayload] = {0x00, 0x00, 0x02, 0x00, 0x01, 0x00};
constexpr u8 kMode0[kConfigPayload] = {0x00, 0x00, 0x00, 0x04, 0x00, 0x00};  // digital
constexpr u8 kMode1[kConfigPayload] = {0x00, 0x00, 0x00, 0x07, 0x00, 0x00};  // analog
}  // namespace

Ds2Pad::Ds2Pad() { reset(); }

void Ds2Pad::recompute_mode() {
    // TODO(verify): a DS2 in analog mode with a non-zero 4Fh mask reports
    // 79h (pressure bytes); neither ps2tek nor ps2sdk states the rule.
    if (!analog_)
        mode_ = pad::MODE_DIGITAL;
    else
        mode_ = press_mask_ != 0 ? pad::MODE_DUALSHOCK2 : pad::MODE_ANALOG;
}

unsigned Ds2Pad::poll_payload(u8 mode, u8* p) const {
    p[0] = static_cast<u8>(state_.buttons & 0xFFu);
    p[1] = static_cast<u8>(state_.buttons >> 8);
    p[2] = state_.rx;
    p[3] = state_.ry;
    p[4] = state_.lx;
    p[5] = state_.ly;
    std::memcpy(p + 6, state_.pressure, pad::PRESSURE_BYTES);
    // TODO(verify): the 4Fh mask selecting individual pressure bytes is not
    // modelled; mode 79h always reports all twelve.
    if (mode == pad::MODE_CONFIG) return kConfigPayload;  // TODO(verify): buttons + sticks while in config
    return std::min<unsigned>(pad::mode_words(mode) * 2u, kMaxPayload);
}

bool Ds2Pad::exchange(std::span<const u8> in, std::span<u8> out) {
    std::memset(out.data(), 0xFF, out.size());
    if (!state_.connected) return false;
    // Only packets addressed to a controller (first byte 01h) are answered;
    // multitap (21h) / infrared (61h) probes on a bare pad see no device.
    if (in.empty() || in[0] != pad::HEADER_DEVICE) return false;

    const u8 cmd = in.size() > 1 ? in[1] : 0;
    auto arg = [&](unsigned i) -> u8 { return i < in.size() ? in[i] : 0; };
    const u8 hdr_mode = config_ ? pad::MODE_CONFIG : mode_;

    u8 payload[kMaxPayload]{};
    unsigned len = 0;
    const bool was_config = config_;

    switch (cmd) {
        case pad::CMD_READ_DATA:
            ++polls_;
            // TODO(verify): bytes 3/4 drive the actuators per the 4Dh map;
            // rumble is not modelled (no host output).
            len = poll_payload(hdr_mode, payload);
            break;
        case pad::CMD_CONFIG_MODE:
            // Answers like a poll in the current mode, then switches.
            len = poll_payload(hdr_mode, payload);
            if (arg(3) == 1)
                config_ = true;
            else if (arg(3) == 0)
                config_ = false;
            break;
        case pad::CMD_SET_VREF_PARAM:
        case pad::CMD_QUERY_MASKED_MODE:
        case pad::CMD_SET_MAIN_MODE:
        case pad::CMD_QUERY_MODEL:
        case pad::CMD_QUERY_ACT:
        case pad::CMD_QUERY_COMB:
        case pad::CMD_QUERY_MODE:
        case pad::CMD_VIBRATION_TOGGLE:
        case pad::CMD_SET_BUTTON_INFO:
            if (!config_) {
                // Outside config mode only 42h and 43h work (ps2tek "SIO2
                // Controller Commands", 43h); answered as a poll so the
                // reply stays well formed.
                STUB("ds2pad", "config command outside config mode (answered as a poll)");
                len = poll_payload(hdr_mode, payload);
                break;
            }
            len = kConfigPayload;
            switch (cmd) {
                case pad::CMD_SET_VREF_PARAM:
                    // Byte 8 = 5Ah is pinned by Sony's ds2o 2.02 (Kingdom
                    // Hearts disc): its 40h routine (.text+0xF2C) succeeds iff
                    // `outbuf[8] == 0x5A` (lbu 40(sp); xori 0x5a; sltiu 1),
                    // and its state machine gives up after 10 failures
                    // (+0x5F4, `sltiu v0,v0,10`) - B2's "not inserted"
                    // screen. ps2sdk padman VrefParam checks F3 only.
                    // TODO(verify): byte 5 echoes byte 4 of the command; every
                    // Sony driver seen (ds2o, padman) sends 02h there, so the
                    // echo and a constant 02h cannot be told apart.
                    payload[2] = arg(4);
                    payload[5] = pad::REPLY_ACK;
                    break;
                case pad::CMD_QUERY_MASKED_MODE:
                    // nocash psx-spx (Controllers, DualShock config commands):
                    // 41h reports the controller's enabled input capabilities
                    // and the response varies with the current mode; it gives
                    // no bytes. Both ps2sdk padman QueryButtonMask (padCmds.c)
                    // and Sony's ds2o 2.02 (.text+0xD88) take bytes 3..6 as
                    // the mask only `if (outbuffer[8] == 0x5A)` and use 0
                    // otherwise. The DS2's full capability FF FF 03 (+ 5Ah) is
                    // answered in every mode, not the 4Fh mask set so far.
                    // TODO(verify): the digital-mode reply (psx-spx: mode
                    // dependent, bytes not given); see the capture request.
                    payload[0] = 0xFF;
                    payload[1] = 0xFF;
                    payload[2] = 0x03;
                    payload[5] = pad::REPLY_ACK;
                    break;
                case pad::CMD_SET_MAIN_MODE:
                    analog_ = arg(3) == 1;
                    locked_ = arg(4) == pad::MAIN_MODE_LOCK;
                    recompute_mode();
                    break;
                case pad::CMD_QUERY_MODEL:
                    payload[0] = pad::MODEL_DUALSHOCK2;
                    payload[1] = 0x02;  // number of modes (padman numModes)
                    payload[2] = analog_ ? 1 : 0;  // current mode index (padman modeCurOffs)
                    payload[3] = 0x02;  // actuators
                    payload[4] = 0x01;  // actuator combinations
                    payload[5] = 0x00;
                    break;
                case pad::CMD_QUERY_ACT:
                    if (arg(3) == 0) std::memcpy(payload, kAct0, kConfigPayload);
                    if (arg(3) == 1) std::memcpy(payload, kAct1, kConfigPayload);
                    break;
                case pad::CMD_QUERY_COMB:
                    if (arg(3) == 0) std::memcpy(payload, kComb0, kConfigPayload);
                    break;
                case pad::CMD_QUERY_MODE:
                    if (arg(3) == 0) std::memcpy(payload, kMode0, kConfigPayload);
                    if (arg(3) == 1) std::memcpy(payload, kMode1, kConfigPayload);
                    break;
                case pad::CMD_VIBRATION_TOGGLE:
                    // Replies with the previous map, then latches the new one.
                    std::memcpy(payload, act_map_, sizeof act_map_);
                    for (unsigned i = 0; i < 6; ++i)
                        if (3 + i < in.size()) act_map_[i] = in[3 + i];
                    break;
                case pad::CMD_SET_BUTTON_INFO:
                    press_mask_ = static_cast<u32>(arg(3)) | (static_cast<u32>(arg(4)) << 8) |
                                  (static_cast<u32>(arg(5)) << 16);
                    recompute_mode();
                    // Byte 8 = 5Ah is pinned by Sony's ds2o 2.02 (.text+0xE64,
                    // which sends the mask FF FF 03 00): it accepts iff
                    // `outbuf[8] == 0x5A`. TODO(verify): bytes 3..7 (zeros).
                    payload[5] = pad::REPLY_ACK;
                    break;
                default: break;
            }
            break;
        default:
            STUB("ds2pad", "unknown command (answered with an empty payload)");
            len = config_ ? kConfigPayload : poll_payload(hdr_mode, payload);
            std::memset(payload, 0, sizeof payload);
            break;
    }

    // Reply: FF, mode, 5A, payload - clocked out byte for byte with the
    // command, so it is truncated to (or FF-padded up to) the packet length.
    u8 reply[3 + kMaxPayload];
    reply[0] = pad::REPLY_FF;
    reply[1] = hdr_mode;
    reply[2] = pad::REPLY_ACK;
    std::memcpy(reply + 3, payload, len);
    std::memcpy(out.data(), reply, std::min<size_t>(out.size(), 3u + len));
    LOG(sio2, "ds2pad cmd %02x arg %02x %02x -> mode %02x%s", cmd, arg(3), arg(4), hdr_mode,
        was_config != config_ ? (config_ ? " (enter config)" : " (exit config)") : "");
    return true;
}

void Ds2Pad::reset() {
    analog_ = false;
    press_mask_ = 0;
    recompute_mode();
    config_ = false;
    locked_ = false;
    std::memset(act_map_, 0xFF, sizeof act_map_);
    polls_ = 0;
}

void Ds2Pad::serialize(Stream& s) {
    if (s.section_begin("DS2P", 2)) {
        s.value(state_.buttons);
        s.value(state_.rx);
        s.value(state_.ry);
        s.value(state_.lx);
        s.value(state_.ly);
        s.array(state_.pressure);
        u8 c = state_.connected ? 1 : 0, cf = config_ ? 1 : 0, lk = locked_ ? 1 : 0, an = analog_ ? 1 : 0;
        s.value(c);
        s.value(mode_);
        s.value(cf);
        s.value(lk);
        s.value(an);
        s.array(act_map_);
        s.value(press_mask_);
        s.value(polls_);
        s.section_end();
        if (s.loading()) {
            state_.connected = c != 0;
            config_ = cf != 0;
            locked_ = lk != 0;
            analog_ = an != 0;
        }
    }
}

}  // namespace ps2::iop
