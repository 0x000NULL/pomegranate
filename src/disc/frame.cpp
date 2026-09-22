#include "disc/frame.h"

#include <cstring>

namespace ps2::disc {

namespace {

constexpr u8 kSync[12] = {0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};

bool has_sync(const u8* frame) {
    return std::memcmp(frame, kSync, sizeof(kSync)) == 0;
}

/// True if the submode byte (the 3rd byte of an 8-byte XA subheader) marks
/// this sector as form 2 (bit 5 / 0x20).
bool submode_is_form2(u8 submode_byte) { return (submode_byte & 0x20) != 0; }

}  // namespace

bool frame_to_user(TrackType t, const u8* frame, u32 frame_bytes, u8* out2048) {
    switch (t) {
    case TrackType::Mode1_2048:
    case TrackType::Mode2Form1_2048:
        if (frame_bytes < 2048) return false;
        std::memcpy(out2048, frame, 2048);
        return true;

    case TrackType::Mode1Raw_2352:
        if (frame_bytes < 16 + 2048) return false;
        std::memcpy(out2048, frame + 16, 2048);
        return true;

    case TrackType::Mode2Raw_2352: {
        // Subheader starts at offset 16 (after sync+address+mode); its
        // submode byte is the 3rd of the 4, i.e. absolute offset 16+2 = 18.
        if (frame_bytes < 16 + 8) return false;
        if (submode_is_form2(frame[18])) return false;  // streaming data
        if (frame_bytes < 24 + 2048) return false;
        std::memcpy(out2048, frame + 24, 2048);
        return true;
    }

    case TrackType::Mode2Form1_2336: {
        // Headerless: subheader starts at offset 0, submode is byte 2.
        if (frame_bytes < 8) return false;
        if (submode_is_form2(frame[2])) return false;
        if (frame_bytes < 8 + 2048) return false;
        std::memcpy(out2048, frame + 8, 2048);
        return true;
    }

    case TrackType::Audio:
    case TrackType::Unknown:
        return false;
    }
    return false;
}

TrackType sniff_frame(const u8* frame2352) {
    if (!has_sync(frame2352)) return TrackType::Unknown;
    const u8 mode = frame2352[15];
    if (mode == 1) return TrackType::Mode1Raw_2352;
    if (mode == 2) return TrackType::Mode2Raw_2352;
    return TrackType::Unknown;
}

}  // namespace ps2::disc
