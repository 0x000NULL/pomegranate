// Raw CD frame -> 2048 logical (filesystem) user bytes.
//
// A physical CD-ROM sector ("frame") is 2352 bytes. Layout (ECMA-130 /
// psdevwiki "CD sector layout"):
//   MODE1 (data, with full error correction):
//     [0..11]  12-byte sync pattern: 00 FF FF FF FF FF FF FF FF FF FF 00
//     [12..14] 3-byte absolute address (MSF, BCD)
//     [15]     1-byte mode (01 for MODE1, 02 for MODE2)
//     [16..2063]  2048 bytes user data
//     [2064..2351] 288 bytes EDC/ECC
//   MODE2 (XA), raw 2352-byte form:
//     [0..15]  same sync+address+mode header as MODE1 (mode byte = 02)
//     [16..23] 8-byte subheader (file#, channel#, submode, coding type,
//              duplicated once for error detection)
//     Form 1 (submode bit 5 clear): [24..2071] 2048 bytes data, then EDC/ECC.
//     Form 2 (submode bit 5 set):   [24..2347] 2324 bytes data (no ECC) --
//              streaming (audio/video) data, NOT filesystem data.
//   MODE2, 2336-byte "headerless" form (no 12-byte sync / 3-byte address /
//   1-byte mode; used by some bin images and chdman's older CD_TRACK_MODE2):
//     [0..7]   8-byte subheader (same layout as above, at offset 0)
//     Form 1 (submode bit 5 clear): [8..2055] 2048 bytes data.
//     Form 2: not filesystem data, same rule as above.
//
// chdman-produced CHDs additionally store some tracks already reduced to
// the plain 2048-byte logical form (its "MODE1"/"MODE2_FORM1" types): no
// framing at all, user data at offset 0.
#pragma once
#include "common/types.h"

namespace ps2::disc {

/// Physical framing of one CD sector, as declared by a .cue TRACK line or a
/// CHD CHT2/CHTR track metadata TYPE string.
enum class TrackType : u8 {
    Mode1_2048,        // already-stripped MODE1 user data, no framing
    Mode1Raw_2352,      // full raw MODE1 frame (sync+addr+mode+data+ecc)
    Mode2Raw_2352,      // full raw MODE2/XA frame (sync+addr+mode+subheader+data)
    Mode2Form1_2048,    // already-stripped MODE2 form-1 user data, no framing
    Mode2Form1_2336,    // headerless MODE2 frame: 8-byte subheader + data, no sync/addr/mode
    Audio,              // redbook audio, not filesystem data
    Unknown,
};

/// Extracts the 2048 bytes of filesystem user data from one physical frame.
/// `frame` holds `frame_bytes` valid bytes (the frame buffer may be larger,
/// e.g. a CHD CD unit that also carries 96 bytes of subcode after the 2352
/// CD bytes -- callers pass however much of it is meaningful).
///
/// Returns false when `t` carries no filesystem data at all (Audio,
/// Unknown), when `frame_bytes` is too small for `t`'s layout, or when a
/// MODE2 frame is form 2 (streaming data, not a filesystem sector).
bool frame_to_user(TrackType t, const u8* frame, u32 frame_bytes, u8* out2048);

/// Best-effort identification of a raw 2352-byte frame from its sync
/// pattern and mode byte. Returns Unknown if the sync pattern is absent
/// (e.g. a raw audio frame, which has no sync marker to sniff, or a
/// corrupt/non-CD buffer) or the mode byte is neither 1 nor 2.
TrackType sniff_frame(const u8* frame2352);

}  // namespace ps2::disc
