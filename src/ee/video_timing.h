// Video timing constants per region, expressed as the exact Rationals from
// scheduler.h so every consumer (vblank source, HBLANK-clocked timers)
// derives cycle positions from the same epoch-0 grid and never drifts.
//
// Sources: ps2tek "EE Timers" (HBLANK rate) and the SMODE2/SYNCV field
// structure; NTSC 262 lines per field (240 visible + 22 vblank), PAL 312
// (286 + 26). ee_regs.h video:: carries the same line counts.
#pragma once
#include "common/scheduler.h"
#include "common/types.h"
#include "ee/ee_regs.h"

namespace ps2::ee {

enum class Region : u8 { Ntsc, Pal };

struct VideoTiming {
    Rational field;         ///< EE cycles per field
    Rational line;          ///< EE cycles per line (the HBLANK tick period)
    u32 lines_per_field;    ///< 262 (NTSC) / 312 (PAL)
    u32 vblank_off_lines;   ///< 240 / 286: vblank starts after this many lines of the field

    static constexpr VideoTiming of(Region r) {
        if (r == Region::Pal) {
            return VideoTiming{kPalField, kPalLine, video::PAL_LINES_PER_FRAME, video::PAL_VBLANK_OFF_LINES};
        }
        return VideoTiming{kNtscField, kNtscLine, video::NTSC_LINES_PER_FRAME, video::NTSC_VBLANK_OFF_LINES};
    }
};

}  // namespace ps2::ee
