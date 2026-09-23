// Vertical blank source: schedules VblankStart / VblankEnd on the master
// scheduler from the region's exact field/line Rationals, raises INTC lines
// VBLANK_START / VBLANK_END, feeds the timers' VBLANK gate and counts frames.
//
// Field f: VblankStart at field.nth(f) + line.nth(vblank_off_lines),
// VblankEnd at field.nth(f + 1). Every time is derived from the field index
// (never from a dispatch `now`), so a late advance_to never drifts the grid.
#pragma once
#include "common/scheduler.h"
#include "common/types.h"
#include "ee/video_timing.h"

namespace ps2 {
class Stream;
}

namespace ps2::iop {
class IopIntc;
}

namespace ps2::ee {

class Intc;
class EeTimers;

class VblankSource {
public:
    VblankSource(Scheduler& sched, Intc& intc, EeTimers& timers, const VideoTiming& vt);

    void bind(Scheduler& sched);   ///< binds VblankStart/VblankEnd (and repoints the scheduler)
    void reset();                  ///< field 0, frames 0, schedules the first VblankStart
    u64 frames() const { return frames_; }
    u64 field() const { return field_; }
    bool in_vblank() const { return in_vblank_; }
    Cycles start_time(u64 field) const;  ///< field.nth(f) + line.nth(vblank_off_lines)
    Cycles end_time(u64 field) const;    ///< field.nth(f + 1)
    void serialize(Stream& s);           ///< "VBLK" v1
    /// M3: the IOP INTC also sees VBLANK start (line 0) and end (line 11).
    /// Construction-time wiring, not saved; null = no IOP.
    void set_iop_intc(iop::IopIntc* intc) { iop_intc_ = intc; }
    /// M4: called at VblankStart (before the INTC lines are raised) and
    /// VblankEnd with the field index - the GS (CSR.VSINT/FIELD) and the
    /// Machine's CRTC readback / frame capture. Construction-time wiring.
    struct Hooks {
        void* self = nullptr;
        void (*start)(void* self, u64 field) = nullptr;
        void (*end)(void* self, u64 field) = nullptr;
    };
    void set_hooks(const Hooks& h) { hooks_ = h; }

private:
    static void on_start(void* self, u64 param, Cycles now);
    static void on_end(void* self, u64 param, Cycles now);

    Scheduler* sched_;
    Intc& intc_;
    EeTimers& timers_;
    VideoTiming vt_;
    u64 field_ = 0;
    u64 frames_ = 0;
    bool in_vblank_ = false;
    iop::IopIntc* iop_intc_ = nullptr;
    Hooks hooks_{};
};

}  // namespace ps2::ee
