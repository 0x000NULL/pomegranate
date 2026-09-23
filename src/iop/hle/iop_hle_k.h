// Lane K's state for the IOP HLE kernel (iop_hle.h): threads, ready queues,
// semaphores, event flags, message boxes, pools, alarms, interrupt handlers
// and frames, vblank handlers, the sysmem block list, the module list, LLE
// libraries and missing imports. Owned by lane K: add whatever tables the
// kernel needs here (POD, fixed-size, serialized by IopHle::serialize_k).
//
// STEP 0b: empty skeleton so the tree builds; lane K fills it in.
#pragma once
#include "common/types.h"

namespace ps2::iop::hle {

struct KState {
    u32 current = 0;  ///< running thread id (0 = the idle context)
};

}  // namespace ps2::iop::hle
