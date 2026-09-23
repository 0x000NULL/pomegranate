// Lane R's state for the IOP HLE kernel (iop_hle.h): the SIF command layer
// (EE buffer address, sregs, queued SIF1 packets), the RPC server/queue
// tables, HLE server state (loadfile, iopheap, fileio descriptors, cdvdfsv
// reads) and the pending reboot. Owned by lane R: add whatever tables it
// needs here (POD, fixed-size, serialized by IopHle::serialize_r).
//
// STEP 0b: empty skeleton so the tree builds; lane R fills it in.
#pragma once
#include "common/types.h"

namespace ps2::iop::hle {

struct RState {
    u32 ee_cmd_buf = 0;  ///< the EE's SIF command receive buffer (INIT_CMD / CHANGE_SADDR)
};

}  // namespace ps2::iop::hle
