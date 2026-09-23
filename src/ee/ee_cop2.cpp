// M1 lane stub: every entry point counts itself as unimplemented and
// continues. The owning lane replaces this file wholesale.
#include "ee/ee_interp.h"

namespace ps2::ee::interp {

void exec_cop2(EeCore& c, u32 w) {
    unimplemented(c, w, "COP2");
}

void exec_lqc2_sqc2(EeCore& c, u32 w, bool store) {
    (void)store;
    unimplemented(c, w, "LQC2/SQC2");
}

}  // namespace ps2::ee::interp
