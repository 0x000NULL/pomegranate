// M1 lane stub: every entry point counts itself as unimplemented and
// continues. The owning lane replaces this file wholesale.
#include "ee/ee_interp.h"

namespace ps2::ee::interp {

void exec_cop1(EeCore& c, u32 w) {
    unimplemented(c, w, "COP1");
}

void exec_lwc1_swc1(EeCore& c, u32 w, bool store) {
    (void)store;
    unimplemented(c, w, "LWC1/SWC1");
}

}  // namespace ps2::ee::interp
