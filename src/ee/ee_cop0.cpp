// M1 lane stub: every entry point counts itself as unimplemented and
// continues. The owning lane replaces this file wholesale.
#include "ee/ee_interp.h"

namespace ps2::ee::interp {

void exec_cop0(EeCore& c, u32 w) {
    unimplemented(c, w, "COP0");
}

}  // namespace ps2::ee::interp
