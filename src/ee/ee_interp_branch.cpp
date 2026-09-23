// M1 lane stub: every entry point counts itself as unimplemented and
// continues. The owning lane replaces this file wholesale.
#include "ee/ee_interp.h"

namespace ps2::ee::interp {

void exec_jump(EeCore& c, u32 w) {
    unimplemented(c, w, "J/JAL");
}

void exec_branch(EeCore& c, u32 w) {
    unimplemented(c, w, "branch");
}

void exec_regimm(EeCore& c, u32 w) {
    unimplemented(c, w, "REGIMM");
}

}  // namespace ps2::ee::interp
