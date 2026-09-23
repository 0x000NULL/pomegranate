// M1 lane stub: every entry point counts itself as unimplemented and
// continues. The owning lane replaces this file wholesale.
#include "ee/ee_interp.h"

namespace ps2::ee::interp {

void exec_muldiv(EeCore& c, u32 w, unsigned pipe) {
    (void)pipe;
    unimplemented(c, w, "MULT/DIV");
}

}  // namespace ps2::ee::interp
