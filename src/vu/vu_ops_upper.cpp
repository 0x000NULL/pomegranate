// VU upper (FMAC) instructions - STEP 0 STUB (lane O fills it in; contract
// in vu_ops.h).
#include <cstdio>

#include "vu/vu.h"
#include "vu/vu_ops.h"

namespace ps2::vu {

OpRegs upper_regs(u32) { return OpRegs{}; }

void exec_upper(Vu&, u32, UpperOut&) {}

void disasm_upper(u32 op, char* buf, unsigned n) { std::snprintf(buf, n, "upper %08x", op); }

}  // namespace ps2::vu
