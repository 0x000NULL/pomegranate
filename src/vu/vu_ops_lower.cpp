// VU lower instructions - STEP 0 STUB (lane O fills it in; contract in
// vu_ops.h).
#include <cstdio>

#include "vu/vu.h"
#include "vu/vu_ops.h"

namespace ps2::vu {

OpRegs lower_regs(u32) { return OpRegs{}; }

void exec_lower(Vu&, u32, LowerOut& out) { out.invalid = true; }

void disasm_lower(u32 op, char* buf, unsigned n) { std::snprintf(buf, n, "lower %08x", op); }

}  // namespace ps2::vu
