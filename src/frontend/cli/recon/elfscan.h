// CLI-facing re-export of the syscall-histogram scanner. The actual
// implementation lives in src/common/recon_scan.{h,cpp} so unit tests (which
// link only ps2emu_core, not this recon/*.cpp translation unit) can exercise
// it directly; ps2::scan_syscalls / ps2::SyscallHistogram / ps2::SyscallHistEntry
// are usable straight from common/recon_scan.h too.
#pragma once
#include "common/recon_scan.h"
