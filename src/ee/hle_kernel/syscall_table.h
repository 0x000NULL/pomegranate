// EE kernel syscall number -> name table, verified against ps2sdk
// (ee/kernel/include/syscallnr.h and the SYSCALL() stubs in
// ee/kernel/src/kernel.S), not against the original spec's from-memory list.
// See src/ee/hle_kernel/syscall_table.cpp for the full table and every
// discrepancy found while checking it against ps2sdk.
//
// Calling convention (confirmed in ps2sdk's SYSCALL() macro, kernel.S):
// the syscall number goes in $v1 (`li $v1, __NR_<name>; syscall`); `li` with
// a value in [-32768, 32767] assembles to a single `addiu $v1, $zero, N`,
// which is how every number in this table fits (the largest magnitude is
// 0xFF = 255). Interrupt-context ("i"-prefixed) syscalls are simply a
// *different, ps2sdk-assigned* syscall number whose __NR_ value happens to
// be written as a negative literal, e.g. `#define __NR_iSignalSema (-0x43)`
// -- so on the wire it is still `addiu $v1, $zero, -0x43; syscall`. This
// table stores that convention as (magnitude, ivariant) so recon_scan's
// SyscallHistogram (which already separates {number, ivariant}) can look
// names up directly.
#pragma once
#include "common/types.h"

namespace ps2 {

/// Number of named rows in the EE syscall table (each ps2sdk __NR_* macro,
/// positive or negative, is one row -- see ee_syscall_name()).
int ee_syscall_count();

/// Display name for EE syscall `number` (the non-negative magnitude placed
/// in $v1) with `ivariant` set when it was invoked as
/// `addiu $v1, $zero, -number; syscall` (ps2sdk's `-N` __NR_ convention).
/// Returns nullptr if there is no ps2sdk entry for (number, ivariant).
///
/// `ivariant` is a real, separate parameter -- not folded into `number` --
/// because a magnitude-only lookup is ambiguous in ps2sdk: several
/// interrupt-context syscalls reuse their synchronous counterpart's exact
/// magnitude and are distinguished *only* by sign, e.g. PutTLBEntry /
/// iPutTLBEntry both at magnitude 0x55, GetTLBEntry / iGetTLBEntry both at
/// 0x57, EnableIntcHandler / iEnableIntcHandler both at 0x5C, GsGetIMR /
/// iGsGetIMR both at 0x70, GsPutIMR / iGsPutIMR both at 0x71,
/// sceSifDmaStat / iSifDmaStat both at 0x76, sceSifSetDma / iSifSetDma both
/// at 0x77, sceSifSetDChain / iSifSetDChain both at 0x78, and GetThreadId /
/// _iGetThreadId both at 0x2f. A `u32 number`-only signature (as sketched
/// from memory in the original spec) cannot tell those pairs apart.
const char* ee_syscall_name(u32 number, bool ivariant = false);

}  // namespace ps2
