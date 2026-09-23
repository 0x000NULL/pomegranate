// Trampoline slot table (DECISIONS.md #35). EeBus writes 256 slots of
// `BREAK 0x1000+n; nop; nop; nop` at BIOS page 0x1FC10000; the HLE kernel
// owns what each slot means. A guest that jumps to trampoline_addr(slot)
// (because the kernel put it in $ra, or because GetEntryAddress handed it
// out) executes the BREAK, the core calls KernelHook::on_trampoline(slot)
// and the kernel continues whatever HLE operation was waiting for that
// guest call to return (a "continuation": no nested run loops, every piece
// of state is a POD that serializes).
//
//   0x00..0xEF  "call syscall n": GetEntryAddress(n) returns this address
//               for n <= 0xEF; jumping there executes syscall n and returns
//               to $ra. (Sony's libkernel calls entry addresses directly
//               and overrides 0x5B with its own table - both work.)
//   0xF0..0xFF  HLE return kinds below.
#pragma once
#include "common/bus.h"
#include "common/types.h"

namespace ps2::ee::slot {

inline constexpr u32 kSyscallSlots = 0xF0;   // 0x00..0xEF
inline constexpr u32 kHandlerReturn = 0xF0;  // INTC/DMAC chain handler or kernel-handler override returned
inline constexpr u32 kAlarmReturn = 0xF1;    // alarm callback returned
inline constexpr u32 kSyscallReturn = 0xF2;  // SetSyscall override function returned (v0 = result)
inline constexpr u32 kThreadReturn = 0xF3;   // thread entry returned with root == 0 -> ExitThread
inline constexpr u32 kIdle = 0xF4;           // the idle context's pc; executing it re-enters go_idle()

inline constexpr u32 addr(u32 s) { return EeBus::trampoline_addr(s); }

}  // namespace ps2::ee::slot
