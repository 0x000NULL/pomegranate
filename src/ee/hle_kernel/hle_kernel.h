// EE HLE kernel, first slice (M1): the KernelHook the Machine attaches to
// the R5900 core. Implements honestly the handful of syscalls a ps2sdk
// crt0/libc startup makes before main() and at exit (SetupThread,
// SetupHeap, FlushCache, semaphores that never block, INTC/DMAC handler
// registration, Exit, GetMemorySize, OSD config, Copy...) and counts every
// other number under Cat::syscall so "what does the game need next" is a
// ranked table (PS2EMU_PROMPT.md 4.4, DECISIONS.md #22).
//
// No thread scheduler exists yet: WaitSema on a zero count is fatal (M2),
// registered INTC handlers are acknowledged but not run (M2 runs them via
// the trampoline page), DMAC handlers/SetSyscall/GetEntryAddress are
// recorded and STUB-logged.
//
// Syscall convention (ps2sdk ee/kernel/src/kernel.S): number in $v1 as a
// signed 32-bit value (negative = interrupt-context "i" variant), args in
// $a0..$a3, result in $v0.
//
// The fioWrite intercept (on_pc_hit): ps2sdk libc prints via fioWrite ->
// SIF RPC, which needs the IOP (M3). Every ps2autotests ELF has one
// fioWrite whose 9-word prologue is identical; find_fio_write() locates it
// and, when the core fetches that PC, the hook copies `a2` bytes from `a1`
// to the SIO TX FIFO (fd 1/2) and returns `v0 = a2` to `$ra`.
#pragma once
#include <span>

#include "common/types.h"
#include "ee/ee_kernel_hook.h"

namespace ps2 {
class Stream;
class EeBus;
}  // namespace ps2

namespace ps2::ee {

class Intc;
class Sio;

class HleKernel final : public KernelHook {
public:
    static constexpr unsigned kMaxSemas = 256;       // ids 1..255; 0 is never handed out
    static constexpr unsigned kMaxIntcHandlers = 128;
    static constexpr unsigned kMaxDmacHandlers = 128;
    static constexpr unsigned kIntcCauses = 16;      // lines 0..14 valid (VALID_MASK)
    static constexpr unsigned kDmacCauses = 16;
    static constexpr unsigned kSyscallSlots = 256;

    /// Top of user RAM the kernel hands SetupThread(stack = -1) callers.
    /// TODO(verify): the real kernel's reserved region above the stack;
    /// 0x01FF0000 leaves the top 64 KB untouched.
    static constexpr u32 kDefaultStackTop = 0x01FF0000u;
    static constexpr u32 kRamSize = 0x02000000u;

    /// GetOsdConfigParam default (ps2sdk osd_config.h ConfigParam bitfield):
    /// spdifMode 0, screenType 0 (4:3), videoOutput 0 (RGB), japLanguage 1
    /// (non-Japanese), ps1drvConfig 0, version 0, language 1 (English),
    /// timezoneOffset 0.
    static constexpr u32 kOsdConfigDefault = (1u << 4) | (1u << 16);

    struct Sema {
        s32 count = 0;
        s32 max_count = 0;
        s32 init_count = 0;
        s32 wait_threads = 0;
        u32 attr = 0;
        u32 option = 0;
        u8 used = 0;
    };
    struct Handler {
        u32 cause = 0;
        u32 fn = 0;
        u32 next = 0;
        u32 arg = 0;
        u8 used = 0;
    };

    HleKernel() = default;

    /// Construction-time binding; none of it is saved.
    void attach(EeCore& core, Intc& intc, EeBus& bus, Sio& sio);
    /// Forget every semaphore/handler/heap record (fio hook included).
    void reset();
    /// "HLEK" v1.
    void serialize(Stream& st);

    /// pc of the libc fioWrite to intercept (0 = none). Mirrored into
    /// EeState::hook_pc so the core's fetch loop sees it.
    void set_fio_hook(u32 pc);
    u32 fio_hook() const { return fio_hook_pc_; }
    /// Scans `ram` (guest addresses `base .. base+size`) for the 9-word
    /// ps2sdk fioWrite prologue; returns its guest address or 0.
    static u32 find_fio_write(std::span<const u8> ram, u32 base, u32 size);

    // --- KernelHook -----------------------------------------------------------
    bool on_syscall(EeCore& core) override;
    bool on_break(EeCore& core, u32 code) override;
    bool on_interrupt(EeCore& core) override;
    void on_pc_hit(EeCore& core) override;
    const char* name() const override { return "hle"; }

    // --- state for tests / M2 ----------------------------------------------------
    u32 heap_start() const { return heap_start_; }
    u32 heap_end() const { return heap_end_; }
    u32 stack_top() const { return stack_top_; }
    u32 root_func() const { return root_func_; }
    u32 thread_args() const { return thread_args_; }
    u32 osd_config() const { return osd_config_; }
    const Sema& sema(unsigned id) const { return semas_[id & (kMaxSemas - 1)]; }
    const Handler& intc_handler(unsigned id) const { return intc_handlers_[id & (kMaxIntcHandlers - 1)]; }
    const Handler& dmac_handler(unsigned id) const { return dmac_handlers_[id & (kMaxDmacHandlers - 1)]; }
    bool intc_has_handler(unsigned cause) const;
    u32 syscall_override(unsigned n) const { return syscall_table_[n & (kSyscallSlots - 1)]; }
    /// Syscalls dispatched through on_syscall (implemented or not).
    u64 syscalls_seen() const { return syscalls_seen_; }

private:
    bool dispatch(EeCore& core, s32 number);
    void sys_setup_thread(EeCore& core);
    void sys_setup_heap(EeCore& core);
    s32 sys_create_sema(EeCore& core, u32 ptr);
    s32 sys_add_intc_handler(u32 cause, u32 fn, u32 next);
    s32 sys_remove_intc_handler(u32 cause, u32 id);
    s32 sys_add_dmac_handler(u32 cause, u32 fn, u32 next);
    s32 sys_remove_dmac_handler(u32 cause, u32 id);
    void unimplemented_syscall(s32 number);

    EeCore* core_ = nullptr;
    Intc* intc_ = nullptr;
    EeBus* bus_ = nullptr;
    Sio* sio_ = nullptr;

    Sema semas_[kMaxSemas]{};
    Handler intc_handlers_[kMaxIntcHandlers]{};
    Handler dmac_handlers_[kMaxDmacHandlers]{};
    u32 syscall_table_[kSyscallSlots]{};

    u32 heap_start_ = 0;
    u32 heap_end_ = 0;
    u32 stack_top_ = 0;
    u32 stack_size_ = 0;
    u32 root_func_ = 0;
    u32 thread_args_ = 0;
    u32 thread_gp_ = 0;
    u32 osd_config_ = kOsdConfigDefault;
    u32 fio_hook_pc_ = 0;
    u64 syscalls_seen_ = 0;
};

}  // namespace ps2::ee
