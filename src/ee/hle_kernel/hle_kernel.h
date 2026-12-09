// EE HLE kernel (M2): the KernelHook the Machine attaches to the R5900
// core. It owns threads, semaphores, interrupt handler chains, alarms,
// syscall overrides and the "call guest code from HLE" frames, and it
// counts every syscall it does not implement under Cat::syscall so "what
// does the game need next" stays a ranked table (the original spec 4.4,
// DECISIONS.md #22, #35).
//
// Layout (one lane per file, DECISIONS.md #35):
//   hle_kernel.cpp   top-level dispatch, boot syscalls (SetupThread/
//                    SetupHeap/EndOfHeap), fioWrite intercept, serialize
//   hle_threads.cpp  TCBs, ready queues, semaphores, sleep/wakeup,
//                    reschedule(): dispatch_threads()
//   hle_calls.cpp    frames, on_interrupt/on_trampoline, INTC/DMAC chains,
//                    alarms, SetSyscall/GetEntryAddress: dispatch_calls()
//   hle_misc.cpp     GS/TLB/cache/OSD/_print/Deci2/...: dispatch_misc()
//
// Execution model: every guest call made by the kernel is a continuation.
// The kernel pushes a Frame, redirects the core (hle_context.h: the
// redirect depends on the Site the kernel was entered from), and returns
// to the core loop; the guest returns through a trampoline slot
// (hle_slots.h) or a syscall that pops the frame. EeCore::step is never
// re-entered and every piece of continuation state is a POD that
// serializes ("HLEK" v2).
//
// Syscall convention (ps2sdk ee/kernel/src/kernel.S): number in $v1 as a
// signed 32-bit value (negative = interrupt-context "i" variant, same
// table slot as |n|), args in $a0..$a3 (+ $t0 as the fifth: SetupThread's
// root_func), result in $v0.
#pragma once
#include <span>
#include <string>
#include <vector>

#include "common/scheduler.h"
#include "common/types.h"
#include "ee/ee_kernel_hook.h"
#include "ee/hle_kernel/hle_context.h"

namespace ps2 {
class Stream;
class EeBus;
}  // namespace ps2

namespace ps2::gs {
class Gs;
}

namespace ps2::sif {
class Sif;
}  // namespace ps2::sif

namespace ps2::ee {

class Intc;
class Sio;
class EeTimers;
class EeDmac;

/// Thread status bits (ps2sdk kernel.h THS_*; hardware-recorded values).
namespace ths {
inline constexpr u8 RUN = 0x01;
inline constexpr u8 READY = 0x02;
inline constexpr u8 WAIT = 0x04;
inline constexpr u8 SUSPEND = 0x08;
inline constexpr u8 WAITSUSPEND = 0x0C;
inline constexpr u8 DORMANT = 0x10;
}  // namespace ths

/// Thread wait types (ps2sdk TSW_*).
namespace tsw {
inline constexpr u8 NONE = 0;
inline constexpr u8 SLEEP = 1;
inline constexpr u8 SEMA = 2;
}  // namespace tsw

class HleKernel final : public KernelHook {
public:
    // --- limits (ps2sdk kernel.h) ------------------------------------------
    static constexpr unsigned kMaxThreads = 256;       // id 0 = idle context, 1 = main
    static constexpr unsigned kMaxSemas = 256;         // ids 1..255; 0 is never handed out
    static constexpr unsigned kMaxPriorities = 128;
    static constexpr unsigned kMaxHandlers = 128;      // per table (INTC, DMAC)
    static constexpr unsigned kMaxAlarms = 64;
    static constexpr unsigned kMaxFrames = 8;
    static constexpr unsigned kIntcCauses = 16;        // lines 0..14 valid (VALID_MASK)
    static constexpr unsigned kDmacCauses = 16;
    static constexpr unsigned kSyscallSlots = 256;
    /// The guest-visible syscall table (DECISIONS.md #37): u32 handler
    /// addresses in kernel RAM, entries 0x00..0xFF = syscalls, 0x120 +
    /// cause = the kernel's INTC handler for that cause. SetSyscall writes
    /// it, GetEntryAddress reads it, and an entry that differs from its
    /// default is a guest override. Sony's libkernel locates the table by
    /// searching kernel RAM for handler addresses it just installed, so it
    /// has to exist in guest memory, not only in C++.
    static constexpr u32 kSyscallTableAddr = 0x80002000u;
    static constexpr unsigned kSyscallTableEntries = 0x140;
    static constexpr u16 kNoLink = 0xFFFF;

    // --- addresses --------------------------------------------------------------
    static constexpr u32 kRamSize = 0x02000000u;
    /// Kernel interrupt stack (inside the reserved first MB): handler chains
    /// and kernel-handler overrides run here; nested frames continue below
    /// the current sp.
    static constexpr u32 kIntrStackTop = 0x000FFFF0u;
    /// The idle context's stack (nothing runs on it; a parked BREAK only).
    static constexpr u32 kIdleStackTop = 0x000EFFF0u;
    /// Alarm callbacks run on the kernel dispatcher stack (ps2sdk eenull.s:
    /// "Set stack address to 0x00081fc0 ... shares the same stack").
    static constexpr u32 kAlarmStackTop = 0x00081FC0u;
    /// SetupThread(stack = -1) returns kRamSize - stack_size (ps2tek: "end of
    /// RDRAM - stack_size"; pinned by memory/ee/default: malloc(30 MB) must
    /// succeed with ps2sdk's default 128 KB stack). This M1 constant is only
    /// the SetupHeap(-1) fallback when SetupThread was never called.
    static constexpr u32 kDefaultStackTop = 0x01FF0000u;
    /// INT0 recognition latency in EE cycles (hle_calls.cpp on_interrupt):
    /// an INTC line is taken this long after the dispatcher first sees it.
    /// TODO(verify): the real latency (see hle_calls.cpp).
    static constexpr Cycles kIntcLatencyCycles = 32;

    /// GetOsdConfigParam default (ps2sdk osd_config.h ConfigParam bitfield):
    /// spdifMode 0, screenType 0 (4:3), videoOutput 0 (RGB), japLanguage 1
    /// (non-Japanese), ps1drvConfig 0, version 0, language 1 (English),
    /// timezoneOffset 0.
    static constexpr u32 kOsdConfigDefault = (1u << 4) | (1u << 16);

    // --- tables -------------------------------------------------------------------
    struct Tcb {
        u8 used = 0;
        u8 status = 0;      // ths::*
        u8 wait_type = 0;   // tsw::*
        u16 wait_id = 0;    // sema id while wait_type == SEMA
        s16 init_prio = 0;
        s16 cur_prio = 0;
        u32 func = 0, stack = 0, stack_size = 0, gp = 0, attr = 0, option = 0;
        u32 arg = 0;        // StartThread argument
        u32 root = 0;       // where a returning entry function lands (inherited from the creator)
        u32 wakeup_count = 0;
        u16 q_prev = kNoLink, q_next = kNoLink;  // ready queue / sema waiter links
        ThreadContext ctx{};
    };
    struct Sema {
        s32 count = 0;
        s32 max_count = 0;
        s32 init_count = 0;
        s32 wait_threads = 0;
        u32 attr = 0;
        u32 option = 0;
        u8 used = 0;
        u16 wait_head = kNoLink, wait_tail = kNoLink;
    };
    struct Handler {
        u32 cause = 0;
        u32 fn = 0;
        u32 arg = 0;
        u32 gp = 0;          // the registering caller's $gp, loaded before each call (hle_calls.cpp)
        u16 next = kNoLink;  // next handler in this cause's chain
        u8 has_arg = 0;      // AddIntcHandler2 form: handler(cause, arg, addr)
        u8 enabled = 1;
        u8 used = 0;
    };
    struct Alarm {
        u8 used = 0;
        u32 callback = 0, common = 0, gp = 0;
        s64 target_tick = 0;  // absolute HBLANK tick
        u16 target16 = 0;     // (T3_COUNT + time) & 0xFFFF as the kernel would report it
        u16 time16 = 0;
        EventId event{};
    };
    enum class FrameKind : u8 {
        None,
        IntcChain,        // walking cause's handler chain; cursor = current handler id
        DmacChain,
        KernelHandler,    // SetSyscall(0x120 + cause) override for the whole cause
        AlarmCb,          // alarm callback (user mode, kAlarmStackTop)
        SyscallOverride,  // SetSyscall(n) override running in the caller's context
        EntryCall,        // GetEntryAddress slot call (syscall n via the trampoline)
    };
    struct Frame {
        FrameKind kind = FrameKind::None;
        u8 cause = 0;
        u8 alarm_id = 0;
        u16 cursor = kNoLink;
        u32 saved_ra = 0;
        u32 return_pc = 0;
        u32 saved_status = 0;
        u8 has_saved = 0;   // interrupt kinds save the whole context
        ThreadContext saved{};
    };

    HleKernel() = default;

    /// Construction-time binding; none of it is saved.
    void attach(EeCore& core, Intc& intc, EeBus& bus, Sio& sio, EeTimers& timers, EeDmac& dmac,
                ::ps2::sif::Sif& sif);
    /// M4: the GS behind GsPutIMR and the SetVSyncFlag CSR copy (null = none).
    void set_gs(::ps2::gs::Gs* gs) { gs_ = gs; }
    /// Binds EventKind::Alarm on `sched` (call after the scheduler is (re)created).
    void bind(Scheduler& sched);
    /// Forget every thread/semaphore/handler/alarm/frame/heap record (fio hook included).
    void reset();
    /// "HLEK" v2.
    void serialize(Stream& st);

    /// Makes thread 1 the running main thread (priority 0, root 0) with the
    /// boot registers already seeded by Machine::load_elf. ps2tek: ExecPS2
    /// "creates a thread with priority 0 (main thread)".
    void boot_main_thread(u32 pc, u32 sp, u32 gp);
    /// M6: guest address of the boot argv[0] string (Machine's boot-args
    /// block), copied by SetupThread into the crt0 argument buffer. 0 = none.
    void set_boot_argv0(u32 addr) { boot_argv0_ = addr; }

    // --- program exec (ExecPS2 / LoadExecPS2, DECISIONS #100) ----------------------
    /// LoadExecPS2's loader: put the ELF that `path` names (e.g.
    /// "cdrom0:\SLUS_212.40;1") into EE RAM and return its entry, or 0 with
    /// `err` set. The Machine owns the disc, so it supplies this.
    using ExecLoadFn = u32 (*)(void* ctx, const std::string& path, std::string* err);
    /// Construction-time binding (not saved): where the boot-args block and
    /// the boot stack are, and the LoadExecPS2 loader (null = unsupported).
    void set_exec(u32 args_addr, u32 stack_top, ExecLoadFn load, void* ctx) {
        exec_args_addr_ = args_addr;
        exec_stack_top_ = stack_top;
        exec_load_ = load;
        exec_ctx_ = ctx;
    }
    /// The boot-args block at set_exec's address: argc, argv[0..argc-1],
    /// a null pointer, then the strings packed NUL-terminated (each at most
    /// 240 bytes, at most kMaxExecArgs, the whole block at most
    /// kExecArgsBytes). Returns the guest address of argv. Also what
    /// Machine::load_elf boots with (one owner of the layout).
    u32 write_boot_args(const std::vector<std::string>& argv);
    /// The kernel side of starting a new program over the running one:
    /// every thread, semaphore, handler, alarm, frame and syscall override
    /// is forgotten, the args block rewritten, and thread 1 starts at
    /// `entry` (gp, sp = the boot stack, a0 = argc, a1 = argv). Kept: the
    /// IOP and the SIF software registers (ps2sdk sifcmd.c: an already
    /// initialised IOP SIFCMD is what a new program's SifInitCmd expects),
    /// OSD config, GS CRT/IMR/H-V parameters, the devices. TODO(verify):
    /// which of the kept records the ROM kernel also keeps.
    void exec_program(EeCore& core, u32 entry, u32 gp, const std::vector<std::string>& argv, Site site);
    static constexpr unsigned kMaxExecArgs = 16;   // ps2sdk crt0 `_args`: char *argv[16]
    static constexpr u32 kExecArgsBytes = 0x800;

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
    /// Vectors to the handler SetVTLBRefillHandler / SetVCommonHandler put
    /// in the exception table for `exccode` (M10); declines (fatal) when
    /// there is none. hle_misc.cpp.
    bool on_exception(EeCore& core, u32 exccode) override;
    bool on_interrupt(EeCore& core) override;
    bool on_trampoline(EeCore& core, u32 slot) override;
    void on_pc_hit(EeCore& core) override;
    const char* name() const override { return "hle"; }

    // --- seams between the families (each implemented in its own file) ---------
    /// Top-level: syscall overrides, then the families in order, then
    /// unimplemented_syscall(). Returns true when handled (always, today).
    bool dispatch(EeCore& core, s32 number, Site site);
    bool dispatch_boot(EeCore& core, s32 number, Site site);      // hle_kernel.cpp
    bool dispatch_threads(EeCore& core, s32 number, Site site);   // hle_threads.cpp
    bool dispatch_calls(EeCore& core, s32 number, Site site);     // hle_calls.cpp
    bool dispatch_sif(EeCore& core, s32 number, Site site);       // hle_sif.cpp
    bool dispatch_misc(EeCore& core, s32 number, Site site);      // hle_misc.cpp

    // threads (hle_threads.cpp)
    /// ps2tek's reschedule: run the highest-priority READY thread, or go
    /// idle. Deferred (dispatch_pending_) while a frame is open or
    /// dispatching is disabled.
    void reschedule(EeCore& core, Site site);
    void make_ready(u32 id);              ///< READY at the tail of its priority queue
    void unlink_ready(u32 id);            ///< remove from its ready queue (no status change)
    void switch_to(EeCore& core, u32 id, Site site);
    void go_idle(EeCore& core, Site site);
    /// ExitThread / ExitDeleteThread for the current thread (also what the
    /// slot::kThreadReturn trampoline does when a thread has no root).
    void thread_exit(EeCore& core, Site site, bool delete_slot);
    /// A thread blocked in WaitSema/SleepThread is being released with
    /// syscall result v0 (sema id, thread id, or -1); READY at the tail.
    void release_waiting(u32 id, s32 v0);
    /// A scheduler event (alarm) or an INTC line needs the core: clear
    /// EeState::idle; the pc stays parked at slot::kIdle.
    void wake_from_idle(EeCore& core);

    // calls (hle_calls.cpp)
    Frame* push_frame(EeCore& core, FrameKind kind, Site site);
    void pop_frame(EeCore& core, Site site);
    /// Starts cause's handler chain (or its kernel-handler override).
    /// Returns false when nothing is registered for the cause.
    bool start_intc_chain(EeCore& core, unsigned cause, Site site);
    bool start_dmac_chain(EeCore& core, unsigned channel, Site site);

    /// Construction-time setting, not saved (reset() keeps it): unit tests of
    /// the dispatch contract use 0, i.e. a line is taken at the boundary
    /// where it is first seen.
    void set_intc_latency(Cycles c) { intc_latency_ = c; }

    // --- state for tests --------------------------------------------------------------
    u32 heap_start() const { return heap_start_; }
    u32 heap_end() const { return heap_end_; }
    u32 stack_top() const { return stack_top_; }
    u32 root_func() const { return root_func_; }
    u32 thread_args() const { return thread_args_; }
    bool hle_active() const { return hle_active_; }
    u32 current_thread() const { return current_; }
    bool dispatch_pending() const { return dispatch_pending_; }
    unsigned frame_depth() const { return frame_depth_; }
    const Frame& frame(unsigned i) const { return frames_[i % kMaxFrames]; }
    const Tcb& thread(unsigned id) const { return threads_[id & (kMaxThreads - 1)]; }
    const Sema& sema(unsigned id) const { return semas_[id & (kMaxSemas - 1)]; }
    const Handler& intc_handler(unsigned id) const { return intc_handlers_[id & (kMaxHandlers - 1)]; }
    const Handler& dmac_handler(unsigned id) const { return dmac_handlers_[id & (kMaxHandlers - 1)]; }
    const Alarm& alarm(unsigned id) const { return alarms_[id & (kMaxAlarms - 1)]; }
    u16 intc_chain_head(unsigned cause) const { return intc_chain_head_[cause & (kIntcCauses - 1)]; }
    u16 dmac_chain_head(unsigned ch) const { return dmac_chain_head_[ch & (kDmacCauses - 1)]; }
    bool intc_has_handler(unsigned cause) const;
    /// The guest override for syscall |n| (0 = the HLE implementation runs).
    u32 syscall_override(unsigned n) const;
    /// The guest override for the kernel's INTC handler of `cause` (0 = none).
    u32 kernel_intc_override(unsigned cause) const;
    /// Default (HLE) value of table entry `idx`: the "call syscall n"
    /// trampoline slot for idx < 0xF0, else 0.
    static u32 table_default(unsigned idx);
    u32 table_entry(unsigned idx) const;
    void set_table_entry(unsigned idx, u32 v);
    /// Writes the default table and the syscall-handler immediates at
    /// 0x800002F0/0x800002F8 that ps2sdk's kernel-mode stub reads.
    void install_syscall_table();
    u64 gs_imr() const { return gs_imr_; }
    /// Syscalls dispatched through on_syscall (implemented or not).
    u64 syscalls_seen() const { return syscalls_seen_; }
    u64 thread_switches() const { return thread_switches_; }
    u32 threads_created() const { return threads_created_; }

    // --- sif (hle_sif.cpp) ---
    u32 sif_sysreg_mainaddr() const { return sif_sysreg_mainaddr_; }

    // --- lane P ---
    u32 gs_crt_interlace() const { return gs_crt_interlace_; }
    u32 gs_crt_mode() const { return gs_crt_mode_; }
    u32 gs_crt_ffmd() const { return gs_crt_ffmd_; }
    u32 gs_hparam(unsigned i) const { return gs_hparam_[i & 3]; }
    u32 gs_vparam() const { return gs_vparam_; }
    u32 osd_config2() const { return osd_config2_; }
    u32 cpu_timer_handler() const { return cpu_timer_handler_; }
    u32 cpu_timer_compare() const { return cpu_timer_compare_; }
    u32 pgif_handler() const { return pgif_handler_; }
    u32 sbus_handler(unsigned cause) const { return sbus_handlers_[cause & 31]; }
    /// The exception table entry for Cause.ExcCode `code` (1..15), set by
    /// SetVTLBRefillHandler / SetVCommonHandler.
    u32 exception_handler(unsigned code) const { return exc_handlers_[code & 15]; }
    /// SetVInterruptHandler's entry `n` (0..7).
    u32 interrupt_vector_handler(unsigned n) const { return intr_vector_handlers_[n & 7]; }
    /// Forget the lane-P misc records (called from reset()).
    void reset_misc();
    // --- end lane P ---

private:
    friend struct HleKernelAccess;  // tests

    // hle_kernel.cpp
    void sys_setup_thread(EeCore& core);
    void sys_setup_heap(EeCore& core);
    void unimplemented_syscall(s32 number);
    void serialize_threads(Stream& st);  // hle_threads.cpp
    void serialize_calls(Stream& st);    // hle_calls.cpp
    void serialize_misc(Stream& st);     // hle_misc.cpp
    void serialize_sif(Stream& st);      // hle_sif.cpp
    void reset_sif();                    // hle_sif.cpp
    static void on_alarm_event(void* self, u64 param, Cycles now);  // hle_calls.cpp

    // --- lane C --- (hle_calls.cpp)
    /// Enter chain handler `id` of `table` inside the top frame: a0 = cause
    /// (+ a1 = arg, a2 = 0 for the AddIntcHandler2 form), gp = the gp it was
    /// registered with, ra = the kHandlerReturn slot, redirect to fn.
    void enter_handler(EeCore& core, const Handler& h, u32 cause, Site site);
    /// Allocate + link a handler (next: -1 append, 0 prepend, id = before id).
    s32 add_handler(Handler* table, u16* heads, unsigned ncauses, u32 cause, u32 fn, s32 next, u32 arg, bool has_arg,
                    u32 gp);
    /// Unlink + free handler `id` of `cause`; open frames of `chain_kind`
    /// whose cursor is `id` are re-pointed at its predecessor.
    s32 remove_handler(Handler* table, u16* heads, unsigned ncauses, u32 cause, u32 id, FrameKind chain_kind);
    /// Discard abandoned frames above the innermost one of an interrupt kind
    /// and pop it (ResumeIntrDispatch / ResumeT3IntrDispatch, chain end).
    bool pop_interrupt_frame(EeCore& core, Site site);
    s32 set_alarm(EeCore& core, u32 time, u32 callback, u32 common);
    s32 release_alarm(u32 id);
    void fire_alarm(u32 id, Cycles now);
    /// The kernel's INTC dispatcher for one line: acknowledge it, run the
    /// SetVSyncFlag bookkeeping for VBON, start the handler chain.
    void dispatch_intc_line(EeCore& core, unsigned line, Site site);
    /// SetVSyncFlag's default VBON handler work: *flag = 1, *csr = GS CSR,
    /// then the registration is cleared (one write per SetVSyncFlag call).
    void kernel_vsync_bookkeeping();
    /// Scheduler end of the INT0 recognition window (on_interrupt).
    void end_intc_window();
    // --- end lane C ---

    // --- lane T --- (hle_threads.cpp)
    /// The dispatcher proper (ps2tek): run the highest-priority READY
    /// thread, keep the current one if it is RUN and at least as urgent
    /// (a self-suspended current thread is normalised back to RUN here),
    /// else park it at the HEAD of its queue and switch; nothing READY and
    /// the current thread not runnable -> go_idle(). Ignores
    /// dispatch_disable_depth_/frame_depth_: reschedule() is the guarded
    /// entry, this one is for a thread that can no longer run (blocked,
    /// exited).
    void dispatch_now(EeCore& core, Site site);
    /// Every thread slot is free or DORMANT after an exit: nothing can ever
    /// run again, so the program is over (exit port, main_exit_code_).
    void end_program(EeCore& core, Site site);
    /// The value crt0's main thread passed to ExitDeleteThread (ps2sdk's
    /// `_exit` puts main's return value there); reported when the last
    /// thread exits. Reset by boot_main_thread().
    u32 main_exit_code_ = 0;
    // --- end lane T ---

    EeCore* core_ = nullptr;
    Intc* intc_ = nullptr;
    EeBus* bus_ = nullptr;
    u32 boot_argv0_ = 0;
    Sio* sio_ = nullptr;
    EeTimers* timers_ = nullptr;
    EeDmac* dmac_ = nullptr;
    ::ps2::sif::Sif* sif_ = nullptr;
    Scheduler* sched_ = nullptr;

    // threads
    Tcb threads_[kMaxThreads]{};
    u16 ready_head_[kMaxPriorities]{};
    u16 ready_tail_[kMaxPriorities]{};
    Sema semas_[kMaxSemas]{};
    u32 current_ = 0;
    bool dispatch_pending_ = false;
    u32 dispatch_disable_depth_ = 0;
    bool hle_active_ = false;
    u64 thread_switches_ = 0;
    u32 threads_created_ = 0;

    // calls
    Handler intc_handlers_[kMaxHandlers]{};
    Handler dmac_handlers_[kMaxHandlers]{};
    u16 intc_chain_head_[kIntcCauses]{};
    u16 dmac_chain_head_[kDmacCauses]{};
    Alarm alarms_[kMaxAlarms]{};
    Frame frames_[kMaxFrames]{};
    unsigned frame_depth_ = 0;
    u32 vsync_flag_ptr_ = 0;
    u32 vsync_csr_ptr_ = 0;
    /// INT0 recognition latency (hle_calls.cpp on_interrupt): INTC lines
    /// seen pending but not yet dispatched, the cycle the dispatcher may
    /// take them, and the scheduler event that ends the window.
    u32 intc_seen_ = 0;
    Cycles intc_due_ = 0;
    EventId intc_event_{};
    Cycles intc_latency_ = kIntcLatencyCycles;  ///< configuration, not saved

    // misc
    u32 gs_crt_interlace_ = 0, gs_crt_mode_ = 0, gs_crt_ffmd_ = 0;
    u64 gs_imr_ = 0;
    ::ps2::gs::Gs* gs_ = nullptr;
    u32 cpu_timer_handler_ = 0;
    u32 osd_config_ = kOsdConfigDefault;
    u32 osd_config2_ = 0x00010200u;  // Config2Param: format 0, version 2, language 1 (English)

    // sif (hle_sif.cpp): ps2sdk libkernel software registers behind
    // SifSetReg/SifGetReg 0x80000000..0x80000002 - no hardware behind them.
    u32 sif_sysreg_subaddr_ = 0;   // SIF_SYSREG_SUBADDR
    u32 sif_sysreg_mainaddr_ = 0;  // SIF_SYSREG_MAINADDR
    u32 sif_sysreg_rpcinit_ = 0;   // SIF_SYSREG_RPCINIT
    // --- lane P ---
    u32 gs_hparam_[4]{};          // SetGsHParam(a, b, c, d) / GetGsHParam(int*, int*, int*, int*)
    u32 gs_vparam_ = 0;           // SetGsVParam / GetGsVParam
    u32 cpu_timer_compare_ = 0;   // SetCPUTimer
    u32 pgif_handler_ = 0;        // SetPgifHandler
    u32 reset_ee_mask_ = 0;       // ResetEE
    u32 sbus_handlers_[32]{};     // AddSbusIntcHandler(cause, fn) by cause
    u32 exc_handlers_[16]{};          // by ExcCode: SetVTLBRefillHandler / SetVCommonHandler (HLEK v8)
    u32 intr_vector_handlers_[8]{};   // SetVInterruptHandler (HLEK v8)
    // --- end lane P ---

    // boot
    u32 heap_start_ = 0;
    u32 heap_end_ = 0;
    u32 stack_top_ = 0;
    u32 stack_size_ = 0;
    u32 root_func_ = 0;
    u32 thread_args_ = 0;
    u32 thread_gp_ = 0;
    u32 fio_hook_pc_ = 0;
    u64 syscalls_seen_ = 0;

    // exec (configuration, not saved)
    u32 exec_args_addr_ = 0;
    u32 exec_stack_top_ = 0;
    ExecLoadFn exec_load_ = nullptr;
    void* exec_ctx_ = nullptr;
};

}  // namespace ps2::ee
