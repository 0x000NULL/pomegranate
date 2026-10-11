// Lane K's state for the IOP HLE kernel (iop_hle.h): threads, ready queues,
// semaphores, event flags, message boxes, pools, alarms, interrupt handlers
// and frames, vblank handlers, the sysmem block list, the module list, LLE
// libraries and missing imports.
//
// Everything here is POD with fixed capacities and no pointers, so the whole
// KState serializes as one validated blob (IopHle::serialize_k). Rules:
//   - never assign a temporary over a table entry (padding would carry
//     indeterminate bytes into the save): use kzero(entry);
//   - every index stored here is validated on load (kstate_valid()).
//
// Handles (guest-visible ids of kernel objects): (type << 16) | (slot << 8) |
// gen, gen 1..255 bumped on every reuse of a slot, so a stale id never names
// a new object (ps2autotests "delete after delete", "invalid thread id").
// Thread id 0 in a guest call is TH_SELF; the seams in iop_hle.h take and
// return these handles (current_thread() == 0 means the idle context).
#pragma once
#include <cstring>
#include <type_traits>

#include "common/scheduler.h"
#include "common/types.h"

namespace ps2::iop::hle {

namespace kcfg {
inline constexpr unsigned kMaxThreads = 128;   ///< slot 0 = the idle context
inline constexpr unsigned kMaxPrio = 128;      ///< guest priorities 1..126
inline constexpr unsigned kMaxSemas = 128;
inline constexpr unsigned kMaxEvfs = 64;
inline constexpr unsigned kMaxMbxs = 64;
inline constexpr unsigned kMaxVpls = 32;
inline constexpr unsigned kMaxFpls = 32;
inline constexpr unsigned kMaxAlarms = 64;
inline constexpr unsigned kMaxFrames = 4;
inline constexpr unsigned kIntrSlots = 0x30;   ///< intrman table (lines 0..0x2D, SW1/SW2 at 0x2E/0x2F)
inline constexpr unsigned kVblankItems = 16;   ///< ps2sdk vblank: 16 list items
inline constexpr unsigned kMemBlocks = 256;
inline constexpr unsigned kModules = 48;
inline constexpr unsigned kLleLibs = 64;
inline constexpr unsigned kMissing = 256;
inline constexpr unsigned kLineBuf = 256;
inline constexpr u16 kNoLink = 0xFFFF;
}  // namespace kcfg

/// Handle types.
namespace htype {
inline constexpr u32 Thread = 1, Sema = 2, Evf = 3, Mbx = 4, Vpl = 5, Fpl = 6;
}

/// Thread status (ps2sdk thbase.h THS_*; hardware rows kernel/iop/thread/stat).
namespace ths {
inline constexpr u8 RUN = 0x01, READY = 0x02, WAIT = 0x04, SUSPEND = 0x08, WAITSUSPEND = 0x0C, DORMANT = 0x10;
}

/// The register file the kernel saves per thread / per interrupt frame.
struct IopContext {
    u32 gpr[32];
    u32 hi, lo;
    u32 pc;     ///< resume pc
    u32 sr;     ///< COP0 Status
    u32 ictrl;  ///< INTC I_CTRL (per-context in the real kernel's regctx)
};

struct Tcb {
    u8 used, status, wait_type, gen;
    u8 hle_owned;   ///< spawned by the kernel: its return deletes it
    u8 cont;        ///< cont:: of the running guest-call chain (None if none)
    u8 in_call;     ///< `outer` holds the context to resume once the chain ends
    u8 cont_block;  ///< blocked from inside a continuation (ctx = outer)
    u8 wait_mode;   ///< WaitEventFlag mode
    u8 pad0[3];
    s16 prio, init_prio;
    u16 q_prev, q_next;  ///< ready queue or wait list links (one list at a time)
    u32 wait_id;         ///< handle waited on (sema/evf/mbx/vpl/fpl), alarm slot (delay), queue (rpc)
    u32 wait_arg;        ///< WaitEventFlag resbits*, ReceiveMbx msgvar*, AllocateVpl size, StartModule result*
    u32 wait_bits;       ///< WaitEventFlag pattern
    u32 wakeup_count;
    u32 entry, stack, stack_size, gp, attr, option;
    u32 cont_arg;
    u32 call_seq;        ///< bumped by every thread_guest_call (continuation bookkeeping)
    IopContext ctx;      ///< saved registers while not running
    IopContext outer;    ///< the context a guest-call chain returns to
};

struct WaitList {
    u16 head, tail;
    s32 count;
};

struct Sema {
    u8 used, gen, pad[2];
    u32 attr, option;
    s32 count, max, init;
    WaitList w;
};

struct EventFlag {
    u8 used, gen, pad[2];
    u32 attr, option, bits, init_bits;
    WaitList w;
};

struct Mbx {
    u8 used, gen, pad[2];
    u32 attr, option;
    s32 msg_count;
    u32 newest;  ///< guest address of the newest message (circular list; newest->next = oldest)
    WaitList w;
};

struct Vpl {
    u8 used, gen, pad[2];
    u32 attr, option;
    u32 heap;       ///< heaplib heap (guest address, 0 = CreateHeap failed)
    s32 free_size;  ///< HeapTotalFreeSize right after creation (ReferVplStatus.size)
    WaitList w;
};

struct Fpl {
    u8 used, gen, pad[2];
    u32 attr, option;
    u32 mem, free_tail;  ///< block memory; circular free list (tail pointer, guest)
    u32 free_blocks, block_size, blocks, mem_size;
    WaitList w;
};

/// Alarm kinds (Alarm::kind).
namespace akind {
inline constexpr u8 User = 1;   ///< SetAlarm(clock, handler, arg)
inline constexpr u8 Delay = 2;  ///< DelayThread: wakes `thread` (handler/arg = the thread's handle)
}

struct Alarm {
    u8 used, kind, pad[2];
    u16 thread;   ///< Delay: thread slot
    u16 pad1;
    u32 handler, arg;
    s64 target;   ///< absolute time in EE cycles
    EventId ev;  ///< 8 bytes: the struct is 32, no padding (KState is saved and hashed raw)
};

/// Interrupt handler table entry (intrman). `internal` marks a handler the
/// HLE kernel itself owns (vblank's lines 0/11, intrman's DMA dispatcher on
/// line 3); ReleaseIntrHandler drops those exactly like a guest handler.
namespace ihle {
inline constexpr u8 None = 0, VblankStart = 1, VblankEnd = 2, Dma = 3;
inline constexpr u8 Timer = 4;  ///< timrman's hardware-timer handler (M6; iop_intrman.cpp)
}
struct IntrSlot {
    u32 handler;  ///< guest function (0 = none)
    u32 arg;
    u8 mode, internal, pad[2];
};

struct VblankItem {
    u8 used, native, list, pad;  ///< native: the vblank module's own base handler
    s32 prio;
    u32 handler, arg;
    u16 next;  ///< next item in its list (kNoLink = end)
    u16 pad1;
};

/// Frame kinds (Frame::kind).
namespace fkind {
inline constexpr u8 None = 0;
inline constexpr u8 Intr = 1;    ///< intrman handler for INTC line `line`
inline constexpr u8 Dma = 2;     ///< DMA sub-line handler (cursor = sub-line index 0..12)
inline constexpr u8 Vblank = 3;  ///< vblank handler list `line` (0 start / 1 end); cursor = item
inline constexpr u8 Alarm = 4;   ///< alarm handler; cursor = alarm slot
inline constexpr u8 Timer = 5;   ///< timrman timer handlers; cursor = timer index, aux = ctrl | phase<<16 | stop<<24
inline constexpr u8 Callback = 6;  ///< M6: lane R's queued library callbacks (rint::cb_deliver), one after another
}

struct Frame {
    u8 kind, line, pad[2];
    u16 cursor, pad1;
    u32 aux;         ///< Dma: remaining sub-line bits; Vblank: next item
    u32 sp_base;     ///< the handler stack pointer of this frame
    IopContext saved;
};

/// timrman's per-timer handler state beyond the allocation table (ps2sdk
/// timrman.c struct Timer: mode, ctrl_config, timeup/overflow flags,
/// compare value, handlers and their common arguments).
struct HwTimerRun {
    u32 mode;         ///< running mode word (0 = stopped)
    u32 ctrl_config;  ///< SetupHardTimer's mode | 0x80000000
    u32 up_flags, ovf_flags;
    u32 compare;
    u32 up_fn, up_arg, ovf_fn, ovf_arg;
};

struct MemBlock {
    u32 addr, size;
    u8 used, pad[3];
};

/// Module states.
namespace mstate {
inline constexpr u8 Free = 0, Loaded = 1, Starting = 2, Resident = 3, Unloaded = 4, Hle = 5;
}
struct Module {
    u8 used, state, lle, pad;
    u16 version, pad1;
    char name[56];
    u32 id, base, mem_size, entry, gp, text_size, data_size, bss_size;
    s32 result;
    u32 rpc_token;
    u32 argv_block;
    u32 waiter;      ///< StartModule caller (thread handle), 0 if none
    u32 result_ptr;  ///< StartModule result* (0 = none)
};

struct LleLib {
    u8 used, pad[3];
    char name[12];
    u16 version, pad1;
    u32 table;  ///< address of the export table's magic word
    u32 count;  ///< function pointers
};

struct MissingImport {
    char lib[12];
    u16 version, ordinal;
    u8 logged, pad[3];
};

struct KState {
    // --- threads -------------------------------------------------------------
    Tcb threads[kcfg::kMaxThreads];
    u16 ready_head[kcfg::kMaxPrio];
    u16 ready_tail[kcfg::kMaxPrio];
    u32 current;           ///< running thread SLOT (0 = the idle context)
    u8 dispatch_pending;
    u8 in_cont;            ///< a continuation (on_trampoline) is running
    u8 harness;            ///< load_irx harness mode
    u8 booted;
    u8 site_now;           ///< Site of the hook being serviced (ret() redirect rule)
    u8 cont_now;           ///< cont:: of the continuation being run (in_cont)
    u16 call_id;           ///< lib << 8 | ordinal of the import being serviced (0xFFFF none)
    u32 harness_module;    ///< module slot + 1
    u32 thread_switches;
    u32 last_gp;           ///< gp of the last module started (interrupts from idle)
    u32 system_status_evf; ///< GetSystemStatusFlag
    u32 vblank_evf;        ///< vblank module's event flag
    u32 vblank_count;
    // --- sync objects --------------------------------------------------------
    Sema semas[kcfg::kMaxSemas];
    EventFlag evfs[kcfg::kMaxEvfs];
    Mbx mbxs[kcfg::kMaxMbxs];
    Vpl vpls[kcfg::kMaxVpls];
    Fpl fpls[kcfg::kMaxFpls];
    u32 pad_alarms;  ///< the 4 bytes before the 8-aligned alarms, named (they were padding)
    Alarm alarms[kcfg::kMaxAlarms];
    // --- interrupts ------------------------------------------------------------
    IntrSlot intr[kcfg::kIntrSlots];
    Frame frames[kcfg::kMaxFrames];
    u32 frame_depth;
    VblankItem vblank[kcfg::kVblankItems];
    u16 vblank_head[2];
    u32 dmac2_handler_mask;
    u32 dispatch_mask;         ///< Enable/DisableDispatchIntr (INTC lines)
    // --- sysmem --------------------------------------------------------------------
    MemBlock blocks[kcfg::kMemBlocks];
    u32 nblocks;
    // --- modules / libraries ------------------------------------------------------
    Module modules[kcfg::kModules];
    u32 next_module_id;
    LleLib libs[kcfg::kLleLibs];
    MissingImport missing[kcfg::kMissing];
    u32 nmissing;
    u32 unimpl_logged[32][8];  ///< IMPORT-UNIMPL logged once per (lib, ordinal)
    // --- misc ------------------------------------------------------------------------
    u32 boot_mode[4];          ///< RegisterBootMode storage (QueryBootMode)
    u32 kelf_path_cb;          ///< SetCheckKelfPathCallback
    u32 secr_mc_command, secr_mc_devid;
    u32 reboot_lib_mode;       ///< SetRebootTimeLibraryHandlingMode
    u8 timer_users[6];
    u8 pad_t[2];
    u32 timer_mode[6];         ///< timrman SetTimerMode shadow (GetTimerMode)
    HwTimerRun timer_run[6];   ///< M6: handler timers (SetupHardTimer & co.)
    u32 strtok_ptr;            ///< sysclib strtok state
    u32 tab_col;               ///< stdio fdputc tab-stop column
    u32 line_len;
    char line[kcfg::kLineBuf]; ///< stdout echo line buffer
};

static_assert(std::is_trivially_copyable_v<KState>);
static_assert(std::has_unique_object_representations_v<KState>);  // no padding bytes to differ

/// Zero a POD table entry (padding included).
template <class T>
inline void kzero(T& v) {
    static_assert(std::is_trivially_copyable_v<T>);
    std::memset(static_cast<void*>(&v), 0, sizeof v);
}

}  // namespace ps2::iop::hle
