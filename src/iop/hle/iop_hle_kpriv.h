// Lane K's internal helpers shared between its files (not part of the
// frozen iop_hle.h surface; lane R never includes this). Free functions over
// IopHle so the frozen class needs no new members.
#pragma once
#include <string>
#include <string_view>

#include "iop/hle/iop_hle.h"

namespace ps2::iop::hle::kint {

// --- kernel error codes (ps2sdk kerr.h) --------------------------------------------
namespace ke {
inline constexpr s32 OK = 0, ERROR = -1, ILLEGAL_CONTEXT = -100, ILLEGAL_INTRCODE = -101, CPUDI = -102,
                     INTRDISABLE = -103, FOUND_HANDLER = -104, NOTFOUND_HANDLER = -105, NO_TIMER = -150,
                     ILLEGAL_TIMERID = -151, LINKERR = -200, ILLEGAL_OBJECT = -201, UNKNOWN_MODULE = -202,
                     NOFILE = -203, FILEERR = -204, MEMINUSE = -205, ALREADY_STARTED = -206, NOT_STARTED = -207,
                     LIBRARY_FOUND = -212, LIBRARY_NOTFOUND = -213, ILLEGAL_LIBRARY = -214, NO_MEMORY = -400,
                     ILLEGAL_ATTR = -401, ILLEGAL_ENTRY = -402, ILLEGAL_PRIORITY = -403,
                     ILLEGAL_STACK_SIZE = -404, ILLEGAL_MODE = -405, ILLEGAL_THID = -406, UNKNOWN_THID = -407,
                     UNKNOWN_SEMID = -408, UNKNOWN_EVFID = -409, UNKNOWN_MBXID = -410, UNKNOWN_VPLID = -411,
                     UNKNOWN_FPLID = -412, DORMANT = -413, NOT_DORMANT = -414, NOT_SUSPEND = -415,
                     NOT_WAIT = -416, CAN_NOT_WAIT = -417, RELEASE_WAIT = -418, SEMA_ZERO = -419,
                     SEMA_OVF = -420, EVF_COND = -421, EVF_MULTI = -422, EVF_ILPAT = -423, MBOX_NOMSG = -424,
                     WAIT_DELETE = -425, ILLEGAL_MEMBLOCK = -426, ILLEGAL_MEMSIZE = -427, ILLEGAL_SIZE = -432;
}

// --- registers -----------------------------------------------------------------------
inline constexpr unsigned kV0 = 2, kV1 = 3, kA0 = 4, kGp = 28, kSp = 29, kFp = 30, kRa = 31;
/// COP0 Status of a running thread / the idle context: IEc | IM2 (the real
/// kernel saves 0x404 and its RFE shifts IEp into IEc).
inline constexpr u32 kThreadSr = 0x401u;
/// Stack used by a module entry thread (TODO(verify): modload runs the entry
/// in its caller's thread on hardware; the harness has no caller).
inline constexpr u32 kModuleStack = 0x4000u;
inline constexpr s32 kModulePrio = 8;  // hardware row kernel/iop/thread/stat: "init prio: 08"
/// HLE-owned low memory (below IopHle::kSifRecvBuf, above the stacks' reach).
inline constexpr u32 kCtypeTable = 0x0000D000u;  ///< 256-byte look_ctype_table table

// --- handles ----------------------------------------------------------------------------
inline u32 make_handle(u32 type, u32 slot, u32 gen) { return (type << 16) | (slot << 8) | (gen & 0xFFu); }
/// Slot of `h` if it is a live object of `type` with generation `gen_of(slot)`, else -1.
template <class GenOf>
inline s32 handle_slot(u32 h, u32 type, unsigned count, GenOf gen_of) {
    if ((h >> 16) != type) return -1;
    const u32 slot = (h >> 8) & 0xFFu;
    if (slot >= count) return -1;
    const s32 g = gen_of(slot);
    if (g < 0 || static_cast<u32>(g) != (h & 0xFFu)) return -1;
    return static_cast<s32>(slot);
}
inline u8 next_gen(u8 g) { return static_cast<u8>(g == 0xFF ? 1 : g + 1); }

// --- contexts (iop_hle.cpp) --------------------------------------------------------------
void ctx_save(IopHle& h, IopContext& c, Site site);
void ctx_restore(IopHle& h, const IopContext& c, Site site);
bool in_intr(const IopHle& h);
/// Current time in EE cycles.
Cycles now(const IopHle& h);

// --- threads (iop_threads.cpp) -------------------------------------------------------------
s32 thread_slot(const IopHle& h, u32 handle);
u32 thread_handle(const IopHle& h, u32 slot);
void make_ready_back(IopHle& h, u32 slot);
/// The scheduler proper (ignores the frame/dispatch guards).
void dispatch_now(IopHle& h, Site site);
/// Park the IOP (idle context), or stop the harness when it is done.
void go_idle(IopHle& h, Site site);
/// Harness: entry returned, nothing runnable, no timed work -> stop.
void harness_check(IopHle& h);
/// Exit the current thread (DORMANT, or deleted if `del`), then dispatch.
void exit_current(IopHle& h, Site site, bool del);
/// Switch-in hook: continuation of a thread that blocked in a continuation.
void on_switched_in(IopHle& h, Site site);
/// Wake a thread that waits (any list), $v0 = result; READY at the back.
void wake(IopHle& h, u32 slot, s32 result);
/// Remove a waiting thread from its wait list (no status change).
void unlink_wait(IopHle& h, u32 slot);
/// A guest-call chain returned through `slot` in the current thread.
bool guest_call_returned(IopHle& h, u32 slot, Site site);
/// Event flag set from inside the kernel (vblank): iSetEventFlag semantics.
void evf_set_internal(IopHle& h, u32 evf_handle, u32 bits);
void evf_clear_internal(IopHle& h, u32 evf_handle, u32 bits);
s32 evf_create_internal(IopHle& h, u32 attr, u32 bits);
/// WaitEventFlag for the current thread (returns through ret(); may block).
void evf_wait(IopHle& h, u32 evf_handle, u32 bits, u32 mode, u32 resbits, Site site);
/// EventKind::IopKernel K work.
void timed_event(IopHle& h, u32 kind, u32 index, Site site);
/// Internal timed-work kinds (< 0x100).
namespace tkind {
inline constexpr u32 Alarm = 1;
}
bool alarms_pending(const IopHle& h);
/// The alarm handler of the top frame returned ($v0 = next interval).
bool alarm_frame_returned(IopHle& h, u32 index, u32 v0);
void serialize_threads_fixup(IopHle& h);

// --- interrupts (iop_intrman.cpp) ---------------------------------------------------------
/// Push an interrupt frame (saves the context, IEc off, interrupt stack).
Frame* push_frame(IopHle& h, u8 kind, Site site);
/// Pop the innermost frame (restore) and run the deferred dispatch.
void pop_frame(IopHle& h, Site site);
/// Enter guest fn(a0, a1) inside the top frame, returning to `ret_slot`.
void frame_call(IopHle& h, u32 fn, u32 a0, u32 a1, u32 ret_slot, Site site);
bool frame_returned(IopHle& h, u32 slot, Site site);
bool intr_dispatch(IopHle& h, Site site);
void intr_boot(IopHle& h);
/// vblank library (ps2sdk vblank.c): register/release a handler of list
/// 0 (VBLANK start) or 1 (end); KE_* results.
s32 vblank_register(IopHle& h, u32 list, s32 prio, u32 handler, u32 arg, bool native);
s32 vblank_release(IopHle& h, u32 list, u32 handler);
/// CpuInvokeInKmode's continuation kind (lane K, >= cont::FirstFree).
inline constexpr u8 kContInvoke = cont::FirstFree;

// --- sysmem / heaplib (iop_sysmem.cpp) --------------------------------------------------------
void mem_boot(IopHle& h);
u32 mem_block_size(const IopHle& h, u32 addr);  ///< QueryBlockSize (0 if not a block start)
u32 heap_create(IopHle& h, s32 size, u32 flag);
void heap_delete(IopHle& h, u32 heap);
u32 heap_alloc(IopHle& h, u32 heap, u32 nbytes);
s32 heap_free(IopHle& h, u32 heap, u32 ptr);
s32 heap_total_free(IopHle& h, u32 heap);

// --- modules (iop_modload.cpp / iop_loadcore.cpp) ----------------------------------------------
/// The module entry of the current thread returned with `result`.
void module_entry_returned(IopHle& h, u32 module_slot, s32 result, Site site);
void modules_boot(IopHle& h);

// --- printf (iop_sysclib.cpp) -------------------------------------------------------------------
/// Argument source for the guest formatter: o32 argument words starting at
/// argument index `first` of the current call ($a0..$a3, then the stack), or
/// consecutive words at guest address `va` (a va_list) when va != 0.
struct VaSource {
    const IopHle* h = nullptr;
    unsigned next = 0;
    u32 va = 0;
    u32 word();
    u64 dword();
};
std::string guest_format(const IopHle& h, u32 fmt_addr, VaSource& args);

// --- stdout echo (iop_hle.cpp) -------------------------------------------------------------------
void flush_line(IopHle& h);

}  // namespace ps2::iop::hle::kint
