// IOP HLE kernel (the original spec 4.7; DECISIONS.md #40, step 0b): the
// boot-ROM and IOPRP modules - sysmem, loadcore, intrman, threadman
// (thbase/thsemap/thevent/thmsgbx/thfpool/thvpool/thrdman), sysclib, stdio,
// timrman, vblank, dmacman, heaplib, ioman, modload, loadfile, sifman,
// sifcmd, fileio, cdvdman, cdvdfsv, secrman, eesync, romdrv - in C++. Disc
// modules (IRX) run LLE on the R3000A core and call these libraries through
// import stubs patched to `break 0x80000 | lib<<8 | ordinal`
// (iop_kernel_hook.h). It is the IopKernelHook the Machine attaches.
//
// Layout (one lane per file; this header is frozen at step 0b):
//   lane K (kernel)                          lane R (SIF, RPC, disc services)
//   iop_hle.cpp      registry, trap dispatch,  iop_sif.cpp       sifman + sifcmd exports,
//                    trampolines, harness                       boot handshake, SIF1
//                    stop, boot/reset,                          arrival, system commands,
//                    serialize, missing imports                 IOP reboot: call_sif()
//   iop_threads.cpp  threads, semas, event     iop_rpc.cpp       bind/call/end/rdata, HLE
//                    flags, mbx, pools,                         and LLE servers, the
//                    alarms, DelayThread,                       sceSifRpcLoop continuation
//                    system clock: call_thread()
//   iop_intrman.cpp  intrman, interrupt frames iop_services.cpp  HLE servers (loadfile,
//                    on_interrupt: call_intrman()               iopheap, iopinfo, fileio,
//   iop_sysmem.cpp   sysmem + heaplib                           cdvdfsv) and the ioman,
//   iop_loadcore.cpp loadcore, LLE libraries                    cdvdman, cdvdfsv exports
//   iop_modload.cpp  modload, IRX load/start                    over the disc: call_io()
//   iop_sysclib.cpp  sysclib + guest printf    iop_hle_r.h       RState (lane R's tables)
//   iop_stdio.cpp    stdio
//   iop_misc.cpp     vblank, dmacman, timrman,
//                    secrman, eesync, romdrv
//   iop_hle_k.h      KState (lane K's tables)
//
// Execution model (the M2 EE kernel's, DECISIONS.md #37): every guest call
// the kernel makes is a continuation. Guest code runs either
//   (a) in a thread: an HLE function called from a thread may block it
//       (switch threads: the caller's context is saved and its $v0 written
//       when it resumes), or run a guest function in it on the kernel's
//       behalf (Tcb::cont: a module entry, an RPC server function) with
//       $ra = a trampoline slot whose BREAK hands control back; or
//   (b) in an interrupt frame: intrman / vblank / alarm handlers run on the
//       interrupt stack with the interrupted context saved; the frame pops
//       at its trampoline slot and a deferred dispatch runs once the
//       outermost frame is gone.
// IopCore::step is never re-entered; all state is POD and serializes
// ("IOPK" v2 = header fields + KState + RState).
//
// Calling convention (MIPS o32): args $a0..$a3 then the caller's stack at
// sp+16.., result $v0. An import trap is taken inside the stub (Site
// InInstruction): "return" = $v0 + next_pc = $ra. Before reading arguments
// or saving a context, call IopCore::commit_load() (a load in the caller's
// `jal` delay slot may still be pending).
#pragma once
#include <cstdarg>
#include <span>
#include <string>
#include <string_view>

#include "common/bus.h"
#include "common/memory.h"
#include "common/scheduler.h"
#include "common/types.h"
#include "iop/hle/iop_hle_exports.h"
#include "iop/hle/iop_hle_k.h"
#include "iop/hle/iop_hle_r.h"
#include "iop/iop_core.h"
#include "iop/iop_kernel_hook.h"

namespace ps2 {
class Stream;
}

namespace ps2::disc {
class Iso9660;
}

namespace ps2::sif {
class Sif;
struct Transfer;
}  // namespace ps2::sif

namespace ps2::iop {
class IopIntc;
class IopDmac;
}  // namespace ps2::iop

namespace ps2::iop::hle {

// --- entry sites (the EE kernel's hle_context.h rules, IOP registers) -------------
enum class Site : u8 {
    InInstruction,        // inside IopCore::step (import trap / trampoline break / syscall)
    BetweenInstructions,  // on_interrupt or a scheduler event
};

inline u32 resume_pc(const IopState& s, Site site) {
    if (site == Site::InInstruction) return s.next_pc;
    return s.branch_pending ? s.pc - 4u : s.pc;
}

inline void redirect(IopState& s, u32 pc, Site site) {
    if (site == Site::InInstruction)
        s.next_pc = pc;
    else
        s.pc = pc;
    s.branch_pending = false;
    s.delay_pc = 0;
}

// --- trampoline slots (IopBus::trampoline_addr(slot)) ------------------------------
namespace slot {
inline constexpr u32 kThreadExit = 0x00;     ///< a thread's entry returned -> ExitThread
inline constexpr u32 kModuleEntry = 0x01;    ///< a module's _start returned ($v0 = result)
inline constexpr u32 kIntrHandler = 0x02;    ///< intrman handler returned ($v0)
inline constexpr u32 kVblankHandler = 0x03;  ///< vblank handler returned ($v0)
inline constexpr u32 kAlarmHandler = 0x04;   ///< alarm handler returned ($v0 = next interval)
inline constexpr u32 kRpcFunction = 0x05;    ///< an LLE RPC server function returned ($v0 = reply buffer)
inline constexpr u32 kGuestCall = 0x06;      ///< generic thread-context guest call (Tcb::cont)
inline constexpr u32 kIdle = 0x07;           ///< the idle context's pc
inline constexpr u32 kFirstFree = 0x10;      ///< lanes may define more from here (document them)
inline constexpr u32 kTimerHandler = 0x10;   ///< M6: a timrman timeup/overflow handler returned ($v0)
/// M6 (lane H): an interrupt-context library callback returned - sceCdCallback's
/// completion callback, a sceSifSetDmaIntr / sceSifSendCmdIntr completion
/// function, an IOP RPC client end function, a guest SIF command handler or
/// the SIF1 callback (rint::cb_*, fkind::Callback frames).
inline constexpr u32 kIopCallback = 0x11;
}  // namespace slot

/// Kernel continuations (Tcb cont): what on_trampoline / the dispatcher does
/// when a thread's kernel-initiated guest call returns or it is switched in.
namespace cont {
inline constexpr u8 None = 0;
inline constexpr u8 ModuleEntry = 1;  ///< K: running a module _start; on return module bookkeeping
inline constexpr u8 RpcLoop = 2;      ///< R: parked in sceSifRpcLoop on a queue (cont_arg = queue addr)
inline constexpr u8 RpcExec = 3;      ///< R: running an LLE RPC server function
inline constexpr u8 FirstFree = 0x10; ///< lanes may define more from here (document them)
}  // namespace cont

/// Why a thread waits (thread_block). ReferThreadStatus reports ps2sdk's
/// TSW_* values; the numbering below is ps2sdk's (iop/system/threadman/
/// include/thbase.h TSW_SLEEP 1 .. TSW_FPL 7).
namespace wait {
inline constexpr u8 None = 0;
inline constexpr u8 Sleep = 1;
inline constexpr u8 Delay = 2;
inline constexpr u8 Sema = 3;
inline constexpr u8 EventFlag = 4;
inline constexpr u8 Mbx = 5;
inline constexpr u8 Vpl = 6;
inline constexpr u8 Fpl = 7;
inline constexpr u8 Rpc = 0x10;  ///< HLE-internal: sceSifRpcLoop / sceSifCallRpc (reported as sleep)
}  // namespace wait

class IopHle final : public IopKernelHook {
public:
    // --- IOP RAM layout (HLE-owned; TODO(verify) sizes, DECISIONS) ----------------------
    static constexpr u32 kRamSize = 0x00200000u;
    /// 0x00000000..kHeapBase-1: vectors and HLE-owned buffers; sysmem hands
    /// out kHeapBase..kRamSize-1.
    static constexpr u32 kHeapBase = 0x00020000u;
    static constexpr u32 kIdleStackTop = 0x0000EFF0u;
    static constexpr u32 kIntrStackTop = 0x0000FFF0u;
    /// The SIF command receive buffer (SMCOM), 0x80 bytes (lane R).
    static constexpr u32 kSifRecvBuf = 0x00010000u;
    /// Lane R's HLE server buffers live in [kHleBufBase, kHeapBase).
    static constexpr u32 kHleBufBase = 0x00011000u;

    IopHle() = default;
    IopHle(const IopHle&) = delete;
    IopHle& operator=(const IopHle&) = delete;

    // --- Machine-facing ------------------------------------------------------------------
    void attach(IopCore& core, IopBus& bus, IopMemory& mem, IopIntc& intc, IopDmac& dmac, sif::Sif& sif);
    void bind(Scheduler& sched);
    /// Forget everything; the IOP core is parked idle.
    void reset();
    /// Cold boot without a BIOS: HLE libraries registered, SIF handshake
    /// (sif_boot), IOP idle. Called by Machine::reset after reset().
    void boot();
    void set_disc(const disc::Iso9660* iso) { disc_ = iso; }
    const disc::Iso9660* disc() const { return disc_; }
    /// IOP test harness (Machine::load_irx): load `bytes` and start it. Once
    /// its entry has returned and the IOP has nothing runnable and no timed
    /// kernel work pending, stop the core with StopReason::ExitPort, code 0.
    bool load_irx(std::span<const u8> bytes, const std::string& argv0, std::string* err);
    /// Everything the IOP printed (stdio, Kprintf); echoed on iop.stdout.
    const std::string& stdout_captured() const { return stdout_; }
    /// One line per module load / RPC bind / reboot (the M3 artifact; the
    /// `ps2emu run` summary prints it).
    const std::string& event_log() const { return event_log_; }

    // --- IopKernelHook ------------------------------------------------------------------------
    bool on_syscall(IopCore& core) override;
    bool on_break(IopCore& core, u32 code) override;
    bool on_trampoline(IopCore& core, u32 slot) override;
    bool on_interrupt(IopCore& core) override;
    const char* name() const override { return "iop.hle"; }

    /// "IOPK" v2: header fields, then serialize_k(), then serialize_r().
    void serialize(Stream& st);

    // --- shared helpers (iop_hle.cpp, lane K) ---------------------------------------------
    u32 rd32(u32 addr) const;
    u16 rd16(u32 addr) const;
    u8 rd8(u32 addr) const;
    void wr32(u32 addr, u32 v);
    void wr16(u32 addr, u16 v);
    void wr8(u32 addr, u8 v);
    /// NUL-terminated guest string (at most `max` bytes).
    std::string rd_string(u32 addr, u32 max = 1024) const;
    /// Host pointer to [addr, addr+bytes) of IOP RAM, or empty if out of range.
    std::span<u8> ram_span(u32 addr, u32 bytes);
    /// Argument n (0-based) of the current HLE call: $a0..$a3, then the stack.
    u32 arg(unsigned n) const;
    /// Return from an import trap: $v0 = v, next_pc = $ra.
    void ret(s32 v);
    /// A table entry that is not implemented: counted (Cat::iop_import,
    /// "IMPORT-UNIMPL lib:ord"), logged once, returns -1 to the caller.
    void import_unimpl(Lib lib, u16 ordinal);
    /// Append to stdout_ and echo on LogCh::iop_stdout.
    void print(std::string_view text);
    /// Append a line to event_log_ and LOG(iop_kernel) it.
    void note_event(const char* fmt, ...);

    // --- threads (iop_threads.cpp, lane K) ---------------------------------------------------
    s32 thread_create(u32 attr, u32 entry, s32 prio, u32 stack_size, u32 option, u32 gp);
    /// DORMANT -> READY with $a0 = arg; may preempt the caller.
    s32 thread_start(u32 id, u32 arg, Site site);
    u32 current_thread() const;
    /// Block the current thread (WAIT, `wait_type`/`wait_id` per KState) and
    /// switch away; `result` becomes its $v0 unless the waker overrides it.
    void thread_block(u8 wait_type, u32 wait_id, Site site);
    /// WAIT -> READY with $v0 = result; `from_intr` defers the dispatch to
    /// the end of the interrupt frame (i-variant semantics).
    void thread_release(u32 id, s32 result, bool from_intr);
    /// Run the scheduler now, or mark it pending inside a frame / while
    /// dispatch is disabled.
    void reschedule(Site site);
    /// Run guest fn(a[0..3]) in thread `id` on the kernel's behalf with
    /// $ra = trampoline(ret_slot); `cont` + cont_arg tell on_trampoline what
    /// to do when it returns. `id` must be the current thread or READY.
    void thread_guest_call(u32 id, u32 fn, const u32 (&a)[4], u8 cont, u32 cont_arg, u32 ret_slot, Site site);
    /// Create + start an HLE-owned thread whose first act is guest call
    /// fn(a0, a1) with continuation `cont`. Returns the thread id (< 0 on
    /// failure).
    s32 spawn_guest_call(u32 fn, u32 a0, u32 a1, u32 gp, s32 prio, u8 cont, u32 cont_arg, Site site);
    void thread_exit_current(Site site);

    // --- memory (iop_sysmem.cpp, lane K) -----------------------------------------------------
    /// AllocSysMemory(mode, size, addr): 0 on failure.
    u32 mem_alloc(u32 size, u32 mode = 0, u32 addr = 0);
    s32 mem_free(u32 addr);

    // --- modules (iop_modload.cpp, lane K) ---------------------------------------------------
    /// Load an IRX image (host bytes), link it and start its entry in a new
    /// thread. When the entry returns, K records the module and, if
    /// `rpc_token` != 0, calls rpc_module_done(rpc_token, id, result) (R).
    /// Returns the module id (< 0 on a load failure; err set).
    s32 module_load_start(std::span<const u8> image, const std::string& path, const std::string& args, u32 rpc_token,
                          Site site, std::string* err);
    /// The module list for `ps2emu run`: "name ver base size lle|hle result".
    std::string module_summary() const;

    // --- library registry (iop_loadcore.cpp, lane K) -----------------------------------------
    /// Resolver for irx_link: HLE lib -> break trap, registered LLE lib -> j,
    /// otherwise a missing-import trap (counted Cat::iop_import).
    u32 resolve_import(const std::string& lib, u16 version, u16 ordinal, u32 stub);

    // --- SIF / RPC (iop_sif.cpp, iop_rpc.cpp, iop_services.cpp, lane R) ----------------------
    /// SMCOM/SMFLG handshake at boot and after a reboot.
    void sif_boot();
    /// sif::Sif IopSink target: a SIF1 transfer with INT_O landed. Queues it
    /// and raises the IOP-side interrupt so it is processed in interrupt
    /// context at the next point the IOP accepts interrupts.
    void sif1_arrived(const sif::Transfer& t);
    /// on_interrupt calls this first; true if it consumed the interrupt.
    bool sif_interrupt(Site site);
    /// slot::kRpcFunction returned in thread `thread`.
    void rpc_function_returned(u32 thread, Site site);
    /// A thread parked in sceSifRpcLoop (Cont RpcLoop) is switched in.
    void rpc_loop_resume(u32 thread, Site site);
    /// The loadfile reply once a module started via the RPC finished its entry.
    void rpc_module_done(u32 token, s32 module_id, s32 result);
    /// EventKind::IopKernel work items owned by R (reboot, CD reads, ...).
    void r_timed(u32 kind, u32 index);

    // --- timed kernel work (iop_threads.cpp owns the EventKind::IopKernel dispatch) ----------
    /// param = (kind << 32) | index; kinds < 0x100 are K's, >= 0x100 go to r_timed().
    EventId schedule_timed(u32 kind, u32 index, Cycles at);

    // --- per-library dispatch (return false = not implemented -> import_unimpl) ---------------
    bool call_thread(Lib lib, u16 ord, Site site);  // K: thbase thsemap thevent thmsgbx thfpool thvpool thrdman
    bool call_intrman(u16 ord, Site site);          // K
    bool call_sysmem(Lib lib, u16 ord, Site site);  // K: sysmem heaplib
    bool call_loadcore(u16 ord, Site site);         // K
    bool call_modload(u16 ord, Site site);          // K
    bool call_sysclib(u16 ord, Site site);          // K
    bool call_stdio(u16 ord, Site site);            // K
    bool call_misc(Lib lib, u16 ord, Site site);    // K: vblank dmacman timrman secrman eesync romdrv
    bool call_sif(Lib lib, u16 ord, Site site);     // R: sifman sifcmd
    bool call_io(Lib lib, u16 ord, Site site);      // R: ioman cdvdman cdvdfsv

    // --- per-lane serialization ---------------------------------------------------------------
    void serialize_k(Stream& st);  // iop_hle.cpp (K)
    void serialize_r(Stream& st);  // iop_sif.cpp (R)
    void reset_r();                // iop_sif.cpp (R), called from reset()

    // --- state (public for tests; mutate only through the seams) -----------------------------
    IopCore* core_ = nullptr;
    IopBus* bus_ = nullptr;
    IopMemory* mem_ = nullptr;
    IopIntc* intc_ = nullptr;
    IopDmac* dmac_ = nullptr;
    sif::Sif* sif_ = nullptr;
    Scheduler* sched_ = nullptr;
    const disc::Iso9660* disc_ = nullptr;
    std::string stdout_;
    std::string event_log_;
    KState k;  ///< lane K's tables (iop_hle_k.h)
    RState r;  ///< lane R's tables (iop_hle_r.h)
};

}  // namespace ps2::iop::hle
