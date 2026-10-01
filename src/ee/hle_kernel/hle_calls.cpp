// Calling guest code from HLE (lane C): frames, interrupt delivery and the
// INTC/DMAC handler chains, alarms, SetSyscall overrides, GetEntryAddress,
// ResumeIntrDispatch, SetVSyncFlag.
//
// Every guest call is a continuation: push a Frame, redirect the core, and
// return to the core loop; the guest comes back through a trampoline slot
// (hle_slots.h) or a syscall that pops the frame. Nothing here re-enters
// EeCore::step.
//
// Ground truth: ps2autotests kernel/ee/interrupt/intc_order.expected (chain
// order for next = -1/0/id, cancel rule, AddIntcHandler2 arg), ps2sdk
// ee/kernel/src/{alarm.c, srcfile/src/{alarm.c,dispatch.s,srcfile.c},
// eenull/src/eenull.s} (Sony's alarm patch: SetSyscall 0x12C/0x08, the
// user-mode callback dispatcher at 0x00082000 with sp = 0x00081FC0 and the
// `syscall -8` return), ps2sdk kernel.h (signatures, ExitHandler = sync;ei).
#include <cstring>

#include "common/bus.h"
#include "common/counters.h"
#include "common/log.h"
#include "common/sync_probe.h"
#include "common/savestate.h"
#include "ee/ee_core.h"
#include "ee/ee_dmac.h"
#include "ee/ee_intc.h"
#include "ee/ee_interp.h"
#include "ee/ee_regs.h"
#include "ee/ee_timers.h"
#include "ee/hle_kernel/hle_kernel.h"
#include "ee/hle_kernel/hle_slots.h"
#include "gs/gs.h"

namespace ps2::ee {

namespace {

namespace nr {
constexpr s32 kResumeIntrDispatch = 0x05;
constexpr s32 kResumeT3IntrDispatch = 0x08;
constexpr s32 kAddIntcHandler = 0x10;
constexpr s32 kRemoveIntcHandler = 0x11;
constexpr s32 kAddDmacHandler = 0x12;
constexpr s32 kRemoveDmacHandler = 0x13;
constexpr s32 kEnableIntc = 0x14;
constexpr s32 kDisableIntc = 0x15;
constexpr s32 kEnableDmac = 0x16;
constexpr s32 kDisableDmac = 0x17;
constexpr s32 kSetAlarmInternal = 0x18;
constexpr s32 kReleaseAlarmInternal = 0x19;
constexpr s32 kIEnableIntc = 0x1A;
constexpr s32 kIDisableIntc = 0x1B;
constexpr s32 kIEnableDmac = 0x1C;
constexpr s32 kIDisableDmac = 0x1D;
constexpr s32 kISetAlarmInternal = 0x1E;
constexpr s32 kIReleaseAlarmInternal = 0x1F;
constexpr s32 kGetEntryAddress = 0x5B;
constexpr s32 kEnableIntcHandler = 0x5C;
constexpr s32 kDisableIntcHandler = 0x5D;
constexpr s32 kEnableDmacHandler = 0x5E;
constexpr s32 kDisableDmacHandler = 0x5F;
constexpr s32 kSetVSyncFlag = 0x73;
constexpr s32 kSetSyscall = 0x74;
constexpr s32 kSetAlarm = 0xFC;
constexpr s32 kISetAlarm = 0xFD;
constexpr s32 kReleaseAlarm = 0xFE;
constexpr s32 kIReleaseAlarm = 0xFF;
}  // namespace nr

constexpr u32 kGp = 28;
/// SetSyscall numbers 0x120 + cause replace the kernel's own INTC handler
/// for that cause (only 0x12C, T3 / alarms, is documented: ps2sdk
/// srcfile.c "Overwrites INTC 12 handler"; the formula is a TODO(verify)
/// generalisation).
constexpr s32 kKernelIntcBase = 0x120;
/// A fired alarm whose callback cannot run yet (Status has interrupts
/// disabled: the hardware T3 interrupt would stay pending) is retried this
/// many cycles later. Deterministic; alarms are rare.
constexpr Cycles kAlarmDeferCycles = 128;
/// INT0 recognition latency (HleKernel::kIntcLatencyCycles): EE cycles
/// between the dispatcher first seeing an INTC line pending (and
/// deliverable) and taking it. Guest code keeps running in the window, so a
/// loop polling I_STAT for that line sees the bit before the kernel's
/// dispatcher acknowledges it. A libgraph-style vsync wait polls I_STAT.VBON
/// with interrupts enabled while the program keeps an enabled
/// AddIntcHandler(VBON) chain installed (GTA III/VC/SA and Bully do:
/// BLOCKERS B3): on hardware the poll's I_STAT load can complete before
/// INT0 is taken; with zero latency the kernel acknowledges every VBON first
/// and the poll never exits. TODO(verify): the real latency; it only has to
/// exceed one poll-loop iteration (7-8 instructions in those games).
/// on_alarm_event param marking the end of an INT0 latency window (alarm
/// ids are < kMaxAlarms).
constexpr u64 kIntcLatencyParam = 0x100;

inline u32 arg(const EeCore& c, unsigned n) { return c.s.gpr[mips::kA0 + n].w[0]; }
inline void ret(EeCore& c, s32 v) { interp::set_gpr32(c, mips::kV0, static_cast<u32>(v)); }
inline u32 magnitude(s32 n) { return n < 0 ? static_cast<u32>(-(static_cast<s64>(n))) : static_cast<u32>(n); }

bool is_interrupt_kind(HleKernel::FrameKind k) {
    return k == HleKernel::FrameKind::IntcChain || k == HleKernel::FrameKind::DmacChain ||
           k == HleKernel::FrameKind::KernelHandler || k == HleKernel::FrameKind::AlarmCb;
}

const char* kind_name(HleKernel::FrameKind k) {
    switch (k) {
        case HleKernel::FrameKind::None: return "none";
        case HleKernel::FrameKind::IntcChain: return "intc chain";
        case HleKernel::FrameKind::DmacChain: return "dmac chain";
        case HleKernel::FrameKind::KernelHandler: return "kernel handler";
        case HleKernel::FrameKind::AlarmCb: return "alarm callback";
        case HleKernel::FrameKind::SyscallOverride: return "syscall override";
        case HleKernel::FrameKind::EntryCall: return "entry call";
    }
    return "?";
}

/// The first enabled handler after `from` in a chain (`from == kNoLink`:
/// from the head). Bounded by the table size so a corrupt link never spins.
u16 next_enabled(const HleKernel::Handler* table, u16 head, u16 from) {
    u16 i = from == HleKernel::kNoLink ? head : table[from & (HleKernel::kMaxHandlers - 1)].next;
    for (unsigned guard = 0; i != HleKernel::kNoLink && guard < HleKernel::kMaxHandlers; ++guard) {
        const HleKernel::Handler& h = table[i & (HleKernel::kMaxHandlers - 1)];
        if (h.used && h.enabled) return static_cast<u16>(i & (HleKernel::kMaxHandlers - 1));
        i = h.next;
    }
    return HleKernel::kNoLink;
}

}  // namespace

bool HleKernel::intc_has_handler(unsigned cause) const {
    for (const auto& h : intc_handlers_)
        if (h.used && h.cause == cause) return true;
    return false;
}

// --- frames ------------------------------------------------------------------------------

HleKernel::Frame* HleKernel::push_frame(EeCore& core, FrameKind kind, Site site) {
    if (frame_depth_ >= kMaxFrames) {
        LOG(ee_kernel, "frame push (%s) at depth %u: overflow", kind_name(kind), frame_depth_);
        core.fatal("interrupt frame overflow");
        return nullptr;
    }
    // Is an interrupt-kind frame already open? Then the kernel stack is in
    // use and a nested handler continues below the current sp.
    bool nested = false;
    for (unsigned i = 0; i < frame_depth_; ++i)
        if (is_interrupt_kind(frames_[i].kind)) nested = true;
    Frame& f = frames_[frame_depth_++];
    f = Frame{};
    f.kind = kind;
    EeState& s = core.s;
    if (is_interrupt_kind(kind)) {
        f.saved.save(s, site);
        f.has_saved = 1;
        f.saved_status = s.cop0.r[cop0::STATUS];
        // Handlers are entered with EIE = 0 (ExitHandler()'s `ei` sets it
        // again), and the pop restores Status exactly. INTC/DMAC chains and
        // kernel-handler overrides also run with EXL = 1: the kernel calls
        // them from inside its interrupt exception and only its closing
        // ERET clears EXL, so a handler's `ei` (ps2sdk ExitHandler = sync;
        // ei, often issued well before the handler returns) sets EIE but
        // cannot let another interrupt in before the frame pops (ps2tek
        // "Status": an interrupt needs IE && EIE && !EXL && !ERL; ps2tek
        // "Thread Scheduler": the BIOS saves the interrupted GPRs into one
        // buffer, so its dispatcher does not nest; ps2sdk dispatch.s:
        // ResumeIntrDispatch clears IE and EXL to go back to the kernel
        // handler). Grand Theft Auto III's VIF1 DMAC handler (0x141158)
        // kicks VIF1 and then does `sync; ei`; with EXL = 0 the next VIF1
        // completion nested a DMAC frame each time until the frame stack
        // overflowed (M8 lane L4). Alarm callbacks are not included: they
        // run in user mode after the kernel's ERET (ps2sdk
        // InvokeUserModeCallback).
        s.cop0.r[cop0::STATUS] &= ~cop0::status::EIE;
        if (kind != FrameKind::AlarmCb) s.cop0.r[cop0::STATUS] |= cop0::status::EXL;
        u32 sp = kIntrStackTop;
        if (nested) sp = (s.gpr[mips::kSp].w[0] - 16u) & ~0xFu;
        interp::set_gpr32(core, mips::kSp, sp);
        // The idle context has no gp of its own: hand it the program's.
        if (current_ == 0 && thread_gp_ != 0) interp::set_gpr32(core, kGp, thread_gp_);
    } else {
        f.saved_ra = s.gpr[mips::kRa].w[0];
        f.return_pc = resume_pc(s, site);
    }
    s.irq_recheck = true;
    LOG(ee_kernel, "frame push %s (depth %u, resume %08x)", kind_name(kind), frame_depth_,
        f.has_saved ? f.saved.pc : f.return_pc);
    return &f;
}

void HleKernel::pop_frame(EeCore& core, Site site) {
    if (frame_depth_ == 0) {
        core.fatal("frame pop with no frame open");
        return;
    }
    Frame& f = frames_[--frame_depth_];
    LOG(ee_kernel, "frame pop %s (depth %u -> %u)", kind_name(f.kind), frame_depth_ + 1, frame_depth_);
    EeState& s = core.s;
    if (f.has_saved) {
        s.cop0.r[cop0::STATUS] = f.saved_status;
        f.saved.restore(s, site);
    } else {
        // SyscallOverride: the caller's $ra and successor come back, $v0 is
        // whatever the override function returned.
        interp::set_gpr32(core, mips::kRa, f.saved_ra);
        redirect(s, f.return_pc, site);
    }
    f = Frame{};
    s.irq_recheck = true;
    if (frame_depth_ == 0 && dispatch_pending_) reschedule(core, site);
}

bool HleKernel::pop_interrupt_frame(EeCore& core, Site site) {
    unsigned i = frame_depth_;
    while (i > 0 && !is_interrupt_kind(frames_[i - 1].kind)) --i;
    if (i == 0) return false;
    while (frame_depth_ > i) {
        Frame& f = frames_[frame_depth_ - 1];
        LOG(ee_kernel, "discarding abandoned %s frame (depth %u)", kind_name(f.kind), frame_depth_);
        f = Frame{};
        --frame_depth_;
    }
    pop_frame(core, site);
    return true;
}

// --- interrupt delivery -----------------------------------------------------------------------

void HleKernel::kernel_vsync_bookkeeping() {
    if (vsync_flag_ptr_ == 0 || !bus_) return;
    // SetVSyncFlag: the kernel's default VBLANK handler writes *flag = 1 and
    // the GS CSR into *csr, once: the registration is consumed by that
    // write. TODO(verify) one-shot (no ps2tek/ps2sdk text; inferred from the
    // shipped callers): libgraph's sceGsSyncV (Ratchet & Clank 0x118c60,
    // Going Commando 0x11b190) registers two slots of its own stack frame
    // on every call, never unregisters, and returns as soon as the flag or
    // I_STAT.VBON is seen. Were the pointers kept, every later VBON would
    // write 1 and the CSR into whatever reuses that stack: Going Commando's
    // stream reader got a saved s6 of 1 and died at 00351438 (lane R).
    bus_->write<u32>(vsync_flag_ptr_, 1);
    if (vsync_csr_ptr_ != 0) probe::touch(probe::Touch::Hle);
    if (vsync_csr_ptr_ != 0) bus_->write<u64>(vsync_csr_ptr_, gs_ ? gs_->csr() : 0);
    vsync_flag_ptr_ = vsync_csr_ptr_ = 0;
}

void HleKernel::dispatch_intc_line(EeCore& core, unsigned line, Site site) {
    intc_->ack(line);  // the kernel's dispatcher acknowledges before running the chain
    // A line that went through a recognition window had its SetVSyncFlag
    // bookkeeping done when the window opened (on_interrupt).
    const bool windowed = (intc_seen_ & intc::bit(line)) != 0;
    intc_seen_ &= ~intc::bit(line);
    if (line == intc::VBLANK_START && !windowed) kernel_vsync_bookkeeping();
    if (!start_intc_chain(core, line, site)) LOG(ee_kernel, "intc line %u acknowledged: nothing registered", line);
    // Remaining lines are delivered one frame each: the core re-checks
    // after this frame pops (or immediately when nothing was pushed).
    core.s.irq_recheck = true;
}

bool HleKernel::on_interrupt(EeCore& core) {
    if (!hle_active_) return false;  // freestanding programs keep the real vector
    const u32 pending = intc_ ? (intc_->stat() & intc_->mask() & intc::VALID_MASK) : 0u;
    // INT0 recognition window (intc_latency_): a line the dispatcher sees
    // while no other is waiting is taken intc_latency_ cycles later, and
    // the guest keeps running meanwhile. When the window ends with interrupts
    // still enabled its lines are committed (intc_seen_): they are
    // dispatched even if the guest has acknowledged them since
    // (end_intc_window).
    const bool in_window = sched_ != nullptr && core.s.cycles < intc_due_;
    // An idle core runs no guest code: a window would be unobservable, so
    // the line is taken at once (and idle-heavy timing is unchanged).
    const bool idle_context = core.s.idle || core.s.pc == slot::addr(slot::kIdle);
    const u32 fresh = pending & ~intc_seen_;
    // The kernel's SetVSyncFlag bookkeeping for a VBON entering a window is
    // done right away, not when the window ends: on hardware it happens as
    // the exception is taken, right after the poll's load, while the
    // program's sceGsSyncV frame (whose stack slots SetVSyncFlag points at)
    // is still live. Deferred to a chain the guest acknowledged itself, it
    // landed after sceGsSyncV had returned and wrote 1 and GS CSR into
    // whatever reused those stack slots (Ratchet & Clank / Going Commando
    // went black: DECISIONS #71 follow-up).
    const bool opens = fresh != 0 && intc_seen_ == 0 && !idle_context && sched_ && intc_latency_ != 0;
    if ((opens || in_window) && (fresh & intc::bit(intc::VBLANK_START)) != 0) kernel_vsync_bookkeeping();
    if (opens) {
        intc_seen_ = fresh;
        intc_due_ = core.s.cycles + intc_latency_;
        sched_->cancel(intc_event_);
        intc_event_ = sched_->schedule(EventKind::Alarm, intc_due_, kIntcLatencyParam);
        // End this slice so the next one is planned up to the window's end:
        // the line is taken exactly at intc_due_ on every execution path
        // (interpreter, block cache, JIT, spin).
        core.request_stop(StopReason::SliceDone, 0);
        LOG(ee_kernel, "intc %04x: INT0 window until %llu", fresh, static_cast<unsigned long long>(intc_due_));
    } else if (in_window) {
        intc_seen_ |= fresh;  // raised inside an open window: taken at its end
    }
    const bool intc_waiting = sched_ != nullptr && core.s.cycles < intc_due_;
    const u32 take = intc_waiting ? 0u : (pending | intc_seen_);
    if (take != 0) {
        unsigned line = 0;
        while (!(take & intc::bit(line))) ++line;
        dispatch_intc_line(core, line, Site::BetweenInstructions);
        return true;
    }
    // INT0 (INTC) has priority over INT1 (DMAC): only look at the DMAC once
    // no INTC line is being taken. The lowest channel with CIS & CIM wins,
    // the same way the lowest INTC line does.
    if (dmac_) {
        const u32 stat = dmac_->stat();
        const u32 active = (stat & dmac::stat::CIS_MASK) & ((stat & dmac::stat::CIM_MASK) >> dmac::stat::CIM_SHIFT);
        if (active != 0) {
            unsigned ch = 0;
            while (!(active & (1u << ch))) ++ch;
            dmac_->ack(ch);
            if (!start_dmac_chain(core, ch, Site::BetweenInstructions))
                LOG(ee_kernel, "dmac channel %u acknowledged: nothing registered", ch);
            core.s.irq_recheck = true;
            return true;
        }
    }
    // INT0 is asserted but inside its recognition window: nothing is taken
    // yet (end_intc_window re-checks at intc_due_).
    if (pending != 0) return true;
    return false;  // IP7: not ours
}

void HleKernel::end_intc_window() {
    intc_event_ = EventId{};
    if (!core_ || !intc_) return;
    EeCore& core = *core_;
    core.s.irq_recheck = true;  // pending lines are taken by on_interrupt
    if (intc_seen_ == 0 || core.s.halted) return;
    // Committed lines the guest acknowledged itself inside the window (its
    // poll saw the bit and wrote I_STAT). The window stands for the
    // in-flight I_STAT load completing before INT0 is taken, so the
    // exception was already committed: the chain still runs, once, as on
    // hardware where it runs right after the poll's load. With interrupts
    // disabled by now (a DI-bracketed acknowledge, as in the Vice City /
    // San Andreas / Bully vsync wait) it runs when they come back, never
    // inside the critical section. TODO(verify): the hardware order of the
    // handler and the poll's own acknowledge (on hardware the handler runs
    // right after the load, before the poll's W1C; here it runs after it).
    const u32 live = intc_->stat() & intc_->mask() & intc::VALID_MASK;
    const u32 gone = intc_seen_ & ~live;
    const u32 st = core.s.cop0.r[cop0::STATUS];
    using namespace cop0::status;
    const bool deliverable = (st & (IE | EIE)) == (IE | EIE) && (st & (EXL | ERL)) == 0 && (st & IM2) != 0;
    if (gone != 0 && deliverable) {
        unsigned line = 0;
        while (!(gone & intc::bit(line))) ++line;
        if (core.s.idle) wake_from_idle(core);
        LOG(ee_kernel, "intc %u: acknowledged by the guest inside its INT0 window, chain still runs", line);
        dispatch_intc_line(core, line, Site::BetweenInstructions);
    }
    // Look again later while committed lines wait and the INT0 level cannot
    // be relied on to bring the core back: a line the guest has already
    // acknowledged asserts nothing, and one still asserted while interrupts
    // are off (the window may end inside a DI section the guest entered
    // after its poll saw the line, when on hardware the exception had
    // already been taken) can be acknowledged by the guest before they come
    // back. Deterministic; the retry stops once every committed line is
    // taken.
    const bool level_suffices = deliverable && (intc_seen_ & ~live) == 0;
    if (intc_seen_ != 0 && !level_suffices && sched_)
        intc_event_ = sched_->schedule(EventKind::Alarm, core.s.cycles + kAlarmDeferCycles, kIntcLatencyParam);
}

void HleKernel::enter_handler(EeCore& core, const Handler& h, u32 cause, Site site) {
    // The handler runs with the gp of the code that registered it, not the
    // interrupted code's. TODO(verify) (no ps2tek/ps2sdk text; capture
    // request): Ratchet & Clank's hand-scheduled VU0 streaming loop
    // (0x1ee650) uses $gp as a scratch register with interrupts enabled
    // while its VIF1 chain raises tag interrupts whose DMAC handler
    // (0x233e00) addresses its flags gp-relative; with the interrupted gp
    // it faults (address error at 0x233eb4, M8 lane L4).
    interp::set_gpr32(core, kGp, h.gp);
    interp::set_gpr32(core, mips::kA0, cause);
    if (h.has_arg) {
        interp::set_gpr32(core, mips::kA1, h.arg);
        interp::set_gpr32(core, mips::kA2, 0);  // AddIntcHandler2's `addr`: TODO(verify), 0
    }
    interp::set_gpr32(core, mips::kRa, slot::addr(slot::kHandlerReturn));
    redirect(core.s, h.fn, site);
    core.s.irq_recheck = true;
}

bool HleKernel::start_intc_chain(EeCore& core, unsigned cause, Site site) {
    if (cause >= kIntcCauses) return false;
    if (const u32 kfn = kernel_intc_override(cause); kfn != 0) {
        Frame* f = push_frame(core, FrameKind::KernelHandler, site);
        if (!f) return true;
        f->cause = static_cast<u8>(cause);
        interp::set_gpr32(core, mips::kRa, slot::addr(slot::kHandlerReturn));
        redirect(core.s, kfn, site);
        g_counters.bump(Cat::progress, fnv1a32("kernel intc handler"), "kernel INTC handler override call");
        LOG(ee_kernel, "intc %u -> kernel handler override %08x", cause, kfn);
        return true;
    }
    const u16 first = next_enabled(intc_handlers_, intc_chain_head_[cause], kNoLink);
    if (first == kNoLink) return false;
    Frame* f = push_frame(core, FrameKind::IntcChain, site);
    if (!f) return true;
    f->cause = static_cast<u8>(cause);
    f->cursor = first;
    enter_handler(core, intc_handlers_[first], cause, site);
    g_counters.bump(Cat::progress, fnv1a32("intc handler call"), "INTC handler chain call");
    LOG(ee_kernel, "intc %u -> handler %u at %08x", cause, first, intc_handlers_[first].fn);
    return true;
}

bool HleKernel::start_dmac_chain(EeCore& core, unsigned channel, Site site) {
    if (channel >= kDmacCauses) return false;
    const u16 first = next_enabled(dmac_handlers_, dmac_chain_head_[channel], kNoLink);
    if (first == kNoLink) return false;
    Frame* f = push_frame(core, FrameKind::DmacChain, site);
    if (!f) return true;
    f->cause = static_cast<u8>(channel);
    f->cursor = first;
    enter_handler(core, dmac_handlers_[first], channel, site);
    g_counters.bump(Cat::progress, fnv1a32("dmac handler call"), "DMAC handler chain call");
    LOG(ee_kernel, "dmac %u -> handler %u at %08x", channel, first, dmac_handlers_[first].fn);
    return true;
}

// --- trampoline returns -----------------------------------------------------------------------

bool HleKernel::on_trampoline(EeCore& core, u32 slot) {
    const Site site = Site::InInstruction;
    if (slot < slot::kSyscallSlots) {
        // GetEntryAddress(n) handed this address out: run syscall n and
        // return to the caller. The successor is set first so an override
        // frame pushed by dispatch() records the caller's $ra as its return.
        core.s.next_pc = core.s.gpr[mips::kRa].w[0];
        dispatch(core, static_cast<s32>(slot), site);
        return true;
    }
    switch (slot) {
        case slot::kHandlerReturn: {
            // Abandoned override frames (Sony's ResumeIntrDispatch never
            // returns through its own frame) are discarded on the way down.
            while (frame_depth_ > 0 && frames_[frame_depth_ - 1].kind == FrameKind::SyscallOverride) {
                LOG(ee_kernel, "discarding abandoned syscall override frame (depth %u)", frame_depth_);
                frames_[--frame_depth_] = Frame{};
            }
            if (frame_depth_ == 0) {
                core.fatal("trampoline return without frame");
                return true;
            }
            Frame& f = frames_[frame_depth_ - 1];
            if (f.kind == FrameKind::IntcChain || f.kind == FrameKind::DmacChain) {
                // intc_order.expected: a handler returning a negative value
                // (-1, 0x89ABCDEF) ends the chain; any other value continues.
                const bool cancel = (core.s.gpr[mips::kV0].w[0] & 0x80000000u) != 0;
                Handler* table = f.kind == FrameKind::IntcChain ? intc_handlers_ : dmac_handlers_;
                const u16 head = f.kind == FrameKind::IntcChain ? intc_chain_head_[f.cause & (kIntcCauses - 1)]
                                                                : dmac_chain_head_[f.cause & (kDmacCauses - 1)];
                const u16 next = cancel ? kNoLink : next_enabled(table, head, f.cursor);
                if (next != kNoLink) {
                    f.cursor = next;
                    enter_handler(core, table[next], f.cause, site);
                    LOG(ee_kernel, "%s %u -> handler %u at %08x", kind_name(f.kind), f.cause, next, table[next].fn);
                    return true;
                }
                if (cancel) LOG(ee_kernel, "%s %u cancelled by handler %u", kind_name(f.kind), f.cause, f.cursor);
            } else if (f.kind != FrameKind::KernelHandler) {
                LOG(ee_kernel, "handler return slot with a %s frame on top", kind_name(f.kind));
                core.fatal("trampoline return without frame");
                return true;
            }
            pop_frame(core, site);
            return true;
        }
        case slot::kAlarmReturn: {
            while (frame_depth_ > 0 && frames_[frame_depth_ - 1].kind == FrameKind::SyscallOverride) {
                LOG(ee_kernel, "discarding abandoned syscall override frame (depth %u)", frame_depth_);
                frames_[--frame_depth_] = Frame{};
            }
            if (frame_depth_ == 0 || frames_[frame_depth_ - 1].kind != FrameKind::AlarmCb) {
                core.fatal("trampoline return without frame");
                return true;
            }
            pop_frame(core, site);
            return true;
        }
        case slot::kSyscallReturn:
            if (frame_depth_ == 0 || frames_[frame_depth_ - 1].kind != FrameKind::SyscallOverride) {
                core.fatal("trampoline return without frame");
                return true;
            }
            pop_frame(core, site);
            return true;
        case slot::kThreadReturn:
            thread_exit(core, site, false);
            return true;
        case slot::kIdle:
            go_idle(core, site);
            return true;
        default:
            return false;
    }
}

// --- handler tables ------------------------------------------------------------------------------

s32 HleKernel::add_handler(Handler* table, u16* heads, unsigned ncauses, u32 cause, u32 fn, s32 next, u32 arg,
                           bool has_arg, u32 gp) {
    if (cause >= ncauses) return -1;
    u32 id = kMaxHandlers;
    for (u32 i = 0; i < kMaxHandlers; ++i) {
        if (!table[i].used) {
            id = i;
            break;
        }
    }
    if (id == kMaxHandlers) return -1;
    Handler h{};
    h.cause = cause;
    h.fn = fn;
    h.arg = arg;
    h.has_arg = has_arg ? 1 : 0;
    h.gp = gp;
    h.enabled = 1;
    h.used = 1;
    u16& head = heads[cause];
    if (next == -1) {
        // Append.
        if (head == kNoLink) {
            head = static_cast<u16>(id);
        } else {
            u16 tail = head;
            unsigned guard = 0;
            while (table[tail].next != kNoLink && guard++ < kMaxHandlers) tail = table[tail].next;
            table[tail].next = static_cast<u16>(id);
        }
    } else if (next == 0) {
        // Prepend.
        h.next = head;
        head = static_cast<u16>(id);
    } else {
        // Insert before handler `next` (intc_order "relative: 1, 4, 2, 3").
        const u32 before = static_cast<u32>(next);
        if (before >= kMaxHandlers || !table[before].used || table[before].cause != cause) return -1;
        if (head == before) {
            h.next = head;
            head = static_cast<u16>(id);
        } else {
            u16 prev = head;
            unsigned guard = 0;
            while (prev != kNoLink && table[prev].next != before && guard++ < kMaxHandlers) prev = table[prev].next;
            if (prev == kNoLink) return -1;
            h.next = static_cast<u16>(before);
            table[prev].next = static_cast<u16>(id);
        }
    }
    table[id] = h;
    return static_cast<s32>(id);
}

s32 HleKernel::remove_handler(Handler* table, u16* heads, unsigned ncauses, u32 cause, u32 id, FrameKind chain_kind) {
    if (cause >= ncauses || id >= kMaxHandlers || !table[id].used || table[id].cause != cause) return -1;
    u16& head = heads[cause];
    u16 prev = kNoLink;
    if (head == id) {
        head = table[id].next;
    } else {
        prev = head;
        unsigned guard = 0;
        while (prev != kNoLink && table[prev].next != id && guard++ < kMaxHandlers) prev = table[prev].next;
        if (prev != kNoLink) table[prev].next = table[id].next;
    }
    // A chain currently walking this handler (typically the handler removing
    // itself) continues from its predecessor.
    for (unsigned i = 0; i < frame_depth_; ++i) {
        Frame& f = frames_[i];
        if (f.kind == chain_kind && f.cause == cause && f.cursor == id) f.cursor = prev;
    }
    table[id] = Handler{};
    return 0;
}

// --- alarms --------------------------------------------------------------------------------------

s32 HleKernel::set_alarm(EeCore& core, u32 time, u32 callback, u32 common) {
    if (!timers_ || !sched_) return -1;
    u32 id = kMaxAlarms;
    for (u32 i = 0; i < kMaxAlarms; ++i) {
        if (!alarms_[i].used) {
            id = i;
            break;
        }
    }
    if (id == kMaxAlarms) return -1;
    Alarm& a = alarms_[id];
    a = Alarm{};
    a.used = 1;
    a.callback = callback;
    a.common = common;
    a.gp = core.s.gpr[kGp].w[0];
    a.time16 = static_cast<u16>(time & 0xFFFFu);
    // The kernel's alarm clock is T3 on the HBLANK grid: target = T3_COUNT + time.
    const s64 now_tick = timers_->ticks_at(3, core.s.cycles);
    a.target_tick = now_tick + a.time16;
    a.target16 = static_cast<u16>(a.target_tick & 0xFFFF);
    a.event = sched_->schedule(EventKind::Alarm, timers_->tick_time(3, a.target_tick), id);
    LOG(ee_kernel, "SetAlarm(%u, cb=%08x, common=%08x) -> %u (tick %lld)", a.time16, callback, common, id,
        static_cast<long long>(a.target_tick));
    return static_cast<s32>(id);
}

s32 HleKernel::release_alarm(u32 id) {
    if (id >= kMaxAlarms || !alarms_[id].used) return -1;  // unknown or already fired
    if (sched_) sched_->cancel(alarms_[id].event);
    alarms_[id] = Alarm{};
    LOG(ee_kernel, "ReleaseAlarm(%u)", id);
    return static_cast<s32>(id);
}

void HleKernel::on_alarm_event(void* self, u64 param, Cycles now) {
    HleKernel* k = static_cast<HleKernel*>(self);
    if (param == kIntcLatencyParam) {
        // End of an INT0 recognition window (on_interrupt).
        k->end_intc_window();
        return;
    }
    k->fire_alarm(static_cast<u32>(param & (kMaxAlarms - 1)), now);
}

void HleKernel::fire_alarm(u32 id, Cycles now) {
    Alarm& a = alarms_[id & (kMaxAlarms - 1)];
    if (!a.used || !core_) return;
    EeCore& core = *core_;
    if (core.s.halted) {
        a = Alarm{};
        return;
    }
    // The hardware alarm is a T3 interrupt: with interrupts disabled it
    // stays pending until the guest re-enables them.
    const u32 st = core.s.cop0.r[cop0::STATUS];
    using namespace cop0::status;
    if ((st & (IE | EIE)) != (IE | EIE) || (st & (EXL | ERL)) != 0) {
        if (sched_) a.event = sched_->schedule(EventKind::Alarm, now + kAlarmDeferCycles, id);
        return;
    }
    const u32 callback = a.callback, common = a.common, gp = a.gp;
    const u16 target16 = a.target16;
    a = Alarm{};  // fired: ReleaseAlarm now reports -1
    if (core.s.idle) wake_from_idle(core);
    Frame* f = push_frame(core, FrameKind::AlarmCb, Site::BetweenInstructions);
    if (!f) return;
    f->alarm_id = static_cast<u8>(id);
    // User-mode callback entry per ps2sdk eenull.s / alarm.c: the dispatcher
    // stack at 0x00081FC0, the caller's $gp, (id, target, common).
    interp::set_gpr32(core, mips::kSp, kAlarmStackTop);
    interp::set_gpr32(core, kGp, gp);
    interp::set_gpr32(core, mips::kA0, id);
    interp::set_gpr32(core, mips::kA1, target16);
    interp::set_gpr32(core, mips::kA2, common);
    interp::set_gpr32(core, mips::kRa, slot::addr(slot::kAlarmReturn));
    redirect(core.s, callback, Site::BetweenInstructions);
    core.s.irq_recheck = true;
    g_counters.bump(Cat::progress, fnv1a32("alarm callback"), "alarm callback call");
    LOG(ee_kernel, "alarm %u fired -> callback %08x (target %u)", id, callback, target16);
}

// --- the guest-visible syscall table ----------------------------------------------------------

u32 HleKernel::table_default(unsigned idx) { return idx < slot::kSyscallSlots ? slot::addr(idx) : 0u; }

u32 HleKernel::table_entry(unsigned idx) const {
    if (!bus_ || idx >= kSyscallTableEntries) return 0;
    return bus_->read<u32>(kSyscallTableAddr + idx * 4u);
}

void HleKernel::set_table_entry(unsigned idx, u32 v) {
    if (!bus_ || idx >= kSyscallTableEntries) return;
    // SetSyscall(n, 0) restores the HLE implementation.
    bus_->write<u32>(kSyscallTableAddr + idx * 4u, v == 0 ? table_default(idx) : v);
}

u32 HleKernel::syscall_override(unsigned n) const {
    if (n >= kSyscallSlots) return 0;
    const u32 v = table_entry(n);
    return (v == table_default(n) || v == 0) ? 0u : v;
}

u32 HleKernel::kernel_intc_override(unsigned cause) const {
    if (cause >= kIntcCauses) return 0;
    return table_entry(kKernelIntcBase + cause);
}

void HleKernel::install_syscall_table() {
    if (!bus_) return;
    for (unsigned i = 0; i < kSyscallTableEntries; ++i) bus_->write<u32>(kSyscallTableAddr + i * 4u, table_default(i));
    // ps2sdk ee/kernel/src/kernel.S (__syscall, kernel mode): the table
    // address is rebuilt from the halfword immediates at 0x800002F0 (lhu,
    // upper) and 0x800002F8 (lh, lower) of the kernel's syscall handler.
    // Encode them as `lui k0, hi` / `addiu k0, k0, lo`.
    const u32 hi = (kSyscallTableAddr + 0x8000u) >> 16;
    const u32 lo = kSyscallTableAddr & 0xFFFFu;
    bus_->write<u32>(0x800002F0u, 0x3C1A0000u | hi);
    bus_->write<u32>(0x800002F8u, 0x275A0000u | lo);
}

// --- syscalls ------------------------------------------------------------------------------------

bool HleKernel::dispatch_calls(EeCore& core, s32 number, Site site) {
    // SetSyscall overrides win over every HLE implementation: the guest
    // routine runs in the caller's context and returns through slot 0xF2.
    const u32 mag = magnitude(number);
    if (const u32 fn = mag < kSyscallSlots ? syscall_override(mag) : 0; fn != 0) {
        Frame* f = push_frame(core, FrameKind::SyscallOverride, site);
        if (!f) return true;
        interp::set_gpr32(core, mips::kRa, slot::addr(slot::kSyscallReturn));
        redirect(core.s, fn, site);
        LOG(ee_kernel, "syscall %d -> override %08x", number, fn);
        return true;
    }

    const u32 a0 = arg(core, 0), a1 = arg(core, 1), a2 = arg(core, 2), a3 = arg(core, 3);
    switch (number) {
        case nr::kResumeIntrDispatch:
        case nr::kResumeT3IntrDispatch:
        case -nr::kResumeT3IntrDispatch:
            // "Returns to the user program": the innermost interrupt frame
            // ends here (the Sony patch overrides 8; then it never gets here).
            if (!pop_interrupt_frame(core, site)) {
                LOG_ONCE(ee_kernel, "ResumeIntrDispatch (%d) with no interrupt frame open", number);
                ret(core, 0);
            }
            return true;
        case nr::kAddIntcHandler: {
            // AddIntcHandler(cause, fn, next) and AddIntcHandler2(cause, fn,
            // next, arg) share the number; a3 != 0 selects the 3-argument
            // handler form (TODO(verify): the kernel's real discriminator).
            const s32 result = add_handler(intc_handlers_, intc_chain_head_, 15, a0, a1, static_cast<s32>(a2), a3, a3 != 0,
                                           core.s.gpr[kGp].w[0]);
            LOG(ee_kernel, "AddIntcHandler%s(cause=%u, fn=%08x, next=%d, arg=%08x) -> %d", a3 ? "2" : "", a0, a1,
                static_cast<s32>(a2), a3, result);
            if (result >= 0) hle_active_ = true;
            ret(core, result);
            return true;
        }
        case nr::kRemoveIntcHandler:
            ret(core, remove_handler(intc_handlers_, intc_chain_head_, 15, a0, a1, FrameKind::IntcChain));
            return true;
        case nr::kAddDmacHandler: {
            const s32 result =
                add_handler(dmac_handlers_, dmac_chain_head_, kDmacCauses, a0, a1, static_cast<s32>(a2), a3, a3 != 0,
                            core.s.gpr[kGp].w[0]);
            LOG(ee_kernel, "AddDmacHandler%s(channel=%u, fn=%08x, next=%d, arg=%08x) -> %d", a3 ? "2" : "", a0, a1,
                static_cast<s32>(a2), a3, result);
            if (result >= 0) hle_active_ = true;
            ret(core, result);
            return true;
        }
        case nr::kRemoveDmacHandler:
            ret(core, remove_handler(dmac_handlers_, dmac_chain_head_, kDmacCauses, a0, a1, FrameKind::DmacChain));
            return true;
        case nr::kEnableIntc:
        case -nr::kIEnableIntc: {
            // ps2sdk _EnableIntc: 1 when the mask bit was set by this call.
            s32 changed = 0;
            if (intc_ && a0 < 15 && !intc_->enabled(a0)) {
                intc_->enable(a0);
                changed = 1;
            }
            ret(core, changed);
            return true;
        }
        case nr::kDisableIntc:
        case -nr::kIDisableIntc: {
            s32 changed = 0;
            if (intc_ && a0 < 15 && intc_->enabled(a0)) {
                intc_->disable(a0);
                changed = 1;
            }
            ret(core, changed);
            return true;
        }
        case nr::kEnableDmac:
        case -nr::kIEnableDmac: {
            // _EnableDmac: 1 when the CIM bit was set by this call (same
            // "changed" rule as _EnableIntc, per ps2tek).
            s32 changed = 0;
            if (dmac_ && a0 < EeDmac::kChannels && !((dmac_->stat() >> (16 + a0)) & 1u)) {
                dmac_->set_irq_enabled(a0, true);
                changed = 1;
            }
            ret(core, changed);
            return true;
        }
        case nr::kDisableDmac:
        case -nr::kIDisableDmac: {
            s32 changed = 0;
            if (dmac_ && a0 < EeDmac::kChannels && ((dmac_->stat() >> (16 + a0)) & 1u)) {
                dmac_->set_irq_enabled(a0, false);
                changed = 1;
            }
            ret(core, changed);
            return true;
        }
        case nr::kEnableIntcHandler:
        case -nr::kEnableIntcHandler:
        case nr::kDisableIntcHandler:
        case -nr::kDisableIntcHandler: {
            // TODO(verify): the argument is the handler id (the plan's
            // reading); ps2sdk's prototype names it `cause`.
            const bool enable = mag == static_cast<u32>(nr::kEnableIntcHandler);
            if (a0 < kMaxHandlers && intc_handlers_[a0].used) intc_handlers_[a0].enabled = enable ? 1 : 0;
            ret(core, 0);
            return true;
        }
        case nr::kEnableDmacHandler:
        case -nr::kEnableDmacHandler:
        case nr::kDisableDmacHandler:
        case -nr::kDisableDmacHandler: {
            const bool enable = mag == static_cast<u32>(nr::kEnableDmacHandler);
            if (a0 < kMaxHandlers && dmac_handlers_[a0].used) dmac_handlers_[a0].enabled = enable ? 1 : 0;
            ret(core, 0);
            return true;
        }
        case nr::kSetAlarm:
        case -nr::kISetAlarm:
        case nr::kSetAlarmInternal:
        case -nr::kISetAlarmInternal:
            ret(core, set_alarm(core, a0, a1, a2));
            return true;
        case nr::kReleaseAlarm:
        case -nr::kIReleaseAlarm:
        case nr::kReleaseAlarmInternal:
        case -nr::kIReleaseAlarmInternal:
            ret(core, release_alarm(a0));
            return true;
        case nr::kGetEntryAddress: {
            // The real kernel returns table[n]; by default that is the
            // "call syscall n" trampoline slot.
            const s32 n = static_cast<s32>(a0);
            u32 addr = 0;
            if (n >= 0 && n < static_cast<s32>(kSyscallTableEntries)) {
                addr = table_entry(static_cast<u32>(n));
            } else {
                LOG_ONCE(ee_kernel, "GetEntryAddress(%d): outside the syscall table, returning 0", n);
            }
            ret(core, static_cast<s32>(addr));
            return true;
        }
        case nr::kSetSyscall: {
            // SetSyscall(n, fn): |n| < 0x100 replaces the syscall (kernel
            // stubs negate the i-variant numbers); 0x120 + cause replaces
            // the kernel's INTC handler for that cause (Sony's alarm patch
            // installs 0x12C); anything else is recorded as a stub.
            const s32 n = static_cast<s32>(a0);
            const u32 m = magnitude(n);
            if (m < kSyscallSlots) {
                set_table_entry(m, a1);
                LOG(ee_kernel, "SetSyscall(%d, %08x): syscall %u overridden", n, a1, m);
            } else if (n >= kKernelIntcBase && n < kKernelIntcBase + static_cast<s32>(kIntcCauses)) {
                const u32 cause = static_cast<u32>(n - kKernelIntcBase);
                set_table_entry(static_cast<u32>(n), a1);
                LOG(ee_kernel, "SetSyscall(0x%x, %08x): kernel INTC %u handler overridden", n, a1, cause);
                // The kernel reserves T3 / INTC 12 for alarms and keeps the
                // line unmasked; a patch that takes the handler over expects
                // that. TODO(verify): I_MASK bit 12 at ELF start.
                if (cause == intc::TIMER3 && a1 != 0 && intc_) intc_->enable(cause);
            } else {
                LOG(ee_kernel, "SetSyscall(%d, %08x): number outside the tables, ignored", n, a1);
                STUB("ee.kernel", "SetSyscall outside 0..0xFF / 0x120..0x12F");
            }
            ret(core, 0);
            return true;
        }
        case nr::kSetVSyncFlag:
            vsync_flag_ptr_ = a0;
            vsync_csr_ptr_ = a1;
            LOG(ee_kernel, "SetVSyncFlag(flag=%08x, csr=%08x)", a0, a1);
            ret(core, 0);
            return true;
        default:
            return false;
    }
}

// --- save state ----------------------------------------------------------------------------

void HleKernel::serialize_calls(Stream& st) {
    auto handlers = [&st](Handler* table, unsigned n) {
        for (unsigned i = 0; i < n; ++i) {
            st.value(table[i].cause);
            st.value(table[i].fn);
            st.value(table[i].arg);
            st.value(table[i].gp);  // HLEK v7
            st.value(table[i].next);
            st.value(table[i].has_arg);
            st.value(table[i].enabled);
            st.value(table[i].used);
            if (st.loading() && table[i].next != kNoLink && table[i].next >= kMaxHandlers)
                st.fail("HLEK: handler link out of range");
        }
    };
    handlers(intc_handlers_, kMaxHandlers);
    handlers(dmac_handlers_, kMaxHandlers);
    st.array(intc_chain_head_);
    st.array(dmac_chain_head_);
    if (st.loading()) {
        for (u16 h : intc_chain_head_)
            if (h != kNoLink && h >= kMaxHandlers) st.fail("HLEK: intc chain head out of range");
        for (u16 h : dmac_chain_head_)
            if (h != kNoLink && h >= kMaxHandlers) st.fail("HLEK: dmac chain head out of range");
    }
    for (auto& a : alarms_) {
        st.value(a.used);
        st.value(a.callback);
        st.value(a.common);
        st.value(a.gp);
        st.value(a.target_tick);
        st.value(a.target16);
        st.value(a.time16);
        st.value(a.event.slot);
        st.value(a.event.gen);
    }
    u32 depth = frame_depth_;
    st.value(depth);
    if (st.loading() && depth > kMaxFrames) {
        st.fail("HLEK: frame depth out of range");
        depth = 0;
    }
    frame_depth_ = depth;
    for (auto& f : frames_) {
        u8 kind = static_cast<u8>(f.kind);
        st.value(kind);
        if (st.loading() && kind > static_cast<u8>(FrameKind::EntryCall)) {
            st.fail("HLEK: frame kind out of range");
            kind = 0;
        }
        f.kind = static_cast<FrameKind>(kind);
        st.value(f.cause);
        st.value(f.alarm_id);
        st.value(f.cursor);
        st.value(f.saved_ra);
        st.value(f.return_pc);
        st.value(f.saved_status);
        st.value(f.has_saved);
        f.saved.serialize(st);
        if (st.loading()) {
            if (f.cursor != kNoLink && f.cursor >= kMaxHandlers) st.fail("HLEK: frame cursor out of range");
            if (f.cause >= kIntcCauses) st.fail("HLEK: frame cause out of range");
            if (f.alarm_id >= kMaxAlarms) st.fail("HLEK: frame alarm id out of range");
        }
    }
    st.value(vsync_flag_ptr_);
    st.value(vsync_csr_ptr_);
    st.value(intc_seen_);
    st.value(intc_due_);
    st.value(intc_event_.slot);
    st.value(intc_event_.gen);
}

}  // namespace ps2::ee
