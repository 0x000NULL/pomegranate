// Threads, ready queues, semaphores, sleep/wakeup and the reschedule
// (lane T, M2). The thread syscalls 0x20..0x3A and the semaphore syscalls
// 0x40..0x49 live here, plus the dispatcher every other family calls
// through reschedule()/make_ready()/release_waiting()/thread_exit().
//
// Ground truth: the hardware-recorded ps2autotests kernel/ee/thread/*.expected
// rows (status values RUN 01 / READY 02 / WAIT 04 / SUSPEND 08 /
// WAITSUSPEND 0c / DORMANT 10, waitType 1 = sleep / 2 = sema, the
// self/DORMANT/invalid -> -1 rules, wakeup counts, the preemption of a
// higher-priority StartThread, the self-suspend "bug"), ps2tek "BIOS EE
// Threading" and ps2sdk kernel.h (struct layouts, syscall numbers).
//
// Model (DECISIONS.md #35): the running thread's registers live in the
// core; a switch saves them into its Tcb (ThreadContext) and restores the
// next one's. current_ == 0 is the idle context (nothing runs; the pc is
// parked on the kIdle trampoline slot). The dispatcher (dispatch_now) is
// ps2tek's: the highest-priority READY thread runs; a preempted current
// thread goes to the HEAD of its priority queue (TODO(verify)); a thread
// that yields (RotateThreadReadyQueue) goes to the tail. reschedule() is
// the guarded entry: while a guest-call frame is open or dispatching is
// disabled it only records dispatch_pending_, and the dispatch happens
// when the outermost frame pops (hle_calls.cpp) or at
// EnableDispatchThread. Blocking syscalls (WaitSema/SleepThread) and exits
// always switch (a thread cannot continue past them) and are fatal inside
// an interrupt handler, where the hardware would corrupt the kernel.
//
// Rules the corpus does not pin, chosen here (each has a unit test):
//   - semaphore waiters are released FIFO; SignalSema past max_count
//     clamps and still returns the id;
//   - the WaitSema/SleepThread of a thread released by DeleteSema or
//     ReleaseWaitThread returns -1;
//   - wakeup_count is cleared when a thread becomes DORMANT
//     (exit/terminate) and stays as it was across StartThread;
//   - ChangeThreadPriority returns the previous current priority;
//   - a program whose last live thread exits (every slot free or DORMANT)
//     is over: the kernel stops through the exit port with the code crt0's
//     main thread passed to ExitDeleteThread (ps2sdk `_exit` passes main's
//     return value; on hardware the console simply idles forever).
#include <cstring>

#include "common/bus.h"
#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_cop0.h"
#include "ee/ee_core.h"
#include "ee/ee_interp.h"
#include "ee/ee_sio.h"
#include "ee/hle_kernel/hle_kernel.h"
#include "ee/hle_kernel/hle_slots.h"

namespace ps2::ee {

namespace {

namespace nr {
constexpr s32 kCreateThread = 0x20;
constexpr s32 kDeleteThread = 0x21;
constexpr s32 kStartThread = 0x22;
constexpr s32 kExitThread = 0x23;
constexpr s32 kExitDeleteThread = 0x24;
constexpr s32 kTerminateThread = 0x25;
constexpr s32 kITerminateThread = 0x26;
constexpr s32 kDisableDispatchThread = 0x27;
constexpr s32 kEnableDispatchThread = 0x28;
constexpr s32 kChangeThreadPriority = 0x29;
constexpr s32 kIChangeThreadPriority = 0x2A;
constexpr s32 kRotateThreadReadyQueue = 0x2B;
constexpr s32 kIRotateThreadReadyQueue = 0x2C;
constexpr s32 kReleaseWaitThread = 0x2D;
constexpr s32 kIReleaseWaitThread = 0x2E;
constexpr s32 kGetThreadId = 0x2F;  // _iGetThreadId is -0x2F
constexpr s32 kReferThreadStatus = 0x30;
constexpr s32 kIReferThreadStatus = 0x31;
constexpr s32 kSleepThread = 0x32;
constexpr s32 kWakeupThread = 0x33;
constexpr s32 kIWakeupThread = 0x34;
constexpr s32 kCancelWakeupThread = 0x35;
constexpr s32 kICancelWakeupThread = 0x36;
constexpr s32 kSuspendThread = 0x37;
constexpr s32 kISuspendThread = 0x38;
constexpr s32 kResumeThread = 0x39;
constexpr s32 kIResumeThread = 0x3A;
constexpr s32 kCreateSema = 0x40;
constexpr s32 kDeleteSema = 0x41;
constexpr s32 kSignalSema = 0x42;
constexpr s32 kISignalSema = 0x43;
constexpr s32 kWaitSema = 0x44;
constexpr s32 kPollSema = 0x45;
constexpr s32 kIPollSema = 0x46;
constexpr s32 kReferSemaStatus = 0x47;
constexpr s32 kIReferSemaStatus = 0x48;
constexpr s32 kIDeleteSema = 0x49;
}  // namespace nr

/// ee_thread_t (0x24 bytes) and ee_thread_status_t (0x30 bytes), ps2sdk
/// kernel.h: the first nine words are shared.
namespace toff {
constexpr u32 kStatus = 0x00, kFunc = 0x04, kStack = 0x08, kStackSize = 0x0C, kGp = 0x10, kInitPrio = 0x14,
              kCurPrio = 0x18, kAttr = 0x1C, kOption = 0x20, kWaitType = 0x24, kWaitId = 0x28, kWakeupCount = 0x2C;
}
/// ee_sema_t (0x18 bytes).
namespace soff {
constexpr u32 kCount = 0x00, kMaxCount = 0x04, kInitCount = 0x08, kWaitThreads = 0x0C, kAttr = 0x10, kOption = 0x14;
}

constexpr u32 kGpReg = 28;
constexpr u16 kNoLink = HleKernel::kNoLink;
using Tcb = HleKernel::Tcb;

inline u32 arg(const EeCore& c, unsigned n) { return c.s.gpr[mips::kA0 + n].w[0]; }
inline void ret(EeCore& c, s32 v) { interp::set_gpr32(c, mips::kV0, static_cast<u32>(v)); }

const char* status_name(u8 st) {
    switch (st) {
        case ths::RUN: return "RUN";
        case ths::READY: return "READY";
        case ths::WAIT: return "WAIT";
        case ths::SUSPEND: return "SUSPEND";
        case ths::WAITSUSPEND: return "WAITSUSPEND";
        case ths::DORMANT: return "DORMANT";
        default: return "?";
    }
}

/// A thread is "alive" when it may run again without being (re)started:
/// anything but free or DORMANT.
inline bool alive(const Tcb& t) { return t.used && t.status != ths::DORMANT; }

// --- intrusive doubly-linked queues over Tcb::q_prev/q_next ------------------
// Ready queues (one per priority) and semaphore waiter lists share the
// links: a thread sits in at most one list at a time.

void q_push_tail(Tcb* t, u16& head, u16& tail, u32 id) {
    Tcb& n = t[id];
    n.q_next = kNoLink;
    n.q_prev = tail;
    if (tail != kNoLink)
        t[tail].q_next = static_cast<u16>(id);
    else
        head = static_cast<u16>(id);
    tail = static_cast<u16>(id);
}

void q_push_head(Tcb* t, u16& head, u16& tail, u32 id) {
    Tcb& n = t[id];
    n.q_prev = kNoLink;
    n.q_next = head;
    if (head != kNoLink)
        t[head].q_prev = static_cast<u16>(id);
    else
        tail = static_cast<u16>(id);
    head = static_cast<u16>(id);
}

void q_remove(Tcb* t, u16& head, u16& tail, u32 id) {
    Tcb& n = t[id];
    if (n.q_prev != kNoLink)
        t[n.q_prev].q_next = n.q_next;
    else if (head == id)
        head = n.q_next;
    if (n.q_next != kNoLink)
        t[n.q_next].q_prev = n.q_prev;
    else if (tail == id)
        tail = n.q_prev;
    n.q_prev = n.q_next = kNoLink;
}

}  // namespace

// --- boot ---------------------------------------------------------------------------

void HleKernel::boot_main_thread(u32 pc, u32 sp, u32 gp) {
    Tcb& t = threads_[1];
    t = Tcb{};
    t.used = 1;
    t.status = ths::RUN;
    t.init_prio = t.cur_prio = 0;
    t.func = pc;
    t.gp = gp;
    t.stack = sp;
    current_ = 1;
    threads_created_ = 1;
    main_exit_code_ = 0;
    // The kernel's standard TLB layout, as the ROM kernel leaves it when it
    // starts a game (ee_cop0.h; DECISIONS proposal "EE TLB").
    if (core_) tlb_seed_kernel_layout(*core_);
}

// --- queues and TCB bookkeeping -------------------------------------------------------

void HleKernel::make_ready(u32 id) {
    id &= kMaxThreads - 1;
    Tcb& t = threads_[id];
    t.status = ths::READY;
    const unsigned p = static_cast<unsigned>(t.cur_prio) & (kMaxPriorities - 1);
    q_push_tail(threads_, ready_head_[p], ready_tail_[p], id);
}

void HleKernel::unlink_ready(u32 id) {
    id &= kMaxThreads - 1;
    Tcb& t = threads_[id];
    const unsigned p = static_cast<unsigned>(t.cur_prio) & (kMaxPriorities - 1);
    q_remove(threads_, ready_head_[p], ready_tail_[p], id);
}

/// Remove `id` from the waiter list of the semaphore it waits on.
static void unlink_waiter(Tcb* threads, HleKernel::Sema& s, u32 id) {
    q_remove(threads, s.wait_head, s.wait_tail, id);
    if (s.wait_threads > 0) --s.wait_threads;
}

void HleKernel::release_waiting(u32 id, s32 v0) {
    id &= kMaxThreads - 1;
    Tcb& t = threads_[id];
    if (!t.used || !(t.status & ths::WAIT)) return;
    if (t.wait_type == tsw::SEMA) unlink_waiter(threads_, semas_[t.wait_id & (kMaxSemas - 1)], id);
    t.wait_type = tsw::NONE;
    t.wait_id = 0;
    // The blocked syscall's result, delivered when the thread resumes.
    t.ctx.gpr[mips::kV0].d[0] = interp::sx32(static_cast<u32>(v0));
    if (t.status == ths::WAITSUSPEND) {
        t.status = ths::SUSPEND;
    } else {
        make_ready(id);
    }
    dispatch_pending_ = true;
}

/// Terminate/exit: out of every list, DORMANT, priority and wakeup count
/// reset (the corpus pins the priority reset; the count is TODO(verify)).
static void make_dormant(Tcb* threads, HleKernel::Sema* semas, u16* ready_head, u16* ready_tail, u32 id) {
    Tcb& t = threads[id];
    if (t.status == ths::READY) {
        const unsigned p = static_cast<unsigned>(t.cur_prio) & (HleKernel::kMaxPriorities - 1);
        q_remove(threads, ready_head[p], ready_tail[p], id);
    } else if ((t.status & ths::WAIT) && t.wait_type == tsw::SEMA) {
        unlink_waiter(threads, semas[t.wait_id & (HleKernel::kMaxSemas - 1)], id);
    }
    t.status = ths::DORMANT;
    t.wait_type = tsw::NONE;
    t.wait_id = 0;
    t.wakeup_count = 0;
    t.cur_prio = t.init_prio;
    t.q_prev = t.q_next = kNoLink;
}

// --- the dispatcher -------------------------------------------------------------------

void HleKernel::switch_to(EeCore& core, u32 id, Site site) {
    const u32 next = id & (kMaxThreads - 1);
    if (current_ != 0 && threads_[current_].used) threads_[current_].ctx.save(core.s, site);
    threads_[next].ctx.restore(core.s, site);
    LOG(ee_kernel, "switch %u -> %u (prio %d)", current_, next, threads_[next].cur_prio);
    current_ = next;
    threads_[next].status = ths::RUN;
    core.s.idle = false;
    ++thread_switches_;
    g_counters.bump(Cat::progress, fnv1a32("thread switch"), "thread switch");
}

void HleKernel::go_idle(EeCore& core, Site site) {
    // A blocked thread's registers are still in the core: keep them.
    if (current_ != 0 && threads_[current_].used) threads_[current_].ctx.save(core.s, site);
    if (current_ != 0) LOG(ee_kernel, "idle (thread %u %s)", current_, status_name(threads_[current_].status));
    current_ = 0;
    redirect(core.s, slot::addr(slot::kIdle), site);
    core.s.gpr[mips::kSp].d[0] = kIdleStackTop;
    core.s.idle = true;
    core.request_stop(StopReason::Idle, 0);
    g_counters.bump(Cat::progress, fnv1a32("ee idle"), "EE idle");
}

void HleKernel::wake_from_idle(EeCore& core) {
    core.s.idle = false;
}

void HleKernel::reschedule(EeCore& core, Site site) {
    if (frame_depth_ > 0 || dispatch_disable_depth_ > 0) {
        dispatch_pending_ = true;
        return;
    }
    dispatch_now(core, site);
}

void HleKernel::dispatch_now(EeCore& core, Site site) {
    dispatch_pending_ = false;
    u32 cand = kNoLink;
    for (unsigned p = 0; p < kMaxPriorities; ++p) {
        if (ready_head_[p] != kNoLink) {
            cand = ready_head_[p];
            break;
        }
    }
    if (current_ != 0 && threads_[current_].used) {
        Tcb& cur = threads_[current_];
        if (cur.status == ths::RUN || cur.status == ths::SUSPEND) {
            // ps2tek: SuspendThread(self) "does NOT force a thread
            // reschedule"; the flag lasts until the next dispatch.
            cur.status = ths::RUN;
            if (cand == kNoLink || cur.cur_prio <= threads_[cand].cur_prio) return;
            // Preempted: back to the HEAD of its queue (TODO(verify)).
            cur.status = ths::READY;
            const unsigned p = static_cast<unsigned>(cur.cur_prio) & (kMaxPriorities - 1);
            q_push_head(threads_, ready_head_[p], ready_tail_[p], current_);
        } else if (cur.status == ths::READY && cand == current_) {
            // RotateThreadReadyQueue put the current thread at the tail and
            // nothing else of that priority exists: it simply keeps running.
            unlink_ready(current_);
            cur.status = ths::RUN;
            return;
        }
    }
    if (cand == kNoLink) {
        go_idle(core, site);
        return;
    }
    unlink_ready(cand);
    switch_to(core, cand, site);
}

void HleKernel::end_program(EeCore& core, Site site) {
    LOG(ee_kernel, "every thread has exited: stopping with exit code %d", static_cast<s32>(main_exit_code_));
    g_counters.bump(Cat::progress, fnv1a32("all threads exited"), "all threads exited");
    if (sio_) sio_->flush();
    redirect(core.s, slot::addr(slot::kIdle), site);
    core.request_stop(StopReason::ExitPort, main_exit_code_);
}

void HleKernel::thread_exit(EeCore& core, Site site, bool delete_slot) {
    if (frame_depth_ > 0) {
        core.fatal(delete_slot ? "ExitDeleteThread inside an interrupt handler" : "ExitThread inside an interrupt handler");
        return;
    }
    if (current_ == 0 || !threads_[current_].used) {
        core.fatal("ExitThread with no current thread");
        return;
    }
    const u32 id = current_;
    LOG(ee_kernel, "%s: thread %u", delete_slot ? "ExitDeleteThread" : "ExitThread", id);
    if (delete_slot)
        threads_[id] = Tcb{};
    else
        make_dormant(threads_, semas_, ready_head_, ready_tail_, id);
    current_ = 0;  // nothing to save: the thread is gone
    bool any = false;
    for (const Tcb& t : threads_)
        if (alive(t)) any = true;
    if (!any) {
        end_program(core, site);
        return;
    }
    dispatch_now(core, site);
}

// --- guest struct access -------------------------------------------------------------------

/// ee_thread_status_t, field by field through the bus (scratchpad works too).
static void write_thread_status(EeBus& bus, u32 addr, const Tcb& t) {
    bus.write<u32>(addr + toff::kStatus, t.status);
    bus.write<u32>(addr + toff::kFunc, t.func);
    bus.write<u32>(addr + toff::kStack, t.stack);
    bus.write<u32>(addr + toff::kStackSize, t.stack_size);
    bus.write<u32>(addr + toff::kGp, t.gp);
    bus.write<u32>(addr + toff::kInitPrio, static_cast<u32>(static_cast<s32>(t.init_prio)));
    bus.write<u32>(addr + toff::kCurPrio, static_cast<u32>(static_cast<s32>(t.cur_prio)));
    bus.write<u32>(addr + toff::kAttr, t.attr);
    bus.write<u32>(addr + toff::kOption, t.option);
    bus.write<u32>(addr + toff::kWaitType, t.wait_type);
    bus.write<u32>(addr + toff::kWaitId, t.wait_id);
    bus.write<u32>(addr + toff::kWakeupCount, t.wakeup_count);
}

// --- syscalls -----------------------------------------------------------------------

bool HleKernel::dispatch_threads(EeCore& core, s32 number, Site site) {
    const u32 a0 = arg(core, 0), a1 = arg(core, 1);
    // id 0 names the calling thread (hardware: ReferThreadStatus(0) works,
    // WakeupThread(0) fails like WakeupThread(self)).
    auto self_or = [this](u32 id) -> u32 { return id == 0 ? current_ : id; };
    auto valid = [this](u32 id) -> bool { return id != 0 && id < kMaxThreads && threads_[id].used; };
    auto sema_valid = [this](u32 id) -> bool { return id != 0 && id < kMaxSemas && semas_[id].used; };
    Tcb* cur = (current_ != 0 && threads_[current_].used) ? &threads_[current_] : nullptr;

    switch (number) {
        // --- threads -------------------------------------------------------------
        case nr::kCreateThread: {
            // CreateThread(ee_thread_t*): DORMANT, root inherited from the creator.
            if (!bus_) {
                ret(core, -1);
                return true;
            }
            const u32 func = bus_->read<u32>(a0 + toff::kFunc);
            const u32 stack = bus_->read<u32>(a0 + toff::kStack);
            const u32 stack_size = bus_->read<u32>(a0 + toff::kStackSize);
            const u32 gp = bus_->read<u32>(a0 + toff::kGp);
            const s32 prio = static_cast<s32>(bus_->read<u32>(a0 + toff::kInitPrio));
            const u32 attr = bus_->read<u32>(a0 + toff::kAttr);
            const u32 option = bus_->read<u32>(a0 + toff::kOption);
            if (func == 0 || prio < 0 || prio >= static_cast<s32>(kMaxPriorities)) {
                LOG(ee_kernel, "CreateThread(func=%08x prio=%d): invalid -> -1", func, prio);
                ret(core, -1);
                return true;
            }
            s32 result = -1;
            for (u32 id = 1; id < kMaxThreads; ++id) {
                if (threads_[id].used) continue;
                Tcb& t = threads_[id];
                t = Tcb{};
                t.used = 1;
                t.status = ths::DORMANT;
                t.init_prio = t.cur_prio = static_cast<s16>(prio);
                t.func = func;
                t.stack = stack;
                t.stack_size = stack_size;
                t.gp = gp;
                t.attr = attr;
                t.option = option;
                t.root = cur ? cur->root : 0;
                ++threads_created_;
                hle_active_ = true;
                LOG(ee_kernel, "CreateThread(func=%08x stack=%08x+%x gp=%08x prio=%d attr=%08x option=%08x) -> %u (root %08x)",
                    func, stack, stack_size, gp, prio, attr, option, id, t.root);
                result = static_cast<s32>(id);
                break;
            }
            ret(core, result);
            return true;
        }
        case nr::kDeleteThread: {
            const u32 id = self_or(a0);
            if (!valid(id) || id == current_ || threads_[id].status != ths::DORMANT) {
                ret(core, -1);
            } else {
                threads_[id] = Tcb{};
                LOG(ee_kernel, "DeleteThread(%u)", id);
                ret(core, static_cast<s32>(id));
            }
            return true;
        }
        case nr::kStartThread: {
            // StartThread(id, arg): a fresh context on the thread's stack,
            // READY at the tail, then dispatch (a higher priority preempts).
            const u32 id = a0;
            if (!valid(id) || threads_[id].status != ths::DORMANT) {
                ret(core, -1);
                return true;
            }
            Tcb& t = threads_[id];
            t.ctx = ThreadContext{};
            t.ctx.fcr31 = Cop1State{}.fcr31;
            t.ctx.pc = t.func;
            t.ctx.gpr[mips::kA0].d[0] = interp::sx32(a1);
            t.ctx.gpr[mips::kSp].d[0] = interp::sx32((t.stack + t.stack_size) & ~0xFu);
            t.ctx.gpr[kGpReg].d[0] = interp::sx32(t.gp);
            t.ctx.gpr[mips::kRa].d[0] = interp::sx32(t.root ? t.root : slot::addr(slot::kThreadReturn));
            t.arg = a1;
            t.cur_prio = t.init_prio;
            make_ready(id);
            LOG(ee_kernel, "StartThread(%u, %08x): pc %08x sp %08x prio %d", id, a1, t.func,
                t.ctx.gpr[mips::kSp].w[0], t.cur_prio);
            ret(core, static_cast<s32>(id));
            reschedule(core, site);
            return true;
        }
        case nr::kExitThread:
            thread_exit(core, site, false);
            return true;
        case nr::kExitDeleteThread:
            // crt0's _exit passes main's return value here (the "return to
            // the loader" convention); remembered for end_program().
            if (current_ == 1) main_exit_code_ = a0;
            thread_exit(core, site, true);
            return true;
        case nr::kTerminateThread:
        case -nr::kITerminateThread: {
            const u32 id = self_or(a0);
            if (!valid(id) || id == current_ || threads_[id].status == ths::DORMANT) {
                ret(core, -1);
                return true;
            }
            LOG(ee_kernel, "%s(%u) from %s", number < 0 ? "iTerminateThread" : "TerminateThread", id,
                status_name(threads_[id].status));
            make_dormant(threads_, semas_, ready_head_, ready_tail_, id);
            ret(core, static_cast<s32>(id));
            reschedule(core, site);
            return true;
        }
        case nr::kDisableDispatchThread:
            ++dispatch_disable_depth_;
            ret(core, 0);
            return true;
        case nr::kEnableDispatchThread:
            if (dispatch_disable_depth_ > 0) --dispatch_disable_depth_;
            ret(core, 0);
            if (dispatch_disable_depth_ == 0 && dispatch_pending_) reschedule(core, site);
            return true;
        case nr::kChangeThreadPriority:
        case -nr::kIChangeThreadPriority: {
            const u32 id = self_or(a0);
            const s32 prio = static_cast<s32>(a1);
            if (!valid(id) || prio < 0 || prio >= static_cast<s32>(kMaxPriorities)) {
                ret(core, -1);
                return true;
            }
            Tcb& t = threads_[id];
            const s32 old = t.cur_prio;
            if (t.status == ths::READY) {
                unlink_ready(id);
                t.cur_prio = static_cast<s16>(prio);
                make_ready(id);  // tail of the new queue
            } else {
                t.cur_prio = static_cast<s16>(prio);
            }
            LOG(ee_kernel, "ChangeThreadPriority(%u, %d) from %d", id, prio, old);
            ret(core, old);  // ps2tek iChangeThreadPriority ("Same as ChangeThreadPriority"): "the thread's old priority on a success"
            reschedule(core, site);
            return true;
        }
        case nr::kRotateThreadReadyQueue:
        case -nr::kIRotateThreadReadyQueue: {
            // 0 = the calling thread's priority (ps2tek); the current thread
            // yields to the tail if it has that priority, else the queue's
            // head goes to its tail.
            u32 prio = a0;
            if (prio == 0 && cur) prio = static_cast<u32>(cur->cur_prio);
            if (prio >= kMaxPriorities) {
                ret(core, -1);
                return true;
            }
            if (cur && cur->status == ths::RUN && static_cast<u32>(cur->cur_prio) == prio) {
                cur->status = ths::READY;
                q_push_tail(threads_, ready_head_[prio], ready_tail_[prio], current_);
            } else if (ready_head_[prio] != kNoLink) {
                const u32 head = ready_head_[prio];
                q_remove(threads_, ready_head_[prio], ready_tail_[prio], head);
                q_push_tail(threads_, ready_head_[prio], ready_tail_[prio], head);
            }
            ret(core, static_cast<s32>(prio));
            reschedule(core, site);
            return true;
        }
        case nr::kReleaseWaitThread:
        case -nr::kIReleaseWaitThread: {
            const u32 id = self_or(a0);
            if (!valid(id) || id == current_ || !(threads_[id].status & ths::WAIT)) {
                ret(core, -1);
                return true;
            }
            LOG(ee_kernel, "ReleaseWaitThread(%u)", id);
            release_waiting(id, -1);  // WAIT -> READY, WAITSUSPEND -> SUSPEND, result -1
            ret(core, static_cast<s32>(id));
            reschedule(core, site);
            return true;
        }
        case nr::kGetThreadId:
        case -nr::kGetThreadId:
            ret(core, static_cast<s32>(current_));
            return true;
        case nr::kReferThreadStatus:
        case -nr::kIReferThreadStatus: {
            const u32 id = self_or(a0);
            if (!valid(id)) {
                ret(core, -1);
                return true;
            }
            const Tcb& t = threads_[id];
            if (a1 != 0 && bus_) write_thread_status(*bus_, a1, t);
            ret(core, t.status);
            return true;
        }
        case nr::kSleepThread: {
            if (!cur) {
                core.fatal("SleepThread with no current thread");
                return true;
            }
            if (cur->wakeup_count > 0) {
                --cur->wakeup_count;
                ret(core, static_cast<s32>(current_));
                return true;
            }
            if (frame_depth_ > 0) {
                core.fatal("SleepThread would block inside an interrupt handler");
                return true;
            }
            LOG(ee_kernel, "SleepThread: thread %u sleeps", current_);
            cur->status = ths::WAIT;
            cur->wait_type = tsw::SLEEP;
            cur->wait_id = 0;
            ret(core, static_cast<s32>(current_));  // delivered by release_waiting
            dispatch_now(core, site);
            return true;
        }
        case nr::kWakeupThread:
        case -nr::kIWakeupThread: {
            const u32 id = self_or(a0);
            if (!valid(id) || id == current_ || threads_[id].status == ths::DORMANT) {
                ret(core, -1);
                return true;
            }
            Tcb& t = threads_[id];
            if ((t.status & ths::WAIT) && t.wait_type == tsw::SLEEP) {
                release_waiting(id, static_cast<s32>(id));  // SleepThread returns the thread id
            } else {
                ++t.wakeup_count;
            }
            LOG(ee_kernel, "%s(%u) -> %s, wakeup count %u", number < 0 ? "iWakeupThread" : "WakeupThread", id,
                status_name(t.status), t.wakeup_count);
            ret(core, static_cast<s32>(id));
            reschedule(core, site);
            return true;
        }
        case nr::kCancelWakeupThread:
        case -nr::kICancelWakeupThread: {
            const u32 id = self_or(a0);
            if (!valid(id)) {
                ret(core, -1);
                return true;
            }
            const u32 old = threads_[id].wakeup_count;
            threads_[id].wakeup_count = 0;
            ret(core, static_cast<s32>(old));
            return true;
        }
        case nr::kSuspendThread:
        case -nr::kISuspendThread: {
            const u32 id = self_or(a0);
            if (!valid(id)) {
                ret(core, -1);
                return true;
            }
            Tcb& t = threads_[id];
            switch (t.status) {
                case ths::READY:
                    unlink_ready(id);
                    t.status = ths::SUSPEND;
                    break;
                case ths::WAIT:
                    t.status = ths::WAITSUSPEND;
                    break;
                case ths::RUN:
                    // Self: flagged, keeps running until the next dispatch
                    // normalises it (ps2tek "BUG: does NOT force a reschedule").
                    t.status = ths::SUSPEND;
                    break;
                default:
                    ret(core, -1);
                    return true;
            }
            LOG(ee_kernel, "SuspendThread(%u) -> %s", id, status_name(t.status));
            ret(core, static_cast<s32>(id));
            return true;
        }
        case nr::kResumeThread:
        case -nr::kIResumeThread: {
            const u32 id = self_or(a0);
            if (!valid(id) || id == current_) {
                ret(core, -1);
                return true;
            }
            Tcb& t = threads_[id];
            if (t.status == ths::SUSPEND) {
                make_ready(id);
            } else if (t.status == ths::WAITSUSPEND) {
                t.status = ths::WAIT;
            } else {
                ret(core, -1);
                return true;
            }
            LOG(ee_kernel, "ResumeThread(%u) -> %s", id, status_name(t.status));
            ret(core, static_cast<s32>(id));
            reschedule(core, site);
            return true;
        }

        // --- semaphores ---------------------------------------------------------------
        case nr::kCreateSema: {
            // ee_sema_t { int count, max_count, init_count, wait_threads; u32 attr, option; }
            if (!bus_) {
                ret(core, -1);
                return true;
            }
            s32 result = -1;
            for (u32 id = 1; id < kMaxSemas; ++id) {
                if (semas_[id].used) continue;
                Sema& s = semas_[id];
                s = Sema{};
                s.max_count = static_cast<s32>(bus_->read<u32>(a0 + soff::kMaxCount));
                s.init_count = static_cast<s32>(bus_->read<u32>(a0 + soff::kInitCount));
                s.attr = bus_->read<u32>(a0 + soff::kAttr);
                s.option = bus_->read<u32>(a0 + soff::kOption);
                s.count = s.init_count;
                s.wait_threads = 0;
                s.used = 1;
                LOG(ee_kernel, "CreateSema(init=%d max=%d attr=%08x option=%08x) -> %u", s.init_count, s.max_count,
                    s.attr, s.option, id);
                result = static_cast<s32>(id);
                break;
            }
            ret(core, result);
            return true;
        }
        case nr::kDeleteSema:
        case -nr::kIDeleteSema: {
            const u32 id = a0;
            if (!sema_valid(id)) {
                ret(core, -1);
                return true;
            }
            Sema& s = semas_[id];
            unsigned guard = 0;
            while (s.wait_head != kNoLink && guard++ < kMaxThreads) {
                const u32 tid = s.wait_head;
                LOG(ee_kernel, "DeleteSema(%u): releasing thread %u with -1", id, tid);
                release_waiting(tid, -1);  // unlinks it
            }
            s = Sema{};
            ret(core, static_cast<s32>(id));
            reschedule(core, site);
            return true;
        }
        case nr::kSignalSema:
        case -nr::kISignalSema: {
            const u32 id = a0;
            if (!sema_valid(id)) {
                ret(core, -1);
                return true;
            }
            Sema& s = semas_[id];
            s32 result = static_cast<s32>(id);
            if (s.wait_head != kNoLink) {
                const u32 tid = s.wait_head;  // FIFO (TODO(verify))
                release_waiting(tid, static_cast<s32>(id));
                LOG(ee_kernel, "%s(%u): released thread %u", number < 0 ? "iSignalSema" : "SignalSema", id, tid);
                if (number < 0) result = -2;  // ps2tek: iSignalSema reports a released waiter as -2
            } else {
                // TODO(verify): clamped at max_count, id still returned.
                if (s.count < s.max_count) ++s.count;
            }
            ret(core, result);
            reschedule(core, site);
            return true;
        }
        case nr::kWaitSema: {
            const u32 id = a0;
            if (!sema_valid(id)) {
                ret(core, -1);
                return true;
            }
            Sema& s = semas_[id];
            if (s.count > 0) {
                --s.count;
                ret(core, static_cast<s32>(id));
                return true;
            }
            if (!cur) {
                core.fatal("WaitSema would block with no current thread");
                return true;
            }
            if (frame_depth_ > 0) {
                core.fatal("WaitSema would block inside an interrupt handler");
                return true;
            }
            LOG(ee_kernel, "WaitSema(%u): thread %u blocks", id, current_);
            cur->status = ths::WAIT;
            cur->wait_type = tsw::SEMA;
            cur->wait_id = static_cast<u16>(id);
            q_push_tail(threads_, s.wait_head, s.wait_tail, current_);
            ++s.wait_threads;
            ret(core, static_cast<s32>(id));  // delivered by release_waiting
            dispatch_now(core, site);
            return true;
        }
        case nr::kPollSema:
        case -nr::kIPollSema: {
            const u32 id = a0;
            if (!sema_valid(id)) {
                ret(core, -1);
            } else if (semas_[id].count > 0) {
                --semas_[id].count;
                ret(core, static_cast<s32>(id));
            } else {
                ret(core, -1);
            }
            return true;
        }
        case nr::kReferSemaStatus:
        case -nr::kIReferSemaStatus: {
            const u32 id = a0;
            if (!sema_valid(id)) {
                ret(core, -1);
                return true;
            }
            if (a1 != 0 && bus_) {
                const Sema& s = semas_[id];
                bus_->write<u32>(a1 + soff::kCount, static_cast<u32>(s.count));
                bus_->write<u32>(a1 + soff::kMaxCount, static_cast<u32>(s.max_count));
                bus_->write<u32>(a1 + soff::kInitCount, static_cast<u32>(s.init_count));
                bus_->write<u32>(a1 + soff::kWaitThreads, static_cast<u32>(s.wait_threads));
                bus_->write<u32>(a1 + soff::kAttr, s.attr);
                bus_->write<u32>(a1 + soff::kOption, s.option);
            }
            ret(core, static_cast<s32>(id));
            return true;
        }
        default:
            return false;
    }
}

// --- save state ----------------------------------------------------------------------

void HleKernel::serialize_threads(Stream& st) {
    for (auto& t : threads_) {
        st.value(t.used);
        st.value(t.status);
        st.value(t.wait_type);
        st.value(t.wait_id);
        st.value(t.init_prio);
        st.value(t.cur_prio);
        st.value(t.func);
        st.value(t.stack);
        st.value(t.stack_size);
        st.value(t.gp);
        st.value(t.attr);
        st.value(t.option);
        st.value(t.arg);
        st.value(t.root);
        st.value(t.wakeup_count);
        st.value(t.q_prev);
        st.value(t.q_next);
        t.ctx.serialize(st);
    }
    st.array(ready_head_);
    st.array(ready_tail_);
    for (auto& s : semas_) {
        st.value(s.count);
        st.value(s.max_count);
        st.value(s.init_count);
        st.value(s.wait_threads);
        st.value(s.attr);
        st.value(s.option);
        st.value(s.used);
        st.value(s.wait_head);
        st.value(s.wait_tail);
    }
    st.value(current_);
    u8 dp = dispatch_pending_ ? 1 : 0, ha = hle_active_ ? 1 : 0;
    st.value(dp);
    st.value(ha);
    dispatch_pending_ = dp != 0;
    hle_active_ = ha != 0;
    st.value(dispatch_disable_depth_);
    st.value(thread_switches_);
    st.value(threads_created_);
    st.value(main_exit_code_);
    if (st.loading()) {
        // A corrupt file must fail the load, never index out of range.
        auto link_ok = [](u16 l, unsigned n) { return l == kNoLink || l < n; };
        if (current_ >= kMaxThreads || (current_ != 0 && !threads_[current_].used))
            st.fail("HLEK: current thread out of range");
        for (unsigned p = 0; p < kMaxPriorities; ++p) {
            if (!link_ok(ready_head_[p], kMaxThreads) || !link_ok(ready_tail_[p], kMaxThreads))
                st.fail("HLEK: ready queue link out of range");
        }
        for (const auto& t : threads_) {
            if (!link_ok(t.q_prev, kMaxThreads) || !link_ok(t.q_next, kMaxThreads)) st.fail("HLEK: thread link out of range");
            if (t.wait_id >= kMaxSemas) st.fail("HLEK: thread wait id out of range");
            if (t.cur_prio < 0 || t.cur_prio >= static_cast<s16>(kMaxPriorities) || t.init_prio < 0 ||
                t.init_prio >= static_cast<s16>(kMaxPriorities))
                st.fail("HLEK: thread priority out of range");
            if (t.used && t.status != ths::RUN && t.status != ths::READY && t.status != ths::WAIT &&
                t.status != ths::SUSPEND && t.status != ths::WAITSUSPEND && t.status != ths::DORMANT)
                st.fail("HLEK: thread status out of range");
        }
        for (const auto& s : semas_) {
            if (!link_ok(s.wait_head, kMaxThreads) || !link_ok(s.wait_tail, kMaxThreads))
                st.fail("HLEK: semaphore waiter link out of range");
        }
    }
}

}  // namespace ps2::ee
