// IOP thread manager (lane K, M3): thbase, thsemap, thevent, thmsgbx,
// thfpool, thvpool, alarms, DelayThread and the system clock, plus the
// scheduler seams lane R uses (thread_block/release, guest calls).
//
// Ground truth: the hardware-recorded ps2autotests kernel/iop/{thread,
// eventflag,messagebox,vpool} rows, ps2sdk iop/system/threadman (a
// reimplementation of Sony's module: struct layouts, KE_* codes, the
// scheduler's queue rules) and ps2sdk heaplib (vpool arithmetic). Where the
// hardware rows and the ps2sdk reimplementation disagree the rows win:
//   - CreateThread accepts only TH_ASM|TH_C|TH_UMODE (TH_NO_FILLSTACK and
//     TH_CLEAR_STACK -> KE_ILLEGAL_ATTR), priorities 1..126 (0 -> -403), the
//     stack-size check is unsigned (~0 -> KE_NO_MEMORY, 300 -> -404);
//   - a created thread reports current priority 0 until it is started;
//   - an EA_SINGLE event flag is busy only while a thread waits on it;
//   - pAllocateVpl compares the size with the pool size signed (-1 and -5
//     allocate a header-only block, -8 fails the heap with KE_NO_MEMORY).
//
// Scheduler (ps2sdk thcommon.c): 126 FIFO ready queues, the highest
// priority (lowest number) runs. A thread made ready by the running thread
// (StartThread, a wakeup, a signal) preempts it only if strictly more urgent;
// the preempted thread goes to the FRONT of its queue. Wakeups, yields and
// priority changes queue at the BACK. i-variants (interrupt context) only
// mark a dispatch pending; it runs when the outermost interrupt frame pops.
// Blocking calls and non-i calls from an interrupt handler return
// KE_ILLEGAL_CONTEXT (as the real kernel's QueryIntrContext check does);
// i-variants from a thread return it too.
//
// System clock: 36.864 MHz = one tick per 8 EE cycles. USec2SysClock =
// usec * 4608 / 125 (ps2sdk threadman's 0x1200/125); alarms and delays are
// at least USec2SysClock(100) = 3686 ticks (threadman's min_wait). They run
// on EventKind::IopKernel events (no IOP hardware timer is consumed; T5,
// which threadman would own, is marked allocated for timrman).
//
// Guest-call chains (iop_hle.h thread_guest_call): the first call saves the
// thread's context in Tcb::outer; the guest function returns through its
// trampoline slot and the continuation runs (k.in_cont, $v0 still the
// function's result). If the continuation starts no new guest call and the
// thread did not block or exit, the chain ends: the outer context resumes.
// ret() inside a continuation sets the outer $v0. A thread that blocks inside
// a continuation is parked on its outer context (it resumes the interrupted
// HLE call's return, $v0 = the release result); a wait::Rpc block made while
// servicing sifcmd:sceSifRpcLoop or an RPC continuation marks the thread
// cont::RpcLoop, and rpc_loop_resume() is called when it is switched in.
#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "iop/hle/iop_hle.h"
#include "iop/hle/iop_hle_kpriv.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"

namespace ps2::iop::hle {

using namespace kint;
using kcfg::kNoLink;

namespace {

constexpr u32 TH_ASM = 0x01000000u, TH_C = 0x02000000u, TH_UMODE = 0x00000008u;
constexpr u32 WEF_OR = 0x01u, WEF_CLEAR = 0x10u;
constexpr u32 EA_MULTI = 0x02u;
constexpr u32 SA_THPRI = 0x001u, SA_IHTHPRI = 0x100u;
constexpr u32 MBA_THPRI = 0x001u, MBA_MSPRI = 0x004u;
constexpr u32 VA_THPRI = 0x001u, VA_MEMBTM = 0x200u;
constexpr u32 FA_THPRI = 0x001u, FA_MEMBTM = 0x200u;
constexpr u32 kMinWait = 3686;  // USec2SysClock(100)
/// A fired alarm whose interrupt could not be taken yet is retried this many
/// EE cycles later (the hardware timer interrupt would stay pending).
constexpr Cycles kAlarmDefer = 256;
/// RESERVED_REGCTX_SIZE (0xB8) - sizeof(regctx) (0x98): the initial $sp sits
/// 0x20 below the top of the stack (ps2sdk thread_init_and_start).
constexpr u32 kInitialSpGap = 0x20;

Tcb& T(IopHle& h, u32 slot) { return h.k.threads[slot & (kcfg::kMaxThreads - 1)]; }
const Tcb& T(const IopHle& h, u32 slot) { return h.k.threads[slot & (kcfg::kMaxThreads - 1)]; }

u64 usec_to_clock(u32 usec) { return static_cast<u64>(usec) * 4608u / 125u; }

// --- intrusive lists over Tcb::q_prev/q_next ----------------------------------------------------

void q_push_back(IopHle& h, u16& head, u16& tail, u32 id) {
    Tcb& n = T(h, id);
    n.q_next = kNoLink;
    n.q_prev = tail;
    if (tail != kNoLink)
        T(h, tail).q_next = static_cast<u16>(id);
    else
        head = static_cast<u16>(id);
    tail = static_cast<u16>(id);
}

void q_push_front(IopHle& h, u16& head, u16& tail, u32 id) {
    Tcb& n = T(h, id);
    n.q_prev = kNoLink;
    n.q_next = head;
    if (head != kNoLink)
        T(h, head).q_prev = static_cast<u16>(id);
    else
        tail = static_cast<u16>(id);
    head = static_cast<u16>(id);
}

/// Insert `id` before `before` (kNoLink = at the back).
void q_insert_before(IopHle& h, u16& head, u16& tail, u32 id, u16 before) {
    if (before == kNoLink) {
        q_push_back(h, head, tail, id);
        return;
    }
    Tcb& n = T(h, id);
    Tcb& b = T(h, before);
    n.q_next = before;
    n.q_prev = b.q_prev;
    if (b.q_prev != kNoLink)
        T(h, b.q_prev).q_next = static_cast<u16>(id);
    else
        head = static_cast<u16>(id);
    b.q_prev = static_cast<u16>(id);
}

void q_remove(IopHle& h, u16& head, u16& tail, u32 id) {
    Tcb& n = T(h, id);
    if (n.q_prev != kNoLink)
        T(h, n.q_prev).q_next = n.q_next;
    else if (head == id)
        head = n.q_next;
    if (n.q_next != kNoLink)
        T(h, n.q_next).q_prev = n.q_prev;
    else if (tail == id)
        tail = n.q_prev;
    n.q_prev = n.q_next = kNoLink;
}

void ready_remove(IopHle& h, u32 slot) {
    const unsigned p = static_cast<unsigned>(T(h, slot).prio) & (kcfg::kMaxPrio - 1);
    q_remove(h, h.k.ready_head[p], h.k.ready_tail[p], slot);
}

void make_ready_front(IopHle& h, u32 slot) {
    Tcb& t = T(h, slot);
    t.status = ths::READY;
    const unsigned p = static_cast<unsigned>(t.prio) & (kcfg::kMaxPrio - 1);
    q_push_front(h, h.k.ready_head[p], h.k.ready_tail[p], slot);
}

/// Highest-priority ready thread slot, or kNoLink.
u32 highest_ready(const IopHle& h) {
    for (unsigned p = 0; p < kcfg::kMaxPrio; ++p)
        if (h.k.ready_head[p] != kNoLink) return h.k.ready_head[p];
    return kNoLink;
}
u32 highest_ready_prio(const IopHle& h) {
    for (unsigned p = 0; p < kcfg::kMaxPrio; ++p)
        if (h.k.ready_head[p] != kNoLink) return p;
    return 128;
}

/// Wait list insertion: FIFO, or by priority (before the first waiter that
/// is strictly less urgent: ps2sdk waitlist_insert).
void wait_insert(IopHle& h, WaitList& w, u32 slot, bool by_prio) {
    u16 before = kNoLink;
    if (by_prio) {
        const s16 p = T(h, slot).prio;
        for (u16 i = w.head, guard = 0; i != kNoLink && guard < kcfg::kMaxThreads; i = T(h, i).q_next, ++guard) {
            if (p < T(h, i).prio) {
                before = i;
                break;
            }
        }
    }
    q_insert_before(h, w.head, w.tail, slot, before);
    ++w.count;
}

// --- object tables ----------------------------------------------------------------------------------

template <class Obj, unsigned N>
s32 obj_slot(const Obj (&tab)[N], u32 handle, u32 type) {
    return handle_slot(handle, type, N, [&](u32 s) -> s32 { return tab[s].used ? tab[s].gen : -1; });
}

template <class Obj, unsigned N>
s32 obj_alloc(Obj (&tab)[N]) {
    for (u32 i = 1; i < N; ++i) {
        if (tab[i].used) continue;
        const u8 g = next_gen(tab[i].gen);
        kzero(tab[i]);
        tab[i].used = 1;
        tab[i].gen = g;
        tab[i].w.head = tab[i].w.tail = kNoLink;
        return static_cast<s32>(i);
    }
    return -1;
}

template <class Obj>
void obj_free(Obj& o) {
    const u8 g = o.gen;
    kzero(o);
    o.gen = g;
    o.w.head = o.w.tail = kNoLink;
}

WaitList* wait_list_of(IopHle& h, const Tcb& t) {
    switch (t.wait_type) {
        case wait::Sema: {
            const s32 s = obj_slot(h.k.semas, t.wait_id, htype::Sema);
            return s < 0 ? nullptr : &h.k.semas[s].w;
        }
        case wait::EventFlag: {
            const s32 s = obj_slot(h.k.evfs, t.wait_id, htype::Evf);
            return s < 0 ? nullptr : &h.k.evfs[s].w;
        }
        case wait::Mbx: {
            const s32 s = obj_slot(h.k.mbxs, t.wait_id, htype::Mbx);
            return s < 0 ? nullptr : &h.k.mbxs[s].w;
        }
        case wait::Vpl: {
            const s32 s = obj_slot(h.k.vpls, t.wait_id, htype::Vpl);
            return s < 0 ? nullptr : &h.k.vpls[s].w;
        }
        case wait::Fpl: {
            const s32 s = obj_slot(h.k.fpls, t.wait_id, htype::Fpl);
            return s < 0 ? nullptr : &h.k.fpls[s].w;
        }
        default: return nullptr;
    }
}

/// Is the wait list `t` sits on ordered by priority (the object's THPRI attr)?
bool wait_by_prio(IopHle& h, const Tcb& t) {
    s32 s;
    switch (t.wait_type) {
        case wait::Sema: return (s = obj_slot(h.k.semas, t.wait_id, htype::Sema)) >= 0 && (h.k.semas[s].attr & SA_THPRI);
        case wait::Mbx: return (s = obj_slot(h.k.mbxs, t.wait_id, htype::Mbx)) >= 0 && (h.k.mbxs[s].attr & MBA_THPRI);
        case wait::Vpl: return (s = obj_slot(h.k.vpls, t.wait_id, htype::Vpl)) >= 0 && (h.k.vpls[s].attr & VA_THPRI);
        case wait::Fpl: return (s = obj_slot(h.k.fpls, t.wait_id, htype::Fpl)) >= 0 && (h.k.fpls[s].attr & FA_THPRI);
        default: return false;
    }
}

// --- alarms -----------------------------------------------------------------------------------------

s32 alarm_alloc(IopHle& h) {
    for (u32 i = 0; i < kcfg::kMaxAlarms; ++i) {
        if (h.k.alarms[i].used) continue;
        kzero(h.k.alarms[i]);
        h.k.alarms[i].used = 1;
        h.k.alarms[i].ev = EventId{};
        return static_cast<s32>(i);
    }
    return -1;
}

void alarm_free(IopHle& h, u32 slot) {
    Alarm& a = h.k.alarms[slot % kcfg::kMaxAlarms];
    if (h.sched_) h.sched_->cancel(a.ev);
    kzero(a);
    a.ev = EventId{};
}

void alarm_arm(IopHle& h, u32 slot, Cycles at) {
    Alarm& a = h.k.alarms[slot % kcfg::kMaxAlarms];
    a.target = at;
    a.ev = h.schedule_timed(tkind::Alarm, slot, at);
}

// --- thread setup -----------------------------------------------------------------------------------

/// A fresh context for a thread about to start (ps2sdk thread_init_and_start):
/// $sp 0x20 below `top`, $ra = the thread-exit trampoline, SR/I_CTRL enabled.
void init_ctx(IopHle& h, u32 slot, u32 top, u32 a0, u32 a1) {
    Tcb& t = T(h, slot);
    kzero(t.ctx);
    kzero(t.outer);
    t.in_call = t.cont_block = 0;
    t.cont = cont::None;
    t.wait_type = wait::None;
    t.wait_id = t.wait_arg = t.wait_bits = 0;
    t.wakeup_count = 0;
    t.prio = t.init_prio;
    const u32 sp = (top - kInitialSpGap) & ~7u;
    t.ctx.gpr[kA0] = a0;
    t.ctx.gpr[kA0 + 1] = a1;
    t.ctx.gpr[kSp] = sp;
    t.ctx.gpr[kFp] = sp;
    t.ctx.gpr[kGp] = t.gp;
    t.ctx.gpr[kRa] = IopBus::trampoline_addr(slot::kThreadExit);
    t.ctx.pc = t.entry;
    t.ctx.sr = kThreadSr;
    t.ctx.ictrl = 1;
}

/// Free a thread slot, keeping its generation.
void tcb_free(IopHle& h, u32 slot) {
    Tcb& t = T(h, slot);
    if (t.stack) h.mem_free(t.stack);
    const u8 g = t.gen;
    kzero(t);
    t.gen = g;
    t.q_prev = t.q_next = kNoLink;
}

/// Terminate/exit bookkeeping: out of every list (delay alarm cancelled),
/// DORMANT, the wait cleared.
void make_dormant(IopHle& h, u32 slot) {
    Tcb& t = T(h, slot);
    if (t.status == ths::READY)
        ready_remove(h, slot);
    else if (t.status & ths::WAIT)
        unlink_wait(h, slot);
    t.status = ths::DORMANT;
    t.wait_type = wait::None;
    t.wait_id = 0;
    t.in_call = t.cont_block = 0;
    t.cont = cont::None;
}

void save_current(IopHle& h, Site site) {
    const u32 cur = h.k.current;
    if (cur == 0) return;
    Tcb& t = T(h, cur);
    if (!t.used || t.status == ths::DORMANT) return;
    if (h.k.in_cont && t.in_call) {
        // Leaving the thread inside a continuation: its registers belong to
        // the finished guest function; it resumes the outer context.
        t.ctx = t.outer;
        t.in_call = 0;
        t.cont_block = 1;
        return;
    }
    ctx_save(h, t.ctx, site);
}

void switch_to(IopHle& h, u32 next, Site site) {
    save_current(h, site);
    Tcb& t = T(h, next);
    LOG(iop_kernel, "switch %u -> %u (prio %d)", h.k.current, next, t.prio);
    h.k.current = next;
    t.status = ths::RUN;
    ctx_restore(h, t.ctx, site);
    h.core_->s.idle = false;
    ++h.k.thread_switches;
    on_switched_in(h, site);
}

/// ps2sdk thread_start: `slot` becomes READY at the back; the dispatcher
/// decides whether it preempts the caller.
void start_ready(IopHle& h, u32 slot, Site site) {
    make_ready_back(h, slot);
    h.reschedule(site);
}

/// The calling thread blocks (status/wait fields already set); $v0 was set
/// by the caller's ret().
void block_current(IopHle& h, Site site) { dispatch_now(h, site); }

bool current_valid(const IopHle& h) { return h.k.current != 0 && T(h, h.k.current).used; }

void write_thread_info(IopHle& h, u32 addr, const Tcb& t) {
    // iop_thread_info_t (0x44 bytes), ps2sdk thbase.h.
    for (u32 o = 0; o < 0x44; o += 4) h.wr32(addr + o, 0);
    h.wr32(addr + 0x00, t.attr);
    h.wr32(addr + 0x04, t.option);
    h.wr32(addr + 0x08, t.status);
    h.wr32(addr + 0x0C, t.entry);
    h.wr32(addr + 0x10, t.stack);
    h.wr32(addr + 0x14, t.stack_size);
    h.wr32(addr + 0x18, t.gp);
    h.wr32(addr + 0x1C, static_cast<u32>(static_cast<s32>(t.init_prio)));
    h.wr32(addr + 0x20, static_cast<u32>(static_cast<s32>(t.prio)));
    if (t.status & ths::WAIT) {
        // wait::Rpc is HLE-internal: reported as a sleep (TODO(verify)).
        const u32 wt = t.wait_type == wait::Rpc ? wait::Sleep : t.wait_type;
        h.wr32(addr + 0x24, wt);
        h.wr32(addr + 0x28, t.wait_type == wait::Delay ? t.wait_arg : (t.wait_type == wait::Rpc ? 0 : t.wait_id));
    }
    h.wr32(addr + 0x2C, t.wakeup_count);
    // regContext: the real kernel points at the saved registers on the
    // thread's stack; the HLE keeps them in C++ (TODO(verify) whether any
    // module reads it): 0.
}

}  // namespace

// --- kint: scheduler ---------------------------------------------------------------------------------

namespace kint {

s32 thread_slot(const IopHle& h, u32 handle) {
    return handle_slot(handle, htype::Thread, kcfg::kMaxThreads,
                       [&](u32 s) -> s32 { return (s != 0 && T(h, s).used) ? T(h, s).gen : -1; });
}

u32 thread_handle(const IopHle& h, u32 slot) {
    if (slot == 0 || slot >= kcfg::kMaxThreads || !T(h, slot).used) return 0;
    return make_handle(htype::Thread, slot, T(h, slot).gen);
}

void make_ready_back(IopHle& h, u32 slot) {
    Tcb& t = T(h, slot);
    t.status = ths::READY;
    const unsigned p = static_cast<unsigned>(t.prio) & (kcfg::kMaxPrio - 1);
    q_push_back(h, h.k.ready_head[p], h.k.ready_tail[p], slot);
}

void dispatch_now(IopHle& h, Site site) {
    h.k.dispatch_pending = 0;
    const u32 cand = highest_ready(h);
    const u32 cur = h.k.current;
    if (cur != 0 && T(h, cur).used) {
        Tcb& c = T(h, cur);
        if (c.status == ths::RUN) {
            if (cand == kNoLink || T(h, cand).prio >= c.prio) return;
            make_ready_front(h, cur);  // preempted: FRONT of its queue
        } else if (c.status == ths::READY && cand == cur) {
            // Yielded, but nothing else of its priority (or better) is ready.
            ready_remove(h, cur);
            c.status = ths::RUN;
            return;
        }
    }
    if (cand == kNoLink) {
        go_idle(h, site);
        return;
    }
    ready_remove(h, cand);
    if (cand == cur) {
        T(h, cur).status = ths::RUN;
        return;
    }
    switch_to(h, cand, site);
}

void go_idle(IopHle& h, Site site) {
    save_current(h, site);
    if (h.k.current != 0)
        LOG(iop_kernel, "idle (thread %u status %02x wait %u id %08x pc %08x)", h.k.current, T(h, h.k.current).status,
            T(h, h.k.current).wait_type, T(h, h.k.current).wait_id, h.core_->s.gpr[31]);
    h.k.current = 0;
    IopState& s = h.core_->s;
    redirect(s, IopBus::trampoline_addr(slot::kIdle), site);
    s.gpr[kSp] = IopHle::kIdleStackTop;
    s.gpr[kGp] = h.k.last_gp;
    s.cop0[cop0::STATUS] = kThreadSr;
    if (h.intc_) h.intc_->set_ctrl(1);
    s.irq_recheck = true;
    s.idle = true;
    h.core_->request_stop(StopReason::Idle, 0);
    harness_check(h);
}

void harness_check(IopHle& h) {
    if (!h.k.harness || h.k.harness_module == 0) return;
    const Module& m = h.k.modules[(h.k.harness_module - 1) % kcfg::kModules];
    if (m.state == mstate::Starting || m.state == mstate::Loaded) return;
    if (h.k.current != 0 || h.k.frame_depth != 0) return;
    if (highest_ready(h) != kNoLink) return;
    if (h.sched_ && h.sched_->pending(EventKind::IopKernel)) return;
    if (h.k.line_len) flush_line(h);
    LOG(iop_kernel, "harness: module entry returned and nothing is left to run: stop");
    h.core_->request_stop(StopReason::ExitPort, 0);
}

void exit_current(IopHle& h, Site site, bool del) {
    const u32 cur = h.k.current;
    if (cur == 0 || !T(h, cur).used) {
        h.core_->fatal("IOP ExitThread with no current thread");
        return;
    }
    LOG(iop_kernel, "%s: thread %u", del ? "ExitDeleteThread" : "ExitThread", cur);
    make_dormant(h, cur);
    if (del) tcb_free(h, cur);
    dispatch_now(h, site);
}

void on_switched_in(IopHle& h, Site site) {
    const u32 cur = h.k.current;
    Tcb& t = T(h, cur);
    t.cont_block = 0;
    // cont::RpcLoop on a thread that is NOT inside a guest call means "parked
    // in sceSifRpcLoop": re-enter the loop. With in_call set the same value is
    // the continuation of an RPC function that was preempted or blocked
    // mid-call (e.g. Disgaea's padman starting a higher-priority thread from
    // its RPC handler): the function must resume, not be abandoned.
    if (t.cont == cont::RpcLoop && !t.in_call) {
        t.cont = cont::None;
        h.rpc_loop_resume(thread_handle(h, cur), site);
    }
}

void unlink_wait(IopHle& h, u32 slot) {
    Tcb& t = T(h, slot);
    if (t.wait_type == wait::Delay) {
        const u32 a = t.wait_id % kcfg::kMaxAlarms;
        if (h.k.alarms[a].used && h.k.alarms[a].kind == akind::Delay && h.k.alarms[a].thread == slot) alarm_free(h, a);
        return;
    }
    if (WaitList* w = wait_list_of(h, t)) {
        q_remove(h, w->head, w->tail, slot);
        if (w->count > 0) --w->count;
    }
}

void wake(IopHle& h, u32 slot, s32 result) {
    Tcb& t = T(h, slot);
    if (!t.used || !(t.status & ths::WAIT)) return;
    unlink_wait(h, slot);
    t.wait_type = wait::None;
    t.wait_id = 0;
    t.ctx.gpr[kV0] = static_cast<u32>(result);
    if (t.status == ths::WAITSUSPEND)
        t.status = ths::SUSPEND;
    else
        make_ready_back(h, slot);
    h.k.dispatch_pending = 1;
}

bool guest_call_returned(IopHle& h, u32 ret_slot, Site site) {
    const u32 cur = h.k.current;
    if (cur == 0 || !T(h, cur).used || !T(h, cur).in_call || in_intr(h)) {
        h.core_->fatal("IOP guest-call return with no guest call in progress");
        return true;
    }
    Tcb& t = T(h, cur);
    const u8 c = t.cont;
    const u32 carg = t.cont_arg;
    const u32 seq = t.call_seq;
    t.cont = cont::None;
    h.k.in_cont = 1;
    h.k.cont_now = c;
    const s32 result = static_cast<s32>(h.core_->s.gpr[kV0]);
    bool known = true;
    switch (ret_slot) {
        case slot::kModuleEntry: module_entry_returned(h, carg, result, site); break;
        case slot::kRpcFunction: h.rpc_function_returned(thread_handle(h, cur), site); break;
        default:
            if (c == cont::ModuleEntry)
                module_entry_returned(h, carg, result, site);
            else if (c == cont::RpcExec || c == cont::RpcLoop)
                h.rpc_function_returned(thread_handle(h, cur), site);
            else if (c == kContInvoke)
                h.ret(result);  // CpuInvokeInKmode returns the function's result
            else
                known = false;
            break;
    }
    h.k.in_cont = 0;
    h.k.cont_now = cont::None;
    if (!known) {
        h.core_->fatal("IOP guest call returned with an unknown continuation");
        return true;
    }
    // The chain is over unless the continuation moved on.
    if (h.k.current == cur && T(h, cur).used && T(h, cur).status == ths::RUN && T(h, cur).in_call &&
        T(h, cur).call_seq == seq) {
        T(h, cur).in_call = 0;
        ctx_restore(h, T(h, cur).outer, site);
    }
    if (h.k.dispatch_pending && !in_intr(h)) h.reschedule(site);
    return true;
}

// --- event flags (shared with vblank) ------------------------------------------------------------------

s32 evf_create_internal(IopHle& h, u32 attr, u32 bits) {
    const s32 s = obj_alloc(h.k.evfs);
    if (s < 0) return ke::NO_MEMORY;
    EventFlag& e = h.k.evfs[s];
    e.attr = attr;
    e.bits = e.init_bits = bits;
    return static_cast<s32>(make_handle(htype::Evf, static_cast<u32>(s), e.gen));
}

/// Set bits and release every waiter whose condition now holds (in queue
/// order, stopping once the pattern is cleared). Returns the wakeups.
static unsigned evf_set(IopHle& h, EventFlag& e, u32 bits) {
    e.bits |= bits;
    unsigned woke = 0;
    u16 i = e.w.head;
    for (unsigned guard = 0; i != kNoLink && guard < kcfg::kMaxThreads; ++guard) {
        if (e.bits == 0) break;
        const u16 next = T(h, i).q_next;
        Tcb& t = T(h, i);
        const bool match = (t.wait_mode & WEF_OR) ? (t.wait_bits & e.bits) != 0 : (t.wait_bits & e.bits) == t.wait_bits;
        if (match) {
            if (t.wait_arg) h.wr32(t.wait_arg, e.bits);
            if (t.wait_mode & WEF_CLEAR) e.bits = 0;
            wake(h, i, ke::OK);
            ++woke;
        }
        i = next;
    }
    return woke;
}

void evf_set_internal(IopHle& h, u32 handle, u32 bits) {
    const s32 s = obj_slot(h.k.evfs, handle, htype::Evf);
    if (s >= 0 && bits) evf_set(h, h.k.evfs[s], bits);
}

void evf_clear_internal(IopHle& h, u32 handle, u32 bits) {
    const s32 s = obj_slot(h.k.evfs, handle, htype::Evf);
    if (s >= 0) h.k.evfs[s].bits &= bits;
}

void evf_wait(IopHle& h, u32 handle, u32 bits, u32 mode, u32 resbits, Site site) {
    if (in_intr(h)) return h.ret(ke::ILLEGAL_CONTEXT);
    if (mode & ~(WEF_OR | WEF_CLEAR)) return h.ret(ke::ILLEGAL_MODE);
    if (bits == 0) return h.ret(ke::EVF_ILPAT);
    const s32 s = obj_slot(h.k.evfs, handle, htype::Evf);
    if (s < 0) return h.ret(ke::UNKNOWN_EVFID);
    EventFlag& e = h.k.evfs[s];
    if (!(e.attr & EA_MULTI) && e.w.count > 0) return h.ret(ke::EVF_MULTI);
    const bool match = (mode & WEF_OR) ? (e.bits & bits) != 0 : (e.bits & bits) == bits;
    if (match) {
        if (resbits) h.wr32(resbits, e.bits);
        if (mode & WEF_CLEAR) e.bits = 0;
        return h.ret(ke::OK);
    }
    Tcb& t = T(h, h.k.current);
    t.status = ths::WAIT;
    t.wait_type = wait::EventFlag;
    t.wait_id = handle;
    t.wait_bits = bits;
    t.wait_mode = static_cast<u8>(mode);
    t.wait_arg = resbits;
    wait_insert(h, e.w, h.k.current, false);
    h.ret(ke::OK);
    block_current(h, site);
}

// --- timed work --------------------------------------------------------------------------------------------

bool alarms_pending(const IopHle& h) {
    for (const auto& a : h.k.alarms)
        if (a.used) return true;
    return false;
}

void timed_event(IopHle& h, u32 kind, u32 index, Site site) {
    if (kind != tkind::Alarm || index >= kcfg::kMaxAlarms) return;
    Alarm& a = h.k.alarms[index];
    if (!a.used) return;
    a.ev = EventId{};
    if (!h.core_ || h.core_->s.halted) return;
    const IopState& s = h.core_->s;
    const bool can_take = !in_intr(h) && (s.cop0[cop0::STATUS] & cop0::status::IEC) && h.intc_ && h.intc_->ctrl() != 0;
    if (!can_take) {
        a.ev = h.schedule_timed(tkind::Alarm, index, now(h) + kAlarmDefer);
        return;
    }
    h.core_->commit_load();
    h.k.site_now = static_cast<u8>(site);
    if (a.kind == akind::Delay) {
        const u32 slot = a.thread;
        alarm_free(h, index);
        if (T(h, slot).used && (T(h, slot).status & ths::WAIT) && T(h, slot).wait_type == wait::Delay) {
            T(h, slot).wait_type = wait::None;  // the alarm is gone already
            wake(h, slot, ke::OK);
        }
        h.reschedule(site);
        return;
    }
    // A user alarm: the handler runs in an interrupt frame, $a0 = arg; it
    // returns the next interval in system clocks (0 = done).
    Frame* f = push_frame(h, fkind::Alarm, site);
    if (!f) return;
    f->cursor = static_cast<u16>(index);
    frame_call(h, a.handler, a.arg, 0, slot::kAlarmHandler, site);
}

/// The alarm handler of the top frame returned with $v0 = next interval.
bool alarm_frame_returned(IopHle& h, u32 index, u32 v0) {
    if (index >= kcfg::kMaxAlarms) return false;
    Alarm& a = h.k.alarms[index];
    if (!a.used || a.kind != akind::User) return true;  // cancelled from inside the handler
    if (v0 == 0) {
        alarm_free(h, index);
        return true;
    }
    const u64 clocks = v0 < kMinWait ? kMinWait : v0;
    alarm_arm(h, index, a.target + static_cast<Cycles>(clocks * 8u));
    return true;
}

void serialize_threads_fixup(IopHle&) {}

}  // namespace kint

// --- seams (iop_hle.h) ---------------------------------------------------------------------------------------

s32 IopHle::thread_create(u32 attr, u32 entry, s32 prio, u32 stack_size, u32 option, u32 gp) {
    if (in_intr(*this)) return ke::ILLEGAL_CONTEXT;
    if (attr & ~(TH_ASM | TH_C | TH_UMODE)) return ke::ILLEGAL_ATTR;
    if (prio < 1 || prio > 126) return ke::ILLEGAL_PRIORITY;
    if (entry & 3u) return ke::ILLEGAL_ENTRY;
    if (stack_size < 0x130u) return ke::ILLEGAL_STACK_SIZE;
    const u64 aligned = (static_cast<u64>(stack_size) + 0xFFu) & ~u64{0xFF};
    if (aligned > kRamSize) return ke::NO_MEMORY;
    u32 slot = 0;
    for (u32 i = 1; i < kcfg::kMaxThreads; ++i) {
        if (!k.threads[i].used) {
            slot = i;
            break;
        }
    }
    if (slot == 0) return ke::NO_MEMORY;
    const u32 stack = mem_alloc(static_cast<u32>(aligned), 1, 0);
    if (stack == 0) return ke::NO_MEMORY;
    Tcb& t = k.threads[slot];
    const u8 g = next_gen(t.gen);
    kzero(t);
    t.used = 1;
    t.gen = g;
    t.q_prev = t.q_next = kNoLink;
    t.status = ths::DORMANT;
    t.prio = 0;  // hardware row thread/create: "curr prio: 00" until started
    t.init_prio = static_cast<s16>(prio);
    t.entry = entry;
    t.stack = stack;
    t.stack_size = static_cast<u32>(aligned);
    t.gp = gp;
    t.attr = attr;
    t.option = option;
    // M6: a fresh stack reads as zero. ps2sdk's reimplementation fills it
    // with 0xFF (minus 0x30 bytes), but no hardware row pins the fill (the
    // BIOS threadman even rejects TH_NO_FILLSTACK), and Sony's sio2d thread
    // entry (0x21ae4 in Kingdom Hearts II) reads an uninitialized local as a
    // slot index: with 0xFF it wrote its own device table at slot -1 and
    // faulted (Kingdom Hearts II, Shadow of the Colossus, God of War I/II,
    // Tales of Legendia, Viewtiful Joe), with zeros it runs.
    // TODO(verify): the hardware's fresh-stack contents.
    if (auto sp = ram_span(stack, static_cast<u32>(aligned) - 0x30u); !sp.empty()) std::memset(sp.data(), 0x00, sp.size());
    const u32 id = make_handle(htype::Thread, slot, g);
    LOG(iop_kernel, "CreateThread(entry=%08x prio=%d stack=%08x+%x attr=%08x) -> %08x", entry, prio, stack,
        static_cast<u32>(aligned), attr, id);
    return static_cast<s32>(id);
}

s32 IopHle::thread_start(u32 id, u32 arg0, Site site) {
    if (in_intr(*this)) return ke::ILLEGAL_CONTEXT;
    if (id == 0) return ke::ILLEGAL_THID;
    const s32 slot = thread_slot(*this, id);
    if (slot < 0) return ke::UNKNOWN_THID;
    Tcb& t = k.threads[slot];
    if (t.status != ths::DORMANT) return ke::NOT_DORMANT;
    init_ctx(*this, static_cast<u32>(slot), t.stack + ((t.stack_size + 3u) & ~3u), arg0, 0);
    LOG(iop_kernel, "StartThread(%08x, %08x): pc %08x prio %d", id, arg0, t.entry, t.prio);
    start_ready(*this, static_cast<u32>(slot), site);
    return ke::OK;
}

u32 IopHle::current_thread() const { return thread_handle(*this, k.current); }

void IopHle::thread_block(u8 wait_type, u32 wait_id, Site site) {
    if (in_intr(*this) || !current_valid(*this)) {
        core_->fatal("IOP thread_block outside a thread");
        return;
    }
    Tcb& t = k.threads[k.current];
    t.status = ths::WAIT;
    t.wait_type = wait_type;
    t.wait_id = wait_id;
    if (wait_type == wait::Rpc) {
        const bool in_rpc_loop =
            k.call_id == ((static_cast<u16>(Lib::sifcmd) << 8) | static_cast<u16>(ord::sifcmd::sceSifRpcLoop));
        const bool in_rpc_cont = k.in_cont && (k.cont_now == cont::RpcExec || k.cont_now == cont::RpcLoop);
        if (in_rpc_loop || in_rpc_cont) {
            t.cont = cont::RpcLoop;
            t.cont_arg = wait_id;
        }
    }
    block_current(*this, site);
}

void IopHle::thread_release(u32 id, s32 result, bool from_intr) {
    const s32 slot = thread_slot(*this, id);
    if (slot < 0) return;
    wake(*this, static_cast<u32>(slot), result);
    (void)from_intr;  // the dispatch is pending either way (reschedule() runs it)
}

void IopHle::reschedule(Site site) {
    if (in_intr(*this)) {
        k.dispatch_pending = 1;
        return;
    }
    dispatch_now(*this, site);
}

void IopHle::thread_guest_call(u32 id, u32 fn, const u32 (&a)[4], u8 cont_kind, u32 cont_arg, u32 ret_slot, Site site) {
    const s32 sl = id == 0 ? static_cast<s32>(k.current) : thread_slot(*this, id);
    if (sl <= 0) {
        core_->fatal("IOP guest call on an unknown thread");
        return;
    }
    const u32 slot = static_cast<u32>(sl);
    Tcb& t = k.threads[slot];
    const u32 ra = IopBus::trampoline_addr(ret_slot);
    if (slot == k.current && t.status == ths::RUN) {
        IopContext now_ctx;
        ctx_save(*this, now_ctx, site);
        if (!t.in_call) {
            t.outer = now_ctx;
            t.in_call = 1;
        }
        IopState& s = core_->s;
        for (unsigned i = 0; i < 4; ++i) s.gpr[kA0 + i] = a[i];
        s.gpr[kRa] = ra;
        s.gpr[kSp] = (t.outer.gpr[kSp] - 0x20u) & ~7u;
        redirect(s, fn, site);
    } else if (t.status == ths::READY) {
        if (!t.in_call) {
            t.outer = t.ctx;
            t.in_call = 1;
        }
        for (unsigned i = 0; i < 4; ++i) t.ctx.gpr[kA0 + i] = a[i];
        t.ctx.gpr[kRa] = ra;
        t.ctx.gpr[kSp] = (t.outer.gpr[kSp] - 0x20u) & ~7u;
        t.ctx.pc = fn;
        t.cont_block = 0;
    } else {
        core_->fatal("IOP guest call on a thread that is neither running nor ready");
        return;
    }
    t.cont = cont_kind;
    t.cont_arg = cont_arg;
    ++t.call_seq;
}

s32 IopHle::spawn_guest_call(u32 fn, u32 a0, u32 a1, u32 gp, s32 prio, u8 cont_kind, u32 cont_arg, Site site) {
    const s32 id = thread_create(TH_C, fn, prio, kModuleStack, 0, gp);
    if (id < 0) return id;
    const u32 slot = static_cast<u32>(thread_slot(*this, static_cast<u32>(id)));
    Tcb& t = k.threads[slot];
    t.hle_owned = 1;
    // C2: a module entry stands in for modload's own loader thread, whose
    // stack below modload's frames holds threadman's CreateThread fill
    // (ps2sdk thbase.c: 0xFF, minus 0x30 bytes), not zeros (M6 keeps zeros
    // for guest threads). Ratchet & Clank: Up Your Arsenal's IOP_stas
    // compares an uninitialized local with 0 / "Deci" / "cdvd" to decode
    // its buffer address. TODO(verify): the hardware's stale contents.
    if (cont_kind == cont::ModuleEntry)
        if (auto sp = ram_span(t.stack, t.stack_size - 0x30u); !sp.empty()) std::memset(sp.data(), 0xFF, sp.size());
    init_ctx(*this, slot, t.stack + t.stack_size, a0, a1);
    // The chain's outer context is the thread-exit trampoline: when the
    // continuation is done the thread exits (and, being HLE-owned, is deleted).
    t.outer = t.ctx;
    t.outer.pc = IopBus::trampoline_addr(slot::kThreadExit);
    t.in_call = 1;
    const u32 ret_slot = cont_kind == cont::ModuleEntry ? slot::kModuleEntry
                         : (cont_kind == cont::RpcExec || cont_kind == cont::RpcLoop) ? slot::kRpcFunction
                                                                                         : slot::kGuestCall;
    t.ctx.gpr[kRa] = IopBus::trampoline_addr(ret_slot);
    t.cont = cont_kind;
    t.cont_arg = cont_arg;
    ++t.call_seq;
    start_ready(*this, slot, site);
    return id;
}

void IopHle::thread_exit_current(Site site) {
    if (!current_valid(*this)) {
        core_->fatal("IOP thread_exit_current with no current thread");
        return;
    }
    exit_current(*this, site, k.threads[k.current].hle_owned != 0);
}

EventId IopHle::schedule_timed(u32 kind, u32 index, Cycles at) {
    if (!sched_) return EventId{};
    return sched_->schedule(EventKind::IopKernel, at, (static_cast<u64>(kind) << 32) | index);
}

// --- the thread libraries ------------------------------------------------------------------------------------------

namespace {

/// Shared by the i- and non-i variants: `intr` says which context the call
/// requires. Returns false when the context is wrong (ret already done).
bool context_ok(IopHle& h, bool intr) {
    if (in_intr(h) != intr) {
        h.ret(ke::ILLEGAL_CONTEXT);
        return false;
    }
    return true;
}

bool call_thbase(IopHle& h, u16 ord, Site site) {
    namespace o = ord::thbase;
    auto& k = h.k;
    const u32 a0 = h.arg(0), a1 = h.arg(1), a2 = h.arg(2);
    switch (ord) {
        case o::CreateThread: {
            // iop_thread_t {attr, option, thread, stacksize, priority}
            h.ret(h.thread_create(h.rd32(a0), h.rd32(a0 + 8), static_cast<s32>(h.rd32(a0 + 16)), h.rd32(a0 + 12),
                                  h.rd32(a0 + 4), h.core_->s.gpr[kGp]));
            return true;
        }
        case o::DeleteThread: {
            if (!context_ok(h, false)) return true;
            if (a0 == 0) return h.ret(ke::ILLEGAL_THID), true;
            const s32 s = thread_slot(h, a0);
            if (s < 0) return h.ret(ke::UNKNOWN_THID), true;
            if (k.threads[s].status != ths::DORMANT) return h.ret(ke::NOT_DORMANT), true;
            tcb_free(h, static_cast<u32>(s));
            h.ret(ke::OK);
            return true;
        }
        case o::StartThread: {
            h.ret(ke::OK);
            const s32 r = h.thread_start(a0, a1, site);
            if (r < 0) h.ret(r);
            return true;
        }
        case o::StartThreadArgs: {
            if (!context_ok(h, false)) return true;
            if (a0 == 0) return h.ret(ke::ILLEGAL_THID), true;
            const s32 s = thread_slot(h, a0);
            if (s < 0) return h.ret(ke::UNKNOWN_THID), true;
            Tcb& t = k.threads[s];
            if (t.status != ths::DORMANT) return h.ret(ke::NOT_DORMANT), true;
            const u32 args = a1;
            const u32 top = t.stack + ((t.stack_size + 3u) & ~3u);
            const u32 alen = (args + 3u) & ~3u;
            if (alen > t.stack_size / 2) return h.ret(ke::ILLEGAL_SIZE), true;  // TODO(verify): no hardware check
            const u32 argbuf = top - alen;
            if (args > 0 && a2 != 0)
                for (u32 i = 0; i < args; ++i) h.wr8(argbuf + i, h.rd8(a2 + i));
            init_ctx(h, static_cast<u32>(s), argbuf, args, argbuf);
            h.ret(ke::OK);
            start_ready(h, static_cast<u32>(s), site);
            return true;
        }
        case o::ExitThread:
        case o::ExitDeleteThread: {
            if (!context_ok(h, false)) return true;
            if (!current_valid(h)) {
                h.core_->fatal("IOP ExitThread with no current thread");
                return true;
            }
            exit_current(h, site, ord == o::ExitDeleteThread || k.threads[k.current].hle_owned);
            return true;
        }
        case o::TerminateThread:
        case o::iTerminateThread: {
            const bool intr = ord == o::iTerminateThread;
            if (!context_ok(h, intr)) return true;
            if (a0 == 0 && intr) return h.ret(ke::ILLEGAL_THID), true;
            const s32 s = a0 == 0 ? static_cast<s32>(k.current) : thread_slot(h, a0);
            if (s <= 0) return h.ret(ke::UNKNOWN_THID), true;
            Tcb& t = k.threads[s];
            if (t.status == ths::DORMANT) return h.ret(ke::DORMANT), true;
            if (static_cast<u32>(s) == k.current) {
                if (!intr) return h.ret(ke::ILLEGAL_THID), true;  // TODO(verify): self from a thread
                t.status = ths::DORMANT;  // the interrupted thread: dispatched away at the frame's end
                k.dispatch_pending = 1;
                return h.ret(ke::OK), true;
            }
            make_dormant(h, static_cast<u32>(s));
            h.ret(ke::OK);
            return true;
        }
        case o::DisableDispatchThread:
        case o::EnableDispatchThread:
            // ps2sdk threadman: both return KE_ERROR (the IOP kernel has no
            // dispatch lock). TODO(verify) on hardware.
            STUB("iop.thbase", "Disable/EnableDispatchThread -> KE_ERROR");
            h.ret(ke::ERROR);
            return true;
        case o::ChangeThreadPriority:
        case o::iChangeThreadPriority: {
            const bool intr = ord == o::iChangeThreadPriority;
            if (!context_ok(h, intr)) return true;
            if (a0 == 0 && intr) return h.ret(ke::ILLEGAL_THID), true;
            const s32 s = a0 == 0 ? static_cast<s32>(k.current) : thread_slot(h, a0);
            if (s <= 0) return h.ret(ke::UNKNOWN_THID), true;
            Tcb& t = k.threads[s];
            if (t.status == ths::DORMANT) return h.ret(ke::DORMANT), true;
            s32 prio = static_cast<s32>(a1);
            if (prio == 0) prio = current_valid(h) ? k.threads[k.current].prio : t.prio;
            if (static_cast<u32>(prio - 1) >= 126u) return h.ret(ke::ILLEGAL_PRIORITY), true;
            h.ret(ke::OK);
            if (static_cast<u32>(s) == k.current) {
                if (intr) {
                    // Interrupted thread: requeued at the back, dispatch pending.
                    t.prio = static_cast<s16>(prio);
                    make_ready_back(h, k.current);
                    k.dispatch_pending = 1;
                } else if (static_cast<u32>(prio) >= highest_ready_prio(h)) {
                    t.prio = static_cast<s16>(prio);
                    make_ready_back(h, k.current);  // yields to equal/higher priority
                    dispatch_now(h, site);
                } else {
                    t.prio = static_cast<s16>(prio);
                }
                return true;
            }
            if (t.status == ths::READY) {
                ready_remove(h, static_cast<u32>(s));
                t.prio = static_cast<s16>(prio);
                make_ready_back(h, static_cast<u32>(s));
                if (intr)
                    k.dispatch_pending = 1;
                else
                    h.reschedule(site);
                return true;
            }
            t.prio = static_cast<s16>(prio);
            if ((t.status & ths::WAIT)) {
                // A priority-ordered wait list is re-sorted.
                if (WaitList* w = wait_list_of(h, t); w && wait_by_prio(h, t)) {
                    q_remove(h, w->head, w->tail, static_cast<u32>(s));
                    --w->count;
                    wait_insert(h, *w, static_cast<u32>(s), true);
                }
            }
            return true;
        }
        case o::RotateThreadReadyQueue:
        case o::iRotateThreadReadyQueue: {
            const bool intr = ord == o::iRotateThreadReadyQueue;
            if (!context_ok(h, intr)) return true;
            u32 prio = a0;
            if (prio >= 127u) return h.ret(ke::ILLEGAL_PRIORITY), true;
            const bool have_cur = current_valid(h);
            if (prio == 0) {
                prio = have_cur ? static_cast<u32>(k.threads[k.current].prio) : 127u;
                if (intr) {
                    const u32 hp = highest_ready_prio(h);
                    if (hp < prio) prio = hp;
                }
                if (prio >= 127u) return h.ret(ke::OK), true;
            }
            h.ret(ke::OK);
            if (k.ready_head[prio] == kNoLink) return true;
            if (have_cur && k.threads[k.current].status == ths::RUN &&
                static_cast<u32>(k.threads[k.current].prio) == prio) {
                make_ready_back(h, k.current);
                if (intr)
                    k.dispatch_pending = 1;
                else
                    dispatch_now(h, site);
            } else {
                const u32 head = k.ready_head[prio];
                q_remove(h, k.ready_head[prio], k.ready_tail[prio], head);
                q_push_back(h, k.ready_head[prio], k.ready_tail[prio], head);
            }
            return true;
        }
        case o::ReleaseWaitThread:
        case o::iReleaseWaitThread: {
            const bool intr = ord == o::iReleaseWaitThread;
            if (!context_ok(h, intr)) return true;
            if (a0 == 0) return h.ret(ke::ILLEGAL_THID), true;
            const s32 s = thread_slot(h, a0);
            if (!intr && s > 0 && static_cast<u32>(s) == k.current) return h.ret(ke::ILLEGAL_THID), true;
            if (s <= 0) return h.ret(ke::UNKNOWN_THID), true;
            if (!(k.threads[s].status & ths::WAIT)) return h.ret(ke::NOT_WAIT), true;
            h.ret(ke::OK);
            wake(h, static_cast<u32>(s), ke::RELEASE_WAIT);
            if (!intr) h.reschedule(site);
            return true;
        }
        case o::GetThreadId:
            if (!context_ok(h, false)) return true;
            h.ret(static_cast<s32>(h.current_thread()));
            return true;
        case o::CheckThreadStack: {
            if (in_intr(h) || !current_valid(h)) return h.ret(0), true;
            h.ret(static_cast<s32>(h.core_->s.gpr[kSp] - k.threads[k.current].stack));
            return true;
        }
        case o::ReferThreadStatus:
        case o::iReferThreadStatus: {
            const bool intr = ord == o::iReferThreadStatus;
            if (!intr && !context_ok(h, false)) return true;
            if (a0 == 0 && intr) return h.ret(ke::ILLEGAL_THID), true;
            const s32 s = a0 == 0 ? static_cast<s32>(k.current) : thread_slot(h, a0);
            if (s <= 0) return h.ret(ke::UNKNOWN_THID), true;
            if (a1) write_thread_info(h, a1, k.threads[s]);
            h.ret(ke::OK);
            return true;
        }
        case o::SleepThread: {
            if (!context_ok(h, false)) return true;
            Tcb& t = k.threads[k.current];
            h.ret(ke::OK);
            if (t.wakeup_count > 0) {
                --t.wakeup_count;
                return true;
            }
            t.status = ths::WAIT;
            t.wait_type = wait::Sleep;
            t.wait_id = 0;
            block_current(h, site);
            return true;
        }
        case o::WakeupThread:
        case o::iWakeupThread: {
            const bool intr = ord == o::iWakeupThread;
            if (!context_ok(h, intr)) return true;
            if (a0 == 0) return h.ret(ke::ILLEGAL_THID), true;
            const s32 s = thread_slot(h, a0);
            if (!intr && s > 0 && static_cast<u32>(s) == k.current) return h.ret(ke::ILLEGAL_THID), true;
            if (s <= 0) return h.ret(ke::UNKNOWN_THID), true;
            Tcb& t = k.threads[s];
            if (t.status == ths::DORMANT) return h.ret(ke::DORMANT), true;
            h.ret(ke::OK);
            if ((t.status & ths::WAIT) && t.wait_type == wait::Sleep) {
                wake(h, static_cast<u32>(s), ke::OK);
                if (!intr) h.reschedule(site);
            } else {
                ++t.wakeup_count;
            }
            return true;
        }
        case o::CancelWakeupThread:
        case o::iCancelWakeupThread: {
            const bool intr = ord == o::iCancelWakeupThread;
            if (!context_ok(h, intr)) return true;
            if (a0 == 0 && intr) return h.ret(ke::ILLEGAL_THID), true;
            const s32 s = a0 == 0 ? static_cast<s32>(k.current) : thread_slot(h, a0);
            if (s <= 0) return h.ret(ke::UNKNOWN_THID), true;
            const u32 old = k.threads[s].wakeup_count;
            k.threads[s].wakeup_count = 0;
            h.ret(static_cast<s32>(old));
            return true;
        }
        case o::SuspendThread:
        case o::iSuspendThread:
        case o::ResumeThread:
        case o::iResumeThread:
            // ps2sdk threadman: KE_ERROR (not supported by the IOP kernel).
            // TODO(verify) on hardware.
            STUB("iop.thbase", "Suspend/ResumeThread -> KE_ERROR");
            h.ret(ke::ERROR);
            return true;
        case o::DelayThread: {
            if (!context_ok(h, false)) return true;
            u64 clocks = usec_to_clock(a0);
            if (clocks < kMinWait) clocks = kMinWait;
            const s32 as = alarm_alloc(h);
            if (as < 0) return h.ret(ke::NO_MEMORY), true;
            Alarm& a = k.alarms[as];
            a.kind = akind::Delay;
            a.thread = static_cast<u16>(k.current);
            alarm_arm(h, static_cast<u32>(as), now(h) + static_cast<Cycles>(clocks * 8u));
            Tcb& t = k.threads[k.current];
            t.status = ths::WAIT;
            t.wait_type = wait::Delay;
            t.wait_id = static_cast<u32>(as);
            t.wait_arg = a0;
            h.ret(ke::OK);
            block_current(h, site);
            return true;
        }
        case o::GetSystemTime: {
            const u64 t = static_cast<u64>(now(h)) / 8u;
            h.wr32(a0, static_cast<u32>(t));
            h.wr32(a0 + 4, static_cast<u32>(t >> 32));
            h.ret(ke::OK);
            return true;
        }
        case o::SetAlarm:
        case o::iSetAlarm: {
            const bool intr = ord == o::iSetAlarm;
            if (!context_ok(h, intr)) return true;
            for (const Alarm& a : k.alarms)
                if (a.used && a.kind == akind::User && a.handler == a1 && a.arg == a2) return h.ret(ke::FOUND_HANDLER), true;
            const s32 as = alarm_alloc(h);
            if (as < 0) return h.ret(ke::NO_MEMORY), true;
            u32 lo = h.rd32(a0);
            const u32 hi = h.rd32(a0 + 4);
            if (hi == 0 && lo < kMinWait) {
                lo = kMinWait;
                h.wr32(a0, lo);  // ps2sdk: the caller's clock is raised in place
            }
            const u64 clocks = (static_cast<u64>(hi) << 32) | lo;
            Alarm& a = k.alarms[as];
            a.kind = akind::User;
            a.handler = a1;
            a.arg = a2;
            const u64 cyc = clocks > (u64{1} << 58) ? (u64{1} << 61) : clocks * 8u;
            alarm_arm(h, static_cast<u32>(as), now(h) + static_cast<Cycles>(cyc));
            h.ret(ke::OK);
            return true;
        }
        case o::CancelAlarm:
        case o::iCancelAlarm: {
            const bool intr = ord == o::iCancelAlarm;
            if (!context_ok(h, intr)) return true;
            for (u32 i = 0; i < kcfg::kMaxAlarms; ++i) {
                const Alarm& a = k.alarms[i];
                if (a.used && a.kind == akind::User && a.handler == a0 && a.arg == a1) {
                    alarm_free(h, i);
                    return h.ret(ke::OK), true;
                }
            }
            h.ret(ke::NOTFOUND_HANDLER);
            return true;
        }
        case o::USec2SysClock: {
            const u64 c = usec_to_clock(a0);
            h.wr32(a1, static_cast<u32>(c));
            h.wr32(a1 + 4, static_cast<u32>(c >> 32));
            h.ret(0);
            return true;
        }
        case o::SysClock2USec: {
            const u64 clk = (static_cast<u64>(h.rd32(a0 + 4)) << 32) | h.rd32(a0);
            const u64 us = (clk / 4608u) * 125u + ((clk % 4608u) * 125u) / 4608u;
            h.wr32(a1, static_cast<u32>(us / 1000000u));
            h.wr32(a2, static_cast<u32>(us % 1000000u));
            h.ret(0);
            return true;
        }
        case o::GetSystemStatusFlag: h.ret(static_cast<s32>(k.system_status_evf)); return true;
        case o::GetThreadCurrentPriority:
            if (!context_ok(h, false)) return true;
            h.ret(k.threads[k.current].prio);
            return true;
        case o::GetSystemTimeLow: h.ret(static_cast<s32>(static_cast<u64>(now(h)) / 8u)); return true;
        case o::ReferSystemStatus: {
            // iop_sys_status_t, 0x40 bytes (ps2sdk thbase.h / xthbase.h TSS_*).
            if (a1 < 0x40u) return h.ret(ke::ERROR), true;
            for (u32 o2 = 0; o2 < a1 && o2 < 0x1000u; o2 += 4) h.wr32(a0 + o2, 0);
            const u32 status = in_intr(h) ? 4u /*TSS_NOTHREAD*/ : (h.intc_->ctrl() == 0 ? 3u /*TSS_DISABLEINTR*/ : 0u);
            h.wr32(a0 + 0x00, status);
            h.wr32(a0 + 0x04, 32);  // systemLowTimerWidth
            h.wr32(a0 + 0x1C, k.thread_switches);
            h.ret(ke::OK);
            return true;
        }
        case o::ReferThreadRunStatus: {
            if (!context_ok(h, false)) return true;
            const s32 s = a0 == 0 ? static_cast<s32>(k.current) : thread_slot(h, a0);
            if (s <= 0) return h.ret(ke::UNKNOWN_THID), true;
            if (a2 < 0x2Cu) return h.ret(ke::ILLEGAL_SIZE), true;
            const Tcb& t = k.threads[s];
            for (u32 o2 = 0; o2 < a2 && o2 < 0x1000u; o2 += 4) h.wr32(a1 + o2, 0);
            h.wr32(a1 + 0x00, t.status);
            h.wr32(a1 + 0x04, static_cast<u32>(static_cast<s32>(t.prio)));
            if (t.status & ths::WAIT) {
                h.wr32(a1 + 0x08, t.wait_type == wait::Rpc ? wait::Sleep : t.wait_type);
                h.wr32(a1 + 0x0C, t.wait_type == wait::Delay ? t.wait_arg : t.wait_id);
            }
            h.wr32(a1 + 0x10, t.wakeup_count);
            h.ret(ke::OK);
            return true;
        }
        case o::GetThreadStackFreeSize: {
            if (!context_ok(h, false)) return true;
            const s32 s = a0 == 0 ? static_cast<s32>(k.current) : thread_slot(h, a0);
            if (s <= 0) return h.ret(ke::UNKNOWN_THID), true;
            const Tcb& t = k.threads[s];
            u32 i = 0;
            for (; i < t.stack_size / 4; ++i)
                if (h.rd32(t.stack + i * 4) != 0u) break;  // untouched words of the zero fill (M6)
            h.ret(static_cast<s32>(i * 4));
            return true;
        }
        case o::GetThreadmanIdList: {
            if (!context_ok(h, false)) return true;
            const u32 type = a0, buf = a1, bufsize = a2, countp = h.arg(3);
            u32 written = 0, total = 0;
            auto emit = [&](u32 id) {
                if (written < bufsize) h.wr32(buf + 4 * written++, id);
                ++total;
            };
            auto emit_waiters = [&](const WaitList& w) {
                for (u16 i = w.head, g = 0; i != kNoLink && g < kcfg::kMaxThreads; i = k.threads[i].q_next, ++g)
                    emit(thread_handle(h, i));
            };
            switch (type) {
                case 1:
                case 7:
                case 8:
                case 9:
                    for (u32 i = 1; i < kcfg::kMaxThreads; ++i) {
                        const Tcb& t = k.threads[i];
                        if (!t.used) continue;
                        if (type == 7 && !((t.status & ths::WAIT) && t.wait_type == wait::Sleep)) continue;
                        if (type == 8 && !((t.status & ths::WAIT) && t.wait_type == wait::Delay)) continue;
                        if (type == 9 && t.status != ths::DORMANT) continue;
                        emit(thread_handle(h, i));
                    }
                    break;
                case 2:
                    for (u32 i = 1; i < kcfg::kMaxSemas; ++i)
                        if (k.semas[i].used) emit(make_handle(htype::Sema, i, k.semas[i].gen));
                    break;
                case 3:
                    for (u32 i = 1; i < kcfg::kMaxEvfs; ++i)
                        if (k.evfs[i].used) emit(make_handle(htype::Evf, i, k.evfs[i].gen));
                    break;
                case 4:
                    for (u32 i = 1; i < kcfg::kMaxMbxs; ++i)
                        if (k.mbxs[i].used) emit(make_handle(htype::Mbx, i, k.mbxs[i].gen));
                    break;
                case 5:
                    for (u32 i = 1; i < kcfg::kMaxVpls; ++i)
                        if (k.vpls[i].used) emit(make_handle(htype::Vpl, i, k.vpls[i].gen));
                    break;
                case 6:
                    for (u32 i = 1; i < kcfg::kMaxFpls; ++i)
                        if (k.fpls[i].used) emit(make_handle(htype::Fpl, i, k.fpls[i].gen));
                    break;
                default: {
                    // An object id: the threads waiting on it.
                    s32 s;
                    if ((s = obj_slot(k.semas, type, htype::Sema)) >= 0)
                        emit_waiters(k.semas[s].w);
                    else if ((s = obj_slot(k.evfs, type, htype::Evf)) >= 0)
                        emit_waiters(k.evfs[s].w);
                    else if ((s = obj_slot(k.mbxs, type, htype::Mbx)) >= 0)
                        emit_waiters(k.mbxs[s].w);
                    else if ((s = obj_slot(k.vpls, type, htype::Vpl)) >= 0)
                        emit_waiters(k.vpls[s].w);
                    else if ((s = obj_slot(k.fpls, type, htype::Fpl)) >= 0)
                        emit_waiters(k.fpls[s].w);
                    else
                        return h.ret(-431 /*KE_ILLEGAL_TYPE*/), true;
                }
            }
            if (countp) h.wr32(countp, total);
            h.ret(static_cast<s32>(written));
            return true;
        }
        default: return false;  // GetThreadCtx (3) and the module-control slots
    }
}

bool call_thsemap(IopHle& h, u16 ord, Site site) {
    namespace o = ord::thsemap;
    auto& k = h.k;
    const u32 a0 = h.arg(0), a1 = h.arg(1);
    switch (ord) {
        case o::CreateSema: {
            if (!context_ok(h, false)) return true;
            // iop_sema_t {attr, option, initial, max}
            const u32 attr = h.rd32(a0);
            if (attr & ~(SA_THPRI | SA_IHTHPRI)) return h.ret(ke::ILLEGAL_ATTR), true;
            const s32 s = obj_alloc(k.semas);
            if (s < 0) return h.ret(ke::NO_MEMORY), true;
            Sema& sm = k.semas[s];
            sm.attr = attr;
            sm.option = h.rd32(a0 + 4);
            sm.count = sm.init = static_cast<s32>(h.rd32(a0 + 8));
            sm.max = static_cast<s32>(h.rd32(a0 + 12));
            h.ret(static_cast<s32>(make_handle(htype::Sema, static_cast<u32>(s), sm.gen)));
            return true;
        }
        case o::DeleteSema: {
            if (!context_ok(h, false)) return true;
            const s32 s = obj_slot(k.semas, a0, htype::Sema);
            if (s < 0) return h.ret(ke::UNKNOWN_SEMID), true;
            Sema& sm = k.semas[s];
            const bool any = sm.w.head != kNoLink;
            for (unsigned g = 0; sm.w.head != kNoLink && g < kcfg::kMaxThreads; ++g) wake(h, sm.w.head, ke::WAIT_DELETE);
            obj_free(sm);
            h.ret(ke::OK);
            if (any) h.reschedule(site);
            return true;
        }
        case o::SignalSema:
        case o::iSignalSema: {
            const bool intr = ord == o::iSignalSema;
            if (!context_ok(h, intr)) return true;
            const s32 s = obj_slot(k.semas, a0, htype::Sema);
            if (s < 0) return h.ret(ke::UNKNOWN_SEMID), true;
            Sema& sm = k.semas[s];
            if (sm.w.head != kNoLink) {
                h.ret(ke::OK);
                wake(h, sm.w.head, ke::OK);
                if (!intr) h.reschedule(site);
                return true;
            }
            if (sm.count >= sm.max) return h.ret(ke::SEMA_OVF), true;
            ++sm.count;
            h.ret(ke::OK);
            return true;
        }
        case o::WaitSema: {
            if (!context_ok(h, false)) return true;
            const s32 s = obj_slot(k.semas, a0, htype::Sema);
            if (s < 0) return h.ret(ke::UNKNOWN_SEMID), true;
            Sema& sm = k.semas[s];
            h.ret(ke::OK);
            if (sm.count >= 1) {
                --sm.count;
                return true;
            }
            Tcb& t = k.threads[k.current];
            t.status = ths::WAIT;
            t.wait_type = wait::Sema;
            t.wait_id = a0;
            wait_insert(h, sm.w, k.current, (sm.attr & SA_THPRI) != 0);
            block_current(h, site);
            return true;
        }
        case o::PollSema: {
            if (!context_ok(h, false)) return true;
            const s32 s = obj_slot(k.semas, a0, htype::Sema);
            if (s < 0) return h.ret(ke::UNKNOWN_SEMID), true;
            if (k.semas[s].count == 0) return h.ret(ke::SEMA_ZERO), true;
            --k.semas[s].count;
            h.ret(ke::OK);
            return true;
        }
        case o::ReferSemaStatus:
        case o::iReferSemaStatus: {
            if (!context_ok(h, ord == o::iReferSemaStatus)) return true;
            const s32 s = obj_slot(k.semas, a0, htype::Sema);
            if (s < 0) return h.ret(ke::UNKNOWN_SEMID), true;
            const Sema& sm = k.semas[s];
            // iop_sema_info_t {attr, option, initial, max, current, numWaitThreads, reserved[2]}
            h.wr32(a1 + 0, sm.attr);
            h.wr32(a1 + 4, sm.option);
            h.wr32(a1 + 8, static_cast<u32>(sm.init));
            h.wr32(a1 + 12, static_cast<u32>(sm.max));
            h.wr32(a1 + 16, static_cast<u32>(sm.count));
            h.wr32(a1 + 20, static_cast<u32>(sm.w.count));
            h.ret(ke::OK);
            return true;
        }
        default: return false;
    }
}

bool call_thevent(IopHle& h, u16 ord, Site site) {
    namespace o = ord::thevent;
    auto& k = h.k;
    const u32 a0 = h.arg(0), a1 = h.arg(1);
    switch (ord) {
        case o::CreateEventFlag: {
            if (!context_ok(h, false)) return true;
            // iop_event_t {attr, option, bits}
            const u32 attr = h.rd32(a0);
            if (attr & ~EA_MULTI) return h.ret(ke::ILLEGAL_ATTR), true;
            const s32 id = evf_create_internal(h, attr, h.rd32(a0 + 8));
            if (id > 0) k.evfs[(static_cast<u32>(id) >> 8) & 0xFF].option = h.rd32(a0 + 4);
            h.ret(id);
            return true;
        }
        case o::DeleteEventFlag: {
            if (!context_ok(h, false)) return true;
            const s32 s = obj_slot(k.evfs, a0, htype::Evf);
            if (s < 0) return h.ret(ke::UNKNOWN_EVFID), true;
            EventFlag& e = k.evfs[s];
            const bool any = e.w.head != kNoLink;
            for (unsigned g = 0; e.w.head != kNoLink && g < kcfg::kMaxThreads; ++g) wake(h, e.w.head, ke::WAIT_DELETE);
            obj_free(e);
            h.ret(ke::OK);
            if (any) h.reschedule(site);
            return true;
        }
        case o::SetEventFlag:
        case o::iSetEventFlag: {
            const bool intr = ord == o::iSetEventFlag;
            if (!context_ok(h, intr)) return true;
            const s32 s = obj_slot(k.evfs, a0, htype::Evf);
            if (s < 0) return h.ret(ke::UNKNOWN_EVFID), true;
            h.ret(ke::OK);
            if (a1 == 0) return true;
            if (evf_set(h, k.evfs[s], a1) && !intr) h.reschedule(site);
            return true;
        }
        case o::ClearEventFlag:
        case o::iClearEventFlag: {
            if (!context_ok(h, ord == o::iClearEventFlag)) return true;
            const s32 s = obj_slot(k.evfs, a0, htype::Evf);
            if (s < 0) return h.ret(ke::UNKNOWN_EVFID), true;
            k.evfs[s].bits &= a1;
            h.ret(ke::OK);
            return true;
        }
        case o::WaitEventFlag: evf_wait(h, a0, a1, h.arg(2), h.arg(3), site); return true;
        case o::PollEventFlag: {
            if (!context_ok(h, false)) return true;
            const u32 mode = h.arg(2), resbits = h.arg(3);
            if (mode & ~(WEF_OR | WEF_CLEAR)) return h.ret(ke::ILLEGAL_MODE), true;
            if (a1 == 0) return h.ret(ke::EVF_ILPAT), true;
            const s32 s = obj_slot(k.evfs, a0, htype::Evf);
            if (s < 0) return h.ret(ke::UNKNOWN_EVFID), true;
            EventFlag& e = k.evfs[s];
            if (!(e.attr & EA_MULTI) && e.w.count > 0) return h.ret(ke::EVF_MULTI), true;
            const bool match = (mode & WEF_OR) ? (e.bits & a1) != 0 : (e.bits & a1) == a1;
            if (!match) return h.ret(ke::EVF_COND), true;
            if (resbits) h.wr32(resbits, e.bits);
            if (mode & WEF_CLEAR) e.bits = 0;
            h.ret(ke::OK);
            return true;
        }
        case o::ReferEventFlagStatus:
        case o::iReferEventFlagStatus: {
            if (!context_ok(h, ord == o::iReferEventFlagStatus)) return true;
            const s32 s = obj_slot(k.evfs, a0, htype::Evf);
            if (s < 0) return h.ret(ke::UNKNOWN_EVFID), true;
            const EventFlag& e = k.evfs[s];
            // iop_event_info_t {attr, option, initBits, currBits, numThreads, reserved1, reserved2}
            h.wr32(a1 + 0, e.attr);
            h.wr32(a1 + 4, e.option);
            h.wr32(a1 + 8, e.init_bits);
            h.wr32(a1 + 12, e.bits);
            h.wr32(a1 + 16, static_cast<u32>(e.w.count));
            h.ret(ke::OK);
            return true;
        }
        default: return false;
    }
}

/// ps2sdk mbx_send: the circular list keeps `newest`; MSPRI inserts before
/// the first message of strictly larger priority value.
void mbx_send(IopHle& h, Mbx& m, u32 msg) {
    ++m.msg_count;
    if (m.newest == 0) {
        m.newest = msg;
        h.wr32(msg, msg);
        return;
    }
    if (!(m.attr & MBA_MSPRI)) {
        h.wr32(msg, h.rd32(m.newest));
        h.wr32(m.newest, msg);
        m.newest = msg;
        return;
    }
    const u8 prio = h.rd8(msg + 4);
    u32 prev = m.newest;
    u32 cur = h.rd32(m.newest);
    for (s32 guard = 0; guard <= m.msg_count + 1; ++guard) {
        if (prio < h.rd8(cur + 4)) {
            h.wr32(msg, cur);
            h.wr32(prev, msg);
            return;
        }
        if (cur == m.newest) break;
        prev = cur;
        cur = h.rd32(cur);
    }
    h.wr32(msg, h.rd32(m.newest));
    h.wr32(m.newest, msg);
    m.newest = msg;
}

u32 mbx_take(IopHle& h, Mbx& m) {
    --m.msg_count;
    const u32 msg = h.rd32(m.newest);
    if (msg == h.rd32(msg) || m.msg_count <= 0)
        m.newest = 0;
    else
        h.wr32(m.newest, h.rd32(msg));
    return msg;
}

bool call_thmsgbx(IopHle& h, u16 ord, Site site) {
    namespace o = ord::thmsgbx;
    auto& k = h.k;
    const u32 a0 = h.arg(0), a1 = h.arg(1);
    switch (ord) {
        case o::CreateMbx: {
            if (!context_ok(h, false)) return true;
            const u32 attr = h.rd32(a0);
            if (attr & ~(MBA_THPRI | MBA_MSPRI)) return h.ret(ke::ILLEGAL_ATTR), true;
            const s32 s = obj_alloc(k.mbxs);
            if (s < 0) return h.ret(ke::NO_MEMORY), true;
            k.mbxs[s].attr = attr;
            k.mbxs[s].option = h.rd32(a0 + 4);
            h.ret(static_cast<s32>(make_handle(htype::Mbx, static_cast<u32>(s), k.mbxs[s].gen)));
            return true;
        }
        case o::DeleteMbx: {
            if (!context_ok(h, false)) return true;
            const s32 s = obj_slot(k.mbxs, a0, htype::Mbx);
            if (s < 0) return h.ret(ke::UNKNOWN_MBXID), true;
            Mbx& m = k.mbxs[s];
            const bool any = m.w.head != kNoLink;
            for (unsigned g = 0; m.w.head != kNoLink && g < kcfg::kMaxThreads; ++g) wake(h, m.w.head, ke::WAIT_DELETE);
            obj_free(m);
            h.ret(ke::OK);
            if (any) h.reschedule(site);
            return true;
        }
        case o::SendMbx:
        case o::iSendMbx: {
            const bool intr = ord == o::iSendMbx;
            if (!context_ok(h, intr)) return true;
            const s32 s = obj_slot(k.mbxs, a0, htype::Mbx);
            if (s < 0) return h.ret(ke::UNKNOWN_MBXID), true;
            Mbx& m = k.mbxs[s];
            h.ret(ke::OK);
            if (m.w.head == kNoLink) {
                mbx_send(h, m, a1);
                return true;
            }
            const u32 w = m.w.head;
            if (k.threads[w].wait_arg) h.wr32(k.threads[w].wait_arg, a1);
            wake(h, w, ke::OK);
            if (!intr) h.reschedule(site);
            return true;
        }
        case o::ReceiveMbx: {
            if (!context_ok(h, false)) return true;
            const s32 s = obj_slot(k.mbxs, a1, htype::Mbx);
            if (s < 0) return h.ret(ke::UNKNOWN_MBXID), true;
            Mbx& m = k.mbxs[s];
            h.ret(ke::OK);
            if (m.msg_count > 0 && m.newest != 0) {
                h.wr32(a0, mbx_take(h, m));
                return true;
            }
            Tcb& t = k.threads[k.current];
            t.status = ths::WAIT;
            t.wait_type = wait::Mbx;
            t.wait_id = a1;
            t.wait_arg = a0;
            wait_insert(h, m.w, k.current, (m.attr & MBA_THPRI) != 0);
            block_current(h, site);
            return true;
        }
        case o::PollMbx: {
            if (!context_ok(h, false)) return true;
            const s32 s = obj_slot(k.mbxs, a1, htype::Mbx);
            if (s < 0) return h.ret(ke::UNKNOWN_MBXID), true;
            Mbx& m = k.mbxs[s];
            if (m.msg_count <= 0 || m.newest == 0) return h.ret(ke::MBOX_NOMSG), true;
            // Hardware: a NULL msgvar still dequeues (and writes address 0).
            h.wr32(a0, mbx_take(h, m));
            h.ret(ke::OK);
            return true;
        }
        case o::ReferMbxStatus:
        case o::iReferMbxStatus: {
            if (!context_ok(h, ord == o::iReferMbxStatus)) return true;
            const s32 s = obj_slot(k.mbxs, a0, htype::Mbx);
            if (s < 0) return h.ret(ke::UNKNOWN_MBXID), true;
            const Mbx& m = k.mbxs[s];
            // iop_mbx_status_t {attr, option, numWaitThreads, numMessage, topPacket, reserved[2]}
            h.wr32(a1 + 0, m.attr);
            h.wr32(a1 + 4, m.option);
            h.wr32(a1 + 8, static_cast<u32>(m.w.count));
            h.wr32(a1 + 12, static_cast<u32>(m.msg_count));
            h.wr32(a1 + 16, m.newest ? h.rd32(m.newest) : 0u);
            h.ret(ke::OK);
            return true;
        }
        default: return false;
    }
}

bool call_thvpool(IopHle& h, u16 ord, Site site) {
    namespace o = ord::thvpool;
    auto& k = h.k;
    const u32 a0 = h.arg(0), a1 = h.arg(1);
    switch (ord) {
        case o::CreateVpl: {
            if (!context_ok(h, false)) return true;
            // iop_vpl_param {attr, option, size}
            const u32 attr = h.rd32(a0);
            const s32 size = static_cast<s32>(h.rd32(a0 + 8));
            if (attr & ~(VA_THPRI | VA_MEMBTM)) return h.ret(ke::ILLEGAL_ATTR), true;
            if (size == 0) return h.ret(ke::ILLEGAL_MEMSIZE), true;
            const s32 s = obj_alloc(k.vpls);
            if (s < 0) return h.ret(ke::NO_MEMORY), true;
            Vpl& v = k.vpls[s];
            v.attr = attr;
            v.option = h.rd32(a0 + 4);
            // heaplib: a failed CreateHeap leaves a pool whose sizes read -4
            // (hardware row vpool/create "bad alloc": size -4).
            v.heap = heap_create(h, size, (attr & VA_MEMBTM) << 1);
            v.free_size = heap_total_free(h, v.heap);
            h.ret(static_cast<s32>(make_handle(htype::Vpl, static_cast<u32>(s), v.gen)));
            return true;
        }
        case o::DeleteVpl: {
            if (!context_ok(h, false)) return true;
            const s32 s = obj_slot(k.vpls, a0, htype::Vpl);
            if (s < 0) return h.ret(ke::UNKNOWN_VPLID), true;
            Vpl& v = k.vpls[s];
            const bool any = v.w.head != kNoLink;
            for (unsigned g = 0; v.w.head != kNoLink && g < kcfg::kMaxThreads; ++g) wake(h, v.w.head, ke::WAIT_DELETE);
            if (v.heap) heap_delete(h, v.heap);
            obj_free(v);
            h.ret(ke::OK);
            if (any) h.reschedule(site);
            return true;
        }
        case o::AllocateVpl:
        case o::pAllocateVpl:
        case o::ipAllocateVpl: {
            const bool intr = ord == o::ipAllocateVpl;
            if (!context_ok(h, intr)) return true;
            const s32 s = obj_slot(k.vpls, a0, htype::Vpl);
            if (s < 0) return h.ret(ke::UNKNOWN_VPLID), true;
            Vpl& v = k.vpls[s];
            const s32 size = static_cast<s32>(a1);
            if (!intr && (size == 0 || v.free_size < size)) return h.ret(ke::ILLEGAL_MEMSIZE), true;
            const u32 mem = v.heap ? heap_alloc(h, v.heap, a1) : 0u;
            if (mem) return h.ret(static_cast<s32>(mem)), true;
            if (ord != o::AllocateVpl) return h.ret(ke::NO_MEMORY), true;
            Tcb& t = k.threads[k.current];
            t.status = ths::WAIT;
            t.wait_type = wait::Vpl;
            t.wait_id = a0;
            t.wait_arg = a1;
            wait_insert(h, v.w, k.current, (v.attr & VA_THPRI) != 0);
            h.ret(ke::OK);
            block_current(h, site);
            return true;
        }
        case o::FreeVpl: {
            if (!context_ok(h, false)) return true;
            const s32 s = obj_slot(k.vpls, a0, htype::Vpl);
            if (s < 0) return h.ret(ke::UNKNOWN_VPLID), true;
            Vpl& v = k.vpls[s];
            if (!v.heap || heap_free(h, v.heap, a1) < 0) return h.ret(ke::ERROR), true;
            h.ret(ke::OK);
            if (v.w.head != kNoLink) {
                const u32 w = v.w.head;
                const u32 mem = heap_alloc(h, v.heap, k.threads[w].wait_arg);
                if (mem) {
                    wake(h, w, static_cast<s32>(mem));
                    h.reschedule(site);
                }
            }
            return true;
        }
        case o::ReferVplStatus:
        case o::iReferVplStatus: {
            if (!context_ok(h, ord == o::iReferVplStatus)) return true;
            const s32 s = obj_slot(k.vpls, a0, htype::Vpl);
            if (s < 0) return h.ret(ke::UNKNOWN_VPLID), true;
            const Vpl& v = k.vpls[s];
            // iop_vpl_info_t {attr, option, size, freeSize, numWaitThreads, reserved[3]}
            h.wr32(a1 + 0, v.attr);
            h.wr32(a1 + 4, v.option);
            h.wr32(a1 + 8, static_cast<u32>(v.free_size));
            h.wr32(a1 + 12, static_cast<u32>(heap_total_free(h, v.heap)));
            h.wr32(a1 + 16, static_cast<u32>(v.w.count));
            h.ret(ke::OK);
            return true;
        }
        default: return false;
    }
}

void fpl_block_free(IopHle& h, Fpl& f, u32 block) {
    ++f.free_blocks;
    if (f.free_tail) {
        h.wr32(block, h.rd32(f.free_tail));
        h.wr32(f.free_tail, block);
        f.free_tail = block;
    } else {
        f.free_tail = block;
        h.wr32(block, block);
    }
}

u32 fpl_block_alloc(IopHle& h, Fpl& f) {
    if (!f.free_tail) return 0;
    --f.free_blocks;
    const u32 tail = f.free_tail;
    const u32 head = h.rd32(tail);
    if (tail == head || f.free_blocks == 0)
        f.free_tail = 0;
    else
        h.wr32(tail, h.rd32(head));
    return head;
}

bool call_thfpool(IopHle& h, u16 ord, Site site) {
    namespace o = ord::thfpool;
    auto& k = h.k;
    const u32 a0 = h.arg(0), a1 = h.arg(1);
    switch (ord) {
        case o::CreateFpl: {
            if (!context_ok(h, false)) return true;
            // iop_fpl_param {attr, option, block_size, blocks}
            const u32 attr = h.rd32(a0);
            const u32 bsize = h.rd32(a0 + 8), blocks = h.rd32(a0 + 12);
            if (attr & ~(FA_THPRI | FA_MEMBTM)) return h.ret(ke::ILLEGAL_ATTR), true;
            if (bsize == 0 || blocks == 0) return h.ret(ke::ILLEGAL_MEMSIZE), true;
            const u64 aligned = (static_cast<u64>(bsize) + 3u) & ~u64{3};
            const u64 total = aligned * blocks;
            if (total > IopHle::kRamSize) return h.ret(ke::NO_MEMORY), true;
            const s32 s = obj_alloc(k.fpls);
            if (s < 0) return h.ret(ke::NO_MEMORY), true;
            const u32 mem = h.mem_alloc(static_cast<u32>(total), (attr & FA_MEMBTM) >> 9, 0);
            if (!mem) {
                obj_free(k.fpls[s]);
                return h.ret(ke::NO_MEMORY), true;
            }
            Fpl& f = k.fpls[s];
            f.attr = attr;
            f.option = h.rd32(a0 + 4);
            f.mem = mem;
            f.block_size = bsize;
            f.blocks = blocks;
            f.mem_size = static_cast<u32>(total);
            for (u32 i = 0; i < blocks; ++i) fpl_block_free(h, f, mem + i * static_cast<u32>(aligned));
            h.ret(static_cast<s32>(make_handle(htype::Fpl, static_cast<u32>(s), f.gen)));
            return true;
        }
        case o::DeleteFpl: {
            if (!context_ok(h, false)) return true;
            const s32 s = obj_slot(k.fpls, a0, htype::Fpl);
            if (s < 0) return h.ret(ke::UNKNOWN_FPLID), true;
            Fpl& f = k.fpls[s];
            const bool any = f.w.head != kNoLink;
            for (unsigned g = 0; f.w.head != kNoLink && g < kcfg::kMaxThreads; ++g) wake(h, f.w.head, ke::WAIT_DELETE);
            h.mem_free(f.mem);
            obj_free(f);
            h.ret(ke::OK);
            if (any) h.reschedule(site);
            return true;
        }
        case o::AllocateFpl:
        case o::pAllocateFpl:
        case o::ipAllocateFpl: {
            const bool intr = ord == o::ipAllocateFpl;
            if (!context_ok(h, intr)) return true;
            const s32 s = obj_slot(k.fpls, a0, htype::Fpl);
            if (s < 0) return h.ret(ke::UNKNOWN_FPLID), true;
            Fpl& f = k.fpls[s];
            if (f.free_tail) return h.ret(static_cast<s32>(fpl_block_alloc(h, f))), true;
            if (ord != o::AllocateFpl) return h.ret(ke::NO_MEMORY), true;
            Tcb& t = k.threads[k.current];
            t.status = ths::WAIT;
            t.wait_type = wait::Fpl;
            t.wait_id = a0;
            wait_insert(h, f.w, k.current, (f.attr & FA_THPRI) != 0);
            h.ret(ke::OK);
            block_current(h, site);
            return true;
        }
        case o::FreeFpl: {
            if (!context_ok(h, false)) return true;
            const s32 s = obj_slot(k.fpls, a0, htype::Fpl);
            if (s < 0) return h.ret(ke::UNKNOWN_FPLID), true;
            Fpl& f = k.fpls[s];
            if (a1 < f.mem || a1 >= f.mem + f.mem_size) return h.ret(ke::ILLEGAL_MEMBLOCK), true;
            h.ret(ke::OK);
            if (f.w.head != kNoLink) {
                wake(h, f.w.head, static_cast<s32>(a1));
                h.reschedule(site);
                return true;
            }
            fpl_block_free(h, f, a1);
            return true;
        }
        case o::ReferFplStatus:
        case o::iReferFplStatus: {
            if (!context_ok(h, ord == o::iReferFplStatus)) return true;
            const s32 s = obj_slot(k.fpls, a0, htype::Fpl);
            if (s < 0) return h.ret(ke::UNKNOWN_FPLID), true;
            const Fpl& f = k.fpls[s];
            // iop_fpl_info_t {attr, option, blockSize, numBlocks, freeBlocks, numWaitThreads, reserved[4]}
            h.wr32(a1 + 0, f.attr);
            h.wr32(a1 + 4, f.option);
            h.wr32(a1 + 8, f.block_size);
            h.wr32(a1 + 12, f.blocks);
            h.wr32(a1 + 16, f.free_blocks);
            h.wr32(a1 + 20, static_cast<u32>(f.w.count));
            h.ret(ke::OK);
            return true;
        }
        default: return false;
    }
}

}  // namespace

bool IopHle::call_thread(Lib lib, u16 ord, Site site) {
    switch (lib) {
        case Lib::thbase: return call_thbase(*this, ord, site);
        case Lib::thsemap: return call_thsemap(*this, ord, site);
        case Lib::thevent: return call_thevent(*this, ord, site);
        case Lib::thmsgbx: return call_thmsgbx(*this, ord, site);
        case Lib::thfpool: return call_thfpool(*this, ord, site);
        case Lib::thvpool: return call_thvpool(*this, ord, site);
        default: return false;  // thrdman: module-control slots only
    }
}

}  // namespace ps2::iop::hle
