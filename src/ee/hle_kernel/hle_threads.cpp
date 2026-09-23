// Threads, ready queues, semaphores, sleep/wakeup and the reschedule
// (lane T). At the m2-interfaces step this file carries the M1 semaphore
// behaviour (never blocks) and the seams as stubs; the thread scheduler
// lands in the next commit.
#include <cstring>

#include "common/bus.h"
#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_core.h"
#include "ee/ee_interp.h"
#include "ee/hle_kernel/hle_kernel.h"
#include "ee/hle_kernel/hle_slots.h"

namespace ps2::ee {

namespace {

namespace nr {
constexpr s32 kCreateSema = 0x40;
constexpr s32 kDeleteSema = 0x41;
constexpr s32 kSignalSema = 0x42;
constexpr s32 kISignalSema = 0x43;
constexpr s32 kWaitSema = 0x44;
constexpr s32 kPollSema = 0x45;
constexpr s32 kIPollSema = 0x46;
}  // namespace nr

inline u32 arg(const EeCore& c, unsigned n) { return c.s.gpr[mips::kA0 + n].w[0]; }
inline void ret(EeCore& c, s32 v) { interp::set_gpr32(c, mips::kV0, static_cast<u32>(v)); }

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
}

// --- seams (lane T) ------------------------------------------------------------------

void HleKernel::reschedule(EeCore&, Site) {
    STUB("ee.kernel", "thread reschedule (lane T)");
}

void HleKernel::make_ready(u32 id) {
    Tcb& t = threads_[id & (kMaxThreads - 1)];
    t.status = ths::READY;
}

void HleKernel::unlink_ready(u32) {}

void HleKernel::switch_to(EeCore& core, u32 id, Site site) {
    if (current_ != 0) threads_[current_ & (kMaxThreads - 1)].ctx.save(core.s, site);
    threads_[id & (kMaxThreads - 1)].ctx.restore(core.s, site);
    current_ = id & (kMaxThreads - 1);
    threads_[current_].status = ths::RUN;
    ++thread_switches_;
}

void HleKernel::go_idle(EeCore& core, Site site) {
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

// --- syscalls -----------------------------------------------------------------------

bool HleKernel::dispatch_threads(EeCore& core, s32 number, Site) {
    const u32 a0 = arg(core, 0);
    switch (number) {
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
                s.max_count = static_cast<s32>(bus_->read<u32>(a0 + 4));
                s.init_count = static_cast<s32>(bus_->read<u32>(a0 + 8));
                s.attr = bus_->read<u32>(a0 + 16);
                s.option = bus_->read<u32>(a0 + 20);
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
        case nr::kDeleteSema: {
            const u32 id = a0;
            if (id == 0 || id >= kMaxSemas || !semas_[id].used) {
                ret(core, -1);
            } else {
                semas_[id] = Sema{};
                ret(core, static_cast<s32>(id));
            }
            return true;
        }
        case nr::kSignalSema:
        case -nr::kISignalSema: {
            const u32 id = a0;
            if (id == 0 || id >= kMaxSemas || !semas_[id].used) {
                ret(core, -1);
            } else {
                // No waiters yet (lane T): the count simply grows.
                // TODO(verify): whether the kernel clamps at max_count.
                if (semas_[id].count < semas_[id].max_count) ++semas_[id].count;
                ret(core, static_cast<s32>(id));
            }
            return true;
        }
        case nr::kWaitSema: {
            const u32 id = a0;
            if (id == 0 || id >= kMaxSemas || !semas_[id].used) {
                ret(core, -1);
            } else if (semas_[id].count > 0) {
                --semas_[id].count;
                ret(core, static_cast<s32>(id));
            } else {
                LOG(ee_kernel, "WaitSema(%u) with count 0", id);
                core.fatal("WaitSema would block: thread scheduler is lane T");
            }
            return true;
        }
        case nr::kPollSema:
        case -nr::kIPollSema: {
            const u32 id = a0;
            if (id == 0 || id >= kMaxSemas || !semas_[id].used) {
                ret(core, -1);
            } else if (semas_[id].count > 0) {
                --semas_[id].count;
                ret(core, static_cast<s32>(id));
            } else {
                ret(core, -1);
            }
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
    if (st.loading()) {
        if (current_ >= kMaxThreads) st.fail("HLEK: current thread out of range");
        for (unsigned p = 0; p < kMaxPriorities; ++p) {
            if ((ready_head_[p] != kNoLink && ready_head_[p] >= kMaxThreads) ||
                (ready_tail_[p] != kNoLink && ready_tail_[p] >= kMaxThreads))
                st.fail("HLEK: ready queue link out of range");
        }
    }
}

}  // namespace ps2::ee
