// Calling guest code from HLE (lane C): frames, interrupt handler chains,
// alarms, SetSyscall overrides, GetEntryAddress. At the m2-interfaces step
// this file carries the M1 behaviour (handlers are registered and
// acknowledged, never run) and the seams as stubs.
#include <cstring>

#include "common/bus.h"
#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_core.h"
#include "ee/ee_intc.h"
#include "ee/ee_interp.h"
#include "ee/ee_regs.h"
#include "ee/hle_kernel/hle_kernel.h"
#include "ee/hle_kernel/hle_slots.h"

namespace ps2::ee {

namespace {

namespace nr {
constexpr s32 kAddIntcHandler = 0x10;
constexpr s32 kRemoveIntcHandler = 0x11;
constexpr s32 kAddDmacHandler = 0x12;
constexpr s32 kRemoveDmacHandler = 0x13;
constexpr s32 kEnableIntc = 0x14;
constexpr s32 kDisableIntc = 0x15;
constexpr s32 kEnableDmac = 0x16;
constexpr s32 kDisableDmac = 0x17;
constexpr s32 kGetEntryAddress = 0x5B;
constexpr s32 kSetSyscall = 0x74;
}  // namespace nr

inline u32 arg(const EeCore& c, unsigned n) { return c.s.gpr[mips::kA0 + n].w[0]; }
inline void ret(EeCore& c, s32 v) { interp::set_gpr32(c, mips::kV0, static_cast<u32>(v)); }

}  // namespace

bool HleKernel::intc_has_handler(unsigned cause) const {
    for (const auto& h : intc_handlers_)
        if (h.used && h.cause == cause) return true;
    return false;
}

// --- KernelHook (interrupts, trampoline) ----------------------------------------------

bool HleKernel::on_interrupt(EeCore&) {
    if (!intc_) return false;
    const u32 pending = intc_->stat() & intc_->mask() & intc::VALID_MASK;
    bool acked = false;
    for (unsigned line = 0; line < 15; ++line) {
        if (!(pending & intc::bit(line))) continue;
        if (!intc_has_handler(line)) continue;
        STUB("ee.kernel", "intc handler dispatch (lane C)");
        LOG(ee_kernel, "intc line %u acknowledged (handler chain not run yet)", line);
        intc_->ack(line);
        acked = true;
    }
    return acked;
}

bool HleKernel::on_trampoline(EeCore& core, u32 slot) {
    if (slot < slot::kSyscallSlots) {
        // GetEntryAddress(n) handed this address out: run syscall n and
        // return to the caller.
        dispatch(core, static_cast<s32>(slot), Site::InInstruction);
        core.s.next_pc = core.s.gpr[mips::kRa].w[0];
        return true;
    }
    return false;  // lane C: frame returns; until then the core reports Trampoline
}

// --- seams (lane C) ---------------------------------------------------------------------

HleKernel::Frame* HleKernel::push_frame(EeCore&, FrameKind, Site) {
    STUB("ee.kernel", "guest call frames (lane C)");
    return nullptr;
}

void HleKernel::pop_frame(EeCore&, Site) {}

bool HleKernel::start_intc_chain(EeCore&, unsigned, Site) { return false; }

bool HleKernel::start_dmac_chain(EeCore&, unsigned, Site) { return false; }

void HleKernel::on_alarm_event(void*, u64, Cycles) {}

// --- syscalls ------------------------------------------------------------------------------

bool HleKernel::dispatch_calls(EeCore& core, s32 number, Site) {
    const u32 a0 = arg(core, 0), a1 = arg(core, 1), a2 = arg(core, 2);
    switch (number) {
        case nr::kAddIntcHandler: {
            s32 result = -1;
            if (a0 <= 14) {
                for (u32 id = 0; id < kMaxHandlers; ++id) {
                    if (intc_handlers_[id].used) continue;
                    intc_handlers_[id] = Handler{a0, a1, 0, kNoLink, 0, 1, 1};
                    LOG(ee_kernel, "AddIntcHandler(cause=%u, fn=%08x, next=%d) -> %u", a0, a1, static_cast<s32>(a2), id);
                    result = static_cast<s32>(id);
                    break;
                }
            }
            ret(core, result);
            return true;
        }
        case nr::kRemoveIntcHandler: {
            const u32 id = a1;
            if (id >= kMaxHandlers || !intc_handlers_[id].used || intc_handlers_[id].cause != a0) {
                ret(core, -1);
            } else {
                intc_handlers_[id] = Handler{};
                ret(core, 0);
            }
            return true;
        }
        case nr::kAddDmacHandler: {
            STUB("ee.kernel", "dmac handlers (lane C)");
            s32 result = -1;
            if (a0 < kDmacCauses) {
                for (u32 id = 0; id < kMaxHandlers; ++id) {
                    if (dmac_handlers_[id].used) continue;
                    dmac_handlers_[id] = Handler{a0, a1, 0, kNoLink, 0, 1, 1};
                    result = static_cast<s32>(id);
                    break;
                }
            }
            ret(core, result);
            return true;
        }
        case nr::kRemoveDmacHandler: {
            const u32 id = a1;
            if (id >= kMaxHandlers || !dmac_handlers_[id].used || dmac_handlers_[id].cause != a0) {
                ret(core, -1);
            } else {
                dmac_handlers_[id] = Handler{};
                ret(core, 0);
            }
            return true;
        }
        case nr::kEnableIntc:
        case -0x1A:  // _iEnableIntc
            if (intc_ && a0 < 15) intc_->enable(a0);
            ret(core, 1);
            return true;
        case nr::kDisableIntc:
        case -0x1B:  // _iDisableIntc
            if (intc_ && a0 < 15) intc_->disable(a0);
            ret(core, 1);
            return true;
        case nr::kEnableDmac:
        case -0x1C:
        case nr::kDisableDmac:
        case -0x1D:
            STUB("ee.kernel", "dmac handlers (lane C)");
            ret(core, 1);
            return true;
        case nr::kGetEntryAddress:
            STUB("ee.kernel", "GetEntryAddress (lane C)");
            ret(core, 0);
            return true;
        case nr::kSetSyscall: {
            STUB("ee.kernel", "SetSyscall override routing (lane C)");
            if (a0 < kSyscallSlots) syscall_table_[a0] = a1;
            LOG(ee_kernel, "SetSyscall(%u, %08x) recorded", a0, a1);
            ret(core, 0);
            return true;
        }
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
            st.value(table[i].next);
            st.value(table[i].has_arg);
            st.value(table[i].enabled);
            st.value(table[i].used);
        }
    };
    handlers(intc_handlers_, kMaxHandlers);
    handlers(dmac_handlers_, kMaxHandlers);
    st.array(intc_chain_head_);
    st.array(dmac_chain_head_);
    st.array(kernel_intc_override_);
    st.array(syscall_table_);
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
        f.kind = static_cast<FrameKind>(kind);
        st.value(f.cause);
        st.value(f.alarm_id);
        st.value(f.cursor);
        st.value(f.saved_ra);
        st.value(f.return_pc);
        st.value(f.saved_status);
        st.value(f.has_saved);
        f.saved.serialize(st);
    }
    st.value(vsync_flag_ptr_);
    st.value(vsync_csr_ptr_);
}

}  // namespace ps2::ee
