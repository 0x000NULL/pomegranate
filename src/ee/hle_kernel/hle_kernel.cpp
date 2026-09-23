#include "ee/hle_kernel/hle_kernel.h"

#include <cstring>

#include "common/bus.h"
#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_core.h"
#include "ee/ee_intc.h"
#include "ee/ee_interp.h"
#include "ee/ee_regs.h"
#include "ee/ee_sio.h"
#include "ee/hle_kernel/syscall_table.h"

namespace ps2::ee {

namespace {

/// ps2sdk syscall numbers (ee/kernel/include/syscallnr.h) handled here.
namespace nr {
constexpr s32 kExit = 0x04;
constexpr s32 kAddIntcHandler = 0x10;
constexpr s32 kRemoveIntcHandler = 0x11;
constexpr s32 kAddDmacHandler = 0x12;
constexpr s32 kRemoveDmacHandler = 0x13;
constexpr s32 kEnableIntc = 0x14;
constexpr s32 kDisableIntc = 0x15;
constexpr s32 kEnableDmac = 0x16;
constexpr s32 kDisableDmac = 0x17;
constexpr s32 kSetupThread = 0x3C;
constexpr s32 kSetupHeap = 0x3D;
constexpr s32 kEndOfHeap = 0x3E;
constexpr s32 kCreateSema = 0x40;
constexpr s32 kDeleteSema = 0x41;
constexpr s32 kSignalSema = 0x42;
constexpr s32 kISignalSema = 0x43;
constexpr s32 kWaitSema = 0x44;
constexpr s32 kPollSema = 0x45;
constexpr s32 kIPollSema = 0x46;
constexpr s32 kSetOsdConfigParam = 0x4A;
constexpr s32 kGetOsdConfigParam = 0x4B;
constexpr s32 kCopy = 0x5A;
constexpr s32 kGetEntryAddress = 0x5B;
constexpr s32 kFlushCache = 0x64;
constexpr s32 kIFlushCache = 0x68;
constexpr s32 kSetSyscall = 0x74;
constexpr s32 kGetMemorySize = 0x7F;
}  // namespace nr

inline u32 arg(const EeCore& c, unsigned n) { return c.s.gpr[mips::kA0 + n].w[0]; }
inline void ret(EeCore& c, s32 v) { interp::set_gpr32(c, mips::kV0, static_cast<u32>(v)); }

/// The ps2sdk libc fioWrite prologue (identical in every ps2autotests ELF):
///   addiu sp,sp,-112; sd s2,80(sp); move s2,a0; sd s1,64(sp); move s1,a2;
///   sd s0,48(sp); sd ra,96(sp); jal <any>; move s0,a1
constexpr u32 kFioPrologue[9] = {0x27bdff90u, 0xffb20050u, 0x0080902du, 0xffb10040u, 0x00c0882du,
                                 0xffb00030u, 0xffbf0060u, 0x0C000000u /* jal, target ignored */, 0x00a0802du};

}  // namespace

// --- lifecycle -----------------------------------------------------------------

void HleKernel::attach(EeCore& core, Intc& intc, EeBus& bus, Sio& sio) {
    core_ = &core;
    intc_ = &intc;
    bus_ = &bus;
    sio_ = &sio;
}

void HleKernel::reset() {
    for (auto& s : semas_) s = Sema{};
    for (auto& h : intc_handlers_) h = Handler{};
    for (auto& h : dmac_handlers_) h = Handler{};
    std::memset(syscall_table_, 0, sizeof syscall_table_);
    heap_start_ = heap_end_ = 0;
    stack_top_ = stack_size_ = 0;
    root_func_ = thread_args_ = thread_gp_ = 0;
    osd_config_ = kOsdConfigDefault;
    fio_hook_pc_ = 0;
    syscalls_seen_ = 0;
    if (core_) core_->s.hook_pc = 0;
}

void HleKernel::serialize(Stream& st) {
    if (!st.section_begin("HLEK", 1)) return;
    for (auto& s : semas_) {
        st.value(s.count);
        st.value(s.max_count);
        st.value(s.init_count);
        st.value(s.wait_threads);
        st.value(s.attr);
        st.value(s.option);
        st.value(s.used);
    }
    auto handlers = [&st](Handler* table, unsigned n) {
        for (unsigned i = 0; i < n; ++i) {
            st.value(table[i].cause);
            st.value(table[i].fn);
            st.value(table[i].next);
            st.value(table[i].arg);
            st.value(table[i].used);
        }
    };
    handlers(intc_handlers_, kMaxIntcHandlers);
    handlers(dmac_handlers_, kMaxDmacHandlers);
    st.array(syscall_table_);
    st.value(heap_start_);
    st.value(heap_end_);
    st.value(stack_top_);
    st.value(stack_size_);
    st.value(root_func_);
    st.value(thread_args_);
    st.value(thread_gp_);
    st.value(osd_config_);
    st.value(fio_hook_pc_);
    st.value(syscalls_seen_);
    st.section_end();
    // EeState::hook_pc is saved by the core; keep the two in step on load.
    if (st.loading() && core_) core_->s.hook_pc = fio_hook_pc_;
}

void HleKernel::set_fio_hook(u32 pc) {
    fio_hook_pc_ = pc;
    if (core_) core_->s.hook_pc = pc;
}

u32 HleKernel::find_fio_write(std::span<const u8> ram, u32 base, u32 size) {
    if (ram.size() < sizeof kFioPrologue) return 0;
    const size_t limit = ram.size() < size ? ram.size() : size;
    if (limit < sizeof kFioPrologue) return 0;
    const size_t last = limit - sizeof kFioPrologue;
    for (size_t off = 0; off <= last; off += 4) {
        u32 w;
        std::memcpy(&w, ram.data() + off, 4);
        if (w != kFioPrologue[0]) continue;
        bool match = true;
        for (unsigned i = 1; i < 9 && match; ++i) {
            std::memcpy(&w, ram.data() + off + i * 4, 4);
            if (i == 7)
                match = (w & 0xFC000000u) == 0x0C000000u;
            else
                match = w == kFioPrologue[i];
        }
        if (match) return base + static_cast<u32>(off);
    }
    return 0;
}

bool HleKernel::intc_has_handler(unsigned cause) const {
    for (const auto& h : intc_handlers_)
        if (h.used && h.cause == cause) return true;
    return false;
}

// --- KernelHook ---------------------------------------------------------------

bool HleKernel::on_syscall(EeCore& core) {
    ++syscalls_seen_;
    const s32 number = static_cast<s32>(core.s.gpr[mips::kV1].w[0]);
    return dispatch(core, number);
}

bool HleKernel::on_break(EeCore&, u32) { return false; }

bool HleKernel::on_interrupt(EeCore&) {
    if (!intc_) return false;
    const u32 pending = intc_->stat() & intc_->mask() & intc::VALID_MASK;
    bool acked = false;
    for (unsigned line = 0; line < 15; ++line) {
        if (!(pending & intc::bit(line))) continue;
        if (!intc_has_handler(line)) continue;
        STUB("ee.kernel", "intc handler dispatch (M2)");
        LOG(ee_kernel, "intc line %u acknowledged (handler chain not run at M1)", line);
        intc_->ack(line);
        acked = true;
    }
    return acked;
}

void HleKernel::on_pc_hit(EeCore& core) {
    // fioWrite(fd, buf, len)
    const u32 fd = arg(core, 0);
    const u32 buf = arg(core, 1);
    const u32 len = arg(core, 2);
    s32 result = -1;
    if (fd == 1 || fd == 2) {
        if (bus_) {
            for (u32 i = 0; i < len; ++i) {
                const u8 b = bus_->read<u8>(buf + i);
                bus_->write<u8>(sio::TXFIFO, b);
            }
        }
        result = static_cast<s32>(len);
    } else {
        LOG(ee_kernel, "fioWrite(fd=%u, %08x, %u) intercepted: fd unsupported, returning -1", fd, buf, len);
    }
    ret(core, result);
    core.s.next_pc = core.s.gpr[mips::kRa].w[0];
}

// --- syscalls -------------------------------------------------------------------

void HleKernel::unimplemented_syscall(s32 number) {
    const bool ivariant = number < 0;
    const u32 mag = ivariant ? static_cast<u32>(-(static_cast<s64>(number))) : static_cast<u32>(number);
    const u32 id = (mag & 0x7FFFFFFFu) | (ivariant ? 0x80000000u : 0u);
    const char* nm = ee_syscall_name(mag, ivariant);
    char fallback[32];
    if (!nm) {
        std::snprintf(fallback, sizeof fallback, "syscall %d", number);
        nm = fallback;
    }
    LOG(ee_syscall, "unimplemented syscall %d (%s) -> 0", number, nm);
    g_counters.bump(Cat::syscall, id, nm);
}

bool HleKernel::dispatch(EeCore& core, s32 number) {
    const u32 a0 = arg(core, 0), a1 = arg(core, 1), a2 = arg(core, 2);
    switch (number) {
        case nr::kExit: {
            LOG(ee_kernel, "Exit(%d)", static_cast<s32>(a0));
            if (sio_) sio_->flush();
            ret(core, 0);
            core.request_stop(StopReason::ExitPort, a0);
            return true;
        }
        case nr::kAddIntcHandler:
            ret(core, sys_add_intc_handler(a0, a1, a2));
            return true;
        case nr::kRemoveIntcHandler:
            ret(core, sys_remove_intc_handler(a0, a1));
            return true;
        case nr::kAddDmacHandler:
            ret(core, sys_add_dmac_handler(a0, a1, a2));
            return true;
        case nr::kRemoveDmacHandler:
            ret(core, sys_remove_dmac_handler(a0, a1));
            return true;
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
            STUB("ee.kernel", "dmac handlers (M2)");
            ret(core, 1);
            return true;
        case nr::kSetupThread:
            sys_setup_thread(core);
            return true;
        case nr::kSetupHeap:
            sys_setup_heap(core);
            return true;
        case nr::kEndOfHeap:
            ret(core, static_cast<s32>(heap_end_));
            return true;
        case nr::kCreateSema:
            ret(core, sys_create_sema(core, a0));
            return true;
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
                // No waiters at M1: the count simply grows.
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
                core.fatal("WaitSema would block: thread scheduler is M2");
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
        case nr::kSetOsdConfigParam:
            if (bus_) osd_config_ = bus_->read<u32>(a0);
            ret(core, 0);
            return true;
        case nr::kGetOsdConfigParam:
            if (bus_) bus_->write<u32>(a0, osd_config_);
            ret(core, 0);
            return true;
        case nr::kCopy: {
            // Copy(dst, src, size): memcpy inside guest RAM, returns dst.
            if (bus_ && a2 != 0) {
                std::span<u8> d = bus_->host_span(a0, a2);
                std::span<u8> s = bus_->host_span(a1, a2);
                if (!d.empty() && !s.empty()) {
                    std::memmove(d.data(), s.data(), a2);
                } else {
                    for (u32 i = 0; i < a2; ++i) bus_->write<u8>(a0 + i, bus_->read<u8>(a1 + i));
                }
            }
            ret(core, static_cast<s32>(a0));
            return true;
        }
        case nr::kGetEntryAddress:
            STUB("ee.kernel", "GetEntryAddress (M2)");
            ret(core, 0);
            return true;
        case nr::kFlushCache:
        case -nr::kIFlushCache:
            ret(core, 0);
            return true;
        case nr::kSetSyscall: {
            STUB("ee.kernel", "SetSyscall override routing (M2)");
            if (a0 < kSyscallSlots) syscall_table_[a0] = a1;
            LOG(ee_kernel, "SetSyscall(%u, %08x) recorded", a0, a1);
            ret(core, 0);
            return true;
        }
        case nr::kGetMemorySize:
            ret(core, static_cast<s32>(kRamSize));
            return true;
        default:
            unimplemented_syscall(number);
            ret(core, 0);
            return true;
    }
}

void HleKernel::sys_setup_thread(EeCore& core) {
    // SetupThread(gp, stack, stack_size, args, root_func) -> initial $sp.
    // $gp is the caller's job (crt0 does `move gp, a0` itself).
    const u32 gp = arg(core, 0), stack = arg(core, 1), stack_size = arg(core, 2), args = arg(core, 3);
    const u32 root = core.s.gpr[mips::kT0].w[0];
    thread_gp_ = gp;
    stack_size_ = stack_size;
    thread_args_ = args;
    root_func_ = root;
    u32 top;
    if (stack == 0xFFFFFFFFu) {
        top = kDefaultStackTop;
    } else {
        top = stack + stack_size;
    }
    top &= ~0xFu;
    stack_top_ = top;
    LOG(ee_kernel, "SetupThread(gp=%08x stack=%08x size=%08x args=%08x root=%08x) -> sp %08x", gp, stack, stack_size,
        args, root, top);
    ret(core, static_cast<s32>(top));
}

void HleKernel::sys_setup_heap(EeCore& core) {
    // SetupHeap(heap_start, heap_size) -> end of heap. size == -1 means
    // "up to the stack".
    const u32 start = arg(core, 0), size = arg(core, 1);
    heap_start_ = start;
    if (size == 0xFFFFFFFFu) {
        const u32 top = stack_top_ ? stack_top_ : kDefaultStackTop;
        heap_end_ = top - stack_size_;
    } else {
        heap_end_ = start + size;
    }
    heap_end_ &= ~0xFu;
    LOG(ee_kernel, "SetupHeap(%08x, %08x) -> end %08x", start, size, heap_end_);
    ret(core, static_cast<s32>(heap_end_));
}

s32 HleKernel::sys_create_sema(EeCore&, u32 ptr) {
    // ee_sema_t { int count, max_count, init_count, wait_threads; u32 attr, option; }
    if (!bus_) return -1;
    for (u32 id = 1; id < kMaxSemas; ++id) {
        if (semas_[id].used) continue;
        Sema& s = semas_[id];
        s.max_count = static_cast<s32>(bus_->read<u32>(ptr + 4));
        s.init_count = static_cast<s32>(bus_->read<u32>(ptr + 8));
        s.attr = bus_->read<u32>(ptr + 16);
        s.option = bus_->read<u32>(ptr + 20);
        s.count = s.init_count;
        s.wait_threads = 0;
        s.used = 1;
        LOG(ee_kernel, "CreateSema(init=%d max=%d attr=%08x option=%08x) -> %u", s.init_count, s.max_count, s.attr,
            s.option, id);
        return static_cast<s32>(id);
    }
    return -1;
}

s32 HleKernel::sys_add_intc_handler(u32 cause, u32 fn, u32 next) {
    if (cause > 14) return -1;
    for (u32 id = 0; id < kMaxIntcHandlers; ++id) {
        if (intc_handlers_[id].used) continue;
        intc_handlers_[id] = Handler{cause, fn, next, 0, 1};
        LOG(ee_kernel, "AddIntcHandler(cause=%u, fn=%08x, next=%d) -> %u", cause, fn, static_cast<s32>(next), id);
        return static_cast<s32>(id);
    }
    return -1;
}

s32 HleKernel::sys_remove_intc_handler(u32 cause, u32 id) {
    if (id >= kMaxIntcHandlers || !intc_handlers_[id].used || intc_handlers_[id].cause != cause) return -1;
    intc_handlers_[id] = Handler{};
    return 0;
}

s32 HleKernel::sys_add_dmac_handler(u32 cause, u32 fn, u32 next) {
    STUB("ee.kernel", "dmac handlers (M2)");
    if (cause >= kDmacCauses) return -1;
    for (u32 id = 0; id < kMaxDmacHandlers; ++id) {
        if (dmac_handlers_[id].used) continue;
        dmac_handlers_[id] = Handler{cause, fn, next, 0, 1};
        return static_cast<s32>(id);
    }
    return -1;
}

s32 HleKernel::sys_remove_dmac_handler(u32 cause, u32 id) {
    if (id >= kMaxDmacHandlers || !dmac_handlers_[id].used || dmac_handlers_[id].cause != cause) return -1;
    dmac_handlers_[id] = Handler{};
    return 0;
}

}  // namespace ps2::ee
