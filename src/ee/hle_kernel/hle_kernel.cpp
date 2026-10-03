#include "ee/hle_kernel/hle_kernel.h"

#include <algorithm>
#include <cstring>

#include "common/bus.h"
#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_core.h"
#include "ee/ee_interp.h"
#include "ee/ee_regs.h"
#include "ee/ee_sio.h"
#include "ee/hle_kernel/hle_slots.h"
#include "ee/hle_kernel/syscall_table.h"

namespace ps2::ee {

namespace {

namespace nr {
constexpr s32 kSetupThread = 0x3C;
constexpr s32 kSetupHeap = 0x3D;
constexpr s32 kEndOfHeap = 0x3E;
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

void HleKernel::attach(EeCore& core, Intc& intc, EeBus& bus, Sio& sio, EeTimers& timers, EeDmac& dmac,
                        ::ps2::sif::Sif& sif) {
    core_ = &core;
    intc_ = &intc;
    bus_ = &bus;
    sio_ = &sio;
    timers_ = &timers;
    dmac_ = &dmac;
    sif_ = &sif;
}

void HleKernel::bind(Scheduler& sched) {
    sched_ = &sched;
    sched.bind(EventKind::Alarm, this, &HleKernel::on_alarm_event);
}

void HleKernel::reset() {
    for (auto& t : threads_) t = Tcb{};
    for (auto& h : ready_head_) h = kNoLink;
    for (auto& t : ready_tail_) t = kNoLink;
    for (auto& s : semas_) s = Sema{};
    current_ = 0;
    dispatch_pending_ = false;
    dispatch_disable_depth_ = 0;
    hle_active_ = false;
    thread_switches_ = 0;
    threads_created_ = 0;

    for (auto& h : intc_handlers_) h = Handler{};
    for (auto& h : dmac_handlers_) h = Handler{};
    for (auto& h : intc_chain_head_) h = kNoLink;
    for (auto& h : dmac_chain_head_) h = kNoLink;
    for (auto& a : alarms_) a = Alarm{};
    for (auto& f : frames_) f = Frame{};
    frame_depth_ = 0;
    vsync_flag_ptr_ = vsync_csr_ptr_ = 0;
    intc_seen_ = 0;
    intc_due_ = 0;
    intc_event_ = EventId{};

    gs_crt_interlace_ = gs_crt_mode_ = gs_crt_ffmd_ = 0;
    gs_imr_ = 0;
    cpu_timer_handler_ = 0;
    osd_config_ = kOsdConfigDefault;
    osd_config2_ = 0x00010200u;
    reset_sif();   // hle_sif.cpp
    reset_misc();  // lane P records (hle_misc.cpp)

    heap_start_ = heap_end_ = 0;
    stack_top_ = stack_size_ = 0;
    boot_argv0_ = 0;
    root_func_ = thread_args_ = thread_gp_ = 0;
    fio_hook_pc_ = 0;
    syscalls_seen_ = 0;
    if (core_) core_->s.hook_pc = 0;
    install_syscall_table();
}

void HleKernel::serialize(Stream& st) {
    if (!st.section_begin("HLEK", 7)) return;
    serialize_threads(st);
    serialize_calls(st);
    serialize_misc(st);
    serialize_sif(st);
    st.value(heap_start_);
    st.value(heap_end_);
    st.value(stack_top_);
    st.value(stack_size_);
    st.value(root_func_);
    st.value(thread_args_);
    st.value(thread_gp_);
    st.value(fio_hook_pc_);
    st.value(syscalls_seen_);
    st.value(boot_argv0_);
    st.section_end();
    // EeState::hook_pc is saved by the core; keep the two in step on load.
    if (st.loading() && core_) core_->s.hook_pc = fio_hook_pc_;
}

// --- program exec (DECISIONS #100) ------------------------------------------------

u32 HleKernel::write_boot_args(const std::vector<std::string>& argv) {
    const u32 base = exec_args_addr_;
    if (!bus_ || !base) return 0;
    const u32 argc = static_cast<u32>(argv.size() < kMaxExecArgs ? argv.size() : kMaxExecArgs);
    const u32 argv_addr = base + 4;
    u32 str = argv_addr + (argc + 1) * 4;
    const u32 end = base + kExecArgsBytes;
    u32 written = 0;
    for (u32 i = 0; i < argc && str < end; ++i) {
        const std::string& a = argv[i];
        const size_t len = std::min<size_t>({a.size(), 240, end - str - 1});
        bus_->write<u32>(argv_addr + i * 4, str);
        for (size_t j = 0; j < len; ++j) bus_->write<u8>(str + static_cast<u32>(j), static_cast<u8>(a[j]));
        bus_->write<u8>(str + static_cast<u32>(len), 0);
        str += static_cast<u32>(len) + 1;
        ++written;
    }
    bus_->write<u32>(base, written);
    bus_->write<u32>(argv_addr + written * 4, 0);
    return argv_addr;
}

void HleKernel::exec_program(EeCore& core, u32 entry, u32 gp, const std::vector<std::string>& argv, Site site) {
    // Scheduler events the forgotten records own must not fire into the new program.
    if (sched_) {
        for (Alarm& a : alarms_)
            if (a.used) sched_->cancel(a.event);
        sched_->cancel(intc_event_);
    }
    // What survives (see the header). Statistics stay cumulative.
    const u32 osd = osd_config_, osd2 = osd_config2_;
    const u32 crt_i = gs_crt_interlace_, crt_m = gs_crt_mode_, crt_f = gs_crt_ffmd_;
    const u64 imr = gs_imr_;
    u32 hparam[4];
    std::memcpy(hparam, gs_hparam_, sizeof hparam);
    const u32 vparam = gs_vparam_;
    const u32 sub = sif_sysreg_subaddr_, main_addr = sif_sysreg_mainaddr_, rpcinit = sif_sysreg_rpcinit_;
    const u64 seen = syscalls_seen_, switches = thread_switches_;
    const u32 created = threads_created_;
    reset();
    osd_config_ = osd;
    osd_config2_ = osd2;
    gs_crt_interlace_ = crt_i;
    gs_crt_mode_ = crt_m;
    gs_crt_ffmd_ = crt_f;
    gs_imr_ = imr;
    std::memcpy(gs_hparam_, hparam, sizeof hparam);
    gs_vparam_ = vparam;
    sif_sysreg_subaddr_ = sub;
    sif_sysreg_mainaddr_ = main_addr;
    sif_sysreg_rpcinit_ = rpcinit;
    syscalls_seen_ = seen;
    thread_switches_ = switches;

    const u32 argv_addr = write_boot_args(argv);
    const u32 argc = argv_addr ? bus_->read<u32>(exec_args_addr_) : 0;
    boot_main_thread(entry, exec_stack_top_, gp);
    threads_created_ = created + 1;
    set_boot_argv0(argc ? bus_->read<u32>(argv_addr) : 0);

    // A fresh register file, as Machine::load_elf boots: sp, gp, a0 = argc,
    // a1 = argv; FPU at its reset value.
    ThreadContext ctx{};
    ctx.gpr[mips::kSp].d[0] = exec_stack_top_;
    ctx.gpr[28].d[0] = gp;
    ctx.gpr[mips::kA0].d[0] = argc;
    ctx.gpr[mips::kA1].d[0] = argv_addr;
    ctx.fcr31 = Cop1State{}.fcr31;
    ctx.pc = entry;
    ctx.restore(core.s, site);
    core.s.idle = false;
    core.spin.clear();  // derived idle-loop records keyed by the old program's pcs
    core.request_stop(StopReason::SliceDone, 0);
    LOG(ee_kernel, "exec: entry %08x gp %08x argc %u", entry, gp, argc);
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

// --- KernelHook ---------------------------------------------------------------

bool HleKernel::on_syscall(EeCore& core) {
    ++syscalls_seen_;
    const s32 number = static_cast<s32>(core.s.gpr[mips::kV1].w[0]);
    return dispatch(core, number, Site::InInstruction);
}

bool HleKernel::on_break(EeCore&, u32) { return false; }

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
    // The real fioWrite blocks its caller in a SIF RPC round trip (WaitSema
    // until the IOP answers), which runs the dispatcher; the intercept
    // answers instantly but still passes through it, so a thread that
    // suspended itself is RUN again "after rescheduling" (suspend.expected)
    // and a higher-priority thread made READY meanwhile gets the CPU.
    if (current_ != 0) reschedule(core, Site::InInstruction);
}

// --- dispatch -------------------------------------------------------------------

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

bool HleKernel::dispatch(EeCore& core, s32 number, Site site) {
    if (dispatch_calls(core, number, site)) return true;  // overrides first (checked inside)
    if (dispatch_boot(core, number, site)) return true;
    if (dispatch_threads(core, number, site)) return true;
    if (dispatch_sif(core, number, site)) return true;
    if (dispatch_misc(core, number, site)) return true;
    unimplemented_syscall(number);
    ret(core, 0);
    return true;
}

bool HleKernel::dispatch_boot(EeCore& core, s32 number, Site) {
    switch (number) {
        case nr::kSetupThread:
            sys_setup_thread(core);
            return true;
        case nr::kSetupHeap:
            sys_setup_heap(core);
            return true;
        case nr::kEndOfHeap:
            ret(core, static_cast<s32>(heap_end_));
            return true;
        default:
            return false;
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
    hle_active_ = true;
    // stack == -1: the stack region is the last `stack_size` bytes of RDRAM
    // (ps2tek: "end of RDRAM - stack_size"); that base is also where
    // SetupHeap(-1) ends the heap (stack_top_). The returned $sp is near the
    // TOP of the region - M1..M5 returned the base, so a crt that clears its
    // heap (Tales of Legendia) wiped its own live stack. TODO(verify): the
    // exact offset below RAM end (0x200 here, room for an argument/context
    // area).
    u32 base, top;
    if (stack == 0xFFFFFFFFu) {
        base = kRamSize - stack_size;
        top = kRamSize - 0x200u;
    } else {
        base = stack;
        top = stack + stack_size;
    }
    base &= ~0xFu;
    top &= ~0xFu;
    stack_top_ = base;
    // M6: the crt0 argument buffer (ps2sdk crt0 `_args`: {int argc; char
    // *argv[16]; char payload[256]}) gets argc = 1 and argv[0] = the boot
    // path, as the BIOS passes the disc path to the booted ELF. God of War
    // only reboots the IOP and loads its modules when argv[0] starts with
    // "cdrom"; M1..M5 left the buffer untouched (argc 0).
    // An exec'd program (DECISIONS #100) gets every argument of the boot-args
    // block, packed into the same 256-byte payload.
    if (args && bus_ && boot_argv0_) {
        u32 strs[kMaxExecArgs] = {boot_argv0_};
        u32 argc = 1;
        if (exec_args_addr_ && bus_->read<u32>(exec_args_addr_ + 4) == boot_argv0_) {
            argc = bus_->read<u32>(exec_args_addr_);
            if (argc > kMaxExecArgs) argc = kMaxExecArgs;
            for (u32 i = 0; i < argc; ++i) strs[i] = bus_->read<u32>(exec_args_addr_ + 4 + i * 4);
        }
        const u32 payload = args + 4 + 16 * 4;
        u32 off = 0, out = 0;
        for (u32 i = 0; i < argc && off < 255; ++i) {
            const u32 start = off;
            for (u32 n = 0; off < 255; ++n, ++off) {
                const u8 c = bus_->read<u8>(strs[i] + n);
                bus_->write<u8>(payload + off, c);
                if (!c) break;
            }
            bus_->write<u8>(payload + off, 0);
            bus_->write<u32>(args + 4 + out * 4, payload + start);
            ++out;
            ++off;
        }
        bus_->write<u32>(args, out);
        for (u32 i = out; i < 16; ++i) bus_->write<u32>(args + 4 + i * 4, 0);
    }
    Tcb& main = threads_[1];
    main.gp = gp;
    main.root = root;
    main.stack = base;
    main.stack_size = stack_size;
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
        // ps2tek: "the end of the heap resides at the thread's stack pointer".
        heap_end_ = stack_top_ ? stack_top_ : kDefaultStackTop;
    } else {
        heap_end_ = start + size;
    }
    heap_end_ &= ~0xFu;
    LOG(ee_kernel, "SetupHeap(%08x, %08x) -> end %08x", start, size, heap_end_);
    ret(core, static_cast<s32>(heap_end_));
}

}  // namespace ps2::ee
