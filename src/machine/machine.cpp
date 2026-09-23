#include "machine/machine.h"

#include <algorithm>
#include <cinttypes>
#include <cstring>
#include <limits>

#include "common/counters.h"
#include "common/elf.h"
#include "common/log.h"
#include "common/mips_decode.h"
#include "common/savestate.h"
#include "common/sha256.h"
#include "ee/ee_regs.h"
#include "ee/hle_kernel/syscall_table.h"
#include "iop/iop_regs.h"

namespace ps2 {

namespace {

constexpr u64 fnv1a64_bytes(const void* p, size_t n, u64 h) {
    const u8* b = static_cast<const u8*>(p);
    for (size_t i = 0; i < n; ++i) {
        h ^= b[i];
        h *= 0x100000001B3ull;
    }
    return h;
}

}  // namespace

const char* stop_reason_name(StopReason r) {
    switch (r) {
        case StopReason::None: return "none";
        case StopReason::BudgetCycles: return "budget-cycles";
        case StopReason::BudgetFrames: return "budget-frames";
        case StopReason::GuestExit: return "guest-exit";
        case StopReason::Fatal: return "fatal";
        case StopReason::Trampoline: return "trampoline";
        case StopReason::Unimpl: return "unimpl";
        case StopReason::SifBoundary: return "sif-boundary";
    }
    return "?";
}

std::string sif_boundary_text(SifKind kind, u32 id) {
    char buf[96];
    switch (kind) {
        case SifKind::None:
            return "none";
        case SifKind::Register: {
            const char* name = ee::SifBoundary::register_name(id);
            if (name[std::strlen(name) - 1] == '+')
                std::snprintf(buf, sizeof buf, "register SIF+0x%02x (0x%08x)", id & 0xFFu, id);
            else
                std::snprintf(buf, sizeof buf, "register %s (0x%08x)", name, id);
            return buf;
        }
        case SifKind::Syscall: {
            // The kernel records the $v1 number; negative = i-variant of |n|.
            const s32 n = static_cast<s32>(id);
            const u32 mag = n < 0 ? static_cast<u32>(-n) : static_cast<u32>(n);
            const char* name = ee_syscall_name(mag, n < 0);
            std::snprintf(buf, sizeof buf, "syscall %s (%s0x%02x)", name ? name : "?", n < 0 ? "-" : "", mag);
            return buf;
        }
    }
    return "?";
}

bool looks_like_autotest_output(std::string_view text) { return text.find("-- TEST BEGIN") != std::string_view::npos; }

std::string normalize_autotest_output(std::string_view text) {
    std::string out;
    out.reserve(text.size());
    for (size_t i = 0; i < text.size(); ++i) {
        if (text[i] == '\r' && i + 1 < text.size() && text[i + 1] == '\n') continue;
        out.push_back(text[i]);
    }
    const size_t begin = out.find("-- TEST BEGIN");
    if (begin != std::string::npos) out.erase(0, begin);
    const char* kEnd = "-- TEST END";
    size_t end = out.find(kEnd);
    while (end != std::string::npos && end != 0 && out[end - 1] != '\n') end = out.find(kEnd, end + 1);
    if (end != std::string::npos) {
        out.erase(end + std::strlen(kEnd));
        out.push_back('\n');
    }
    return out;
}

// --- construction -----------------------------------------------------------------

Machine::Machine(const MachineConfig& cfg)
    : cfg_(cfg),
      timing_(ee::VideoTiming::of(cfg.region)),
      intc_(ee::IrqLine{this, &Machine::irq_sink}),
      timers_(sched_, intc_, core_.clock(), timing_),
      exit_(ee::StopSink{this, &Machine::stop_sink}),
      sif_(ee::SifSink{this, &Machine::sif_sink}),
      vblank_(sched_, intc_, timers_, timing_),
      hub_(timers_, intc_, sio_, sif_, exit_),
      iop_intc_(iop::CoreLine{this, &Machine::iop_irq_sink}),
      iop_dmac_(sched_, iop_intc_, iop_mem_),
      iop_timers_(sched_, iop_intc_, iop_core_.clock()),
      sio2_(iop_intc_),
      spu2_(iop_intc_),
      iop_exit_(iop::IopStopSink{this, &Machine::iop_stop_sink}),
      sif_hw_(sched_, ee_mem_, iop_mem_),
      dmac_(sched_, ee::IrqLine{this, &Machine::dmac_irq_sink}, ee_mem_, iop_mem_, sif_hw_),
      iop_hub_(iop::IopDevices{&iop_intc_, &iop_dmac_, &iop_timers_, &usb_, &sio2_, &spu2_, &sif_hw_.iop_view(),
                               &iop_exit_, nullptr}) {
    core_.attach(ee_bus_, kernel_);
    iop_core_.attach(iop_bus_, iop_hle_);
    iop_hle_.attach(iop_core_, iop_bus_, iop_mem_, iop_intc_, iop_dmac_, sif_hw_);
    sif_hw_.set_ee_dmac(&dmac_);
    vblank_.set_iop_intc(&iop_intc_);
    iop_dmac_.attach_port(iop::dma::CH_SPU2_CORE0, &spu2_.port(0));
    iop_dmac_.attach_port(iop::dma::CH_SPU2_CORE1, &spu2_.port(1));
    iop_dmac_.attach_port(iop::dma::CH_SIO2_IN, &sio2_.in_port());
    iop_dmac_.attach_port(iop::dma::CH_SIO2_OUT, &sio2_.out_port());
    kernel_.attach(core_, intc_, ee_bus_, sio_, timers_);
    kernel_.set_stop_at_sif(cfg_.stop_at_sif);
    reset();
}

void Machine::irq_sink(void* self, bool level) {
    static_cast<Machine*>(self)->core_.set_int_line(0, level);
}

void Machine::iop_irq_sink(void* self, bool level) { static_cast<Machine*>(self)->iop_core_.set_int_line(level); }

void Machine::dmac_irq_sink(void* self, bool level) { static_cast<Machine*>(self)->core_.set_int_line(1, level); }

void Machine::iop_stop_sink(void* self, int code) {
    Machine* m = static_cast<Machine*>(self);
    m->exit_code_ = code;
    m->iop_core_.request_stop(iop::StopReason::ExitPort, static_cast<u32>(code));
}

void Machine::stop_sink(void* self, int code) {
    Machine* m = static_cast<Machine*>(self);
    m->exit_code_ = code;
    m->core_.request_stop(ee::StopReason::ExitPort, static_cast<u32>(code));
}

void Machine::sif_sink(void* self, u32 addr, bool write) {
    Machine* m = static_cast<Machine*>(self);
    if (!m->cfg_.stop_at_sif) return;  // merely counted (Cat::unmapped), like an unrouted block
    (void)write;
    // Inside step(): s.pc is still the accessing instruction. Stop after it
    // without halting: SliceDone makes run_to return at once and the run
    // loop then sees the boundary.
    m->note_sif(SifKind::Register, addr, m->core_.s.pc);
    m->core_.request_stop(ee::StopReason::SliceDone, 0);
}

void Machine::note_sif(SifKind kind, u32 id, u32 pc) {
    if (first_sif_kind_ != SifKind::None) return;
    first_sif_kind_ = kind;
    first_sif_ = id;
    first_sif_pc_ = pc;
    g_counters.bump(Cat::progress, fnv1a32("sif boundary"), "sif boundary");
    // The milestone line: printed regardless of the channel mask (one per run).
    g_log.printf(LogCh::ee_kernel, "reached SIF boundary: %s at pc %08x, cycles %" PRId64,
                 sif_boundary_text(kind, id).c_str(), pc, core_.s.cycles);
}

void Machine::install_maps() {
    ee_bus_.reset_maps();
    iop_bus_.reset_maps();
    ee_bus_.install_fixed_map(ee_mem_, iop_mem_);
    iop_bus_.install_fixed_map(iop_mem_, ee_mem_.bios);
    hub_.attach(ee_bus_);
    iop_hub_.attach(iop_bus_);
}

void Machine::reset() {
    std::memset(ee_mem_.ram, 0, EeMemory::kRamSize);
    std::memset(ee_mem_.spr, 0, EeMemory::kSprSize);
    std::memset(ee_mem_.vu0_micro, 0, EeMemory::kVu0MicroSize);
    std::memset(ee_mem_.vu0_data, 0, EeMemory::kVu0DataSize);
    std::memset(ee_mem_.vu1_micro, 0, EeMemory::kVu1MicroSize);
    std::memset(ee_mem_.vu1_data, 0, EeMemory::kVu1DataSize);
    std::memset(ee_mem_.bios, 0, EeMemory::kBiosSize);
    std::memset(iop_mem_.ram, 0, IopMemory::kRamSize);
    std::memset(iop_mem_.spr, 0, IopMemory::kSprSize);
    install_maps();

    sched_ = Scheduler{};
    timers_.bind(sched_);
    vblank_.bind(sched_);
    kernel_.bind(sched_);
    iop_dmac_.bind(sched_);
    iop_timers_.bind(sched_);
    sif_hw_.bind(sched_);
    dmac_.bind(sched_);
    iop_hle_.bind(sched_);

    intc_.reset();
    timers_.reset();
    sio_.reset();
    exit_.reset();
    sif_.reset();
    vblank_.reset();
    kernel_.reset();
    core_.reset(0);
    core_.s.cycles = 0;
    g_log.set_clock(core_.clock());

    iop_intc_.reset();
    iop_dmac_.reset();
    iop_timers_.reset();
    sio2_.reset();
    spu2_.reset();
    usb_.reset();
    iop_exit_.reset();
    sif_hw_.reset();
    dmac_.reset();
    iop_core_.reset(0);
    iop_core_.s.cycles = 0;
    iop_hle_.reset();
    iop_hle_.boot();

    std::memset(elf_sha_, 0, sizeof elf_sha_);
    elf_loaded_ = false;
    elf_entry_ = 0;
    exit_code_ = 0;
    idle_cycles_ = 0;
    iop_idle_cycles_ = 0;
    first_sif_ = 0;
    first_sif_kind_ = SifKind::None;
    first_sif_pc_ = 0;
    last_stop_ = StopReason::None;
}

bool Machine::load_irx(std::span<const u8> bytes, const std::string& argv0, std::string* err) {
    reset();
    Sha256::hash(bytes.data(), bytes.size(), elf_sha_);
    // No EE program: park the EE for good (nothing runnable, interrupts off).
    core_.s.idle = true;
    if (!iop_hle_.load_irx(bytes, argv0, err)) {
        reset();
        return false;
    }
    elf_loaded_ = true;
    return true;
}

// --- ELF boot -------------------------------------------------------------------------

bool Machine::load_elf(std::span<const u8> bytes, const std::string& argv0, std::string* err) {
    reset();
    Sha256::hash(bytes.data(), bytes.size(), elf_sha_);

    ElfFile elf;
    if (!elf.parse(bytes, err)) return false;
    if (elf.type() != kEtExec) {
        if (err) *err = "not an ET_EXEC ELF (IRX modules run on the IOP, M3)";
        return false;
    }
    bool ok = elf.load([this](u32 vaddr, u32 n) -> u8* {
        std::span<u8> sp = ee_bus_.host_span(vaddr, n);
        return sp.empty() ? nullptr : sp.data();
    });
    if (!ok) {
        if (err) *err = "a PT_LOAD segment does not fit in host-backed EE memory";
        reset();
        return false;
    }
    elf_loaded_ = true;
    elf_entry_ = elf.entry();

    // Boot arguments: argc, argv[0] -> string, argv[1] = 0, then the string.
    const u32 argv_addr = kBootArgsAddr + 4;
    const u32 str_addr = kBootArgsAddr + 12;
    ee_bus_.write<u32>(kBootArgsAddr, 1);
    ee_bus_.write<u32>(argv_addr, str_addr);
    ee_bus_.write<u32>(argv_addr + 4, 0);
    for (size_t i = 0; i < argv0.size() && i < 240; ++i) ee_bus_.write<u8>(str_addr + static_cast<u32>(i), static_cast<u8>(argv0[i]));
    ee_bus_.write<u8>(str_addr + static_cast<u32>(std::min<size_t>(argv0.size(), 240)), 0);

    core_.reset(elf_entry_);
    core_.s.cycles = 0;
    core_.s.gpr[mips::kSp].d[0] = kBootStackTop;
    core_.s.gpr[mips::kA0].d[0] = 1;
    core_.s.gpr[mips::kA1].d[0] = argv_addr;
    core_.s.gpr[28].d[0] = 0;  // $gp
    kernel_.boot_main_thread(elf_entry_, kBootStackTop, 0);

    if (cfg_.libc_fio_hook) {
        u32 hook = 0;
        for (const ElfSegment& seg : elf.segments()) {
            if (seg.type != kPtLoad || seg.memsz == 0) continue;
            std::span<u8> sp = ee_bus_.host_span(seg.vaddr, seg.memsz);
            if (sp.empty()) continue;
            hook = ee::HleKernel::find_fio_write(std::span<const u8>(sp.data(), sp.size()), seg.vaddr, seg.memsz);
            if (hook) break;
        }
        if (hook) {
            kernel_.set_fio_hook(hook);
            // ps2sdk crt0 treats a non-zero $a0 at entry as a loader return
            // block and dereferences it at exit; a0 = 0 selects Exit(retval)
            // (ps2autotests convention, DECISIONS.md #22).
            core_.s.gpr[mips::kA0].d[0] = 0;
            core_.s.gpr[mips::kA1].d[0] = 0;
            LOG(ee_kernel, "libc fioWrite intercept installed at %08x; boot a0 = 0", hook);
        }
    }
    return true;
}

std::string Machine::elf_sha256_hex() const {
    if (!elf_loaded_) return {};
    return sha256_hex(elf_sha_);
}

// --- run loop -------------------------------------------------------------------------

RunResult Machine::run(const RunBudget& budget) {
    RunResult r;
    auto finish = [&](StopReason why) {
        last_stop_ = why;
        r.reason = why;
        r.cycles = core_.s.cycles;
        r.frames = vblank_.frames();
        r.exit_code = exit_code_;
        r.idle_cycles = idle_cycles_;
        r.iop_idle_cycles = iop_idle_cycles_;
        r.first_sif = first_sif_;
        r.first_sif_kind = first_sif_kind_;
        r.first_sif_pc = first_sif_pc_;
        return r;
    };
    // A Sif* syscall sets the kernel flag from inside dispatch; the register
    // path records itself through sif_sink. Either way the boundary is final
    // for this configuration: the IOP side is M3.
    auto sif_reached = [&]() {
        if (!cfg_.stop_at_sif) return false;
        if (first_sif_kind_ == SifKind::None && kernel_.sif_boundary_hit())
            note_sif(SifKind::Syscall, kernel_.first_sif_syscall(), core_.s.pc);
        return first_sif_kind_ != SifKind::None;
    };

    if (core_.s.halted) {
        // Already stopped for good (guest exit / fatal): report it again.
        if (last_stop_ == StopReason::GuestExit || last_stop_ == StopReason::Fatal) return finish(last_stop_);
        return finish(core_.s.stop == ee::StopReason::ExitPort ? StopReason::GuestExit : StopReason::Fatal);
    }
    if (sif_reached()) return finish(StopReason::SifBoundary);

    const Cycles start = core_.s.cycles;
    const Cycles limit =
        budget.cycles >= 0 ? start + budget.cycles : std::numeric_limits<Cycles>::max();
    const u64 frame_limit =
        budget.frames >= 0 ? vblank_.frames() + static_cast<u64>(budget.frames) : std::numeric_limits<u64>::max();

    for (;;) {
        if (vblank_.frames() >= frame_limit) return finish(StopReason::BudgetFrames);
        if (core_.s.cycles >= limit) return finish(StopReason::BudgetCycles);

        const Cycles target = std::min(sched_.next_deadline(), limit);
        if (core_.s.idle) {
            // Nothing runnable on the EE: skip its share of the slice without
            // fetching, run the IOP over the same span, then fire the due
            // events. Events may wake the kernel (alarm) or assert an INTC
            // line; a deliverable interrupt un-parks the core and the next
            // run_to delivers it to the idle context.
            idle_cycles_ += target - core_.s.cycles;
            core_.s.cycles = target;
            run_iop_to(target);
            sched_.advance_to(target);
            if (core_.s.idle && core_.interrupt_deliverable()) core_.s.idle = false;
            if (iop_core_.s.idle && iop_core_.interrupt_deliverable()) iop_core_.s.idle = false;
            if (core_.s.halted) return finish(core_.s.stop == ee::StopReason::ExitPort ? StopReason::GuestExit : StopReason::Fatal);
            if (iop_core_.s.halted)
                return finish(iop_core_.s.stop == iop::StopReason::ExitPort ? StopReason::GuestExit : StopReason::Fatal);
            if (cfg_.stop_on_unimpl && g_counters.any_unimpl()) return finish(StopReason::Unimpl);
            continue;
        }
        const ee::StopReason sr = core_.run_to(target);
        run_iop_to(core_.s.cycles);
        sched_.advance_to(core_.s.cycles);
        if (iop_core_.s.idle && iop_core_.interrupt_deliverable()) iop_core_.s.idle = false;
        if (iop_core_.s.halted) {
            if (iop_core_.s.stop == iop::StopReason::ExitPort) {
                sio_.flush();
                return finish(StopReason::GuestExit);
            }
            return finish(StopReason::Fatal);
        }

        switch (sr) {
            case ee::StopReason::ExitPort:
                exit_code_ = static_cast<int>(core_.s.stop_code);
                sio_.flush();
                // An unimplemented hit in the exiting slice still wins under
                // --stop-on-unimpl: the flag asks "did anything go missing".
                if (cfg_.stop_on_unimpl && g_counters.any_unimpl()) return finish(StopReason::Unimpl);
                return finish(StopReason::GuestExit);
            case ee::StopReason::Fatal:
                return finish(StopReason::Fatal);
            case ee::StopReason::Trampoline:
                core_.fatal("trampoline return with no HLE caller");
                return finish(StopReason::Fatal);
            case ee::StopReason::Halted:
                return finish(core_.s.stop == ee::StopReason::ExitPort ? StopReason::GuestExit : StopReason::Fatal);
            case ee::StopReason::Idle:
            case ee::StopReason::None:
            case ee::StopReason::SliceDone:
            case ee::StopReason::StepLimit:
                break;
        }
        if (cfg_.stop_on_unimpl && g_counters.any_unimpl()) return finish(StopReason::Unimpl);
        if (sif_reached()) return finish(StopReason::SifBoundary);
    }
}

void Machine::run_iop_to(Cycles t) {
    while (iop_core_.s.cycles < t) {
        if (iop_core_.s.halted) return;
        if (iop_core_.s.idle) {
            iop_idle_cycles_ += t - iop_core_.s.cycles;
            iop_core_.s.cycles = t;
            return;
        }
        const iop::StopReason sr = iop_core_.run_to(t);
        switch (sr) {
            case iop::StopReason::Trampoline:
                iop_core_.fatal("IOP trampoline return with no HLE caller");
                return;
            case iop::StopReason::Fatal:
            case iop::StopReason::Halted:
            case iop::StopReason::ExitPort:
                return;
            case iop::StopReason::Idle:  // parked mid-slice: the loop skips the rest
            case iop::StopReason::None:
            case iop::StopReason::SliceDone:
            case iop::StopReason::StepLimit:
                break;
        }
    }
}

// --- save state -------------------------------------------------------------------------

void Machine::serialize(Stream& st) {
    if (st.section_begin("MACH", 4)) {
        u8 region = static_cast<u8>(cfg_.region);
        u64 frames = vblank_.frames();
        s32 code = exit_code_;
        u8 stop = static_cast<u8>(last_stop_);
        u8 loaded = elf_loaded_ ? 1 : 0;
        u8 sif_kind = static_cast<u8>(first_sif_kind_);
        st.value(region);
        st.value(frames);
        st.value(code);
        st.value(stop);
        st.value(loaded);
        st.value(elf_entry_);
        st.bytes(elf_sha_, sizeof elf_sha_);
        st.value(idle_cycles_);
        st.value(iop_idle_cycles_);
        st.value(first_sif_);
        st.value(sif_kind);
        st.value(first_sif_pc_);
        st.section_end();
        if (st.loading()) {
            exit_code_ = code;
            last_stop_ = static_cast<StopReason>(stop);
            elf_loaded_ = loaded != 0;
            first_sif_kind_ = sif_kind <= static_cast<u8>(SifKind::Syscall) ? static_cast<SifKind>(sif_kind) : SifKind::None;
        }
    }
    sched_.serialize(st);
    ee_mem_.serialize(st);
    iop_mem_.serialize(st);
    core_.serialize(st);
    kernel_.serialize(st);
    timers_.serialize(st);
    intc_.serialize(st);
    vblank_.serialize(st);
    sio_.serialize(st);
    exit_.serialize(st);
    sif_.serialize(st);
    iop_core_.serialize(st);
    iop_hle_.serialize(st);
    iop_intc_.serialize(st);
    iop_dmac_.serialize(st);
    iop_timers_.serialize(st);
    sio2_.serialize(st);
    spu2_.serialize(st);
    usb_.serialize(st);
    iop_exit_.serialize(st);
    sif_hw_.serialize(st);
    dmac_.serialize(st);
    if (st.loading()) {
        intc_.sync();
        iop_intc_.sync();
        dmac_.sync();
        core_.s.irq_recheck = true;
        iop_core_.s.irq_recheck = true;
    }
}

u64 Machine::config_hash() const {
    u64 h = 0xCBF29CE484222325ull;
    h = fnv1a64_bytes("ps2emu-m3", 9, h);
    const u8 region = static_cast<u8>(cfg_.region);
    h = fnv1a64_bytes(&region, 1, h);
    h = fnv1a64_bytes(elf_sha_, sizeof elf_sha_, h);
    return h;
}

bool Machine::save_state(std::vector<u8>& out, std::string* err) {
    MemoryStream ms;
    StateHeader hdr;
    hdr.config_hash = config_hash();
    hdr.serialize(ms);
    serialize(ms);
    if (!ms.ok()) {
        if (err) *err = ms.error();
        return false;
    }
    out = ms.data();
    return true;
}

bool Machine::load_state(std::span<const u8> data, std::string* err) {
    MemoryStream ms(std::vector<u8>(data.begin(), data.end()));
    StateHeader hdr;
    if (!hdr.serialize(ms)) {
        if (err) *err = ms.error();
        return false;
    }
    if (hdr.config_hash != config_hash()) {
        if (err) *err = "save state belongs to a different ELF/region (config hash mismatch)";
        return false;
    }
    serialize(ms);
    if (!ms.ok()) {
        if (err) *err = ms.error();
        return false;
    }
    return true;
}

u64 Machine::state_hash() {
    HashStream hs;
    serialize(hs);
    return hs.hash();
}

}  // namespace ps2
