#include "machine/machine.h"

#include "common/phase.h"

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
#include "common/triage.h"
#include "ee/ee_regs.h"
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
      sif_hw_(sched_, ee_mem_, iop_mem_),
      dmac_(sched_, ee::IrqLine{this, &Machine::dmac_irq_sink}, ee_mem_, iop_mem_, sif_hw_),
      vblank_(sched_, intc_, timers_, timing_),
      gs_(gs_mem_, raster_, intc_),
      gif_(gs_),
      vu0_(0, core_.s.vu0, ee_mem_.vu0_micro, ee_mem_.vu0_data, intc_, nullptr),
      vu1_(1, vu1_regs_, ee_mem_.vu1_micro, ee_mem_.vu1_data, intc_, &gif_),
      vu_host_(vu0_, vu1_),
      vif0_(0, ee_mem_, intc_, nullptr),
      vif1_(1, ee_mem_, intc_, &gif_),
      ipu_(intc_),
      hub_(timers_, intc_, sio_, dmac_, sif_hw_.ee_view(), exit_),
      iop_intc_(iop::CoreLine{this, &Machine::iop_irq_sink}),
      iop_dmac_(sched_, iop_intc_, iop_mem_),
      iop_timers_(sched_, iop_intc_, iop_core_.clock()),
      sio2_(iop_intc_),
      spu2_(iop_intc_, iop_core_.clock()),
      iop_exit_(iop::IopStopSink{this, &Machine::iop_stop_sink}),
      iop_hub_(iop::IopDevices{&iop_intc_, &iop_dmac_, &iop_timers_, &usb_, &sio2_, &spu2_, &sif_hw_.iop_view(),
                               &iop_exit_, nullptr}) {
    core_.attach(ee_bus_, kernel_);
    core_.jit.enabled = cfg.jit;  // M7 lane J: x86-64 block JIT (--jit)
    vu1_.set_jit(cfg.jit && cfg.vu_jit);  // M9: VU1 block JIT
    // M12 S4: VU starts at the starter's clock (VU1's interrupts at its own:
    // EventKind::IntcRaise, bound in reset()).
    vu0_.set_scheduler(&sched_);
    vu1_.set_scheduler(&sched_);
    // M8 hang triage: interrupt history timestamps (diagnostic only).
    intc_.set_diag_clock(core_.clock());
    iop_intc_.set_diag_clock(iop_core_.clock());
    iop_core_.attach(iop_bus_, iop_hle_);
    iop_hle_.attach(iop_core_, iop_bus_, iop_mem_, iop_intc_, iop_dmac_, sif_hw_);
    sif_hw_.set_ee_dmac(&dmac_);
    sif_hw_.set_iop_sink(sif::IopSink{this, &Machine::sif1_sink});
    vblank_.set_iop_intc(&iop_intc_);
    iop_dmac_.attach_port(iop::dma::CH_SPU2_CORE0, &spu2_.port(0));
    iop_dmac_.attach_port(iop::dma::CH_SPU2_CORE1, &spu2_.port(1));
    iop_dmac_.attach_port(iop::dma::CH_SIO2_IN, &sio2_.in_port());
    iop_dmac_.attach_port(iop::dma::CH_SIO2_OUT, &sio2_.out_port());
    spu2_.set_dmac(&iop_dmac_);
    kernel_.attach(core_, intc_, ee_bus_, sio_, timers_, dmac_, sif_hw_);
    // M4: graphics wiring.
    kernel_.set_gs(&gs_);
    kernel_.set_exec(kBootArgsAddr, kBootStackTop, &Machine::exec_load, this);
    const bool probe = cfg_.vu_sync_probe;
    hub_.set_route(0x30, 0x30, probe ? static_cast<ee::IoDevice*>(&gif_gate_) : &gif_);
    hub_.set_route(0x38, 0x3B, &vif0_);
    hub_.set_route(0x3C, 0x3F, probe ? static_cast<ee::IoDevice*>(&vif1_gate_) : &vif1_);
    hub_.set_route(0x40, 0x40, &vif0_);
    hub_.set_route(0x50, 0x50, probe ? static_cast<ee::IoDevice*>(&vif1_fifo_gate_) : &vif1_);
    hub_.set_route(0x60, 0x60, probe ? static_cast<ee::IoDevice*>(&gif_fifo_gate_) : &gif_);
    if (probe) {
        probe::g_sync.vu1_busy = &Machine::vu1_busy_probe;
        probe::g_sync.vu1_self = this;
    }
    dmac_.attach_sink(ee::dmac::CH_VIF0, &vif0_);
    dmac_.attach_sink(ee::dmac::CH_VIF1, &vif1_);
    dmac_.attach_sink(ee::dmac::CH_GIF, &gif_.path3_sink());
    dmac_.set_cpcond_line(ee::IrqLine{this, &Machine::cpcond_sink});
    vblank_.set_hooks(ee::VblankSource::Hooks{this, &Machine::vblank_start_hook, &Machine::vblank_end_hook});
    // M5: VU micro mode.
    core_.cop2 = &vu_host_;
    vu0_.set_peer(&vu1_);
    vu0_.set_end_hook(this, &Machine::vu_end_hook);
    vu1_.set_end_hook(this, &Machine::vu_end_hook);
    vif0_.set_vu(&vu0_);
    vif1_.set_vu(&vu1_);
    vif0_.set_dmac(&dmac_);
    vif1_.set_dmac(&dmac_);
    vif1_.set_catch_up(this, &Machine::vif1_catch_up);
    gif_.set_path_free_hook(this, &Machine::gif_free_hook);
    gif_.set_state_hook(this, [](void* self) { static_cast<Machine*>(self)->vif1_.gif_path_free(); });
    // M5 (lane I): IPU.
    hub_.set_route(0x20, 0x20, &ipu_);
    hub_.set_route(0x70, 0x70, &ipu_);
    dmac_.attach_sink(ee::dmac::CH_TO_IPU, &ipu_);
    dmac_.attach_source(ee::dmac::CH_FROM_IPU, &ipu_);
    ipu_.set_dmac(&dmac_);
    // M7 (lane T): GS memory work on a GS thread + raster workers; M12: or
    // another backend (gs_backend.h).
    if (cfg_.gs == MachineConfig::GsKind::Null) {
        gs_backend_ = std::make_unique<gs::GsNull>();
    } else if (cfg_.gs == MachineConfig::GsKind::Gpu) {
        if (auto g = gs::GpuGs::create(gs_mem_, raster_, &gs_error_)) {
            gpu_gs_ = g.get();
            if (cfg_.gs_verify) {
                // M12 G4: the software GS beside it as the reference.
                auto v = std::make_unique<gs::VerifyGs>(std::move(g), gs_mem_, raster_, cfg_.gs_threads,
                                                        cfg_.gs_verify);
                gs_verify_ = v.get();
                gs_verify_->set_gpu(gpu_gs_);
                gs_backend_ = std::move(v);
            } else {
                gs_backend_ = std::move(g);
            }
        }
    } else if (cfg_.gs_threads > 0) {
        auto t = std::make_unique<gs::GsThread>(gs_mem_, raster_, cfg_.gs_threads);
        gs_thread_ = t.get();
        gs_backend_ = std::move(t);
    }
    gs_.set_async(gs_backend_.get());
    reset();
}

Machine::~Machine() {
    gs_.set_async(nullptr);
    gs_thread_ = nullptr;
    gpu_gs_ = nullptr;
    gs_verify_ = nullptr;
    gs_backend_.reset();  // finishes the queued work, joins the threads
    g_log.set_clock(nullptr);
}

void Machine::gs_sync() {
    if (!gs_backend_) return;
    gs_backend_->sync();
    retire_captures();
}

void Machine::retire_captures() {
    gs::Frame f;
    u64 index = 0;
    for (;;) {
        while (gs_backend_->take_capture(f, index)) {
            frame_ = std::move(f);
            frame_index_ = index;
            frame_captured();
        }
        if (gs_backend_->captures_in_flight() <= kCaptureLag) return;
        gs_backend_->wait_capture();
    }
}

void Machine::frame_captured() {
    if (frame_.nonblack()) {
        ++frames_nonblack_;
        if (first_nonblack_ < 0) first_nonblack_ = static_cast<s64>(frame_index_);
    }
    if (frame_sink_) frame_sink_(frame_sink_self_, frame_, frame_index_);
}

void Machine::vu_end_hook(void* self, unsigned n) { static_cast<Machine*>(self)->vif(n).vu_ended(); }

void Machine::ee_horizon(void* self) { static_cast<Machine*>(self)->core_.request_stop(ee::StopReason::SliceDone, 0); }

void Machine::intc_raise_event(void* self, u64 line, Cycles) {
    static_cast<Machine*>(self)->intc_.raise(static_cast<unsigned>(line));
}

void Machine::vu1_ahead(Cycles t) {
    sched_.set_clock(vu1_.clock_ptr());
    intc_.set_defer(&sched_);
    vu1_.run_to(t);
    intc_.set_defer(nullptr);
    sched_.set_clock(nullptr);
}

void Machine::vu_catch_up(Cycles t) {
    sched_.set_clock(vu0_.clock_ptr());
    vu0_.run_to(t);
    sched_.set_clock(vu1_.clock_ptr());
    vu1_.run_to(t);
    sched_.set_clock(nullptr);
}

void Machine::vif1_catch_up(void* self, u32 qw) {
    Machine* m = static_cast<Machine*>(self);
    if (!m->vu1_.busy() || m->vu1_.in_run()) return;
    const Cycles t = m->sched_.now() + static_cast<Cycles>(qw) * ee::EeDmac::kEeCyclesPerQw;
    if (m->vu1_.clock() >= t) return;
    const Cycles* prev = m->sched_.clock_source();
    m->vu1_ahead(t);
    m->sched_.set_clock(prev);
}

void Machine::gif_free_hook(void* self, unsigned path) {
    Machine* m = static_cast<Machine*>(self);
    // VIF1 waits on every path (FLUSH / MSCALF on PATH1-2, FLUSHA / DIRECTHL
    // on PATH3), so it hears about all of them.
    if (path == 1) m->vu1_.gif_path_free();
    if (path == 3) m->dmac_.kick(ee::dmac::CH_GIF);
    m->vif1_.gif_path_free();
}

void Machine::cpcond_sink(void* self, bool level) { static_cast<Machine*>(self)->core_.s.cpcond0 = level; }

void Machine::vblank_start_hook(void* self, u64 field) {
    Machine* m = static_cast<Machine*>(self);
    {
        // M8 hang triage: how much of the frame each CPU spent parked.
        TriageDiag& d = m->triage_;
        TriageDiag::Frame& fr = d.frame[d.frames++ % TriageDiag::kFrames];
        const Cycles now = m->core_.s.cycles;
        fr.cycles = now - d.mark_cycles;
        fr.ee_idle = m->idle_cycles_ - d.mark_ee_idle;
        fr.iop_idle = m->iop_idle_cycles_ - d.mark_iop_idle;
        fr.ee_pc = m->core_.s.pc;
        d.mark_cycles = now;
        d.mark_ee_idle = m->idle_cycles_;
        d.mark_iop_idle = m->iop_idle_cycles_;
    }
    // M6: sample the pads for the frame that starts now (frames() already
    // counts it), so input replay depends only on the frame index.
    if (m->input_) {
        for (unsigned p = 0; p < input::kPorts; ++p) m->sio2_.pad(p).set_state(m->input_->at(m->vblank_.frames(), p));
    }
    m->gs_.on_vblank_start(field);
    if (m->gs_backend_) {
        // Captured by the GS backend in command order; collected (frame_,
        // the counters, the frame sink) up to kCaptureLag frames later and at
        // every gs_sync - in the same order, with the same index.
        m->gs_backend_->capture(m->gs_.priv(), (field & 1u) != 0, m->vblank_.frames());
        m->retire_captures();
        return;
    }
    m->crtc_.readback(m->gs_.priv(), m->gs_mem_, (field & 1u) != 0, m->frame_);
    m->frame_index_ = m->vblank_.frames();
    m->frame_captured();
}

void Machine::vblank_end_hook(void* self, u64 field) { static_cast<Machine*>(self)->gs_.on_vblank_end(field); }

void Machine::irq_sink(void* self, bool level) {
    static_cast<Machine*>(self)->core_.set_int_line(0, level);
}

void Machine::iop_irq_sink(void* self, bool level) { static_cast<Machine*>(self)->iop_core_.set_int_line(level); }

void Machine::dmac_irq_sink(void* self, bool level) {
    Machine* m = static_cast<Machine*>(self);
    if (level) {  // M8 hang triage (diagnostic only)
        ++m->triage_.int1_rises;
        m->triage_.int1_last_rise = m->core_.s.cycles;
    }
    m->core_.set_int_line(1, level);
}

void Machine::iop_stop_sink(void* self, int code) {
    Machine* m = static_cast<Machine*>(self);
    m->exit_code_ = code;
    m->iop_core_.request_stop(iop::StopReason::ExitPort, static_cast<u32>(code));
}

void Machine::sif1_sink(void* self, const sif::Transfer& t) { static_cast<Machine*>(self)->iop_hle_.sif1_arrived(t); }

void Machine::stop_sink(void* self, int code) {
    Machine* m = static_cast<Machine*>(self);
    m->exit_code_ = code;
    m->core_.request_stop(ee::StopReason::ExitPort, static_cast<u32>(code));
}

void Machine::install_maps() {
    ee_bus_.reset_maps();
    iop_bus_.reset_maps();
    ee_bus_.install_fixed_map(ee_mem_, iop_mem_);
    ee_bus_.set_vumem_write_hook(&Machine::vumem_written, this);  // M12 S6
    iop_bus_.install_fixed_map(iop_mem_, ee_mem_.bios);
    hub_.attach(ee_bus_);
    if (cfg_.vu_sync_probe) {
        // The same ranges Gs::attach and the fixed map install, behind the
        // counting gates.
        for (const u32 seg : {0u, 0x80000000u, 0xA0000000u}) {
            ee_bus_.map_mmio(0x12000000u | seg, 0x2000u, &gs_gate_);
            ee_bus_.map_mmio(0x11008000u | seg, EeMemory::kVu1MicroSize, &vu1_micro_gate_);
            ee_bus_.map_mmio(0x1100C000u | seg, EeMemory::kVu1DataSize, &vu1_data_gate_);
        }
    } else {
        gs_.attach(ee_bus_);
    }
    iop_hub_.attach(iop_bus_);
}

void Machine::gate_touch(void*, probe::Touch kind) { probe::touch(kind); }

bool Machine::vu1_busy_probe(void* self) {
    const vu::Vu& v = static_cast<Machine*>(self)->vu1_;
    return v.busy() || v.xgkick_pending();
}

void Machine::reset() {
    gs_sync();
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
    spu2_.bind(sched_);
    sif_hw_.bind(sched_);
    dmac_.bind(sched_);
    iop_hle_.bind(sched_);
    sched_.bind(EventKind::IntcRaise, this, &Machine::intc_raise_event);

    intc_.reset();
    timers_.reset();
    sio_.reset();
    exit_.reset();
    vblank_.reset();
    kernel_.reset();
    core_.reset(0);
    core_.s.cycles = 0;
    g_log.set_clock(core_.clock());

    iop_intc_.reset();
    iop_dmac_.reset();
    iop_timers_.reset();
    iop_hub_.reset();
    sio2_.reset();
    spu2_.reset();
    usb_.reset();
    iop_exit_.reset();
    sif_hw_.reset();
    dmac_.reset();
    gs_mem_.reset();
    raster_.stats = gs::RasterStats{};
    if (gs_verify_) gs_verify_->adopt();
    gs_.reset();
    gif_.reset();
    vif0_.reset();
    vif1_.reset();
    vu0_.reset();
    vu1_.reset();
    vu0_.set_clock(0);
    vu1_.set_clock(0);
    ipu_.reset();
    frame_ = gs::Frame{};
    frame_index_ = 0;
    frames_nonblack_ = 0;
    first_nonblack_ = -1;
    iop_core_.reset(0);
    iop_core_.s.cycles = 0;
    ee_hist_ = PcHist{};
    iop_hist_ = PcHist{};
    ee_ra_hist_ = PcHist{};
    triage_ = TriageDiag{};
    triage::g_rpc.clear();
    iop_hle_.reset();
    iop_hle_.set_disc(iso_.get());
    iop_hle_.boot();

    std::memset(elf_sha_, 0, sizeof elf_sha_);
    elf_loaded_ = false;
    elf_entry_ = 0;
    exit_code_ = 0;
    idle_cycles_ = 0;
    iop_idle_cycles_ = 0;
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

bool Machine::attach_disc(std::unique_ptr<disc::BlockDevice> dev, std::string* err) {
    iso_.reset();
    disc_dev_.reset();
    iop_hle_.set_disc(nullptr);
    if (!dev) {
        if (err) *err = "no disc device";
        return false;
    }
    auto iso = std::make_unique<disc::Iso9660>();
    if (!iso->open(*dev, err)) return false;
    disc_dev_ = std::move(dev);
    iso_ = std::move(iso);
    iop_hle_.set_disc(iso_.get());
    return true;
}

bool Machine::insert_card(unsigned slot, std::vector<u8> image, iop::CardStore* store, std::string* err) {
    if (slot > 1) {
        if (err) *err = "memory card slot must be 0 or 1";
        return false;
    }
    return sio2_.card(slot).insert(std::move(image), store, err);
}


// --- ELF boot -------------------------------------------------------------------------

bool Machine::load_segments(const ElfFile& elf) {
    const bool ok = elf.load([this](u32 vaddr, u32 n) -> u8* {
        std::span<u8> sp = ee_bus_.host_span(vaddr, n);
        return sp.empty() ? nullptr : sp.data();
    });
    vu1_.micro_written();  // M12 S6: a segment may have landed in VU1 micro memory
    return ok;
}

void Machine::vumem_written(void* self, u32, u32) { static_cast<Machine*>(self)->vu1_.micro_written(); }
void Machine::vumem_gate_written(void* self) { static_cast<Machine*>(self)->vu1_.micro_written(); }

u32 Machine::exec_load(void* self, const std::string& path, std::string* err) {
    Machine* m = static_cast<Machine*>(self);
    // "cdrom0:\DIR\FILE.ELF;1": the disc is the only device a game execs from.
    const size_t colon = path.find(':');
    std::string dev = colon == std::string::npos ? std::string() : path.substr(0, colon);
    for (char& c : dev) c = static_cast<char>(c >= 'a' && c <= 'z' ? c - 32 : c);
    if (dev.rfind("CDROM", 0) != 0) {
        *err = "not a disc path";
        return 0;
    }
    std::string file = path.substr(colon + 1);
    for (char& c : file)
        if (c == '/') c = '\\';
    const size_t semi = file.find(';');
    if (semi != std::string::npos) file.erase(semi);
    if (file.empty() || file.front() != '\\') file.insert(file.begin(), '\\');
    if (!m->iso_) {
        *err = "no disc";
        return 0;
    }
    const disc::DirEntry* e = m->iso_->find(file);
    std::vector<u8> bytes;
    if (e && e->size > EeMemory::kRamSize) {
        *err = "larger than EE RAM";
        return 0;
    }
    if (!e || !m->iso_->read_file(*e, bytes)) {
        *err = e ? "unreadable" : "not on the disc";
        return 0;
    }
    ElfFile elf;
    if (!elf.parse(bytes, err)) return 0;
    if (elf.type() != kEtExec || !m->load_segments(elf)) {
        *err = "not a loadable ET_EXEC ELF";
        return 0;
    }
    return elf.entry();
}

bool Machine::load_elf(std::span<const u8> bytes, const std::string& argv0, std::string* err) {
    reset();
    Sha256::hash(bytes.data(), bytes.size(), elf_sha_);

    ElfFile elf;
    if (!elf.parse(bytes, err)) return false;
    if (elf.type() != kEtExec) {
        if (err) *err = "not an ET_EXEC ELF (IRX modules run on the IOP, M3)";
        return false;
    }
    if (!load_segments(elf)) {
        if (err) *err = "a PT_LOAD segment does not fit in host-backed EE memory";
        reset();
        return false;
    }
    elf_loaded_ = true;
    elf_entry_ = elf.entry();

    // Boot arguments: argc, argv[0] -> string, argv[1] = 0, then the string.
    const u32 argv_addr = kernel_.write_boot_args({argv0});
    const u32 str_addr = ee_bus_.read<u32>(argv_addr);

    core_.reset(elf_entry_);
    core_.s.cycles = 0;
    core_.s.gpr[mips::kSp].d[0] = kBootStackTop;
    core_.s.gpr[mips::kA0].d[0] = 1;
    core_.s.gpr[mips::kA1].d[0] = argv_addr;
    core_.s.gpr[28].d[0] = 0;  // $gp
    kernel_.boot_main_thread(elf_entry_, kBootStackTop, 0);
    kernel_.set_boot_argv0(str_addr);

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

void Machine::PcHist::add(u32 v) {
    // kSlots is a power of two; a full table drops new PCs after 64 probes.
    static_assert((kSlots & (kSlots - 1)) == 0);
    u32 i = ((v >> 2) * 2654435761u) & (kSlots - 1);
    for (unsigned probe = 0; probe < 64; ++probe, i = (i + 1) & (kSlots - 1)) {
        if (n[i] == 0) {
            pc[i] = v;
            n[i] = 1;
            return;
        }
        if (pc[i] == v) {
            ++n[i];
            return;
        }
    }
}

unsigned Machine::PcHist::top(unsigned k, u32* pcs, u64* counts) const {
    unsigned got = 0;
    for (unsigned i = 0; i < kSlots; ++i) {
        if (n[i] == 0) continue;
        unsigned j = got < k ? got++ : k;
        if (j == k) {
            if (n[i] <= counts[k - 1]) continue;
            j = k - 1;
        }
        while (j > 0 && counts[j - 1] < n[i]) {
            pcs[j] = pcs[j - 1];
            counts[j] = counts[j - 1];
            --j;
        }
        pcs[j] = pc[i];
        counts[j] = n[i];
    }
    return got;
}

RunResult Machine::run(const RunBudget& budget) {
    RunResult r;
    auto finish = [&](StopReason why) {
        // GS memory, raster stats and last_frame() are final on return, unless
        // a budget stop says the caller runs on (RunBudget::sync_gs = false).
        if (budget.sync_gs || (why != StopReason::BudgetFrames && why != StopReason::BudgetCycles)) gs_sync();
        last_stop_ = why;
        r.reason = why;
        r.cycles = core_.s.cycles;
        r.frames = vblank_.frames();
        r.exit_code = exit_code_;
        r.idle_cycles = idle_cycles_;
        r.iop_idle_cycles = iop_idle_cycles_;
        return r;
    };

    if (core_.s.halted) {
        // Already stopped for good (guest exit / fatal): report it again.
        if (last_stop_ == StopReason::GuestExit || last_stop_ == StopReason::Fatal) return finish(last_stop_);
        return finish(core_.s.stop == ee::StopReason::ExitPort ? StopReason::GuestExit : StopReason::Fatal);
    }

    const Cycles start = core_.s.cycles;
    const Cycles limit =
        budget.cycles >= 0 ? start + budget.cycles : std::numeric_limits<Cycles>::max();
    const u64 frame_limit =
        budget.frames >= 0 ? vblank_.frames() + static_cast<u64>(budget.frames) : std::numeric_limits<u64>::max();

    for (;;) {
        if (vblank_.frames() >= frame_limit) return finish(StopReason::BudgetFrames);
        if (core_.s.cycles >= limit) return finish(StopReason::BudgetCycles);

        // M12 S4 (DECISIONS #125): VU1 runs ahead to the slice's end first.
        // Its effects (a VIF1 / GIF kick when its program or PATH1 transfer
        // ends, an interrupt) are events at its own clock, so the slice is
        // cut there and the EE meets them on time instead of up to a slice
        // late. VU1 depends on the EE only through DMA (events, in order)
        // and a few register touches (COP2 syncs it; --vu-sync-stats counts
        // the rest while VU1 is busy).
        if (slice_hook_) slice_hook_(slice_self_, SliceMark::VuAhead, core_.s.idle, EventKind::Count);
        vu1_ahead(std::min(sched_.next_deadline(), limit));
        const Cycles target = std::min(sched_.next_deadline(), limit);
        // M9 wave 6 (stage 0): bench's per-slice timing marks (host side).
        const bool idle_slice = core_.s.idle;
        const EventKind dkind =
            !slice_hook_ || target < sched_.next_deadline() ? EventKind::Count : sched_.next_kind();
        const auto mark = [&](SliceMark m) {
            if (slice_hook_) slice_hook_(slice_self_, m, idle_slice, dkind);
        };
        mark(SliceMark::Start);
        if (core_.s.idle) {
            // Nothing runnable on the EE: skip its share of the slice without
            // fetching, run the IOP over the same span, then fire the due
            // events. Events may wake the kernel (alarm) or assert an INTC
            // line; a deliverable interrupt un-parks the core and the next
            // run_to delivers it to the idle context.
            const phase::Scope ph(phase::EeIdle);
            idle_cycles_ += target - core_.s.cycles;
            core_.s.cycles = target;
            mark(SliceMark::Ee);
            run_iop_to(target);
            mark(SliceMark::Iop);
            vu_catch_up(target);
            mark(SliceMark::Vu);
            {
                const phase::Scope ps(phase::Spu2);
                spu2_.run_to(target);
            }
            mark(SliceMark::Spu2);
            {
                const phase::Scope pe(phase::Events);
                sched_.advance_to(target);
            }
            mark(SliceMark::Events);
            if (core_.s.idle && core_.interrupt_deliverable()) core_.s.idle = false;
            if (iop_core_.s.idle && iop_core_.interrupt_deliverable()) iop_core_.s.idle = false;
            if (core_.s.halted) return finish(core_.s.stop == ee::StopReason::ExitPort ? StopReason::GuestExit : StopReason::Fatal);
            if (iop_core_.s.halted)
                return finish(iop_core_.s.stop == iop::StopReason::ExitPort ? StopReason::GuestExit : StopReason::Fatal);
            if (cfg_.stop_on_unimpl && g_counters.any_unimpl()) return finish(StopReason::Unimpl);
            continue;
        }
        ee::StopReason sr;
        {
            // The EE stamps its effects with its own clock, and an event it
            // schedules inside the slice ends the slice there.
            const phase::Scope ph(phase::Ee);
            sched_.set_clock(core_.clock());
            sched_.set_horizon(target, &Machine::ee_horizon, this);
            sr = core_.run_to(target);
            sched_.set_horizon(Scheduler::kNoHorizon);
            sched_.set_clock(nullptr);
        }
        if (cfg_.pc_histograms && !core_.s.idle) {
            ee_hist_.add(core_.s.pc);
            ee_ra_hist_.add(static_cast<u32>(core_.s.gpr[31].d[0]));
        }
        mark(SliceMark::Ee);
        run_iop_to(core_.s.cycles);
        if (cfg_.pc_histograms && !iop_core_.s.idle) iop_hist_.add(iop_core_.s.pc);
        mark(SliceMark::Iop);
        vu_catch_up(core_.s.cycles);
        mark(SliceMark::Vu);
        {
            const phase::Scope ps(phase::Spu2);
            spu2_.run_to(core_.s.cycles);
        }
        mark(SliceMark::Spu2);
        {
            const phase::Scope pe(phase::Events);
            sched_.advance_to(core_.s.cycles);
        }
        mark(SliceMark::Events);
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
    }
}

void Machine::run_iop_to(Cycles t) {
    const phase::Scope ph(phase::Iop);
    // The IOP stamps its effects (IOP DMA, SIF) with its own clock.
    struct Clock {
        Scheduler& s;
        ~Clock() { s.set_clock(nullptr); }
    } clock{sched_};
    sched_.set_clock(iop_core_.clock());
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
    gs_sync();
    if (st.section_begin("MACH", 9)) {
        u8 region = static_cast<u8>(cfg_.region);
        u64 frames = vblank_.frames();
        s32 code = exit_code_;
        u8 stop = static_cast<u8>(last_stop_);
        u8 loaded = elf_loaded_ ? 1 : 0;
        st.value(region);
        st.value(frames);
        st.value(code);
        st.value(stop);
        st.value(loaded);
        st.value(elf_entry_);
        st.bytes(elf_sha_, sizeof elf_sha_);
        st.value(idle_cycles_);
        st.value(iop_idle_cycles_);
        st.value(frames_nonblack_);
        st.value(first_nonblack_);
        for (u64& n : raster_.stats.prims) st.value(n);
        st.value(raster_.stats.pixels);
        st.value(raster_.stats.texels);
        st.section_end();
        if (st.loading()) {
            exit_code_ = code;
            last_stop_ = static_cast<StopReason>(stop);
            elf_loaded_ = loaded != 0;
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
    iop_core_.serialize(st);
    iop_hle_.serialize(st);
    iop_intc_.serialize(st);
    iop_dmac_.serialize(st);
    iop_timers_.serialize(st);
    iop_hub_.serialize(st);
    sio2_.serialize(st);
    spu2_.serialize(st);
    usb_.serialize(st);
    iop_exit_.serialize(st);
    sif_hw_.serialize(st);
    dmac_.serialize(st);
    gs_mem_.serialize(st);
    gs_.serialize(st);
    gif_.serialize(st);
    vif0_.serialize(st);
    vif1_.serialize(st);
    vu1_regs_.serialize(st, "VU1R");
    vu0_.serialize(st);
    vu1_.serialize(st);
    ipu_.serialize(st);
    if (st.loading()) {
        intc_.sync();
        iop_intc_.sync();
        dmac_.sync();
        core_.s.irq_recheck = true;
        iop_core_.s.irq_recheck = true;
        // M8 hang triage: per-frame idle deltas restart from the loaded state.
        triage_.mark_cycles = core_.s.cycles;
        triage_.mark_ee_idle = idle_cycles_;
        triage_.mark_iop_idle = iop_idle_cycles_;
        if (gs_verify_) gs_verify_->adopt();  // M12 G4: the loaded GS state
    }
}

u64 Machine::config_hash() const {
    u64 h = 0xCBF29CE484222325ull;
    h = fnv1a64_bytes("ps2emu-m6", 9, h);
    const u8 region = static_cast<u8>(cfg_.region);
    h = fnv1a64_bytes(&region, 1, h);
    h = fnv1a64_bytes(elf_sha_, sizeof elf_sha_, h);
    if (iso_) {
        // The disc identity: volume id + sector count.
        const std::string vol = iso_->volume_id();
        h = fnv1a64_bytes(vol.data(), vol.size(), h);
        const u32 sectors = disc_dev_ ? disc_dev_->sector_count() : 0;
        h = fnv1a64_bytes(&sectors, sizeof sectors, h);
    }
    // M8: an inserted memory card changes the save-state layout ("MCRD" v2
    // carries the image), so a state only loads with the same slots filled.
    // Nothing is hashed for an empty slot: card-less hashes stay as they were.
    for (unsigned slot = 0; slot < 2; ++slot) {
        if (!sio2_.card(slot).present()) continue;
        const char tag[4] = {'m', 'c', static_cast<char>('1' + slot), 0};
        h = fnv1a64_bytes(tag, 3, h);
    }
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
    // A section can fail after earlier ones were applied: keep the machine
    // as it was, and touch the card files only once the whole state loaded.
    std::vector<u8> undo;
    if (!save_state(undo, err)) return false;
    serialize(ms);
    if (!ms.ok()) {
        if (err) *err = ms.error();
        MemoryStream back(std::move(undo));
        StateHeader h2;
        h2.serialize(back);
        serialize(back);
        return false;
    }
    for (unsigned slot = 0; slot < 2; ++slot) sio2_.card(slot).flush();
    return true;
}

u64 Machine::state_hash() {
    HashStream hs;
    serialize(hs);
    return hs.hash();
}

}  // namespace ps2
