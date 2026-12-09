// Machine: the object that assembles guest memories, buses, the scheduler,
// the EE core, the HLE kernel and the EE-side devices (timers, INTC,
// vblank source, SIO, debug exit port, I/O hub) into one deterministic,
// serializable whole. The CLI (`ps2emu elf`) and the ELF-level tests drive
// it; nothing in here knows about files or the command line.
//
// Run model: `run(budget)` executes EE slices up to the scheduler's next
// deadline (never more than Scheduler::kMaxSlice cycles), advances the
// scheduler to the core's time, and stops on guest exit, a fatal
// exception, the cycle/frame budget, or (when configured) the first
// unimplemented op/register/syscall counter. Each slice runs the EE to the
// target, then the IOP to the time the EE reached, then advances the
// scheduler (M3); a parked core skips its share of the slice without
// fetching.
//
// State: serialize() writes every component in a fixed order; save_state /
// load_state wrap it in a StateHeader whose config hash covers the region
// and the loaded ELF's SHA-256, so a state is never applied to a different
// program. state_hash() over the same stream is the determinism oracle.
#pragma once
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "common/audio.h"
#include "common/bus.h"
#include "common/input.h"
#include "common/memory.h"
#include "common/scheduler.h"
#include "common/types.h"
#include "disc/block_device.h"
#include "disc/iso9660.h"
#include "machine/domain_gate.h"
#include "ee/ee_core.h"
#include "ee/ee_debug_exit.h"
#include "ee/ee_dmac.h"
#include "ee/ee_intc.h"
#include "ee/ee_io_hub.h"
#include "ee/ee_sio.h"
#include "ee/ee_timers.h"
#include "ee/ee_vblank.h"
#include "ee/hle_kernel/hle_kernel.h"
#include "ee/video_timing.h"
#include "gs/gif.h"
#include "gs/gs.h"
#include "gs/gs_crtc.h"
#include "gs/gs_mem.h"
#include "gs/gs_raster.h"
#include "gs/gpu/gpu_gs.h"
#include "gs/gs_null.h"
#include "gs/gs_thread.h"
#include "gs/gs_verify.h"
#include "iop/hle/iop_hle.h"
#include "iop/iop_core.h"
#include "iop/iop_devices.h"
#include "iop/iop_dmac.h"
#include "iop/iop_intc.h"
#include "iop/iop_io_hub.h"
#include "ipu/ipu.h"
#include "sif/sif.h"
#include "vu/vif.h"
#include "vu/vu.h"
#include "vu/vu_host.h"

namespace ps2 {

class Stream;
class ElfFile;

struct MachineConfig {
    ee::Region region = ee::Region::Ntsc;
    /// Stop at the first slice boundary where g_counters.any_unimpl().
    bool stop_on_unimpl = false;
    /// Scan the loaded ELF for the ps2sdk libc fioWrite prologue and
    /// intercept it (ps2autotests print path). `ps2emu elf` only.
    bool libc_fio_hook = true;
    /// M7: sample the EE/IOP hot-PC and EE $ra histograms at every slice end
    /// (the run summary's ee_hot_pcs / ee_hot_ra / iop_hot_pcs lines). A
    /// diagnostic only - never saved, never affects emulation - and off by
    /// default so `bench` and the tests don't pay for it.
    bool pc_histograms = false;
    /// M7: run the EE through the x86-64 block JIT (lane J) where supported;
    /// results must be bit-identical to the interpreter (ledger). Off =
    /// interpreter only. Not part of the saved state or the config hash.
    bool jit = false;
    /// M9: with `jit`, VU1 micro programs also run through the VU block JIT
    /// (vu/jit/vu_jit.h); `--no-vu-jit` turns just that off (bisection).
    bool vu_jit = true;
    /// M7: GS rasterization threads (lane T): 0 = everything on the emulation
    /// thread; N >= 1 = a GS front thread plus N raster workers splitting
    /// each primitive into screen bands. Bit-identical for every N (ledger).
    unsigned gs_threads = 0;
    /// M12 G0: Null drops every GS memory command (gs_null.h) - a diagnostic
    /// for `bench`, never deterministic against Soft; gs_threads is then
    /// ignored. Soft = the software rasterizer as gs_threads says. M12 G2:
    /// Gpu = GS memory on a Vulkan device (gs/gpu/gpu_gs.h), the same bits
    /// as Soft; gs_threads is ignored; if no device opens, gs_error() says
    /// why and the machine runs the synchronous software GS.
    enum class GsKind : u8 { Soft, Null, Gpu };
    GsKind gs = GsKind::Soft;
    /// M12 G4 (`--gs-verify[=N]`): with gs Gpu, also run the software GS as
    /// a reference and compare the whole GS state every N frames and every
    /// captured frame (gs/gs_verify.h); 0 = off. gs_threads sets the
    /// reference's raster workers. Not part of the saved state.
    u64 gs_verify = 0;
    /// M9 wave 6 (stage 0): count the EE side's touches of the VU1 domain
    /// (common/sync_probe.h) through gates in front of VIF1, the GIF, the GS
    /// privileged registers and VU1 memory (machine/domain_gate.h). The
    /// gates only count; emulation is unchanged. `bench --vu-sync-stats`.
    bool vu_sync_probe = false;
};

struct RunBudget {
    /// Negative = unlimited.
    s64 cycles = -1;
    s64 frames = -1;
    /// Wait for the GS thread on return (GS memory, raster stats and
    /// last_frame() final). false lets the GS thread keep drawing while the
    /// caller runs the next frame; the accessors and serialize still sync.
    bool sync_gs = true;
};

/// Why Machine::run returned.
enum class StopReason : u8 {
    None,          // never returned by run()
    BudgetCycles,  // the cycle budget is spent
    BudgetFrames,  // the frame budget is spent
    GuestExit,     // exit port / Exit(): exit_code valid
    Fatal,         // EE fatal exception (dump on the log sink)
    Trampoline,    // a trampoline slot no HLE frame was waiting for (fatal)
    Unimpl,        // stop_on_unimpl and a counter fired
};

const char* stop_reason_name(StopReason r);

/// ps2autotests-style output normalization (their gentest.py): CRLF -> LF,
/// drop everything before "-- TEST BEGIN" and everything after the
/// "-- TEST END" line. Applied to both sides of an --expect comparison
/// whenever the expected text contains "-- TEST BEGIN"; other text is
/// returned with only the CRLF -> LF step applied.
std::string normalize_autotest_output(std::string_view text);
bool looks_like_autotest_output(std::string_view text);

struct RunResult {
    StopReason reason = StopReason::None;
    Cycles cycles = 0;       // core cycles at return
    u64 frames = 0;          // vblank frames at return
    int exit_code = 0;       // valid when reason == GuestExit
    Cycles idle_cycles = 0;  // cycles skipped while the EE was parked (cumulative)
    Cycles iop_idle_cycles = 0;  // EE-clock cycles skipped while the IOP was parked (cumulative)
};

class Machine {
public:
    /// Where the boot args block (argc, argv[], argv[0] string) lives.
    static constexpr u32 kBootArgsAddr = 0x00010000u;
    static constexpr u32 kBootStackTop = 0x01FFFFF0u;

    explicit Machine(const MachineConfig& cfg);
    /// Clears the global log's clock pointer (it points into this core).
    ~Machine();
    Machine(const Machine&) = delete;
    Machine& operator=(const Machine&) = delete;

    /// Rebuild the fixed maps, reset every device and the core (pc = 0).
    void reset();

    /// Parse + load an ET_EXEC ELF into EE RAM, seed the boot registers
    /// (the original spec 4.4 "Boot without BIOS") and, if configured,
    /// install the fioWrite intercept. On failure `err` names the reason
    /// and the machine is left reset.
    bool load_elf(std::span<const u8> bytes, const std::string& argv0, std::string* err);

    /// IOP test harness (M3): reset, park the EE, and load + start `bytes`
    /// as an IRX module on the HLE IOP (argv[0] = argv0). The config hash
    /// covers the IRX's SHA-256 like an ELF's.
    bool load_irx(std::span<const u8> bytes, const std::string& argv0, std::string* err);

    /// Attach a disc (M3): the machine keeps the device and its ISO9660 view
    /// alive, the IOP HLE's cdvdfsv/fileio/loadfile read from it, and the
    /// config hash covers its identity (volume id + sector count). Survives
    /// reset() and load_elf(). On failure `err` says why and no disc is
    /// attached.
    bool attach_disc(std::unique_ptr<disc::BlockDevice> dev, std::string* err);
    const disc::Iso9660* disc() const { return iso_.get(); }

    /// M8: put a memory card in slot 0 or 1 (SIO2 port 2/3; the frontend's
    /// --mc1/--mc2). `image` is the raw 8 MB + ECC card (iop/memcard.h);
    /// `store` (may be null: an in-memory card) receives every change and
    /// must outlive the card. Like a disc, a card is an input: it survives
    /// reset() and load_elf(), its presence is part of the config hash
    /// (only when inserted, so card-less hashes are unchanged) and its
    /// contents are part of the save state.
    bool insert_card(unsigned slot, std::vector<u8> image, iop::CardStore* store, std::string* err);

    RunResult run(const RunBudget& budget);

    /// Full state, in the fixed section order (see machine.cpp).
    void serialize(Stream& st);
    /// StateHeader + serialize(). load_state validates the header's config
    /// hash (region + ELF SHA-256) and every section tag/version.
    bool save_state(std::vector<u8>& out, std::string* err);
    bool load_state(std::span<const u8> data, std::string* err);
    u64 state_hash();
    u64 config_hash() const;

    // --- accessors --------------------------------------------------------------
    const MachineConfig& config() const { return cfg_; }
    Scheduler& sched() { return sched_; }
    ee::EeCore& core() { return core_; }
    EeBus& bus() { return ee_bus_; }
    EeMemory& ee_mem() { return ee_mem_; }
    ee::Sio& sio() { return sio_; }
    ee::Intc& intc() { return intc_; }
    ee::EeTimers& timers() { return timers_; }
    ee::VblankSource& vblank() { return vblank_; }
    ee::HleKernel& kernel() { return kernel_; }
    ee::DebugExit& debug_exit() { return exit_; }
    iop::IopCore& iop_core() { return iop_core_; }
    iop::hle::IopHle& iop_hle() { return iop_hle_; }
    iop::IopIntc& iop_intc() { return iop_intc_; }
    iop::IopDmac& iop_dmac() { return iop_dmac_; }
    iop::Sio2& sio2() { return sio2_; }
    iop::Spu2& spu2() { return spu2_; }
    iop::UsbOhci& usb() { return usb_; }
    IopMemory& iop_mem() { return iop_mem_; }
    sif::Sif& sif_hw() { return sif_hw_; }
    ee::EeDmac& dmac() { return dmac_; }
    // M4: graphics. With gs_threads (M7) gs_mem() / raster() first wait for
    // the GS threads to finish every command (their contents are final).
    gs::GsMemory& gs_mem() {
        gs_sync();
        return gs_mem_;
    }
    gs::Rasterizer& raster() {
        gs_sync();
        return raster_;
    }
    gs::Gs& gs() { return gs_; }
    /// M9: the GS thread's host-side counters (bench), after a sync; zero
    /// without GS threads.
    gs::GsThread::Diag gs_thread_diag() {
        gs_sync();
        return gs_thread_ ? gs_thread_->diag() : gs::GsThread::Diag{};
    }
    /// M12: the GPU GS when MachineConfig::gs is Gpu and a device opened,
    /// else null (its diagnostics and device name).
    gs::GpuGs* gpu_gs() { return gpu_gs_; }
    const gs::GpuGs* gpu_gs() const { return gpu_gs_; }
    /// M12 G4: the `--gs-verify` checker, else null (its counts and first
    /// mismatch; read after a sync).
    gs::VerifyGs* gs_verify() {
        gs_sync();
        return gs_verify_;
    }
    /// M12: why the GS backend MachineConfig asked for could not start
    /// (empty when it did); the machine then runs the synchronous GS.
    const std::string& gs_error() const { return gs_error_; }
    gs::Gif& gif() { return gif_; }
    vu::Vif& vif(unsigned n) { return n ? vif1_ : vif0_; }
    vu::Vu& vu(unsigned n) { return n ? vu1_ : vu0_; }
    ipu::Ipu& ipu() { return ipu_; }
    /// The CRTC image captured at the most recent VblankStart (empty before
    /// the first vblank; not part of the save state).
    const gs::Frame& last_frame() const { return frame_; }
    /// M6: the pad source sampled at every VblankStart (null = no input:
    /// released pads). Not saved; the frame index is the replay position.
    void set_input(const input::InputSource* src) { input_ = src; }
    const input::InputSource* input() const { return input_; }
    /// M6: where SPU2 samples go (null = discarded). Not saved.
    void set_audio_sink(AudioSink* sink) { spu2_.set_sink(sink); }
    /// Vblank index (1-based, = frames() at capture) of last_frame().
    u64 last_frame_index() const { return frame_index_; }
    /// Frames whose capture had a non-black pixel, and the first such index
    /// (-1 = none yet).
    u64 frames_nonblack() const { return frames_nonblack_; }
    s64 first_nonblack_frame() const { return first_nonblack_; }
    /// Called after every capture (the CLI's --dump-frames). Not saved.
    using FrameSink = void (*)(void* self, const gs::Frame& f, u64 index);
    void set_frame_sink(void* self, FrameSink fn) {
        frame_sink_self_ = self;
        frame_sink_ = fn;
    }
    /// M9 wave 6 (stage 0): host-side timing hook called at fixed points of
    /// every scheduler slice, so `bench --vu-sync-stats` can time the EE,
    /// IOP, VU, SPU2 and event shares slice by slice. `idle` is true for a
    /// slice the EE skipped; `kind` is the event kind at the slice's
    /// deadline (EventKind::Count = the kMaxSlice cap or the budget). Not
    /// saved; the machine never reads anything back from it.
    /// VuAhead comes before Start (M12 S4: VU1 runs ahead of the EE first).
    enum class SliceMark : u8 { Start, Ee, Iop, Vu, Spu2, Events, VuAhead };
    using SliceHook = void (*)(void* self, SliceMark mark, bool idle, EventKind kind);
    void set_slice_hook(void* self, SliceHook fn) {
        slice_self_ = self;
        slice_hook_ = fn;
    }

    /// Diagnostic PC histogram (M6 sweep triage): the EE / IOP pc sampled at
    /// every slice end while the core is not parked. Not saved, not part of
    /// the state hash; it never influences emulation.
    struct PcHist {
        static constexpr unsigned kSlots = 4096;
        u32 pc[kSlots]{};
        u64 n[kSlots]{};
        void add(u32 v);
        /// Up to `k` (pc, count) pairs, most frequent first.
        unsigned top(unsigned k, u32* pcs, u64* counts) const;
    };
    const PcHist& ee_pc_hist() const { return ee_hist_; }
    const PcHist& iop_pc_hist() const { return iop_hist_; }
    const PcHist& ee_ra_hist() const { return ee_ra_hist_; }

    /// M8 hang triage (machine/triage.h): per-frame idle accounting and the
    /// DMAC INT1 edge history. Diagnostic only, like PcHist: not saved, not
    /// in state_hash(), never read by emulation; reset() clears it.
    struct TriageDiag {
        static constexpr unsigned kFrames = 64;
        struct Frame {
            Cycles cycles = 0;    ///< EE cycles this frame (vblank start to vblank start)
            Cycles ee_idle = 0;   ///< of which the EE was parked
            Cycles iop_idle = 0;  ///< of which the IOP was parked
            u32 ee_pc = 0;        ///< EE pc when the frame ended (spin-loop detection)
        };
        Frame frame[kFrames]{};
        u64 frames = 0;  ///< frames recorded (frame[(frames - 1) % kFrames] is the newest)
        Cycles mark_cycles = 0, mark_ee_idle = 0, mark_iop_idle = 0;
        u64 int1_rises = 0;
        Cycles int1_last_rise = -1;
    };
    const TriageDiag& triage_diag() const { return triage_; }

    Cycles iop_idle_cycles() const { return iop_idle_cycles_; }
    u64 frames() const { return vblank_.frames(); }
    Cycles idle_cycles() const { return idle_cycles_; }
    int exit_code() const { return exit_code_; }
    u32 elf_entry() const { return elf_entry_; }
    /// Lowercase hex SHA-256 of the loaded ELF ("" before load_elf).
    std::string elf_sha256_hex() const;
    /// pc of the intercepted fioWrite, 0 if none was found/enabled.
    u32 fio_hook_pc() const { return kernel_.fio_hook(); }

private:
    static void irq_sink(void* self, bool level);
    static void stop_sink(void* self, int code);
    static void iop_irq_sink(void* self, bool level);
    static void dmac_irq_sink(void* self, bool level);
    static void iop_stop_sink(void* self, int code);
    static void sif1_sink(void* self, const sif::Transfer& t);
    /// PT_LOAD segments of `elf` into host-backed EE memory (load_elf, exec_load).
    bool load_segments(const ElfFile& elf);
    /// HleKernel::ExecLoadFn for LoadExecPS2 (DECISIONS #100): a disc path -> loaded, entry.
    static u32 exec_load(void* self, const std::string& path, std::string* err);
    static void cpcond_sink(void* self, bool level);
    static void vblank_start_hook(void* self, u64 field);
    static void vblank_end_hook(void* self, u64 field);
    static void vu_end_hook(void* self, unsigned n);
    static void gif_free_hook(void* self, unsigned path);
    /// M12 S4 (DECISIONS #125): Scheduler::set_horizon's callback while the
    /// EE runs (an event it scheduled lands inside the slice: stop there),
    /// and the EventKind::IntcRaise handler (a line VU1 raised ahead).
    static void ee_horizon(void* self);
    static void intc_raise_event(void* self, u64 line, Cycles now);
    /// VU1 up to `t` before the EE runs its slice, its effects stamped with
    /// its own clock and its INTC raises deferred to that clock.
    void vu1_ahead(Cycles t);
    /// Both VUs up to `t` after the EE (VU0 lags the EE; VU1 is normally
    /// there already), each stamping with its own clock.
    void vu_catch_up(Cycles t);
    /// C2: Vif::set_catch_up for VIF1. VU1 up to the time the `qw`-th
    /// quadword of the VIF1 data at hand arrives (now + qw bus cycles)
    /// before an UNPACK writes it, so a program VIF1 just started reads its
    /// data memory before the UNPACK behind its MSCAL overwrites it.
    static void vif1_catch_up(void* self, u32 qw);
    void install_maps();
    /// M7 (lane T): with a GS thread, wait until it has done every command
    /// and collect its captures; a no-op without one. Called before anything
    /// reads GS memory or the raster statistics (serialize, reset, run()
    /// returning, the accessors).
    void gs_sync();
    /// Collect the GS thread's finished captures (all: after gs_sync) and
    /// keep at most kCaptureLag of them in flight.
    void retire_captures();
    /// Bookkeeping of a new frame_ (non-black counters, the frame sink).
    void frame_captured();
    static constexpr u64 kCaptureLag = 2;
    /// Run the IOP to EE-clock time `t` (skipping while it is parked).
    void run_iop_to(Cycles t);

    MachineConfig cfg_;
    ee::VideoTiming timing_;

    // Construction order matters: each member below may hold references to
    // the ones above it.
    EeMemory ee_mem_;
    IopMemory iop_mem_;
    EeBus ee_bus_;
    IopBus iop_bus_;
    Scheduler sched_;
    ee::HleKernel kernel_;
    ee::EeCore core_;
    ee::Intc intc_;
    ee::EeTimers timers_;
    ee::Sio sio_;
    ee::DebugExit exit_;
    // sif_hw_ and dmac_ are constructed here (rather than down with the rest
    // of the IOP-side devices) because hub_ needs sif_hw_.ee_view() and
    // dmac_ as IoDevice references, and members construct in declaration
    // order.
    sif::Sif sif_hw_;
    ee::EeDmac dmac_;
    ee::VblankSource vblank_;
    // M4: GS memory, rasterizer, GS front end, GIF, VIF0/1 (the hub routes
    // the GIF/VIF register and FIFO blocks to them).
    gs::GsMemory gs_mem_;
    gs::Rasterizer raster_;
    gs::Gs gs_;
    gs::Gif gif_;
    vu::VuRegs vu1_regs_{};
    vu::Vu vu0_;
    vu::Vu vu1_;
    vu::VuHost vu_host_;
    vu::Vif vif0_;
    vu::Vif vif1_;
    // M5 (lane I): the IPU (hub routes 0x10002000 and the 0x10007000 FIFOs;
    // DMAC ch3 fromIPU source, ch4 toIPU sink).
    ipu::Ipu ipu_;
    ee::EeIoHub hub_;

    // M3: the IOP and its devices.
    iop::IopCore iop_core_;
    iop::IopIntc iop_intc_;
    iop::IopDmac iop_dmac_;
    iop::IopTimers iop_timers_;
    iop::Sio2 sio2_;
    iop::Spu2 spu2_;
    iop::UsbOhci usb_;
    iop::IopDebugExit iop_exit_;
    iop::hle::IopHle iop_hle_;
    iop::IopIoHub iop_hub_;

    std::unique_ptr<disc::BlockDevice> disc_dev_;
    std::unique_ptr<disc::Iso9660> iso_;

    gs::Crtc crtc_;
    // M7 (lane T), M12: the GS backend (gs_backend.h), else null
    // (synchronous). Declared after gs_mem_ / raster_ so it is destroyed
    // (joined) before them. gs_thread_ is the same object when it is the
    // software GS thread (its diagnostics), else null.
    std::unique_ptr<gs::GsBackend> gs_backend_;
    gs::GsThread* gs_thread_ = nullptr;
    gs::GpuGs* gpu_gs_ = nullptr;  ///< gs_backend_ when it is the GPU GS (or the one it verifies)
    gs::VerifyGs* gs_verify_ = nullptr;  ///< gs_backend_ when it is `--gs-verify`
    std::string gs_error_;
    gs::Frame frame_;
    u64 frame_index_ = 0;
    u64 frames_nonblack_ = 0;
    s64 first_nonblack_ = -1;
    void* frame_sink_self_ = nullptr;
    FrameSink frame_sink_ = nullptr;
    void* slice_self_ = nullptr;
    SliceHook slice_hook_ = nullptr;
    // M9 wave 6 (stage 0): the probe gates, installed only with
    // cfg_.vu_sync_probe.
    static void gate_touch(void* self, probe::Touch kind);
    /// M12 S6: an EE store reached VU1 micro memory (the bus hook, or the
    /// probe's gate): Vu::micro_written.
    static void vumem_written(void* self, u32 vaddr, u32 bytes);
    static void vumem_gate_written(void* self);
    static bool vu1_busy_probe(void* self);
    GateIo gif_gate_{gif_, "gif", probe::Touch::GifReg, &Machine::gate_touch, this};
    GateIo gif_fifo_gate_{gif_, "gif", probe::Touch::GifFifo, &Machine::gate_touch, this};
    GateIo vif1_gate_{vif1_, "vif1", probe::Touch::Vif1Reg, &Machine::gate_touch, this};
    GateIo vif1_fifo_gate_{vif1_, "vif1", probe::Touch::Vif1Fifo, &Machine::gate_touch, this};
    GateMmio gs_gate_{gs_, "gs.priv", probe::Touch::GsPriv, &Machine::gate_touch, this};
    GateVuMem vu1_micro_gate_{ee_mem_.vu1_micro, EeMemory::kVu1MicroSize, &Machine::gate_touch, this,
                              &Machine::vumem_gate_written};
    GateVuMem vu1_data_gate_{ee_mem_.vu1_data, EeMemory::kVu1DataSize, &Machine::gate_touch, this};
    const input::InputSource* input_ = nullptr;
    PcHist ee_hist_;
    PcHist iop_hist_;
    PcHist ee_ra_hist_;
    TriageDiag triage_;

    u8 elf_sha_[32]{};
    bool elf_loaded_ = false;
    u32 elf_entry_ = 0;
    int exit_code_ = 0;
    Cycles idle_cycles_ = 0;
    Cycles iop_idle_cycles_ = 0;
    StopReason last_stop_ = StopReason::None;
};

}  // namespace ps2
