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
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "common/bus.h"
#include "common/memory.h"
#include "common/scheduler.h"
#include "common/types.h"
#include "ee/ee_core.h"
#include "ee/ee_debug_exit.h"
#include "ee/ee_dmac.h"
#include "ee/ee_intc.h"
#include "ee/ee_io_hub.h"
#include "ee/ee_sif_boundary.h"
#include "ee/ee_sio.h"
#include "ee/ee_timers.h"
#include "ee/ee_vblank.h"
#include "ee/hle_kernel/hle_kernel.h"
#include "ee/video_timing.h"
#include "iop/hle/iop_hle.h"
#include "iop/iop_core.h"
#include "iop/iop_devices.h"
#include "iop/iop_dmac.h"
#include "iop/iop_intc.h"
#include "iop/iop_io_hub.h"
#include "sif/sif.h"

namespace ps2 {

class Stream;

struct MachineConfig {
    ee::Region region = ee::Region::Ntsc;
    /// Stop at the first slice boundary where g_counters.any_unimpl().
    bool stop_on_unimpl = false;
    /// Scan the loaded ELF for the ps2sdk libc fioWrite prologue and
    /// intercept it (ps2autotests print path). `ps2emu elf` only.
    bool libc_fio_hook = true;
    /// Stop at the first SIF interaction (a SIF/SBUS register access at
    /// 0x1000F200.. or a Sif* syscall): the IOP side is M3, so `ps2emu run`
    /// reports how far the EE got instead of spinning on a flag.
    bool stop_at_sif = false;
};

struct RunBudget {
    /// Negative = unlimited.
    s64 cycles = -1;
    s64 frames = -1;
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
    SifBoundary,   // stop_at_sif and the guest touched the SIF (M3 starts here)
};

const char* stop_reason_name(StopReason r);

/// What the first SIF interaction was (RunResult::first_sif_kind).
enum class SifKind : u8 {
    None,      // no SIF interaction observed
    Register,  // a load/store in 0x1000F200..0x1000F2FF: first_sif = register address
    Syscall,   // a Sif* syscall: first_sif = the $v1 number as the kernel recorded it
};

/// "register SIF_MSCOM (0x1000f200)" / "syscall SifSetDma (0x77)" / "none".
std::string sif_boundary_text(SifKind kind, u32 id);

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
    u32 first_sif = 0;       // valid when reason == SifBoundary: register address or syscall id
    SifKind first_sif_kind = SifKind::None;
    u32 first_sif_pc = 0;    // pc of the accessing instruction (register) or of the slice end (syscall)
};

class Machine {
public:
    /// Where the boot args block (argc, argv[], argv[0] string) lives.
    static constexpr u32 kBootArgsAddr = 0x00010000u;
    static constexpr u32 kBootStackTop = 0x01FFFFF0u;

    explicit Machine(const MachineConfig& cfg);
    Machine(const Machine&) = delete;
    Machine& operator=(const Machine&) = delete;

    /// Rebuild the fixed maps, reset every device and the core (pc = 0).
    void reset();

    /// Parse + load an ET_EXEC ELF into EE RAM, seed the boot registers
    /// (PS2EMU_PROMPT.md 4.4 "Boot without BIOS") and, if configured,
    /// install the fioWrite intercept. On failure `err` names the reason
    /// and the machine is left reset.
    bool load_elf(std::span<const u8> bytes, const std::string& argv0, std::string* err);

    /// IOP test harness (M3): reset, park the EE, and load + start `bytes`
    /// as an IRX module on the HLE IOP (argv[0] = argv0). The config hash
    /// covers the IRX's SHA-256 like an ELF's.
    bool load_irx(std::span<const u8> bytes, const std::string& argv0, std::string* err);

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
    ee::SifBoundary& sif() { return sif_; }
    iop::IopCore& iop_core() { return iop_core_; }
    iop::hle::IopHle& iop_hle() { return iop_hle_; }
    iop::IopIntc& iop_intc() { return iop_intc_; }
    iop::IopDmac& iop_dmac() { return iop_dmac_; }
    iop::IopTimers& iop_timers() { return iop_timers_; }
    iop::Sio2& sio2() { return sio2_; }
    iop::Spu2& spu2() { return spu2_; }
    iop::UsbOhci& usb() { return usb_; }
    iop::IopDebugExit& iop_debug_exit() { return iop_exit_; }
    IopBus& iop_bus() { return iop_bus_; }
    IopMemory& iop_mem() { return iop_mem_; }
    sif::Sif& sif_hw() { return sif_hw_; }
    ee::EeDmac& dmac() { return dmac_; }
    Cycles iop_idle_cycles() const { return iop_idle_cycles_; }
    u64 frames() const { return vblank_.frames(); }
    Cycles idle_cycles() const { return idle_cycles_; }
    int exit_code() const { return exit_code_; }
    StopReason last_stop() const { return last_stop_; }
    u32 elf_entry() const { return elf_entry_; }
    SifKind first_sif_kind() const { return first_sif_kind_; }
    u32 first_sif() const { return first_sif_; }
    /// Lowercase hex SHA-256 of the loaded ELF ("" before load_elf).
    std::string elf_sha256_hex() const;
    /// pc of the intercepted fioWrite, 0 if none was found/enabled.
    u32 fio_hook_pc() const { return kernel_.fio_hook(); }

private:
    static void irq_sink(void* self, bool level);
    static void stop_sink(void* self, int code);
    static void sif_sink(void* self, u32 addr, bool write);
    static void iop_irq_sink(void* self, bool level);
    static void dmac_irq_sink(void* self, bool level);
    static void iop_stop_sink(void* self, int code);
    void install_maps();
    /// Run the IOP to EE-clock time `t` (skipping while it is parked).
    void run_iop_to(Cycles t);
    /// Record the first SIF interaction (once) and log the boundary line.
    void note_sif(SifKind kind, u32 id, u32 pc);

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
    ee::SifBoundary sif_;
    ee::VblankSource vblank_;
    ee::EeIoHub hub_;

    // M3: the IOP, its devices, the SIF and the EE DMAC.
    iop::IopCore iop_core_;
    iop::IopIntc iop_intc_;
    iop::IopDmac iop_dmac_;
    iop::IopTimers iop_timers_;
    iop::Sio2 sio2_;
    iop::Spu2 spu2_;
    iop::UsbOhci usb_;
    iop::IopDebugExit iop_exit_;
    sif::Sif sif_hw_;
    ee::EeDmac dmac_;
    iop::hle::IopHle iop_hle_;
    iop::IopIoHub iop_hub_;

    u8 elf_sha_[32]{};
    bool elf_loaded_ = false;
    u32 elf_entry_ = 0;
    int exit_code_ = 0;
    Cycles idle_cycles_ = 0;
    Cycles iop_idle_cycles_ = 0;
    u32 first_sif_ = 0;
    SifKind first_sif_kind_ = SifKind::None;
    u32 first_sif_pc_ = 0;
    StopReason last_stop_ = StopReason::None;
};

}  // namespace ps2
