// IOP HLE kernel (PS2EMU_PROMPT.md 4.7): the boot-ROM and IOPRP modules -
// sysmem, loadcore, intrman, threadman (thbase/thsemap/thevent/thmsgbx/
// thfpool/thvpool), sysclib, stdio, timrman, vblank, dmacman, ioman, modload,
// loadfile, sifman, sifcmd, fileio, cdvdman, cdvdfsv, secrman, eesync,
// romdrv - in C++, with disc modules (IRX) running LLE on the R3000A core.
//
// STEP 0 STATE (M3): only the Machine-facing surface below exists. The IOP
// is parked idle and every hook call is refused, so nothing changes for the
// EE until wave 2. The kernel's internals (threads, frames, the library
// registry, the RPC server table, per-library dispatch seams) are frozen in
// step 0b, after wave 1 lands (DECISIONS.md "M3 interface amendments").
#pragma once
#include <span>
#include <string>

#include "common/bus.h"
#include "common/memory.h"
#include "common/scheduler.h"
#include "common/types.h"
#include "iop/iop_core.h"
#include "iop/iop_kernel_hook.h"

namespace ps2 {
class Stream;
}

namespace ps2::disc {
class Iso9660;
}

namespace ps2::sif {
class Sif;
}

namespace ps2::iop {
class IopIntc;
class IopDmac;
}  // namespace ps2::iop

namespace ps2::iop::hle {

class IopHle final : public IopKernelHook {
public:
    IopHle() = default;
    IopHle(const IopHle&) = delete;
    IopHle& operator=(const IopHle&) = delete;

    /// Construction-time wiring (not saved).
    void attach(IopCore& core, IopBus& bus, IopMemory& mem, IopIntc& intc, IopDmac& dmac, sif::Sif& sif);
    void bind(Scheduler& sched);
    /// Forget everything; the IOP core is parked idle.
    void reset();
    /// Cold boot without a BIOS: register the HLE libraries, run the SIF
    /// boot handshake. Called by Machine::reset after reset().
    void boot();
    /// The disc the HLE cdvdman/fileio/IOPRP loader read from (null = none).
    void set_disc(const disc::Iso9660* iso) { disc_ = iso; }
    const disc::Iso9660* disc() const { return disc_; }

    /// Load `bytes` as an IRX and start it in a fresh HLE thread (the IOP
    /// test harness: Machine::load_irx). False + err if it cannot.
    /// Harness contract: once the module's entry has returned and the IOP
    /// has nothing runnable and no timed kernel work pending, the kernel
    /// stops the core with StopReason::ExitPort, code 0 (Machine::run then
    /// reports GuestExit), so a test ends like an EE ELF reaching its exit
    /// port.
    bool load_irx(std::span<const u8> bytes, const std::string& argv0, std::string* err);

    /// Everything the IOP printed (stdio printf/puts/putchar, sysmem
    /// Kprintf), also echoed on the iop.stdout log channel. Serialized.
    const std::string& stdout_captured() const { return stdout_; }

    // --- IopKernelHook ---------------------------------------------------------------
    bool on_syscall(IopCore& core) override;
    bool on_break(IopCore& core, u32 code) override;
    bool on_trampoline(IopCore& core, u32 slot) override;
    bool on_interrupt(IopCore& core) override;
    const char* name() const override { return "iop.hle"; }

    /// "IOPK" v1.
    void serialize(Stream& st);

private:
    IopCore* core_ = nullptr;
    IopBus* bus_ = nullptr;
    IopMemory* mem_ = nullptr;
    IopIntc* intc_ = nullptr;
    IopDmac* dmac_ = nullptr;
    sif::Sif* sif_ = nullptr;
    Scheduler* sched_ = nullptr;
    const disc::Iso9660* disc_ = nullptr;
    std::string stdout_;
};

}  // namespace ps2::iop::hle
