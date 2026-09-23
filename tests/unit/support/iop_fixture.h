// Unit-test fixture for the R3000A (IOP) core: real IopMemory/IopBus (fixed
// map), NullIopKernelHook, IopCore reset to kBase. Mirrors support/ee_fixture.h.
// The EE's BIOS buffer is only borrowed for the IOP trampoline page (the
// two CPUs share one ROM chip; IopBus::install_fixed_map takes that pointer
// - see common/bus.h); nothing else about EeMemory is used here.
#pragma once
#include <initializer_list>
#include <vector>

#include "common/bus.h"
#include "common/counters.h"
#include "common/memory.h"
#include "iop/iop_core.h"
#include "iop/iop_kernel_hook.h"

namespace ps2::test {

struct IopFixture {
    static constexpr u32 kBase = 0x00100000u;

    ps2::EeMemory ee_bios_holder;  ///< only .bios is used (shared ROM chip)
    ps2::IopMemory mem;
    ps2::IopBus bus;
    ps2::iop::NullIopKernelHook hook;
    ps2::iop::IopCore core;

    IopFixture() {
        bus.install_fixed_map(mem, ee_bios_holder.bios);
        core.attach(bus, hook);
        core.reset(kBase);
        ps2::g_counters.clear();
    }

    /// Full core reset (memory untouched), pc = at.
    void reset(u32 at = kBase) { core.reset(at); }

    /// Writes `words` consecutively at `at` and points pc there.
    void load(std::initializer_list<u32> words, u32 at = kBase) { load(std::vector<u32>(words), at); }
    void load(const std::vector<u32>& words, u32 at = kBase) {
        u32 a = at;
        for (u32 w : words) {
            bus.write<u32>(a, w);
            a += 4;
        }
        core.s.pc = at;
        core.s.next_pc = at + 4;
        core.s.branch_pending = false;
        core.s.in_delay_slot = false;
    }

    ps2::iop::StopReason run(u64 n) { return core.run_steps(n); }

    u32 r(unsigned n) const { return core.s.gpr[n]; }
    void set(unsigned n, u32 v) { core.s.gpr[n] = v; }
    u32 cop0(unsigned n) const { return core.s.cop0[n]; }
    void set_cop0(unsigned n, u32 v) { core.s.cop0[n] = v; }
    u32 pc() const { return core.s.pc; }
};

}  // namespace ps2::test
