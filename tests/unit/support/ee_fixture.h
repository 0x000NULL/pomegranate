// Unit-test fixture for the R5900 core: real EeMemory/EeBus (fixed map),
// NullKernelHook, EeCore reset to the boot state at kBase. Tests load
// hand-encoded words (tests/unit/support/mips_asm.h) and run N steps.
#pragma once
#include <initializer_list>
#include <vector>

#include "common/bus.h"
#include "common/counters.h"
#include "common/memory.h"
#include "ee/ee_core.h"
#include "ee/ee_kernel_hook.h"

namespace ps2::test {

struct EeFixture {
    static constexpr u32 kBase = 0x00100000u;

    ps2::EeMemory mem;
    ps2::IopMemory iop;
    ps2::EeBus bus;
    ps2::ee::NullKernelHook hook;
    ps2::ee::EeCore core;

    EeFixture() {
        bus.install_fixed_map(mem, iop);
        core.attach(bus, hook);
        core.reset(kBase);
        ps2::g_counters.clear();
    }

    /// Full core reset (memory untouched), pc = at.
    void reset(u32 at = kBase) { core.reset(at); }

    /// Writes `words` consecutively at `at` and points pc there.
    void load(std::initializer_list<u32> words, u32 at = kBase) {
        load(std::vector<u32>(words), at);
    }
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

    ps2::ee::StopReason run(u64 n) { return core.run_steps(n); }

    u64 r64(unsigned n) const { return core.s.gpr[n].d[0]; }
    u32 r32(unsigned n) const { return core.s.gpr[n].w[0]; }
    const u128& r128(unsigned n) const { return core.s.gpr[n]; }
    void set64(unsigned n, u64 v) { core.s.gpr[n].d[0] = v; }
    void set128(unsigned n, u64 hi, u64 lo) {
        core.s.gpr[n].d[0] = lo;
        core.s.gpr[n].d[1] = hi;
    }
    u32 fpr(unsigned n) const { return core.s.cop1.fpr[n]; }
    void set_fpr(unsigned n, u32 v) { core.s.cop1.fpr[n] = v; }
    u32 cop0(unsigned n) const { return core.s.cop0.r[n]; }
    void set_cop0(unsigned n, u32 v) { core.s.cop0.r[n] = v; }
    u32 pc() const { return core.s.pc; }
};

}  // namespace ps2::test
