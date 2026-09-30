// Host-side phase tag for the `bench` sampler (M9). The emulation thread
// stores which part of Machine::run it is in; a host thread in `bench`
// samples the tag at a fixed rate and prints the share of each phase. The
// core only stores a byte (relaxed): it never reads a clock, and nothing in
// the machine state depends on the tag, so determinism is untouched.
// gprof cannot see time spent in JIT code and its per-call overhead
// distorts small functions; this measures the real threaded build.
#pragma once
#include <atomic>

#include "common/types.h"

namespace ps2::phase {

enum : u8 {
    Other = 0,  ///< outside Machine::run (frontend, frame handling)
    Ee,         ///< EeCore::run_to (interpreter, block cache, JIT)
    EeIdle,     ///< the EE is parked: the slice is skipped
    Iop,        ///< the IOP up to the EE's time
    Vu,         ///< VU0/VU1 catching up (VuHost::sync)
    Spu2,       ///< SPU2 samples
    Events,     ///< scheduler events (vblank, timers, DMAC/VIF/GIF steps)
    GsWait,     ///< the emulation thread waiting for the GS thread
    Count
};

inline constexpr const char* kNames[Count] = {"other", "ee", "ee_idle", "iop", "vu", "spu2", "events", "gs_wait"};

inline std::atomic<u8> g_current{Other};

/// Sets the tag for a scope and restores the previous one.
class Scope {
public:
    explicit Scope(u8 p) : prev_(g_current.load(std::memory_order_relaxed)) {
        g_current.store(p, std::memory_order_relaxed);
    }
    ~Scope() { g_current.store(prev_, std::memory_order_relaxed); }
    Scope(const Scope&) = delete;
    Scope& operator=(const Scope&) = delete;

private:
    u8 prev_;
};

}  // namespace ps2::phase
