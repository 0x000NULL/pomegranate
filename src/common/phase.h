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
    GsWait,     ///< the emulation thread waiting for GS command-ring space (gs_wait_ring)
    GsWaitBytes,  ///< ... for GS byte-ring space (image transfers)
    GsWaitSync,   ///< ... in GsThread::sync (run() return, serialize, accessors)
    GsWaitCapture,  ///< ... for a capture (more than kCaptureLag frames in flight)
    GsWaitDownload,  ///< ... in GsThread::sync for a GS -> host download (Gs::image_read)
    GpuWait,    ///< M12: --gs gpu waiting for a submit (gs/gpu/gpu_gs.cpp)
    GpuRecord,  ///< ... building draw records, tile lists, uploads
    GpuCpu,     ///< ... drawing prims on the CPU mirror (the ones the kernel cannot)
    GpuClut,    ///< ... CLUT loads (on the CPU mirror)
    GpuCapture,  ///< ... captures (on the CPU mirror)
    GpuBin,      ///< ... binning a batch's prims into tiles (flush_draws)
    GpuSelfOrder,  ///< ... proving a self-sampling prim's pixel order (self_order_ok)
    GpuWaitRing,  ///< ... a submit waiting for its ring slot (GpuWait is then a full wait: flush)
    Count
};

inline constexpr const char* kNames[Count] = {"other",          "ee",          "ee_idle",       "iop",
                                              "vu",             "spu2",        "events",        "gs_wait_ring",
                                              "gs_wait_bytes",  "gs_wait_sync", "gs_wait_cap",  "gs_wait_download",
                                              "gpu_wait",       "gpu_record",  "gpu_cpu",      "gpu_clut",
                                              "gpu_capture",
                                              "gpu_bin",        "gpu_selforder", "gpu_wait_ring"};

inline std::atomic<u8> g_current{Other};

/// The GS front thread's state (gs_thread.cpp), sampled the same way.
enum : u8 { FrontIdle = 0, FrontWork, FrontSerial, FrontWaitLanes, FrontCount };
inline constexpr const char* kFrontNames[FrontCount] = {"idle", "work", "serial_draw", "wait_lanes"};
inline std::atomic<u8> g_front{FrontIdle};
/// While the front is in FrontWaitLanes: why (gs::GsThread::WaitWhy).
inline std::atomic<u8> g_front_why{0};
/// GS raster workers drawing (1) or not (0), by worker index.
inline constexpr unsigned kWorkerTags = 32;
inline std::atomic<u8> g_worker[kWorkerTags]{};

/// Sets the tag for a scope and restores the previous one.
class Scope {
public:
    explicit Scope(u8 p, std::atomic<u8>& tag = g_current) : tag_(tag), prev_(tag.load(std::memory_order_relaxed)) {
        tag_.store(p, std::memory_order_relaxed);
    }
    ~Scope() { tag_.store(prev_, std::memory_order_relaxed); }
    Scope(const Scope&) = delete;
    Scope& operator=(const Scope&) = delete;

private:
    std::atomic<u8>& tag_;
    u8 prev_;
};

}  // namespace ps2::phase
