// M9 wave 6 (stage 0): a counting probe for the places where the EE side
// touches the VU1 domain (VU1, VIF1, the GIF and the GS register front end)
// in the middle of a scheduler slice. A VU1 host thread would have to stop
// and catch up at each of them, so their rate decides whether one pays.
// `bench --vu-sync-stats` turns it on; nothing in the emulated machine ever
// reads it, so it is diagnostics only (host side, not state). Bumped from
// the emulation thread only.
#pragma once
#include <array>

#include "common/types.h"

namespace ps2::probe {

/// What the EE side touched.
enum class Touch : u8 {
    Vu1Mem,      ///< EE load/store to VU1 micro or data memory
    Vif1Reg,     ///< VIF1 registers (0x10003C00-0x10003FFF)
    Vif1Fifo,    ///< VIF1 FIFO (0x10005000)
    GifReg,      ///< GIF registers (0x10003000)
    GifFifo,     ///< GIF FIFO (0x10006000)
    GsPriv,      ///< GS privileged registers (0x12000000), CSR etc.
    DmaStart,    ///< D1/D2 CHCR STR write: the first step runs at once
    Cop2Vu0,     ///< a COP2 op that syncs both VUs because VU0 is busy
    Cop2Vu1,     ///< BC2, VCALLMS*, CFC2 VPU_STAT, CTC2: always syncs
    Vu0Window,   ///< VU0 micro code reading/writing VU1 registers
    Hle,         ///< HLE kernel: GS CSR/IMR, Copy into VU1 memory
    Count,
};

inline constexpr const char* kTouchNames[] = {"vu1mem", "vif1reg", "vif1fifo", "gifreg", "giffifo", "gspriv",
                                              "dmastart", "cop2vu0", "cop2vu1", "vu0win", "hle"};
static_assert(sizeof(kTouchNames) / sizeof(kTouchNames[0]) == static_cast<size_t>(Touch::Count));

struct SyncProbe {
    bool on = false;
    /// Whether VU1 is running or still moving an XGKICK (set by Machine).
    bool (*vu1_busy)(void*) = nullptr;
    void* vu1_self = nullptr;

    std::array<u64, static_cast<size_t>(Touch::Count)> touch{};       ///< every touch
    std::array<u64, static_cast<size_t>(Touch::Count)> touch_busy{};  ///< touches while VU1 is busy
    /// M12 S4: stall backstop retries that took data (a missing kick).
    /// Counted with or without the probe on; never read by emulation.
    u64 dma_lost_wake = 0;
    u64 vu1_starts = 0;        ///< VU1 microprogram starts
    u64 idle_restart = 0;      ///< transfer end after the program -> end hook restarted VU1 (split case 1)
    u64 epilogue_restart = 0;  ///< run_to's epilogue restarted VU1 (split case 2)

    // M12 S3: EE DMAC source steps by outcome (all channels with a sink).
    u64 dma_steps = 0;         ///< steps that offered data
    u64 dma_stalled = 0;       ///< ...whose sink took less than offered
    u64 dma_stalled_zero = 0;  ///< ...and took nothing at all
    u64 dma_polls = 0;         ///< steps run by the kDmaStallPoll retry (no kick in between)
    std::array<u64, 10> dma_polls_accepted{};  ///< ...that moved data or read a tag, by channel
    std::array<bool, 10> dma_poll_armed{};     ///< per channel: the pending step is a stall retry
};

inline SyncProbe g_sync;

inline void touch(Touch t) {
    if (!g_sync.on) return;
    ++g_sync.touch[static_cast<size_t>(t)];
    if (g_sync.vu1_busy && g_sync.vu1_busy(g_sync.vu1_self)) ++g_sync.touch_busy[static_cast<size_t>(t)];
}

}  // namespace ps2::probe
