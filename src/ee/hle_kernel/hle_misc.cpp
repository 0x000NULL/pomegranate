// The remaining syscalls (lane P): exit, GS, TLB, cache, OSD config, Copy,
// _print, Deci2, SIF boundary flagging. At the m2-interfaces step this file
// carries the M1 set.
#include <cstring>

#include "common/bus.h"
#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_core.h"
#include "ee/ee_interp.h"
#include "ee/ee_sio.h"
#include "ee/hle_kernel/hle_kernel.h"

namespace ps2::ee {

namespace {

namespace nr {
constexpr s32 kExit = 0x04;
constexpr s32 kSetOsdConfigParam = 0x4A;
constexpr s32 kGetOsdConfigParam = 0x4B;
constexpr s32 kCopy = 0x5A;
constexpr s32 kFlushCache = 0x64;
constexpr s32 kIFlushCache = 0x68;
constexpr s32 kGetMemorySize = 0x7F;
}  // namespace nr

inline u32 arg(const EeCore& c, unsigned n) { return c.s.gpr[mips::kA0 + n].w[0]; }
inline void ret(EeCore& c, s32 v) { interp::set_gpr32(c, mips::kV0, static_cast<u32>(v)); }

}  // namespace

bool HleKernel::dispatch_misc(EeCore& core, s32 number, Site) {
    const u32 a0 = arg(core, 0), a1 = arg(core, 1), a2 = arg(core, 2);
    switch (number) {
        case nr::kExit: {
            LOG(ee_kernel, "Exit(%d)", static_cast<s32>(a0));
            if (sio_) sio_->flush();
            ret(core, 0);
            core.request_stop(StopReason::ExitPort, a0);
            return true;
        }
        case nr::kSetOsdConfigParam:
            if (bus_) osd_config_ = bus_->read<u32>(a0);
            ret(core, 0);
            return true;
        case nr::kGetOsdConfigParam:
            if (bus_) bus_->write<u32>(a0, osd_config_);
            ret(core, 0);
            return true;
        case nr::kCopy: {
            // Copy(dst, src, size): memcpy inside guest RAM, returns dst.
            if (bus_ && a2 != 0) {
                std::span<u8> d = bus_->host_span(a0, a2);
                std::span<u8> s = bus_->host_span(a1, a2);
                if (!d.empty() && !s.empty()) {
                    std::memmove(d.data(), s.data(), a2);
                } else {
                    for (u32 i = 0; i < a2; ++i) bus_->write<u8>(a0 + i, bus_->read<u8>(a1 + i));
                }
            }
            ret(core, static_cast<s32>(a0));
            return true;
        }
        case nr::kFlushCache:
        case -nr::kIFlushCache:
            ret(core, 0);
            return true;
        case nr::kGetMemorySize:
            ret(core, static_cast<s32>(kRamSize));
            return true;
        default:
            return false;
    }
}

void HleKernel::serialize_misc(Stream& st) {
    st.value(gs_crt_interlace_);
    st.value(gs_crt_mode_);
    st.value(gs_crt_ffmd_);
    st.value(gs_imr_);
    st.value(cpu_timer_handler_);
    st.value(osd_config_);
    st.value(osd_config2_);
    u8 sif = sif_boundary_hit_ ? 1 : 0;
    st.value(sif);
    sif_boundary_hit_ = sif != 0;
    st.value(first_sif_syscall_);
}

}  // namespace ps2::ee
