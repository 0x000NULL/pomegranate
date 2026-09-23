// EE HLE SIF syscalls (lane S): SifStopDma, SifDmaStat, SifSetDma,
// SifSetDChain, SifSetReg, SifGetReg (ps2sdk sifdma.h numbers). The EE
// kernel's SifSetDma queues SIF1 (EE -> IOP) directly into sif::Sif - the
// guest never programs EE DMAC ch6 itself (DECISIONS.md #40 d) - while
// SifSetDChain/SifStopDma drive ch5 (SIF0, IOP -> EE) through EeDmac.
//
// SifSetReg/SifGetReg indices 1-4 map straight onto sif::Reg (the hardware
// mailbox/flag registers, offset_of() in sif.cpp); 0x80000000..0x80000002
// (SIF_SYSREG_SUBADDR / SIF_SYSREG_MAINADDR / SIF_SYSREG_RPCINIT) are
// software registers ps2sdk's libkernel keeps for itself - no hardware sits
// behind them - so they live here, serialized in the kernel section.
#include "common/bus.h"
#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_core.h"
#include "ee/ee_dmac.h"
#include "ee/ee_interp.h"
#include "ee/hle_kernel/hle_kernel.h"
#include "sif/sif.h"

namespace ps2::ee {

namespace {

namespace nr {
constexpr s32 kSifStopDma = 0x6B;
constexpr s32 kSifDmaStat = 0x76;
constexpr s32 kSifSetDma = 0x77;
constexpr s32 kSifSetDChain = 0x78;
constexpr s32 kSifSetReg = 0x79;
constexpr s32 kSifGetReg = 0x7A;
}  // namespace nr

/// EE SifSetReg/SifGetReg software registers (ps2sdk sifdma.h); no hardware
/// behind them, unlike indices 1..4 (sif::Reg).
constexpr u32 kSysregSubaddr = 0x80000000u;
constexpr u32 kSysregMainaddr = 0x80000001u;
constexpr u32 kSysregRpcinit = 0x80000002u;

/// SifDmaTransfer_t (ps2sdk sifdma.h): {void* src; void* dest; int size; int
/// attr}, 16 bytes.
constexpr unsigned kTransferBytes = 16;
constexpr unsigned kMaxTransfersPerCall = ::ps2::sif::kQueueDepth;

inline u32 arg(const EeCore& c, unsigned n) { return c.s.gpr[mips::kA0 + n].w[0]; }
inline void ret(EeCore& c, s32 v) { interp::set_gpr32(c, mips::kV0, static_cast<u32>(v)); }

}  // namespace

void HleKernel::reset_sif() {
    sif_sysreg_subaddr_ = 0;
    sif_sysreg_mainaddr_ = 0;
    sif_sysreg_rpcinit_ = 0;
}

bool HleKernel::dispatch_sif(EeCore& core, s32 number, Site) {
    const u32 a0 = arg(core, 0), a1 = arg(core, 1);
    switch (number) {
        case nr::kSifStopDma:
            if (dmac_) dmac_->sif0_stop();
            LOG(ee_kernel, "SifStopDma()");
            ret(core, 0);
            return true;
        case nr::kSifDmaStat:
        case -nr::kSifDmaStat: {
            const s32 result = sif_ ? sif_->ee_dma_stat(static_cast<s32>(a0)) : -1;
            LOG(ee_kernel, "SifDmaStat(%d) -> %d", static_cast<s32>(a0), result);
            ret(core, result);
            return true;
        }
        case nr::kSifSetDma:
        case -nr::kSifSetDma: {
            // SifSetDma(SifDmaTransfer_t* sdd, int len) -> id (0 = failure).
            // `len` is guest-controlled: bounded to the queue depth before
            // any guest memory is read.
            s32 result = 0;
            if (sif_ && bus_ && a1 > 0 && a1 <= kMaxTransfersPerCall) {
                ::ps2::sif::Transfer list[kMaxTransfersPerCall];
                for (u32 i = 0; i < a1; ++i) {
                    const u32 p = a0 + i * kTransferBytes;
                    list[i].src = bus_->read<u32>(p + 0);
                    list[i].dest = bus_->read<u32>(p + 4);
                    list[i].bytes = bus_->read<u32>(p + 8);
                    list[i].attr = bus_->read<u32>(p + 12);
                }
                result = sif_->ee_set_dma(list, a1);
            }
            LOG(ee_kernel, "SifSetDma(%08x, %u) -> %d", a0, a1, result);
            ret(core, result);
            return true;
        }
        case nr::kSifSetDChain:
        case -nr::kSifSetDChain:
            if (dmac_) dmac_->sif0_set_dchain();
            LOG(ee_kernel, "SifSetDChain()");
            ret(core, 0);
            return true;
        case nr::kSifSetReg:
            switch (a0) {
                case kSysregSubaddr: sif_sysreg_subaddr_ = a1; break;
                case kSysregMainaddr: sif_sysreg_mainaddr_ = a1; break;
                case kSysregRpcinit: sif_sysreg_rpcinit_ = a1; break;
                default:
                    if (sif_) sif_->ee_write_reg(a0, a1);
                    break;
            }
            LOG(ee_kernel, "SifSetReg(%08x, %08x)", a0, a1);
            ret(core, 0);
            return true;
        case nr::kSifGetReg: {
            u32 v = 0;
            switch (a0) {
                case kSysregSubaddr: v = sif_sysreg_subaddr_; break;
                case kSysregMainaddr: v = sif_sysreg_mainaddr_; break;
                case kSysregRpcinit: v = sif_sysreg_rpcinit_; break;
                default:
                    if (sif_) v = sif_->ee_read_reg(a0);
                    break;
            }
            LOG(ee_kernel, "SifGetReg(%08x) -> %08x", a0, v);
            ret(core, static_cast<s32>(v));
            return true;
        }
        default:
            return false;
    }
}

void HleKernel::serialize_sif(Stream& st) {
    st.value(sif_sysreg_subaddr_);
    st.value(sif_sysreg_mainaddr_);
    st.value(sif_sysreg_rpcinit_);
}

}  // namespace ps2::ee
