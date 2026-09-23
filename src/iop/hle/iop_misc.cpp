// vblank, dmacman, timrman, secrman, eesync, romdrv (lane K, M3).
//
// vblank (ps2sdk vblank.c, based on Sony's SDK 1.3.4 module): an EA_MULTI
// event flag driven by the VBLANK start/end interrupt handlers (bits 1 start,
// 2 in-vblank, 4 end, 8 not-in-vblank); WaitVblankStart & co. wait on it,
// so a waiting thread reports waitType 4. Handlers: 16 items in two
// priority-ordered lists (iop_intrman.cpp runs them; a zero return removes
// the handler).
// dmacman (ps2sdk dmacman.c): thin wrappers over the IOP DMAC registers.
// DPCR3 (FDMA 13..15) and the "4_9_a" registers are not modelled by the
// IopDmac device: those calls are counted stubs.
// timrman (ps2sdk timrman.c): the hardware timer table (T5 is threadman's,
// as on hardware where threadman allocates it first); counters/modes/compares
// go straight to the timer registers. Handler-based timers are IMPORT-UNIMPL.
// secrman: the memory-card handlers are stored; SecrAuthCard fails (no card
// authentication in the HLE, TODO(verify) what mcman does with 0); the
// boot/download functions are IMPORT-UNIMPL.
#include "common/counters.h"
#include "common/log.h"
#include "iop/hle/iop_hle.h"
#include "iop/hle/iop_hle_kpriv.h"
#include "iop/iop_dmac.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"

namespace ps2::iop::hle {

using namespace kint;

namespace {

constexpr u32 WEF_OR = 1;

u32 chan_reg(u32 ch, u32 reg) { return dma::channel_base(ch) + reg; }

struct HwTimer {
    u32 addr;
    u8 sources, size;
    u16 max_prescale;
    u8 irq;
};
constexpr HwTimer kTimers[6] = {
    {0xBF801100u, 0xB, 16, 1, 4},    {0xBF801110u, 0xD, 16, 1, 5},    {0xBF801120u, 1, 16, 8, 6},
    {0xBF801480u, 5, 32, 1, 0xE},    {0xBF801490u, 1, 32, 256, 0xF}, {0xBF8014A0u, 1, 32, 256, 0x10},
};
constexpr u32 kTimerOrder[6] = {2, 5, 4, 3, 0, 1};

/// Timer index of a timrman timer id, or -1.
s32 timer_of(u32 timid) {
    const u32 t = (timid >> 28) - 1u;
    return t < 6 ? static_cast<s32>(t) : -1;
}

bool call_vblank(IopHle& h, u16 ordn, Site site) {
    namespace o = ord::vblank;
    switch (ordn) {
        case o::WaitVblankStart: evf_wait(h, h.k.vblank_evf, 1, WEF_OR, 0, site); return true;
        case o::WaitVblankEnd: evf_wait(h, h.k.vblank_evf, 4, WEF_OR, 0, site); return true;
        case o::WaitVblank: evf_wait(h, h.k.vblank_evf, 2, WEF_OR, 0, site); return true;
        case o::WaitNonVblank: evf_wait(h, h.k.vblank_evf, 8, WEF_OR, 0, site); return true;
        case o::RegisterVblankHandler:
            if (in_intr(h)) return h.ret(ke::ILLEGAL_CONTEXT), true;
            h.ret(vblank_register(h, h.arg(0) ? 1u : 0u, static_cast<s32>(h.arg(1)), h.arg(2), h.arg(3), false));
            return true;
        case o::ReleaseVblankHandler:
            if (in_intr(h)) return h.ret(ke::ILLEGAL_CONTEXT), true;
            h.ret(vblank_release(h, h.arg(0) ? 1u : 0u, h.arg(1)));
            return true;
        default: return false;
    }
}

bool call_dmacman(IopHle& h, u16 ordn) {
    namespace o = ord::dmacman;
    IopDmac& d = *h.dmac_;
    const u32 a0 = h.arg(0), a1 = h.arg(1);
    auto chan_ok = [](u32 ch) { return ch < dma::NUM_CHANNELS; };
    auto rw = [&](u32 reg, bool set) {
        if (!chan_ok(a0)) return h.ret(0);
        if (set) {
            d.write(chan_reg(a0, reg), 4, a1);
            h.ret(0);
        } else {
            h.ret(static_cast<s32>(d.read(chan_reg(a0, reg), 4)));
        }
    };
    switch (ordn) {
        case o::dmac_ch_set_madr: rw(dma::MADR, true); return true;
        case o::dmac_ch_get_madr: rw(dma::MADR, false); return true;
        case o::dmac_ch_set_bcr: rw(dma::BCR, true); return true;
        case o::dmac_ch_get_bcr: rw(dma::BCR, false); return true;
        case o::dmac_ch_set_chcr: rw(dma::CHCR, true); return true;
        case o::dmac_ch_get_chcr: rw(dma::CHCR, false); return true;
        case o::dmac_ch_set_tadr:
            if (a0 == dma::CH_SPU2_CORE0 || a0 == dma::CH_SIF0) d.write(chan_reg(a0, dma::TADR), 4, a1);
            h.ret(0);
            return true;
        case o::dmac_ch_get_tadr:
            h.ret((a0 == dma::CH_SPU2_CORE0 || a0 == dma::CH_SIF0) ? static_cast<s32>(d.read(chan_reg(a0, dma::TADR), 4))
                                                                    : 0);
            return true;
        case o::dmac_set_dpcr: d.write(dma::DPCR, 4, a0); return h.ret(0), true;
        case o::dmac_get_dpcr: return h.ret(static_cast<s32>(d.read(dma::DPCR, 4))), true;
        case o::dmac_set_dpcr2: d.write(dma::DPCR2, 4, a0); return h.ret(0), true;
        case o::dmac_get_dpcr2: return h.ret(static_cast<s32>(d.read(dma::DPCR2, 4))), true;
        case o::dmac_set_dicr: d.write(dma::DICR, 4, a0); return h.ret(0), true;
        case o::dmac_get_dicr: return h.ret(static_cast<s32>(d.read(dma::DICR, 4))), true;
        case o::dmac_set_dicr2: d.write(dma::DICR2, 4, a0); return h.ret(0), true;
        case o::dmac_get_dicr2: return h.ret(static_cast<s32>(d.read(dma::DICR2, 4))), true;
        case o::dmac_set_BF80157C: d.write(dma::DMACINTEN, 4, a0); return h.ret(0), true;
        case o::dmac_get_BF80157C: return h.ret(static_cast<s32>(d.read(dma::DMACINTEN, 4))), true;
        case o::dmac_set_BF801578: d.write(dma::DMACEN, 4, a0); return h.ret(0), true;
        case o::dmac_get_BF801578: return h.ret(static_cast<s32>(d.read(dma::DMACEN, 4))), true;
        case o::dmac_set_dpcr3:
        case o::dmac_get_dpcr3:
        case o::dmac_set_4_9_a:
        case o::dmac_get_4_9_a:
            STUB("iop.dmacman", "DPCR3 / 4_9_a register (not modelled)");
            h.ret(0);
            return true;
        case o::sceSetSliceDMA: {
            // (channel, addr, size, count, dir)
            if (a0 >= dma::NUM_CHANNELS || a0 == dma::CH_OTC) return h.ret(0), true;
            const u32 size = h.arg(2), count = h.arg(3), dir = h.arg(4);
            d.write(chan_reg(a0, dma::MADR), 4, a1 & 0xFFFFFFu);
            d.write(chan_reg(a0, dma::BCR), 4, (size & 0xFFFFu) | (count << 16));
            d.write(chan_reg(a0, dma::CHCR), 4, (dir & 1u) | 0x200u | (dir == 0 ? 0x40000000u : 0u));
            h.ret(1);
            return true;
        }
        case o::dmac_set_dma_chained_spu_sif0:
            if (a0 != dma::CH_SPU2_CORE0 && a0 != dma::CH_SIF0) return h.ret(0), true;
            d.write(chan_reg(a0, dma::BCR), 4, a1 & 0xFFFFu);
            d.write(chan_reg(a0, dma::CHCR), 4, 0x601u);
            d.write(chan_reg(a0, dma::TADR), 4, h.arg(2) & 0xFFFFFFu);
            h.ret(1);
            return true;
        case o::dmac_set_dma_sif0:
            if (a0 != dma::CH_SIF0) return h.ret(0), true;
            d.write(chan_reg(a0, dma::BCR), 4, a1 & 0xFFFFu);
            d.write(chan_reg(a0, dma::CHCR), 4, 0x701u);
            d.write(chan_reg(a0, dma::TADR), 4, h.arg(2) & 0xFFFFFFu);
            h.ret(1);
            return true;
        case o::dmac_set_dma_sif1:
            if (a0 != dma::CH_SIF1) return h.ret(0), true;
            d.write(chan_reg(a0, dma::BCR), 4, a1 & 0xFFFFu);
            d.write(chan_reg(a0, dma::CHCR), 4, 0x40000300u);
            h.ret(1);
            return true;
        case o::sceStartDMA:
            if (chan_ok(a0)) d.write(chan_reg(a0, dma::CHCR), 4, d.read(chan_reg(a0, dma::CHCR), 4) | dma::chcr::START);
            h.ret(0);
            return true;
        case o::sceSetDMAPriority:
        case o::sceEnableDMAChannel:
        case o::sceDisableDMAChannel: {
            u32 reg = 0, shift = 0;
            if (a0 < 7) {
                reg = dma::DPCR;
                shift = 4 * a0;
            } else if (a0 < 13) {
                reg = dma::DPCR2;
                shift = 4 * (a0 - 7);
            } else if (a0 == 67) {  // IOP_DMAC_CPU: DPCR nibble 7 (priority only)
                reg = dma::DPCR;
                shift = 28;
                if (ordn != o::sceSetDMAPriority) return h.ret(0), true;
            } else if (a0 == 85) {  // IOP_DMAC_USB: DPCR2 nibble 6
                reg = dma::DPCR2;
                shift = 24;
            } else {
                if (a0 >= 13 && a0 <= 15) STUB("iop.dmacman", "FDMA channel priority/enable (DPCR3)");
                return h.ret(0), true;
            }
            u32 v = d.read(reg, 4);
            if (ordn == o::sceSetDMAPriority)
                v = (v & ~(7u << shift)) | ((a1 & 7u) << shift);
            else if (ordn == o::sceEnableDMAChannel)
                v |= 8u << shift;
            else
                v &= ~(8u << shift);
            d.write(reg, 4, v);
            h.ret(0);
            return true;
        }
        default: return false;
    }
}

bool call_timrman(IopHle& h, u16 ordn) {
    namespace o = ord::timrman;
    const u32 a0 = h.arg(0), a1 = h.arg(1);
    const s32 t = timer_of(a0);
    const u32 addr = a0 << 4;
    const bool wide = (addr & 0x400u) != 0;
    switch (ordn) {
        case o::AllocHardTimer: {
            if (in_intr(h)) return h.ret(ke::ILLEGAL_CONTEXT), true;
            const u32 prescale = h.arg(2);
            for (u32 idx : kTimerOrder) {
                const HwTimer& ht = kTimers[idx];
                if (h.k.timer_users[idx] != 0 || !(ht.sources & a0) || ht.size != a1 || ht.max_prescale < prescale) continue;
                const u32 timid = ((idx + 1) << 28) | (ht.addr >> 4);
                h.wr16(ht.addr + 4, 0);
                h.k.timer_mode[idx] = 0;
                h.intc_->set_mask(h.intc_->mask() & ~(1u << ht.irq));
                h.k.timer_users[idx] = 1;
                return h.ret(static_cast<s32>(timid)), true;
            }
            h.ret(ke::NO_TIMER);
            return true;
        }
        case o::ReferHardTimer: {
            // ps2sdk timrman.c: (source, size, mode, modemask) -> the first
            // allocated timer whose mode shadow is non-zero, supports `source`,
            // has `size` and (mode & modemask) == mode; users++.
            if (in_intr(h)) return h.ret(ke::ILLEGAL_CONTEXT), true;
            const u32 mode = h.arg(2), modemask = h.arg(3);
            LOG(iop_kernel, "ReferHardTimer(source %u, size %u, mode %04x, mask %04x)", a0, a1, mode, modemask);
            for (u32 idx = 0; idx < 6; ++idx) {
                const HwTimer& ht = kTimers[idx];
                if (h.k.timer_users[idx] == 0 || h.k.timer_mode[idx] == 0) continue;
                if (!(ht.sources & a0) || ht.size != a1 || (h.k.timer_mode[idx] & modemask) != mode) continue;
                ++h.k.timer_users[idx];
                return h.ret(static_cast<s32>(((idx + 1) << 28) | (ht.addr >> 4))), true;
            }
            h.ret(ke::NO_TIMER);
            return true;
        }
        case o::FreeHardTimer: {
            if (in_intr(h)) return h.ret(ke::ILLEGAL_CONTEXT), true;
            if (t < 0 || h.k.timer_users[t] == 0) return h.ret(ke::ILLEGAL_TIMERID), true;
            if (--h.k.timer_users[t] == 0) {
                h.wr16(kTimers[t].addr + 4, 0);
                h.k.timer_mode[t] = 0;
                h.intc_->set_mask(h.intc_->mask() & ~(1u << kTimers[t].irq));
            }
            h.ret(0);
            return true;
        }
        case o::SetTimerMode:
            if (t >= 0) {
                h.k.timer_mode[t] = a1;
                h.wr16(addr + 4, static_cast<u16>(a1));
            }
            h.ret(0);
            return true;
        case o::GetTimerMode: h.ret(t < 0 ? ke::ILLEGAL_TIMERID : static_cast<s32>(h.k.timer_mode[t])); return true;
        case o::GetTimerStatus: h.ret(static_cast<s32>(h.rd16(addr + 4))); return true;
        case o::SetTimerCounter:
            if (wide)
                h.wr32(addr, a1);
            else
                h.wr16(addr, static_cast<u16>(a1));
            h.ret(0);
            return true;
        case o::GetTimerCounter: h.ret(static_cast<s32>(wide ? h.rd32(addr) : h.rd16(addr))); return true;
        case o::SetTimerCompare:
            if (wide)
                h.wr32(addr + 8, a1);
            else
                h.wr16(addr + 8, static_cast<u16>(a1));
            h.ret(0);
            return true;
        case o::GetTimerCompare: h.ret(static_cast<s32>(wide ? h.rd32(addr + 8) : h.rd16(addr + 8))); return true;
        case o::GetHardTimerIntrCode: h.ret(t < 0 ? ke::ILLEGAL_TIMERID : kTimers[t].irq); return true;
        default: return false;
    }
}

bool call_secrman(IopHle& h, u16 ordn) {
    namespace o = ord::secrman;
    switch (ordn) {
        case o::SecrSetMcCommandHandler:
            h.k.secr_mc_command = h.arg(0);
            h.ret(0);
            return true;
        case o::SecrSetMcDevIDHandler:
            h.k.secr_mc_devid = h.arg(0);
            h.ret(0);
            return true;
        case o::SecrAuthCard:
            STUB("iop.secrman", "SecrAuthCard -> 0 (no card authentication)");
            h.ret(0);
            return true;
        default: return false;
    }
}

}  // namespace

bool IopHle::call_misc(Lib lib, u16 ordn, Site site) {
    switch (lib) {
        case Lib::vblank: return call_vblank(*this, ordn, site);
        case Lib::dmacman: return call_dmacman(*this, ordn);
        case Lib::timrman: return call_timrman(*this, ordn);
        case Lib::secrman: return call_secrman(*this, ordn);
        default: return false;  // eesync / romdrv: see the stub rule in iop_hle.cpp
    }
}

}  // namespace ps2::iop::hle
