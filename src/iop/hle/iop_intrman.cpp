// intrman (lane K, M3): the interrupt handler table, INTC/DMAC enables,
// CpuSuspendIntr & co., and interrupt frames - guest handlers run as
// continuations on the interrupt stack, never re-entering the core.
//
// Ground truth: ps2sdk iop/system/intrman (the handler table, the line
// numbering 0..0x2D + SW1/SW2, Enable/DisableIntr's DICR/DICR2 arithmetic,
// the DMA dispatcher, the exception handler's dispatch) and the hardware
// rows kernel/iop/interrupt/{register,release}:
//   - a line has a handler iff its table entry is non-zero: registering NULL
//     succeeds and leaves the line free (a second NULL registration also
//     succeeds), ReleaseIntrHandler of a NULL entry is KE_NOTFOUND_HANDLER;
//   - the mode argument is not validated (INT_MIN / INT_MAX -> 0); its low
//     two bits are OR-ed into the stored handler word (non-DMA lines);
//   - lines outside 0..0x2D / 0x3E..0x3F -> KE_ILLEGAL_INTRCODE.
// Dispatch (the intrman exception handler): the lowest pending line of
// I_STAT & I_MASK is acknowledged and masked, handler(arg) runs; a non-zero
// return re-enables the line, zero leaves it masked. A line without a
// handler stays masked. Line 3 (DMA) is intrman's own dispatcher over the
// DICR/DICR2 flags (sub-lines 0x20..0x26, 0x28..0x2D); a sub-line handler
// returning zero clears that channel's DICR enable bit. VBLANK start/end
// (lines 0/11) belong to the vblank library (iop_misc.cpp) from boot, as the
// vblank module registers them on hardware; ReleaseIntrHandler(0) takes them
// away exactly like there.
//
// CpuSuspendIntr/CpuResumeIntr/CpuDisableIntr/CpuEnableIntr gate interrupts
// through INTC I_CTRL (read-clears; per-thread in the saved context), as the
// non-"intrmanp" ps2sdk intrman does. COP0 Status.IEc stays set in threads
// and is cleared inside interrupt frames.
#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "iop/hle/iop_hle.h"
#include "iop/hle/iop_hle_kpriv.h"
#include "iop/iop_dmac.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"

namespace ps2::iop::hle {

using namespace kint;
using kcfg::kNoLink;

namespace {

constexpr s32 IRQ_DMA_FIRST = 0x20, IRQ_DMA_LAST1 = 0x26, IRQ_DMA_BERR = 0x27, IRQ_DMA2_FIRST = 0x28,
              IRQ_DMA_LAST = 0x2D, IRQ_SW1 = 0x3E, IRQ_SW2 = 0x3F;
/// The interrupt stack occupies [kIntrStackBottom, kIntrStackTop].
constexpr u32 kIntrStackBottom = 0x0000F000u;

/// Table index of an intrman irq number, or -1.
s32 intr_index(s32 irq) {
    if (irq >= 0 && irq <= IRQ_DMA_LAST) return irq;
    if (irq >= IRQ_SW1 && irq <= IRQ_SW2) return irq - 0x10;
    return -1;
}

bool slot_present(const IntrSlot& s) { return s.handler != 0 || s.internal != ihle::None; }

u32 rd_dicr(IopHle& h) { return h.dmac_->read(dma::DICR, 4); }
u32 rd_dicr2(IopHle& h) { return h.dmac_->read(dma::DICR2, 4); }
void wr_dicr(IopHle& h, u32 v) { h.dmac_->write(dma::DICR, 4, v); }
void wr_dicr2(IopHle& h, u32 v) { h.dmac_->write(dma::DICR2, 4, v); }

void mask_on(IopHle& h, u32 line) { h.intc_->set_mask(h.intc_->mask() | (1u << line)); }

Frame& top_frame(IopHle& h) { return h.k.frames[(h.k.frame_depth - 1) % kcfg::kMaxFrames]; }

// --- vblank ----------------------------------------------------------------------------------------------

void vblank_base_action(IopHle& h, u32 list) {
    // ps2sdk vblank_handler_base_beginning / _end.
    if (list == 0) {
        evf_set_internal(h, h.k.vblank_evf, 1);
        evf_set_internal(h, h.k.vblank_evf, 2);
        evf_clear_internal(h, h.k.vblank_evf, ~9u);
    } else {
        evf_set_internal(h, h.k.vblank_evf, 4);
        evf_set_internal(h, h.k.vblank_evf, 8);
        evf_clear_internal(h, h.k.vblank_evf, ~6u);
    }
}

void vblank_unlink(IopHle& h, u32 list, u16 item) {
    u16& head = h.k.vblank_head[list & 1];
    if (head == item) {
        head = h.k.vblank[item].next;
    } else {
        for (u16 i = head, g = 0; i != kNoLink && g < kcfg::kVblankItems; i = h.k.vblank[i].next, ++g) {
            if (h.k.vblank[i].next == item) {
                h.k.vblank[i].next = h.k.vblank[item].next;
                break;
            }
        }
    }
    kzero(h.k.vblank[item]);
    h.k.vblank[item].next = kNoLink;
}

/// Walk list `list` from item `from`; a guest handler suspends the walk in a
/// Vblank frame (opened on first need). At the end the line is re-enabled
/// (the vblank module's interrupt handler returns 1) and the frame popped.
void vblank_walk(IopHle& h, u32 list, u32 line, u16 from, Site site) {
    const bool have_frame = h.k.frame_depth > 0 && top_frame(h).kind == fkind::Vblank;
    u16 i = from;
    for (unsigned g = 0; i != kNoLink && g < kcfg::kVblankItems; ++g) {
        VblankItem& it = h.k.vblank[i];
        const u16 next = it.next;
        if (it.native) {
            vblank_base_action(h, list);
        } else if (it.handler) {
            Frame* f = have_frame ? &top_frame(h) : push_frame(h, fkind::Vblank, site);
            if (!f) return;
            f->line = static_cast<u8>(line);
            f->pad[0] = static_cast<u8>(list);
            f->cursor = i;
            f->aux = next;
            frame_call(h, it.handler, it.arg, 0, slot::kVblankHandler, site);
            return;
        }
        i = next;
    }
    mask_on(h, line);
    if (have_frame)
        pop_frame(h, site);
    else if (h.k.dispatch_pending)
        h.reschedule(site);
}

// --- DMA dispatcher ------------------------------------------------------------------------------------------

/// Pending DMA sub-lines as bits 0..12 (DICR flags 0..6, DICR2 flags 7..12).
u32 dma_pending(IopHle& h) {
    const u32 f1 = (rd_dicr(h) >> dma::dicr::FLAG_SHIFT) & 0x7Fu;
    const u32 f2 = (rd_dicr2(h) >> dma::dicr2::FLAG_SHIFT) & 0x3Fu;
    return f1 | (f2 << 7);
}

void dma_disable_channel(IopHle& h, u32 ch) {
    if (ch < 7)
        wr_dicr(h, rd_dicr(h) & 0xFFFFFFu & ~(1u << (16 + ch)));
    else
        wr_dicr2(h, rd_dicr2(h) & 0xFFFFFFu & ~(1u << (16 + ch - 7)));
}

/// Dispatch the DMA sub-lines in `bits` (then any that latched meanwhile).
void dma_walk(IopHle& h, u32 bits, Site site) {
    const bool have_frame = h.k.frame_depth > 0 && top_frame(h).kind == fkind::Dma;
    for (unsigned rounds = 0; rounds < 64; ++rounds) {
        if (bits == 0) bits = dma_pending(h);
        if (bits == 0) break;
        const u32 ch = static_cast<u32>(__builtin_ctz(bits));
        bits &= bits - 1;
        // Acknowledge the flag (write-1-to-clear; the other flags written 0).
        if (ch < 7)
            wr_dicr(h, (rd_dicr(h) & 0xFFFFFFu) | (1u << (24 + ch)));
        else
            wr_dicr2(h, (rd_dicr2(h) & 0xFFFFFFu) | (1u << (24 + ch - 7)));
        const u32 idx = ch < 7 ? static_cast<u32>(IRQ_DMA_FIRST) + ch : static_cast<u32>(IRQ_DMA2_FIRST) + (ch - 7);
        const IntrSlot& s = h.k.intr[idx];
        if (s.handler == 0) {
            dma_disable_channel(h, ch);
            continue;
        }
        Frame* f = have_frame ? &top_frame(h) : push_frame(h, fkind::Dma, site);
        if (!f) return;
        f->line = intc::DMA;
        f->cursor = static_cast<u16>(ch);
        f->aux = bits;
        frame_call(h, s.handler, s.arg, 0, slot::kIntrHandler, site);
        return;
    }
    // ps2sdk: toggle the DICR master enable to re-arm the INTC edge.
    const u32 d = rd_dicr(h);
    wr_dicr(h, d & 0x7FFFFFu);
    wr_dicr(h, (d & 0x7FFFFFu) | dma::dicr::MASTER_ENABLE);
    mask_on(h, intc::DMA);
    if (have_frame)
        pop_frame(h, site);
    else if (h.k.dispatch_pending)
        h.reschedule(site);
}

}  // namespace

// --- kint: frames -------------------------------------------------------------------------------------------------

namespace kint {

Frame* push_frame(IopHle& h, u8 kind, Site site) {
    if (h.k.frame_depth >= kcfg::kMaxFrames) {
        h.core_->fatal("IOP interrupt frame overflow");
        return nullptr;
    }
    Frame& f = h.k.frames[h.k.frame_depth++];
    kzero(f);
    f.kind = kind;
    ctx_save(h, f.saved, site);
    IopState& s = h.core_->s;
    s.cop0[cop0::STATUS] &= ~(cop0::status::IEC | cop0::status::KUC);
    const u32 sp = h.k.frame_depth == 1 ? IopHle::kIntrStackTop : ((s.gpr[kSp] - 16u) & ~15u);
    f.sp_base = sp;
    s.gpr[kSp] = sp;
    if (h.k.current == 0 && h.k.last_gp) s.gpr[kGp] = h.k.last_gp;
    s.irq_recheck = true;
    s.idle = false;  // a frame opened from a scheduler event while parked must run
    LOG(iop_kernel, "frame push kind %u (depth %u, resume %08x)", kind, h.k.frame_depth, f.saved.pc);
    return &f;
}

void pop_frame(IopHle& h, Site site) {
    if (h.k.frame_depth == 0) {
        h.core_->fatal("IOP frame pop with no frame open");
        return;
    }
    Frame& f = h.k.frames[--h.k.frame_depth];
    LOG(iop_kernel, "frame pop kind %u (depth %u)", f.kind, h.k.frame_depth);
    const IopContext saved = f.saved;
    kzero(f);
    ctx_restore(h, saved, site);
    if (h.k.frame_depth == 0 && h.k.dispatch_pending) h.reschedule(site);
}

void frame_call(IopHle& h, u32 fn, u32 a0, u32 a1, u32 ret_slot, Site site) {
    IopState& s = h.core_->s;
    s.gpr[kA0] = a0;
    s.gpr[kA0 + 1] = a1;
    s.gpr[kRa] = IopBus::trampoline_addr(ret_slot);
    s.gpr[kSp] = top_frame(h).sp_base;
    redirect(s, fn & ~3u, site);
}

// --- timrman handler timers (M6) ------------------------------------------------------------
//
// ps2sdk timrman.c irqHandler, run as an interrupt frame: snapshot the
// timer's MODE (reading it clears CMPF/OVFF), call the overflow handler if
// OVFF was set, then the timeup handler if CMPF was set; a zero from the
// overflow handler stops the timer, a zero from the timeup handler stops it
// too, a non-zero one becomes the next compare value. Stopped (or stopped
// meanwhile): MODE = 0 and the line stays masked; otherwise re-enabled.

namespace {

constexpr u32 kTmrCmpIrq = 1u << 11, kTmrOvflIrq = 1u << 12;
constexpr u8 kTimerIrq[6] = {4, 5, 6, 0xE, 0xF, 0x10};

u32 timer_mode_addr(u32 idx) { return 0xA0000000u | (timer::base(idx) + 4u); }

void timer_step(IopHle& h, Site site) {
    Frame& f = top_frame(h);
    const u32 idx = f.cursor;
    HwTimerRun& t = h.k.timer_run[idx];
    const u32 ctrl = f.aux & 0xFFFFu;
    u32 phase = (f.aux >> 16) & 3u;
    const u32 stop = f.aux >> 24;
    if (phase == 0) {
        phase = 1;
        f.aux = ctrl | (phase << 16) | (stop << 24);
        if ((ctrl & kTmrOvflIrq) && t.ovf_fn) {
            frame_call(h, t.ovf_fn, t.ovf_arg, 0, slot::kTimerHandler, site);
            return;
        }
    }
    if (phase == 1) {
        phase = 2;
        f.aux = ctrl | (phase << 16) | (stop << 24);
        if ((ctrl & kTmrCmpIrq) && t.up_fn) {
            frame_call(h, t.up_fn, t.up_arg, 0, slot::kTimerHandler, site);
            return;
        }
    }
    if (stop || t.mode == 0) {
        t.mode = 0;
        h.wr16(timer_mode_addr(idx), 0);
    } else {
        mask_on(h, f.line);
    }
    pop_frame(h, site);
}

void timer_returned(IopHle& h, u32 v0, Site site) {
    Frame& f = top_frame(h);
    const u32 idx = f.cursor;
    const u32 phase = (f.aux >> 16) & 3u;
    u32 stop = f.aux >> 24;
    if (phase == 1) {
        if (v0 == 0) stop |= 1u << 5;
    } else if (v0 == 0) {
        stop |= 1u << 4;
    } else {
        const u32 cmp = (timer_mode_addr(idx) - 4u) + 8u;
        if (idx < 3)
            h.wr16(cmp, static_cast<u16>(v0));
        else
            h.wr32(cmp, v0);
    }
    f.aux = (f.aux & 0x00FFFFFFu) | (stop << 24);
    timer_step(h, site);
}

void timer_irq(IopHle& h, u32 line, Site site) {
    u32 idx = 6;
    for (u32 i = 0; i < 6; ++i)
        if (kTimerIrq[i] == line) idx = i;
    if (idx == 6) return;
    const u32 ctrl = h.rd16(timer_mode_addr(idx));
    Frame* f = push_frame(h, fkind::Timer, site);
    if (!f) return;
    f->line = static_cast<u8>(line);
    f->cursor = static_cast<u16>(idx);
    f->aux = ctrl & 0xFFFFu;
    timer_step(h, site);
}

}  // namespace

bool frame_returned(IopHle& h, u32 ret_slot, Site site) {
    if (h.k.frame_depth == 0) {
        h.core_->fatal("IOP handler return with no interrupt frame");
        return true;
    }
    Frame& f = top_frame(h);
    const u32 v0 = h.core_->s.gpr[kV0];
    switch (ret_slot) {
        case slot::kIntrHandler:
            if (f.kind == fkind::Intr) {
                if (v0 != 0) mask_on(h, f.line);
                pop_frame(h, site);
                return true;
            }
            if (f.kind == fkind::Dma) {
                if (v0 == 0) dma_disable_channel(h, f.cursor);
                dma_walk(h, f.aux, site);
                return true;
            }
            break;
        case slot::kVblankHandler:
            if (f.kind == fkind::Vblank) {
                const u32 list = f.pad[0] & 1u;
                const u16 next = static_cast<u16>(f.aux);
                if (v0 == 0 && f.cursor < kcfg::kVblankItems && h.k.vblank[f.cursor].used)
                    vblank_unlink(h, list, f.cursor);
                vblank_walk(h, list, f.line, next, site);
                return true;
            }
            break;
        case slot::kTimerHandler:
            if (f.kind == fkind::Timer) {
                timer_returned(h, v0, site);
                return true;
            }
            break;
        case slot::kIopCallback:
            if (f.kind == fkind::Callback) return rint::cb_returned(h, site);
            break;
        case slot::kAlarmHandler:
            if (f.kind == fkind::Alarm) {
                alarm_frame_returned(h, f.cursor, v0);
                pop_frame(h, site);
                return true;
            }
            break;
        default: break;
    }
    h.core_->fatal("IOP handler return does not match the open interrupt frame");
    return true;
}

bool intr_dispatch(IopHle& h, Site site) {
    const u32 raw = h.intc_->stat() & h.intc_->mask();
    const u32 pending = raw & intc::VALID_MASK & h.k.dispatch_mask;
    if (raw & ~pending) {
        // Lines that can never be dispatched (garbage bits, DisableDispatchIntr)
        // would keep the INTC output high forever: mask them.
        LOG(iop_kernel, "masking undispatchable INTC lines %08x", raw & ~pending);
        h.intc_->set_mask(h.intc_->mask() & ~(raw & ~pending));
    }
    if (pending == 0) return true;
    const u32 line = static_cast<u32>(__builtin_ctz(pending));
    h.intc_->ack(line);
    h.intc_->set_mask(h.intc_->mask() & ~(1u << line));
    const IntrSlot& s = h.k.intr[line];
    switch (s.internal) {
        case ihle::VblankStart:
            if (h.k.vblank_count == 0) evf_set_internal(h, h.k.system_status_evf, 0x200);
            ++h.k.vblank_count;
            vblank_walk(h, 0, line, h.k.vblank_head[0], site);
            return true;
        case ihle::VblankEnd: vblank_walk(h, 1, line, h.k.vblank_head[1], site); return true;
        case ihle::Dma: dma_walk(h, 0, site); return true;
        case ihle::Timer: timer_irq(h, line, site); return true;
        default: break;
    }
    if ((s.handler & ~3u) == 0) {
        LOG(iop_kernel, "INTC line %u has no handler: left masked", line);
        return true;
    }
    Frame* f = push_frame(h, fkind::Intr, site);
    if (!f) return true;
    f->line = static_cast<u8>(line);
    frame_call(h, s.handler, s.arg, 0, slot::kIntrHandler, site);
    return true;
}

void intr_boot(IopHle& h) {
    h.k.dispatch_mask = 0xFFFFFFFFu;
    // intrman: the DMA dispatcher owns line 3.
    h.k.intr[intc::DMA].internal = ihle::Dma;
    h.k.intr[intc::DMA].mode = 1;
    // vblank module: an event flag, its two base handlers, lines 0/11.
    h.k.vblank_evf = static_cast<u32>(evf_create_internal(h, 2 /*EA_MULTI*/, 0));
    vblank_register(h, 0, 128, 0, 0, true);
    vblank_register(h, 1, 128, 0, 0, true);
    h.k.intr[intc::VBLANK].internal = ihle::VblankStart;
    h.k.intr[intc::VBLANK].mode = 1;
    h.k.intr[intc::EVBLANK].internal = ihle::VblankEnd;
    h.k.intr[intc::EVBLANK].mode = 1;
    if (h.intc_) h.intc_->set_mask((1u << intc::VBLANK) | (1u << intc::EVBLANK));
}

s32 vblank_register(IopHle& h, u32 list, s32 prio, u32 handler, u32 arg, bool native) {
    list &= 1;
    u16 free_item = kNoLink;
    for (u16 i = 0; i < kcfg::kVblankItems; ++i) {
        if (!h.k.vblank[i].used) {
            free_item = i;
            break;
        }
    }
    if (free_item == kNoLink) return ke::NO_MEMORY;
    u16& head = h.k.vblank_head[list];
    for (u16 i = head, g = 0; i != kNoLink && g < kcfg::kVblankItems; i = h.k.vblank[i].next, ++g)
        if (!native && !h.k.vblank[i].native && h.k.vblank[i].handler == handler) return ke::FOUND_HANDLER;
    VblankItem& n = h.k.vblank[free_item];
    kzero(n);
    n.used = 1;
    n.native = native ? 1 : 0;
    n.list = static_cast<u8>(list);
    n.prio = prio;
    n.handler = handler;
    n.arg = arg;
    // Before the first item of strictly larger priority value.
    u16 prev = kNoLink, i = head;
    for (u16 g = 0; i != kNoLink && g < kcfg::kVblankItems; ++g) {
        if (prio < h.k.vblank[i].prio) break;
        prev = i;
        i = h.k.vblank[i].next;
    }
    n.next = i;
    if (prev == kNoLink)
        head = free_item;
    else
        h.k.vblank[prev].next = free_item;
    return ke::OK;
}

s32 vblank_release(IopHle& h, u32 list, u32 handler) {
    list &= 1;
    for (u16 i = h.k.vblank_head[list], g = 0; i != kNoLink && g < kcfg::kVblankItems; i = h.k.vblank[i].next, ++g) {
        if (!h.k.vblank[i].native && h.k.vblank[i].handler == handler) {
            vblank_unlink(h, list, i);
            return ke::OK;
        }
    }
    return ke::NOTFOUND_HANDLER;
}

}  // namespace kint

// --- the intrman library ----------------------------------------------------------------------------------------------

bool IopHle::call_intrman(u16 ordn, Site site) {
    namespace o = ord::intrman;
    const u32 a0 = arg(0), a1 = arg(1);
    const s32 irq = static_cast<s32>(a0);
    switch (ordn) {
        case o::RegisterIntrHandler: {
            LOG(iop_kernel, "RegisterIntrHandler(%d, mode %u, fn %08x, arg %08x)", irq, a1, arg(2), arg(3));
            if (in_intr(*this)) return ret(ke::ILLEGAL_CONTEXT), true;
            const s32 idx = intr_index(irq);
            if (idx < 0) return ret(ke::ILLEGAL_INTRCODE), true;
            IntrSlot& s = k.intr[idx];
            if (slot_present(s)) return ret(ke::FOUND_HANDLER), true;
            const u32 handler = arg(2);
            const bool dma_line = irq >= IRQ_DMA_FIRST && irq <= IRQ_DMA_LAST;
            s.handler = dma_line ? handler : (handler | (a1 & 3u));
            s.mode = static_cast<u8>(a1 & 3u);
            s.arg = arg(3);
            s.internal = ihle::None;
            ret(ke::OK);
            return true;
        }
        case o::ReleaseIntrHandler: {
            if (in_intr(*this)) return ret(ke::ILLEGAL_CONTEXT), true;
            const s32 idx = intr_index(irq);
            if (idx < 0) return ret(ke::ILLEGAL_INTRCODE), true;
            IntrSlot& s = k.intr[idx];
            if (!slot_present(s)) return ret(ke::NOTFOUND_HANDLER), true;
            kzero(s);
            ret(ke::OK);
            return true;
        }
        case o::EnableIntr: {
            const u32 i = a0 & 0xFFu;
            const u32 sel = (a0 >> 8) & 0xFFu;
            LOG(iop_kernel, "EnableIntr(%u, sel %u)", i, sel);
            if (i < static_cast<u32>(IRQ_DMA_FIRST)) {
                intc_->set_mask(intc_->mask() | (1u << i));
            } else if (i <= static_cast<u32>(IRQ_DMA_LAST1)) {
                const u32 b = 1u << (i - 32);
                wr_dicr(*this, (rd_dicr(*this) & ~b & 0xFFFFFFu) | ((sel & 1) ? b : 0u) | (1u << (i - 32 + 16)) |
                                   dma::dicr::MASTER_ENABLE);
                wr_dicr2(*this, (rd_dicr2(*this) & ~b & 0xFFFFFFu) | ((sel & 2) ? b : 0u));
                intc_->set_mask(intc_->mask() | (1u << intc::DMA));
            } else if (i >= static_cast<u32>(IRQ_DMA2_FIRST) && i <= static_cast<u32>(IRQ_DMA_LAST)) {
                wr_dicr2(*this, (rd_dicr2(*this) & ~(1u << (i - 40 + 7)) & 0xFFFFFFu) | ((sel & 2) ? (1u << (i - 33)) : 0u) |
                                    (1u << (i - 40 + 16)));
                wr_dicr(*this, (rd_dicr(*this) & 0x7FFFFFu) | dma::dicr::MASTER_ENABLE);
                intc_->set_mask(intc_->mask() | (1u << intc::DMA));
            } else {
                return ret(ke::ILLEGAL_INTRCODE), true;
            }
            ret(ke::OK);
            return true;
        }
        case o::DisableIntr: {
            const u32 i = a0 & 0xFFu;
            LOG(iop_kernel, "DisableIntr(%u)", i);
            s32 res = ke::INTRDISABLE;
            s32 rc = ke::OK;
            if (i < static_cast<u32>(IRQ_DMA_FIRST)) {
                const u32 m = intc_->mask();
                intc_->set_mask(m & ~(1u << i));
                if (m & (1u << i))
                    res = static_cast<s32>(i);
                else
                    rc = ke::INTRDISABLE;
            } else if (i <= static_cast<u32>(IRQ_DMA_LAST1)) {
                const u32 d = rd_dicr(*this) & 0xFFFFFFu;
                if (d & (1u << (i - 16))) {
                    res = static_cast<s32>(i);
                    if ((d >> (i - 32)) & 1u) res |= 0x100;
                    if (rd_dicr2(*this) & (1u << (i - 32))) res |= 0x200;
                    wr_dicr(*this, d & ~(1u << (i - 16)));
                } else {
                    rc = ke::INTRDISABLE;
                }
            } else if (i >= static_cast<u32>(IRQ_DMA2_FIRST) && i <= static_cast<u32>(IRQ_DMA_LAST)) {
                const u32 d = rd_dicr2(*this) & 0xFFFFFFu;
                if (d & (1u << (i - 24))) {
                    res = static_cast<s32>(i);
                    if ((d >> (i - 33)) & 1u) res |= 0x200;
                    wr_dicr2(*this, d & ~(1u << (i - 24)));
                } else {
                    rc = ke::INTRDISABLE;
                }
            } else {
                rc = ke::ILLEGAL_INTRCODE;
            }
            if (a1) wr32(a1, static_cast<u32>(res));
            ret(rc);
            return true;
        }
        case o::CpuDisableIntr:
        case o::CpuGetICTRL: {
            // I_CTRL reads clear it: reading is disabling.
            const u32 old = intc_->ctrl();
            intc_->set_ctrl(0);
            if (ordn == o::CpuGetICTRL) return ret(static_cast<s32>(old)), true;
            ret(old == 0 ? ke::CPUDI : ke::OK);
            return true;
        }
        case o::CpuEnableIntr:
        case o::CpuEnableICTRL:
            intc_->set_ctrl(1);
            ret(ke::OK);
            return true;
        case o::CpuSuspendIntr:
        case o::CpuSuspendIntr_2: {
            const u32 old = intc_->ctrl();
            intc_->set_ctrl(0);
            if (a0) wr32(a0, old);
            ret(old == 0 ? ke::CPUDI : ke::OK);
            return true;
        }
        case o::CpuResumeIntr:
        case o::CpuResumeIntr_2:
            intc_->set_ctrl(a0);
            ret(ke::OK);
            return true;
        case o::CpuInvokeInKmode: {
            // fn(a1, a2, a3) in the calling thread; returns fn's result.
            if (in_intr(*this) || k.current == 0) return false;
            const u32 args[4] = {a1, arg(2), arg(3), 0};
            ret(0);
            thread_guest_call(current_thread(), a0, args, kContInvoke, 0, slot::kGuestCall, site);
            return true;
        }
        case o::DisableDispatchIntr:
        case o::EnableDispatchIntr: {
            const u32 i = a0 & 0xFFu;
            if (i < static_cast<u32>(IRQ_DMA_FIRST)) {
                if (ordn == o::EnableDispatchIntr)
                    k.dispatch_mask |= 1u << i;
                else
                    k.dispatch_mask &= ~(1u << i);
            } else {
                // DMA sub-lines: ps2sdk's masked_icr words; not modelled.
                STUB("iop.intrman", "Enable/DisableDispatchIntr for a DMA sub-line");
            }
            ret(ke::OK);
            return true;
        }
        case o::QueryIntrContext: ret(in_intr(*this) ? 1 : 0); return true;
        case o::QueryIntrStack: ret((a0 > kIntrStackBottom && a0 <= kIntrStackTop + 0x10u) ? 1 : 0); return true;
        case o::intrman_set_dmac2_interrupt_handler_mask:
            k.dmac2_handler_mask = a0;
            ret(0);
            return true;
        default:
            (void)IRQ_DMA_BERR;
            return false;  // internal data, syscall entry points, iCatchMultiIntr, ctx-switch callbacks
    }
}

}  // namespace ps2::iop::hle
