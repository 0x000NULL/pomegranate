#include "iop/iop_intc.h"

#include "common/log.h"
#include "common/savestate.h"
#include "iop/iop_regs.h"

namespace ps2::iop {

IopIntc::IopIntc(CoreLine out) : out_(out) {}

void IopIntc::reset() {
    stat_ = 0;
    mask_ = 0;
    ctrl_ = 1;
    level_ = false;
    diag_.clear();
    out_.set(false);
}

void IopIntc::raise(unsigned line) {
    if (line >= 32) return;
    LOG(intc, "iop intc raise line %u", line);
    stat_ |= 1u << line;
    diag_.on_raise(line);
    recompute();
}

void IopIntc::ack(unsigned line) {
    if (line >= 32) return;
    diag_.on_ack(stat_ & (1u << line));
    stat_ &= ~(1u << line);
    recompute();
}

void IopIntc::set_mask(u32 m) {
    mask_ = m;
    recompute();
}

void IopIntc::set_ctrl(u32 c) {
    ctrl_ = c;
    recompute();
}

void IopIntc::sync() {
    level_ = level();
    out_.set(level_);
}

void IopIntc::recompute() {
    const bool l = level();
    if (l == level_) return;
    level_ = l;
    out_.set(l);
}

u32 IopIntc::read(u32 addr, unsigned bytes) {
    (void)bytes;
    switch (addr & ~3u) {
        case intc::I_STAT: return stat_;
        case intc::I_MASK: return mask_;
        case intc::I_CTRL: {
            // ps2tek: reading I_CTRL returns it and clears it.
            const u32 v = ctrl_;
            ctrl_ = 0;
            recompute();
            return v;
        }
        default: return 0;
    }
}

void IopIntc::write(u32 addr, unsigned bytes, u32 value) {
    (void)bytes;
    switch (addr & ~3u) {
        case intc::I_STAT:  // write 0 to acknowledge
            diag_.on_ack(stat_ & ~value);
            stat_ &= value;
            break;
        case intc::I_MASK: mask_ = value; break;
        case intc::I_CTRL: ctrl_ = value; break;
        default: return;
    }
    recompute();
}

void IopIntc::serialize(Stream& s) {
    if (s.section_begin("IINT", 1)) {
        s.value(stat_);
        s.value(mask_);
        s.value(ctrl_);
        s.section_end();
    }
}

}  // namespace ps2::iop
