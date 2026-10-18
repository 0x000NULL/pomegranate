#include "ee/ee_intc.h"

#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_regs.h"

namespace ps2::ee {

namespace {
constexpr u32 line_bit(unsigned line) { return line < 32 ? (1u << line) & intc::VALID_MASK : 0u; }
}  // namespace

Intc::Intc(IrqLine int0) : line_(int0) {}

void Intc::reset() {
    stat_ = 0;
    mask_ = 0;
    diag_.clear();
    recompute();
}

void Intc::recompute() {
    const bool level = int0_level();
    if (level != level_) {
        level_ = level;
        line_.set(level);
    }
}

void Intc::sync() {
    level_ = int0_level();
    line_.set(level_);
}

void Intc::raise(unsigned line) {
    const u32 bit = line_bit(line);
    if (!bit) return;
    if (defer_) {
        defer_->schedule(EventKind::IntcRaise, defer_->now(), line);
        return;
    }
    LOG(intc, "raise line %u (stat %04x -> %04x, mask %04x)", line, stat_, stat_ | bit, mask_);
    stat_ |= bit;
    diag_.on_raise(line);
    recompute();
}

void Intc::ack(unsigned line) {
    diag_.on_ack(stat_ & line_bit(line));
    stat_ &= ~line_bit(line);
    recompute();
}

void Intc::enable(unsigned line) {
    const u32 bit = line_bit(line);
    if (!bit) return;
    LOG(intc, "enable line %u (mask %04x -> %04x)", line, mask_, mask_ | bit);
    mask_ |= bit;
    recompute();
}

void Intc::disable(unsigned line) {
    const u32 bit = line_bit(line);
    if (!bit) return;
    LOG(intc, "disable line %u (mask %04x -> %04x)", line, mask_, mask_ & ~bit);
    mask_ &= ~bit;
    recompute();
}

bool Intc::enabled(unsigned line) const { return (mask_ & line_bit(line)) != 0; }
bool Intc::pending(unsigned line) const { return (stat_ & line_bit(line)) != 0; }

u32 Intc::read32(u32 addr) {
    const u32 reg = addr & ~0xFu;
    if (addr & 0xCu) return 0;  // the +4/+8/+C words of a 32-bit register
    switch (reg) {
        case intc::I_STAT: return stat_;
        case intc::I_MASK: return mask_;
        default: return unimpl_read(addr);
    }
}

void Intc::write32(u32 addr, u32 v) {
    const u32 reg = addr & ~0xFu;
    if (addr & 0xCu) return;
    switch (reg) {
        case intc::I_STAT:
            // Write 1 to clear (acknowledge).
            diag_.on_ack(stat_ & v & intc::VALID_MASK);
            stat_ &= ~(v & intc::VALID_MASK);
            recompute();
            return;
        case intc::I_MASK:
            // Write 1 to toggle (ps2tek "EE Interrupt Controller": "Mask: Write
            // INTC_MASK (0=No effect, 1=Reverse)").
            LOG(intc, "I_MASK write %04x: mask %04x -> %04x", v & intc::VALID_MASK, mask_,
                mask_ ^ (v & intc::VALID_MASK));
            mask_ ^= (v & intc::VALID_MASK);
            recompute();
            return;
        default:
            unimpl_write(addr, v);
            return;
    }
}

void Intc::serialize(Stream& s) {
    if (!s.section_begin("INTC", 1)) return;
    s.value(stat_);
    s.value(mask_);
    u8 level = level_ ? 1 : 0;
    s.value(level);
    if (s.loading()) {
        level_ = level != 0;
        stat_ &= intc::VALID_MASK;
        mask_ &= intc::VALID_MASK;
    }
    s.section_end();
}

}  // namespace ps2::ee
