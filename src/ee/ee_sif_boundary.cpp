#include "ee/ee_sif_boundary.h"

#include "common/savestate.h"
#include "ee/ee_regs.h"

namespace ps2::ee {

SifBoundary::SifBoundary(SifSink sink) : sink_(sink) {}

void SifBoundary::reset() {
    hit_ = false;
    first_write_ = false;
    first_addr_ = 0;
}

const char* SifBoundary::register_name(u32 addr) {
    switch (addr & ~0xFu) {
        case sif::MSCOM: return "SIF_MSCOM";
        case sif::SMCOM: return "SIF_SMCOM";
        case sif::MSFLG: return "SIF_MSFLG";
        case sif::SMFLG: return "SIF_SMFLG";
        case sif::CTRL: return "SIF_CTRL";
        case sif::BD6: return "SIF_BD6";
        default: return "SIF+";
    }
}

void SifBoundary::note(u32 addr, bool write) {
    if (hit_) return;
    hit_ = true;
    first_write_ = write;
    first_addr_ = addr;
    if (sink_.fn) sink_.fn(sink_.self, addr, write);
}

u32 SifBoundary::read32(u32 addr) {
    // Counted like an unrouted block (Cat::unmapped keyed by the register)
    // so --stop-on-unimpl and the ranked table behave as before the route.
    const u32 v = unimpl_read(addr);
    note(addr, false);
    return v;
}

void SifBoundary::write32(u32 addr, u32 v) {
    unimpl_write(addr, v);
    note(addr, true);
}

void SifBoundary::serialize(Stream& s) {
    if (!s.section_begin("SIFB", 1)) return;
    u8 hit = hit_ ? 1 : 0;
    u8 write = first_write_ ? 1 : 0;
    s.value(hit);
    s.value(write);
    s.value(first_addr_);
    if (s.loading()) {
        hit_ = hit != 0;
        first_write_ = write != 0;
    }
    s.section_end();
}

}  // namespace ps2::ee
