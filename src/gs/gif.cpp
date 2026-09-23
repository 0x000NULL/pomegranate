// GIF (lane G). Step 0: accepts and discards every packet (counted STUB);
// registers read back.
#include "gs/gif.h"

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_regs.h"
#include "gs/gs.h"

namespace ps2::gs {

namespace GI = ::ps2::ee::gif;

Gif::Gif(Gs& gs) : gs_(gs), path3_(*this) {}

void Gif::reset() {
    for (PathState& p : path_) p = PathState{};
    owner_ = 0;
    ctrl_ = mode_ = 0;
    vif_m3p_ = false;
}

size_t Gif::push(unsigned path, std::span<const u128> qw) {
    (void)path;
    (void)gs_;
    STUB("gif", "packet discarded (lane G)");
    return qw.size();
}

void Gif::set_path3_vif_mask(bool masked) { vif_m3p_ = masked; }

bool Gif::idle() const { return owner_ == 0; }

u32 Gif::read32(u32 addr) {
    switch (addr & ~0xFu) {
        case GI::STAT: {
            u32 v = 0;
            if (mode_ & GI::mode::M3R) v |= GI::stat::M3R;
            if (vif_m3p_) v |= GI::stat::M3P;
            if (mode_ & GI::mode::IMT) v |= GI::stat::IMT;
            if (ctrl_ & GI::ctrl::PSE) v |= GI::stat::PSE;
            return v;
        }
        case GI::CTRL:
        case GI::MODE:
            return 0;  // write-only
        default: return 0;
    }
}

void Gif::write32(u32 addr, u32 value) {
    switch (addr & ~0xFu) {
        case GI::CTRL:
            if (value & GI::ctrl::RST) {
                for (PathState& p : path_) p = PathState{};
                owner_ = 0;
            }
            ctrl_ = value & GI::ctrl::PSE;
            return;
        case GI::MODE: mode_ = value & (GI::mode::M3R | GI::mode::IMT); return;
        default: IoDevice::unimpl_write(addr, value); return;
    }
}

void Gif::write128(u32 addr, const u128& v) {
    if ((addr & ~0xFu) == GI::FIFO) {
        push(3, std::span<const u128>(&v, 1));
        return;
    }
    IoDevice::write128(addr, v);
}

void Gif::serialize(Stream& s) {
    if (!s.section_begin("GIF ", 1)) return;
    for (PathState& p : path_) {
        u8 f = static_cast<u8>((p.in_packet ? 1 : 0) | (p.tag_pending ? 2 : 0) | (p.reglist_half ? 4 : 0) |
                               (p.waiting ? 8 : 0));
        s.value(f);
        s.value(p.tag_lo);
        s.value(p.tag_hi);
        s.value(p.nloop);
        s.value(p.reg);
        if (s.loading()) {
            p.in_packet = (f & 1) != 0;
            p.tag_pending = (f & 2) != 0;
            p.reglist_half = (f & 4) != 0;
            p.waiting = (f & 8) != 0;
        }
    }
    s.value(owner_);
    s.value(ctrl_);
    s.value(mode_);
    u8 m = vif_m3p_ ? 1 : 0;
    s.value(m);
    if (s.loading()) {
        vif_m3p_ = m != 0;
        if (owner_ > 3) owner_ = 0;
    }
    s.section_end();
}

}  // namespace ps2::gs
