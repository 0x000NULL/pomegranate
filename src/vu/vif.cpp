// VIF0 / VIF1 (lane D). Step 0: registers store and read back; the
// VIFcode stream is accepted and discarded (counted STUB).
#include "vu/vif.h"

#include "common/counters.h"
#include "common/log.h"
#include "common/memory.h"
#include "common/savestate.h"
#include "ee/ee_intc.h"
#include "ee/ee_regs.h"
#include "gs/gif.h"

namespace ps2::vu {

namespace V = ::ps2::ee::vif;

Vif::Vif(unsigned n, EeMemory& mem, ee::Intc& intc, gs::Gif* gif) : n_(n), mem_(mem), intc_(intc), gif_(gif) {}

void Vif::reset() {
    stat_ = err_ = mark_ = cycle_ = mode_ = num_ = mask_ = code_ = 0;
    itops_ = itop_ = base_ = ofst_ = tops_ = top_ = 0;
    for (u32& r : row_) r = 0;
    for (u32& c : col_) c = 0;
    cmd_ = words_left_ = subpos_ = 0;
    stalled_ = false;
}

size_t Vif::push(std::span<const u128> qw) {
    (void)mem_;
    (void)intc_;
    (void)gif_;
    STUB("vif", "VIFcode stream discarded (lane D)");
    return qw.size();
}

u32 Vif::read32(u32 addr) {
    const u32 off = addr - V::base(n_);
    switch (off & ~0xFu) {
        case V::STAT: return stat_;
        case V::ERR: return err_;
        case V::MARK: return mark_;
        case V::CYCLE: return cycle_;
        case V::MODE: return mode_;
        case V::NUM: return num_;
        case V::MASK: return mask_;
        case V::CODE: return code_;
        case V::ITOPS: return itops_;
        case V::ITOP: return itop_;
        case V::BASE_REG: return base_;
        case V::OFST: return ofst_;
        case V::TOPS: return tops_;
        case V::TOP: return top_;
        default: break;
    }
    if (off >= V::R0 && off < V::R0 + 0x40) return row_[(off - V::R0) >> 4];
    if (off >= V::C0 && off < V::C0 + 0x40) return col_[(off - V::C0) >> 4];
    return 0;
}

void Vif::write32(u32 addr, u32 value) {
    const u32 off = addr - V::base(n_);
    switch (off & ~0xFu) {
        case V::FBRST:
            if (value & V::fbrst::RST) {
                const u32 keep_err = err_;
                reset();
                err_ = keep_err;
            }
            return;
        case V::ERR: err_ = value & 7u; return;
        case V::MARK:
            mark_ = value & 0xFFFFu;
            stat_ &= ~V::stat::MRK;
            return;
        default: return;  // other registers are read-only from the EE
    }
}

void Vif::write128(u32 addr, const u128& v) {
    const u32 fifo = n_ ? V::VIF1_FIFO : V::VIF0_FIFO;
    if ((addr & ~0xFu) == fifo) {
        push(std::span<const u128>(&v, 1));
        return;
    }
    IoDevice::write128(addr, v);
}

void Vif::serialize(Stream& s) {
    if (!s.section_begin(n_ ? "VIF1" : "VIF0", 1)) return;
    s.value(stat_);
    s.value(err_);
    s.value(mark_);
    s.value(cycle_);
    s.value(mode_);
    s.value(num_);
    s.value(mask_);
    s.value(code_);
    s.value(itops_);
    s.value(itop_);
    s.value(base_);
    s.value(ofst_);
    s.value(tops_);
    s.value(top_);
    for (u32& r : row_) s.value(r);
    for (u32& c : col_) s.value(c);
    s.value(cmd_);
    s.value(words_left_);
    s.value(subpos_);
    u8 st = stalled_ ? 1 : 0;
    s.value(st);
    if (s.loading()) stalled_ = st != 0;
    s.section_end();
}

}  // namespace ps2::vu
