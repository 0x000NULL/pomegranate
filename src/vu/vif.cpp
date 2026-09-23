// VIF0 / VIF1 (lane D, M4). Sources: ps2tek "VIF I/O Registers", "VIF
// Commands", "VIF UNPACK"; the contract is vif.h's top comment.
//
// Decoder model. The stream is a sequence of 32-bit words arriving as
// quadwords (DMA or FIFO). push() walks the words of each offered quadword;
// a quadword counts as accepted only once all four of its words have been
// consumed. When the VIF stalls part-way through a quadword, push() returns
// the whole quadwords consumed so far and remembers the word position, so
// the DMAC's retry (which re-offers that same quadword) resumes at the
// right word.
//
// Decoder state lives in the header's existing fields (no header change at
// M4; see the lane D report):
//   cmd_         bits 7..0  VIFcode bits 31..24 (I bit + CMD) of the
//                           command whose data is still arriving
//                bit 8      ACTIVE: that command is waiting for data
//                bits 10..9 word position inside the quadword being offered
//                bit 11     IPEND: an I-bit command completed; the next
//                           non-MARK command stalls (VIS)
//                bit 12     STOPPEND: FBRST.STP arrived mid-command; stall
//                           (VSS) once it completes
//   words_left_  data words still expected (DIRECT/DIRECTHL: quadwords)
//   subpos_      STROW/STCOL register index, MPG micro-memory word index
//   stalled_     mirror of "the VIF refuses data" (VSS/VFS/VIS/ER1 stall)
//
// Choices (TODO(verify)):
//   * DIRECT/DIRECTHL data starts at the next quadword boundary: the rest
//     of the VIFcode's quadword is skipped as padding. MPG data starts at
//     the next 64-bit boundary (one padding word skipped when needed).
//     Well-formed streams place these VIFcodes so no padding is needed.
//   * UNPACK length: num = NUM (0 = 256) vectors written; with WL <= CL all
//     of them come from the stream, with WL > CL (filling) only
//     CL * (num / WL) + min(num % WL, CL) do. Each input vector is vn
//     components of 32/16/8 bits (V4-5: one 16-bit value), and the total is
//     rounded up to whole 32-bit words.
//   * ERR.MII masks both the I-bit interrupt and its stall (ps2tek: "Disable
//     interrupt bit stalls and interrupts").
//   * The I-bit stall applies to the next VIFcode that is not MARK; a MARK
//     executes and the stall stays pending.
//   * VIF1-only commands (OFFSET, BASE, MSKPATH3, FLUSH, FLUSHA, MSCALF,
//     DIRECT, DIRECTHL) are invalid on VIF0 (ER1).
//   * An invalid command is consumed as a one-word command; ER1 is set and
//     the VIF stalls unless ERR.ME1 (counted as Cat::unmapped).
//   * MSCAL/MSCALF/MSCNT: ITOP = ITOPS; VIF1 also TOP = TOPS, DBF flips and
//     TOPS = BASE (+ OFST when DBF = 1). No VU runs at M4 (STUB).
//   * A FIFO write the VIF cannot take (stalled) is dropped and counted: the
//     FIFO itself is not modelled (FQC reads 0).
#include "vu/vif.h"

#include <algorithm>

#include "common/counters.h"
#include "common/log.h"
#include "common/memory.h"
#include "common/savestate.h"
#include "ee/ee_intc.h"
#include "ee/ee_regs.h"
#include "gs/gif.h"

namespace ps2::vu {

namespace V = ::ps2::ee::vif;
namespace C = ::ps2::ee::vif::cmd;

namespace {

constexpr u32 kCmdByte = 0xFFu;
constexpr u32 kActive = 1u << 8;
constexpr unsigned kWposShift = 9;
constexpr u32 kWposMask = 3u << kWposShift;
constexpr u32 kIPend = 1u << 11;
constexpr u32 kStopPend = 1u << 12;

constexpr u32 kStallBits = V::stat::VSS | V::stat::VFS | V::stat::VIS;
constexpr u32 kRegMask10 = 0x3FFu;

bool vif1_only(u32 c) {
    switch (c) {
        case C::OFFSET:
        case C::BASE:
        case C::MSKPATH3:
        case C::FLUSH:
        case C::FLUSHA:
        case C::MSCALF:
        case C::DIRECT:
        case C::DIRECTHL: return true;
        default: return false;
    }
}

bool valid_cmd(u32 c) {
    switch (c) {
        case C::NOP:
        case C::STCYCL:
        case C::OFFSET:
        case C::BASE:
        case C::ITOP:
        case C::STMOD:
        case C::MSKPATH3:
        case C::MARK:
        case C::FLUSHE:
        case C::FLUSH:
        case C::FLUSHA:
        case C::MSCAL:
        case C::MSCALF:
        case C::MSCNT:
        case C::STMASK:
        case C::STROW:
        case C::STCOL:
        case C::MPG:
        case C::DIRECT:
        case C::DIRECTHL: return true;
        default: break;
    }
    if ((c & C::UNPACK_RANGE_MASK) == C::UNPACK_RANGE_MASK) {
        const u32 vn = (c >> 2) & 3u, vl = c & 3u;
        return vl != 3u || vn == 3u;  // only V4-5 uses vl = 3
    }
    return false;
}

/// Words of stream data an UNPACK with this VIFcode consumes (see the file
/// comment; TODO(verify) the WL > CL formula).
u32 unpack_words(u32 code, u32 cycle) {
    const u32 c = (code >> 24) & 0x7Fu;
    const u32 vn = ((c >> 2) & 3u) + 1u;
    const u32 vl = c & 3u;
    u32 num = (code >> 16) & 0xFFu;
    if (num == 0) num = 256;
    const u32 cl = cycle & 0xFFu, wl = (cycle >> 8) & 0xFFu;
    u32 n_in = num;
    if (wl > cl) n_in = cl * (num / wl) + std::min(num % wl, cl);
    const u32 bits_per_vec = vl == 3u ? 16u : vn * (32u >> vl);
    return (n_in * bits_per_vec + 31u) / 32u;
}

}  // namespace

Vif::Vif(unsigned n, EeMemory& mem, ee::Intc& intc, gs::Gif* gif) : n_(n), mem_(mem), intc_(intc), gif_(gif) {}

// M5 step 0: interface only (lane F implements the waits these resume).
void Vif::vu_ended() { (void)vu_; }
void Vif::gif_path_free() { (void)dmac_; }

void Vif::reset() {
    stat_ = err_ = mark_ = cycle_ = mode_ = num_ = mask_ = code_ = 0;
    itops_ = itop_ = base_ = ofst_ = tops_ = top_ = 0;
    for (u32& r : row_) r = 0;
    for (u32& c : col_) c = 0;
    cmd_ = words_left_ = subpos_ = 0;
    stalled_ = false;
}

namespace {

/// Stall state from STAT/ERR (+ the header's stalled_ mirror).
bool is_stalled(u32 stat, u32 err) {
    if (stat & kStallBits) return true;
    return (stat & V::stat::ER1) && !(err & V::err::ME1);
}

}  // namespace

size_t Vif::push(std::span<const u128> qw) {
    size_t i = 0;
    const bool vif1 = n_ != 0;
    u8* micro = vif1 ? mem_.vu1_micro : mem_.vu0_micro;
    const u32 micro_words = (vif1 ? EeMemory::kVu1MicroSize : EeMemory::kVu0MicroSize) / 4u;

    auto wpos = [&]() { return (cmd_ & kWposMask) >> kWposShift; };
    auto set_wpos = [&](u32 w) { cmd_ = (cmd_ & ~kWposMask) | ((w & 3u) << kWposShift); };
    // Advance one word; returns true when the quadword was completed.
    auto next_word = [&]() {
        const u32 w = wpos() + 1u;
        if (w == 4u) {
            set_wpos(0);
            ++i;
            return true;
        }
        set_wpos(w);
        return false;
    };
    auto skip_to_qw = [&]() {
        if (wpos() != 0) {
            set_wpos(0);
            ++i;
        }
    };

    // A command finished (its VIFcode and all of its data): I bit, STOP.
    auto complete = [&]() {
        const bool ibit = (cmd_ & 0x80u) != 0;
        cmd_ &= ~(kActive | kCmdByte);
        words_left_ = 0;
        subpos_ = 0;
        if (ibit && !(err_ & V::err::MII)) {
            stat_ |= V::stat::INT;
            cmd_ |= kIPend;
            intc_.raise(vif1 ? ee::intc::VIF1 : ee::intc::VIF0);
            LOG(vif, "%s: I-bit interrupt (CODE %08x)", name(), code_);
        }
        if (cmd_ & kStopPend) {
            cmd_ &= ~kStopPend;
            stat_ |= V::stat::VSS;
        }
    };

    while (i < qw.size()) {
        if (is_stalled(stat_, err_)) break;
        const u128& q = qw[i];

        if (cmd_ & kActive) {
            const u32 c = cmd_ & 0x7Fu;
            if (c == C::DIRECT || c == C::DIRECTHL) {
                // Whole quadwords to PATH2 (wpos is 0: the VIFcode skipped its padding).
                const size_t n = std::min<size_t>(words_left_, qw.size() - i);
                const size_t acc = gif_ ? std::min(gif_->push(2, qw.subspan(i, n)), n) : n;
                i += acc;
                words_left_ -= static_cast<u32>(acc);
                if (words_left_ == 0) {
                    stat_ &= ~V::stat::VGW;
                    complete();
                    continue;
                }
                if (acc < n) {
                    stat_ |= V::stat::VGW;  // the GIF refused: retry later
                    break;
                }
                stat_ &= ~V::stat::VGW;
                continue;
            }
            const u32 w = q.w[wpos()];
            switch (c) {
                case C::STMASK: mask_ = w; break;
                case C::STROW: row_[subpos_++ & 3u] = w; break;
                case C::STCOL: col_[subpos_++ & 3u] = w; break;
                case C::MPG: {
                    const u32 idx = subpos_++ % micro_words;
                    for (unsigned b = 0; b < 4; ++b) micro[idx * 4u + b] = static_cast<u8>(w >> (8u * b));
                    num_ = ((words_left_ - 1u) / 2u) & 0xFFu;
                    break;
                }
                default: break;  // UNPACK: data consumed (M5 decompresses it)
            }
            --words_left_;
            next_word();
            if (words_left_ == 0) {
                if ((c & C::UNPACK_RANGE_MASK) == C::UNPACK_RANGE_MASK) num_ = 0;
                complete();
            }
            continue;
        }

        // Decode a VIFcode.
        const u32 code = q.w[wpos()];
        const u32 c = (code >> 24) & 0x7Fu;
        if ((cmd_ & kIPend) && c != C::MARK) {
            stat_ |= V::stat::VIS;  // stall on this command until FBRST.STC
            break;
        }
        code_ = code;
        const u32 imm = code & 0xFFFFu;
        const u32 num = (code >> 16) & 0xFFu;
        next_word();
        cmd_ = (cmd_ & ~kCmdByte) | (code >> 24);
        if (!valid_cmd(c) || (!vif1 && vif1_only(c))) {
            stat_ |= V::stat::ER1;
            g_counters.bump(Cat::unmapped, V::base(n_) + V::CODE, "vif: invalid VIFcode");
            LOG_ONCE(vif, "%s: invalid VIFcode %08x", name(), code);
            complete();
            continue;
        }
        u32 data = 0;  // words (DIRECT: quadwords) of data that follow
        switch (c) {
            case C::NOP: break;
            case C::STCYCL: cycle_ = imm; break;
            case C::OFFSET:
                ofst_ = imm & kRegMask10;
                stat_ &= ~V::stat::DBF;
                tops_ = base_;
                break;
            case C::BASE: base_ = imm & kRegMask10; break;
            case C::ITOP: itops_ = imm & kRegMask10; break;
            case C::STMOD: mode_ = imm & 3u; break;
            case C::MSKPATH3:
                if (gif_) gif_->set_path3_vif_mask((imm & 0x8000u) != 0);
                break;
            case C::MARK:
                mark_ = imm;
                stat_ |= V::stat::MRK;
                break;
            case C::FLUSHE:
            case C::FLUSH:
            case C::FLUSHA: break;  // no VU runs and the GIF is synchronous at M4
            case C::MSCAL:
            case C::MSCALF:
            case C::MSCNT:
                STUB("vif", "MSCAL/MSCALF/MSCNT: no VU microprogram runs (M5)");
                itop_ = itops_;
                if (vif1) {
                    top_ = tops_;
                    stat_ ^= V::stat::DBF;
                    tops_ = (stat_ & V::stat::DBF) ? ((base_ + ofst_) & kRegMask10) : base_;
                }
                break;
            case C::STMASK: data = 1; break;
            case C::STROW:
            case C::STCOL: data = 4; break;
            case C::MPG:
                data = (num ? num : 256u) * 2u;
                subpos_ = imm * 2u;  // IMM*8 bytes = IMM*2 words
                num_ = num;
                if (wpos() & 1u) next_word();  // 64-bit alignment padding (TODO(verify))
                break;
            case C::DIRECT:
            case C::DIRECTHL:
                data = imm ? imm : 65536u;
                skip_to_qw();  // quadword alignment padding (TODO(verify))
                break;
            default:  // UNPACK
                STUB("vif", "UNPACK data consumed, not decompressed (M5)");
                data = unpack_words(code, cycle_);
                num_ = num;
                break;
        }
        if (data == 0) {
            complete();
            continue;
        }
        words_left_ = data;
        subpos_ = (c == C::MPG) ? subpos_ : 0u;
        cmd_ |= kActive;
    }

    stat_ = (stat_ & ~V::stat::VPS_MASK) | ((cmd_ & kActive) ? 1u : 0u);
    stalled_ = is_stalled(stat_, err_);
    return i;
}

u32 Vif::read32(u32 addr) {
    const u32 off = addr - V::base(n_);
    if (off & 0xCu) return 0;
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
    if (off & 0xCu) return;
    switch (off & ~0xFu) {
        case V::FBRST:
            if (value & V::fbrst::RST) {
                const u32 keep_err = err_;
                reset();
                err_ = keep_err;
                LOG(vif, "%s: reset", name());
            }
            if (value & V::fbrst::FBK) stat_ |= V::stat::VFS;
            if (value & V::fbrst::STP) {
                if (cmd_ & kActive)
                    cmd_ |= kStopPend;  // stall once the current command completes
                else
                    stat_ |= V::stat::VSS;
            }
            if (value & V::fbrst::STC) {
                stat_ &= ~(V::stat::VSS | V::stat::VFS | V::stat::VIS | V::stat::INT | V::stat::ER0 | V::stat::ER1);
                cmd_ &= ~(kIPend | kStopPend);
            }
            stalled_ = is_stalled(stat_, err_);
            return;
        case V::ERR:
            err_ = value & 7u;
            stalled_ = is_stalled(stat_, err_);
            return;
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
        if (push(std::span<const u128>(&v, 1)) == 0) {
            // The VIF could not finish this quadword (stalled): the FIFO is
            // not modelled, so what was not consumed is lost. Counted.
            g_counters.bump(Cat::unmapped, fifo, "vif: FIFO write while stalled (dropped)");
            LOG_ONCE(vif, "%s: FIFO write while stalled: dropped", name());
            cmd_ &= ~kWposMask;  // the next FIFO quadword starts at word 0
        }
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
    s.value(cmd_);  // decoder word (see the file comment)
    s.value(words_left_);
    s.value(subpos_);
    u8 st = stalled_ ? 1 : 0;
    s.value(st);
    if (s.loading()) stalled_ = st != 0;
    s.section_end();
}

}  // namespace ps2::vu
