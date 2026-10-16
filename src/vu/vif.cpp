// VIF0 / VIF1 (lane D at M4, lane F at M5). Sources: ps2tek "VIF I/O
// Registers", "VIF Commands", "VIF UNPACK"; hardware-recorded behaviour from
// ps2autotests dma/vif/{basic,intstall,stcycl,stmod,unpack}.expected. The
// contract is vif.h's top comment.
//
// Decoder model. The stream is a sequence of 32-bit words arriving as
// quadwords (DMA or FIFO). decode() walks the words of each offered
// quadword; a quadword counts as accepted only once all four of its words
// have been consumed. When the VIF stops part-way through a quadword, the
// whole quadwords consumed so far are returned and the word position is
// remembered, so the DMAC's retry (which re-offers that same quadword)
// resumes at the right word.
//
// Decoder state:
//   cmd_         bits 7..0  VIFcode bits 31..24 (I bit + CMD) of the
//                           command whose data is still arriving
//                bit 8      ACTIVE: that command is waiting for data
//                bits 10..9 word position inside the (first) quadword
//                bit 11     IPEND: an I-bit command completed; the next
//                           non-MARK command stalls (VIS)
//                bit 12     STOPPEND: FBRST.STP arrived mid-command; stall
//                           (VSS) once it completes
//                bit 13     HOLD: a VIFcode was read but not executed (the
//                           VIS stall, or a wait); STAT.VPS reads 2
//                bit 14     WAIT: the held VIFcode (code_) waits for the VU
//                           or the GIF
//   words_left_  data words still expected (DIRECT/DIRECTHL: quadwords)
//   subpos_      STROW/STCOL register index, MPG micro-memory word index
//   stalled_     mirror of "the VIF refuses data" (VSS/VFS/VIS/ER1 stall)
//   up_*         the UNPACK in progress (below)
//   fifo_        the FIFO (below)
//
// Waits (M5). MSCAL/MSCNT/MPG/FLUSHE wait while the VU runs (STAT.VEW);
// MSCALF/FLUSH also while VU1 has an XGKICK pending or PATH1/PATH2 is busy
// (VGW); FLUSHA while the VU runs (VEW) or the GIF is not idle (VGW);
// DIRECTHL while a PATH3 IMAGE transfer is active (VGW). A waiting VIFcode
// is read, CODE shows it, STAT.VPS reads 2, but it is not consumed: the
// decoder stops before it, push() returns the whole quadwords done, and the
// retry decodes it again. vu_ended() / gif_path_free() re-check the held
// VIFcode and, once it may run, drain the FIFO and kick the DMAC channel.
// UNPACK never waits for the VU (double buffering is the program's job).
//
// FIFO (ps2tek "VIF I/O Registers": STAT.FQC "Amount of quadwords in FIFO,
// max 8 for VIF0, 16 for VIF1"). ps2autotests intstall shows a VIF stalled
// on the I bit still lets a 3-quadword DMA transfer finish (no timeout,
// MADR advanced), so a stall that only an FBRST.STC write clears (VIS, VSS,
// VFS, ER1) lets the FIFO take up to 8 (VIF0) / 16 (VIF1) more quadwords;
// STC decodes them at once. M8 (lane T): a wait fills the FIFO the same way
// - a VIFcode held for the VU or the GIF (VEW/VGW), and a DIRECT/DIRECTHL
// whose data the GIF refuses - so DMA (or EE FIFO stores) keep flowing
// until the FIFO is full, and only then does the DMAC stall with STR set;
// vu_ended() / gif_path_free() decode the queue and kick the DMAC. STAT.FQC
// reads the queued quadwords during a wait; in an FBRST-cleared stall it
// reads 0 even with quadwords queued, which is what intstall.expected shows
// in exactly that state (TODO(verify): why the hardware reports 0 there).
// Decoding itself is modelled as instantaneous (TODO(verify): per-VIFcode
// and UNPACK cycle costs), so the FIFO holds data only while the VIF waits
// or stalls. C2: but while the VU runs, an UNPACK first brings it up to
// the time each quadword reaches the VIF at bus pace (set_catch_up), so a
// program started by an MSCAL reads its data before the UNPACK behind the
// MSCAL overwrites it (Ratchet: Deadlocked's and Going Commando's sprite
// program loads its constants at its start while the next batch unpacks
// over them; TODO(verify): the VIF's real UNPACK pace, here one quadword
// per DMA quadword time). A FIFO write (write128) with the FIFO full is
// dropped and counted.
//
// UNPACK. IMM bits 9..0 are the quadword address, bit 14 USN (zero- instead
// of sign-extension of 8/16-bit components), bit 15 FLG (VIF1: + TOPS);
// addresses wrap at the VU data size (VU0 256 quadwords, VU1 1024:
// stcycl.expected's CL 253..255 rows show VIF0 wrapping). NUM 0 = 256
// vectors written. CYCLE: WL 0 acts as 256 (unpack.expected's STCYCL(1, 0)
// fills 256 quadwords from one input byte; stcycl's WL 0 rows equal WL 8).
// CL >= WL is a skipping write: blocks of WL written quadwords, CL - WL
// skipped after each block, every write reads an input vector. CL < WL is
// a filling write: contiguous quadwords, in each block of WL the first CL
// read input and the other WL - CL are filled without data. M8 (lane X):
// CYCLE 0 (CL 0, WL 0) is neither: every write reads an input vector, in
// contiguous blocks of 256 with nothing skipped, i.e. a plain write
// (TODO(verify)). stcycl.expected's CL 0 rows equal its CL = WL rows, which
// fixes the layout but not the input; Midnight Club 3 unpacks NUM 0x40
// V4-32 on VIF0 with CYCLE never set (0) and 0x40 quadwords of data behind
// it, which a filling write would decode as VIFcodes (ER1) (TODO(verify):
// on a console the BIOS may leave CYCLE non-zero). C2: CL 0 with WL != 0
// is a filling write that reads no input at all: Tales of Legendia sends
// STCYCL(0, 6), STMASK, UNPACK S-32 NUM 13 (masked: ROW and write
// protect) and its next VIFcode right behind, with no data. The cycle
// counter restarts at every UNPACK (TODO(verify)). Mask row = min(cycle
// index, 3). Input vectors are packed back to back in the stream (V4-5 =
// 16 bits), the total rounded up to whole words. Output lanes: S x,x,x,x;
// V2 x,y,x,y (unpack.expected); V3 x,y,z,0 (TODO(verify): unpack.expected
// shows w = 0 where the next stream element is also 0); V4-5: R = bits
// 4..0 << 3, G = 9..5 << 3, B = 14..10 << 3, A = bit 15 << 7. Per lane
// with the m bit (CMD bit 4) set, the 2-bit MASK field (row * 8 + lane * 2)
// selects 0 data, 1 ROW register, 2 COL register of the mask row, 3 write
// protect; without m every lane is data. A data lane goes through MODE: 0
// data, 1 data + ROW, 2 data + ROW and ROW := result, 3 data and ROW :=
// data (stmod.expected; ROW/COL/protected lanes never change ROW). A filled
// lane (filling write, no data) with mask field 0 (or no m bit) writes ROW
// (TODO(verify)). NUM reads the vectors still to write; VIF1 reports 256
// for NUM 0 and VIF0 0 (unpack.expected).
//
// DIRECT/DIRECTHL data starts at the word after the VIFcode (C2), whatever
// its position: ps2stuff's CloseDirect counts the quadwords from the
// VIFcode's address + 4, and Kingdom Hearts sends FLUSH, DIRECT 5 at word
// 2 and the GIFtag at word 3 (its New Game load). Software normally puts
// the VIFcode at word 3, so the data is quadword aligned; when it is not,
// the PATH2 quadwords are assembled from the word stream.
//
// Choices (TODO(verify)):
//   * MPG data starts at the next 64-bit boundary (one padding word
//     skipped when needed).
//   * ERR.MII masks both the I-bit interrupt and its stall.
//   * The I-bit stall applies to the next VIFcode that is not MARK; a MARK
//     executes and the stall stays pending. An I bit on MARK itself raises
//     the interrupt without a stall (intstall.expected: STAT 0x840).
//   * VIF1-only commands (OFFSET, BASE, MSKPATH3, FLUSH, FLUSHA, MSCALF,
//     DIRECT, DIRECTHL) are invalid on VIF0 (ER1).
//   * An invalid command is consumed as a one-word command; ER1 is set and
//     the VIF stalls unless ERR.ME1 (counted as Cat::unmapped).
//   * MSCAL/MSCALF/MSCNT: ITOP = ITOPS; VIF1 also TOP = TOPS, DBF flips and
//     TOPS = BASE (+ OFST when DBF = 1); then Vu::set_vif_tops(TOP (VIF0:
//     0), ITOP) and Vu::start(IMM, MSCNT: the VU's TPC).
//   * VEW / VGW are set only while the VIF waits (ps2tek words VEW as "VU is
//     executing"; a running VU without a waiting VIFcode reads VEW 0).
//   * FLUSH counts a pending VU1 XGKICK as PATH1 activity.
#include "vu/vif.h"

#include <algorithm>
#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "common/memory.h"
#include "common/savestate.h"
#include "ee/ee_dmac.h"
#include "ee/ee_intc.h"
#include "ee/ee_regs.h"
#include "gs/gif.h"
#include "vu/vu.h"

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
constexpr u32 kHold = 1u << 13;
constexpr u32 kWait = 1u << 14;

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

bool is_unpack(u32 c) { return (c & C::UNPACK_RANGE_MASK) == C::UNPACK_RANGE_MASK; }

/// CYCLE.CL / CYCLE.WL (WL 0 acts as 256).
u32 cycle_cl(u32 cycle) { return cycle & 0xFFu; }
u32 cycle_wl(u32 cycle) {
    const u32 wl = (cycle >> 8) & 0xFFu;
    return wl ? wl : 256u;
}

/// A filling write (CL < WL); CYCLE 0 is a plain write (file comment).
bool cycle_filling(u32 cycle) {
    return (cycle & 0xFFFFu) != 0 && cycle_cl(cycle) < cycle_wl(cycle);
}

/// Bytes of one input vector for UNPACK command byte `c`.
u32 unpack_vec_bytes(u32 c) {
    const u32 vn = ((c >> 2) & 3u) + 1u, vl = c & 3u;
    return vl == 3u ? 2u : vn * (4u >> vl);
}

/// Words of stream data an UNPACK with this VIFcode consumes: the vectors
/// that read input (all of them for a skipping write; CL of every WL for a
/// filling write), packed back to back, rounded up to whole words.
u32 unpack_words(u32 code, u32 cycle) {
    const u32 c = (code >> 24) & 0x7Fu;
    u32 num = (code >> 16) & 0xFFu;
    if (num == 0) num = 256;
    const u32 cl = cycle_cl(cycle), wl = cycle_wl(cycle);
    u32 n_in = num;
    if (cycle_filling(cycle)) n_in = cl * (num / wl) + std::min(num % wl, cl);
    return (n_in * unpack_vec_bytes(c) + 3u) / 4u;
}

/// Stall state from STAT/ERR: the stalls an FBRST.STC write clears.
bool is_stalled(u32 stat, u32 err) {
    if (stat & kStallBits) return true;
    return (stat & V::stat::ER1) && !(err & V::err::ME1);
}

}  // namespace

Vif::Vif(unsigned n, EeMemory& mem, ee::Intc& intc, gs::Gif* gif) : n_(n), mem_(mem), intc_(intc), gif_(gif) {}

namespace {
bool g_unpack_runs = true;
bool g_unpack_plain = true;
}  // namespace

void Vif::set_unpack_runs(bool on) { g_unpack_runs = on; }
void Vif::set_unpack_plain(bool on) { g_unpack_plain = on; }

void Vif::reset() {
    stat_ = err_ = mark_ = cycle_ = mode_ = num_ = mask_ = code_ = 0;
    itops_ = itop_ = base_ = ofst_ = tops_ = top_ = 0;
    for (u32& r : row_) r = 0;
    for (u32& c : col_) c = 0;
    cmd_ = words_left_ = subpos_ = 0;
    stalled_ = false;
    up_addr_ = up_cyc_ = up_left_ = up_nbytes_ = 0;
    std::memset(up_buf_, 0, sizeof up_buf_);
    for (u128& q : fifo_) q = u128{};
    fifo_n_ = 0;
}

u8* Vif::data_mem() {
    if (vu_) return vu_->data();
    return n_ ? mem_.vu1_data : mem_.vu0_data;
}

u32 Vif::data_qw_mask() const {
    const u32 size = vu_ ? vu_->data_size() : (n_ ? EeMemory::kVu1DataSize : EeMemory::kVu0DataSize);
    return size / 16u - 1u;
}

u8* Vif::micro_mem() {
    if (vu_) return vu_->micro();
    return n_ ? mem_.vu1_micro : mem_.vu0_micro;
}

u32 Vif::micro_words() const {
    return (vu_ ? vu_->micro_size() : (n_ ? EeMemory::kVu1MicroSize : EeMemory::kVu0MicroSize)) / 4u;
}

void Vif::update_vps() {
    const u32 vps = (cmd_ & kActive) ? 1u : (cmd_ & kHold) ? 2u : 0u;
    stat_ = (stat_ & ~V::stat::VPS_MASK) | vps;
    stalled_ = is_stalled(stat_, err_);
}

// --- waits ------------------------------------------------------------------------------

bool Vif::wait_clear(u32 code) {
    const u32 c = (code >> 24) & 0x7Fu;
    const bool vu_busy = vu_ && vu_->busy();
    const bool kick = vu_ && n_ && vu_->xgkick_pending();
    const bool p12 = gif_ && (gif_->path_busy(1) || gif_->path_busy(2));
    bool vew = false, vgw = false;
    switch (c) {
        case C::FLUSHE:
        case C::MSCAL:
        case C::MSCNT:
        case C::MPG: vew = vu_busy; break;
        case C::MSCALF:
        case C::FLUSH:
            vew = vu_busy;
            vgw = kick || p12;
            break;
        case C::FLUSHA:
            vew = vu_busy;
            vgw = kick || (gif_ && !gif_->idle());
            break;
        case C::DIRECTHL: vgw = gif_ && gif_->path3_image_active(); break;
        default: return true;
    }
    stat_ = (stat_ & ~(V::stat::VEW | V::stat::VGW)) | (vew ? V::stat::VEW : 0u) | (vgw ? V::stat::VGW : 0u);
    return !vew && !vgw;
}

void Vif::resume() {
    if (in_push_) return;  // push() re-checks by itself
    if ((cmd_ & kWait) && !wait_clear(code_)) return;
    in_push_ = true;
    drain_fifo();
    in_push_ = false;
    update_vps();
    if (dmac_) dmac_->kick(n_ ? ee::dmac::CH_VIF1 : ee::dmac::CH_VIF0);
}

void Vif::vu_ended() { resume(); }

void Vif::set_dmac(ee::EeDmac* dmac) {
    dmac_ = dmac;
    if (dmac_ && n_) dmac_->attach_source(ee::dmac::CH_VIF1, this);
}

size_t Vif::pull(std::span<u128> out) {
    if (!n_ || !gif_) return 0;
    return gif_->read_fifo(out);
}

void Vif::gif_path_free() { resume(); }

void Vif::start_vu(u32 c, u32 imm) {
    itop_ = itops_;
    if (n_) {
        top_ = tops_;
        stat_ ^= V::stat::DBF;
        tops_ = (stat_ & V::stat::DBF) ? ((base_ + ofst_) & kRegMask10) : base_;
    }
    if (!vu_) {
        STUB("vif", "MSCAL/MSCALF/MSCNT with no VU attached");
        return;
    }
    vu_->set_vif_tops(n_ ? top_ : 0u, itop_);
    vu_->start(c == C::MSCNT ? vu_->regs().tpc : imm);
}

// --- UNPACK -----------------------------------------------------------------------------

void Vif::unpack_begin(u32 code) {
    const u32 imm = code & 0xFFFFu;
    u32 num = (code >> 16) & 0xFFu;
    if (num == 0) num = 256;
    up_addr_ = (imm & C::UNPACK_IMM_ADDR_MASK) + ((n_ && (imm & C::UNPACK_IMM_FLG)) ? tops_ : 0u);
    up_cyc_ = 0;
    up_left_ = num;
    up_nbytes_ = 0;
    num_ = n_ ? num : (num & 0xFFu);
    words_left_ = unpack_words(code, cycle_);
}

void Vif::unpack_write(const u32* d, bool fill) {
    const u32 row = std::min(up_cyc_, 3u);
    const bool m = (cmd_ & C::UNPACK_MASK_BIT) != 0;
    u8* dst = data_mem() + (up_addr_ & data_qw_mask()) * 16u;
    for (unsigned lane = 0; lane < 4; ++lane) {
        u32 sel = m ? (mask_ >> (row * 8u + lane * 2u)) & 3u : 0u;
        if (fill && sel == 0) sel = 1;  // TODO(verify): a filled lane without a mask field writes ROW
        u32 v = 0;
        switch (sel) {
            case 0:
                switch (mode_ & 3u) {
                    case 0: v = d[lane]; break;
                    case 1: v = d[lane] + row_[lane]; break;
                    case 2:
                        v = d[lane] + row_[lane];
                        row_[lane] = v;
                        break;
                    default:  // mode 3 (stmod.expected): data written, ROW := data
                        v = d[lane];
                        row_[lane] = v;
                        break;
                }
                break;
            case 1: v = row_[lane]; break;
            case 2: v = col_[row]; break;
            default: continue;  // write protect
        }
        std::memcpy(dst + lane * 4u, &v, 4);
    }
}

bool Vif::unpack_drain() {
    const u32 vb = unpack_vec_bytes(cmd_ & 0x7Fu);
    const u32 used = unpack_vectors(up_buf_, up_nbytes_);
    // One shift per vector, as the buffer always moved (its stale tail
    // bytes are saved state).
    for (u32 k = 0; k < used; k += vb) {
        up_nbytes_ -= vb;
        std::memmove(up_buf_, up_buf_ + vb, up_nbytes_);
    }
    return up_left_ == 0;
}

void Vif::unpack_rest(const u8* src, u32 nw, u32 used, u32 vb) {
    // Word by word from empty, greedy consumption leaves 4j mod vb bytes
    // after word j until `used` is reached: a cycle of vb / gcd(4, vb)
    // words whose appends cover every byte they will ever touch (below
    // the cycle's peak) and never those above it. So replaying the last
    // two cycles from the live bytes reproduces every byte the word-by-
    // word path leaves, the bytes above the peak are this buffer's own;
    // when consumption stopped before the last word, replay everything.
    const u32 period = vb / (vb % 4u == 0 ? 4u : (vb % 2u == 0 ? 2u : 1u));
    auto consumed_at = [&](u32 j) { return std::min(vb * ((4u * j) / vb), used); };
    const bool early = nw > 0 && used < vb * ((4u * (nw - 1u)) / vb);
    const u32 w = early ? nw : std::min(nw, 2u * period + 2u);
    const u32 j0 = nw - w;
    u32 c = consumed_at(j0);
    u32 nb = 4u * j0 - c;
    std::memcpy(up_buf_, src + c, nb);
    for (u32 j = j0; j < nw; ++j) {
        if (nb + 4u > sizeof up_buf_) {  // the word-by-word path's guard
            g_counters.bump(Cat::unmapped, V::base(n_) + V::NUM, "vif: UNPACK buffer overrun");
            nb = 0;
        }
        std::memcpy(up_buf_ + nb, src + 4u * j, 4);
        nb += 4;
        while (nb >= vb && c + vb <= used) {
            nb -= vb;
            std::memmove(up_buf_, up_buf_ + vb, nb);
            c += vb;
        }
    }
    up_nbytes_ = nb;
}

namespace {

/// M12 S5: one input vector of format VN-VL (VL 3: V4-5) as the four lanes
/// unpack_vectors' generic loop builds (`usn`: zero extension).
template <u32 VN, u32 VL>
inline void unpack_one(const u8* b, bool usn, u32 d[4]) {
    if constexpr (VL == 3u) {
        const u32 v = b[0] | (u32{b[1]} << 8);
        d[0] = (v & 0x1Fu) << 3;
        d[1] = ((v >> 5) & 0x1Fu) << 3;
        d[2] = ((v >> 10) & 0x1Fu) << 3;
        d[3] = ((v >> 15) & 1u) << 7;
    } else {
        constexpr u32 cb = 4u >> VL;
        u32 comp[VN];
        for (u32 k = 0; k < VN; ++k) {
            u32 x = 0;
            std::memcpy(&x, b + k * cb, cb);  // little-endian host
            if constexpr (cb == 2) {
                if (!usn) x = static_cast<u32>(static_cast<s32>(static_cast<s16>(x)));
            } else if constexpr (cb == 1) {
                if (!usn) x = static_cast<u32>(static_cast<s32>(static_cast<s8>(x)));
            }
            comp[k] = x;
        }
        if constexpr (VN == 1) {
            d[0] = d[1] = d[2] = d[3] = comp[0];
        } else if constexpr (VN == 2) {
            d[0] = d[2] = comp[0];
            d[1] = d[3] = comp[1];
        } else if constexpr (VN == 3) {
            d[0] = comp[0];
            d[1] = comp[1];
            d[2] = comp[2];
            d[3] = 0;  // TODO(verify) (as the generic loop)
        } else {
            d[0] = comp[0];
            d[1] = comp[1];
            d[2] = comp[2];
            d[3] = comp[3];
        }
    }
}

}  // namespace

template <u32 VN, u32 VL>
u32 Vif::unpack_plain(const u8* b, u32 nbytes, u32 cl, u32 wl) {
    // No mask, MODE 0, no fill: every lane is the input lane, so each
    // vector is written whole; the counters live in locals.
    constexpr u32 vb = VL == 3u ? 2u : VN * (4u >> VL);
    const bool usn = (code_ & C::UNPACK_IMM_USN) != 0;
    u8* const mem = data_mem();
    const u32 qmask = data_qw_mask();
    u32 used = 0, left = up_left_, addr = up_addr_, cyc = up_cyc_;
    while (left != 0 && nbytes - used >= vb) {
        u32 d[4];
        unpack_one<VN, VL>(b + used, usn, d);
        std::memcpy(mem + (addr & qmask) * 16u, d, 16);
        used += vb;
        --left;
        ++addr;
        if (++cyc >= wl) {
            cyc = 0;
            if (cl > wl) addr += cl - wl;  // skipping write
        }
    }
    up_left_ = left;
    up_addr_ = addr;
    up_cyc_ = cyc;
    if (used != 0) num_ = n_ ? up_left_ : (up_left_ & 0xFFu);  // as the generic loop: per vector written
    return used;
}

u32 Vif::unpack_vectors(const u8* b, u32 nbytes) {
    const u32 c = cmd_ & 0x7Fu;
    u32 used = 0;
    const u32 cl = cycle_cl(cycle_), wl = cycle_wl(cycle_);
    const bool filling = cycle_filling(cycle_);
    const u32 vb = unpack_vec_bytes(c);
    const u32 vn = ((c >> 2) & 3u) + 1u, vl = c & 3u;
    const bool usn = (code_ & C::UNPACK_IMM_USN) != 0;
    // M12 S5: the common case, unmasked MODE 0 without filling, in one
    // specialised loop per format (vif_test checks it against this one).
    if (g_unpack_plain && !(cmd_ & C::UNPACK_MASK_BIT) && (mode_ & 3u) == 0 && !filling && up_left_ != 0) {
        switch ((vn - 1u) * 4u + vl) {
            case 0: return unpack_plain<1, 0>(b, nbytes, cl, wl);
            case 1: return unpack_plain<1, 1>(b, nbytes, cl, wl);
            case 2: return unpack_plain<1, 2>(b, nbytes, cl, wl);
            case 4: return unpack_plain<2, 0>(b, nbytes, cl, wl);
            case 5: return unpack_plain<2, 1>(b, nbytes, cl, wl);
            case 6: return unpack_plain<2, 2>(b, nbytes, cl, wl);
            case 8: return unpack_plain<3, 0>(b, nbytes, cl, wl);
            case 9: return unpack_plain<3, 1>(b, nbytes, cl, wl);
            case 10: return unpack_plain<3, 2>(b, nbytes, cl, wl);
            case 12: return unpack_plain<4, 0>(b, nbytes, cl, wl);
            case 13: return unpack_plain<4, 1>(b, nbytes, cl, wl);
            case 14: return unpack_plain<4, 2>(b, nbytes, cl, wl);
            case 15: return unpack_plain<4, 3>(b, nbytes, cl, wl);
            default: break;  // S-5 / V2-5 / V3-5 (invalid formats): the generic loop
        }
    }
    while (up_left_ != 0) {
        const bool fill = filling && up_cyc_ >= cl;
        u32 d[4]{};
        if (!fill) {
            if (nbytes - used < vb) return used;
            if (vl == 3u) {
                const u32 v = b[0] | (u32{b[1]} << 8);
                d[0] = (v & 0x1Fu) << 3;
                d[1] = ((v >> 5) & 0x1Fu) << 3;
                d[2] = ((v >> 10) & 0x1Fu) << 3;
                d[3] = ((v >> 15) & 1u) << 7;
            } else {
                u32 comp[4]{};
                const u32 cb = 4u >> vl;
                for (u32 k = 0; k < vn; ++k) {
                    u32 x = 0;
                    for (u32 j = 0; j < cb; ++j) x |= u32{b[k * cb + j]} << (8u * j);
                    if (cb == 2 && !usn) x = static_cast<u32>(static_cast<s32>(static_cast<s16>(x)));
                    if (cb == 1 && !usn) x = static_cast<u32>(static_cast<s32>(static_cast<s8>(x)));
                    comp[k] = x;
                }
                switch (vn) {
                    case 1: d[0] = d[1] = d[2] = d[3] = comp[0]; break;
                    case 2:
                        d[0] = d[2] = comp[0];
                        d[1] = d[3] = comp[1];
                        break;
                    case 3:
                        d[0] = comp[0];
                        d[1] = comp[1];
                        d[2] = comp[2];
                        d[3] = 0;  // TODO(verify)
                        break;
                    default: std::memcpy(d, comp, sizeof d); break;
                }
            }
            used += vb;
            b += vb;
        }
        unpack_write(d, fill);
        --up_left_;
        num_ = n_ ? up_left_ : (up_left_ & 0xFFu);
        ++up_addr_;
        if (++up_cyc_ >= wl) {
            up_cyc_ = 0;
            if (cl > wl) up_addr_ += cl - wl;  // skipping write
        }
    }
    return used;
}

// --- decoder ----------------------------------------------------------------------------

size_t Vif::decode(std::span<const u128> qw) {
    size_t i = 0;
    const bool vif1 = n_ != 0;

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

    // A command finished (its VIFcode and all of its data): I bit, STOP.
    auto complete = [&]() {
        const bool ibit = (cmd_ & 0x80u) != 0;
        const u32 c = cmd_ & 0x7Fu;
        cmd_ &= ~(kActive | kCmdByte);
        words_left_ = 0;
        subpos_ = 0;
        if (is_unpack(c)) {
            num_ = 0;
            up_left_ = up_nbytes_ = 0;
        }
        if (ibit && !(err_ & V::err::MII)) {
            stat_ |= V::stat::INT;
            if (c != C::MARK) cmd_ |= kIPend;  // MARK with I: interrupt, no stall (intstall)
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
            if ((c == C::DIRECT || c == C::DIRECTHL) && (wpos() != 0 || up_nbytes_ != 0)) {
                // C2: the data follows a VIFcode that was not at word 3, so
                // each PATH2 quadword is assembled from the word stream in
                // up_buf_ (free during a DIRECT) and handed over whole.
                if (up_nbytes_ < 16u) {
                    std::memcpy(up_buf_ + up_nbytes_, &q.w[wpos()], 4);
                    up_nbytes_ += 4u;
                    next_word();
                    if (up_nbytes_ < 16u) continue;
                }
                u128 t;
                std::memcpy(&t, up_buf_, 16);
                if (gif_ && gif_->push(2, std::span<const u128>(&t, 1)) == 0) {
                    stat_ |= V::stat::VGW;  // the GIF refused: retry later (the quadword stays in up_buf_)
                    break;
                }
                stat_ &= ~V::stat::VGW;
                up_nbytes_ = 0;
                if (--words_left_ == 0) complete();
                continue;
            }
            if (c == C::DIRECT || c == C::DIRECTHL) {
                // Whole quadwords to PATH2 (the data starts on a quadword boundary).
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
            const bool cu = is_unpack(c) && catching_up();
            if (cu) cu_fn_(cu_self_, static_cast<u32>(i));
            if (is_unpack(c) && up_nbytes_ == 0 && words_left_ != 0 && g_unpack_runs) {
                // M9: nothing buffered: the vectors straight from the input
                // words at hand, only the bytes of a vector they cut off (or
                // the end padding) buffered, exactly what the word-by-word
                // path below leaves there. C2: one quadword at a time while
                // the VU runs (catching_up).
                const u32 wp = wpos();
                const u64 avail = cu ? 4u - wp : (qw.size() - i) * 4u - wp;
                const u32 nw = static_cast<u32>(std::min<u64>(words_left_, avail));
                const u8* src = reinterpret_cast<const u8*>(&qw[i].w[wp]);
                const u32 used = unpack_vectors(src, nw * 4u);
                unpack_rest(src, nw, used, unpack_vec_bytes(c));
                words_left_ -= nw;
                const u32 adv = wp + nw;
                i += adv / 4u;
                set_wpos(adv % 4u);
                if (words_left_ == 0) {
                    if (up_left_ != 0) g_counters.bump(Cat::unmapped, V::base(n_) + V::NUM, "vif: UNPACK data short");
                    complete();
                }
                continue;
            }
            const u32 w = q.w[wpos()];
            if (is_unpack(c)) {
                if (up_nbytes_ + 4u > sizeof up_buf_) {  // cannot happen: < one vector is ever pending
                    g_counters.bump(Cat::unmapped, V::base(n_) + V::NUM, "vif: UNPACK buffer overrun");
                    up_nbytes_ = 0;
                }
                std::memcpy(up_buf_ + up_nbytes_, &w, 4);
                up_nbytes_ += 4;
                --words_left_;
                next_word();
                const bool done = unpack_drain();
                if (words_left_ == 0) {
                    if (!done) {  // cannot happen: the word count covers every data vector
                        g_counters.bump(Cat::unmapped, V::base(n_) + V::NUM, "vif: UNPACK data short");
                    }
                    complete();
                }
                continue;
            }
            switch (c) {
                case C::STMASK: mask_ = w; break;
                case C::STROW: row_[subpos_++ & 3u] = w; break;
                case C::STCOL: col_[subpos_++ & 3u] = w; break;
                case C::MPG: {
                    const u32 idx = subpos_++ % micro_words();
                    u8* micro = micro_mem();
                    for (unsigned b = 0; b < 4; ++b) micro[idx * 4u + b] = static_cast<u8>(w >> (8u * b));
                    if (vu_) vu_->micro_written();  // M12 S6
                    num_ = ((words_left_ - 1u) / 2u) & 0xFFu;
                    break;
                }
                default: break;
            }
            --words_left_;
            next_word();
            if (words_left_ == 0) complete();
            continue;
        }

        // Decode a VIFcode.
        const u32 code = q.w[wpos()];
        const u32 c = (code >> 24) & 0x7Fu;
        if ((cmd_ & kIPend) && c != C::MARK) {
            stat_ |= V::stat::VIS;  // stall on this command until FBRST.STC
            cmd_ = (cmd_ & ~kWait) | kHold;
            break;
        }
        const bool valid = valid_cmd(c) && (vif1 || !vif1_only(c));
        if (valid && !wait_clear(code)) {
            code_ = code;  // CODE shows the command being waited on
            cmd_ |= kHold | kWait;
            break;
        }
        cmd_ &= ~(kHold | kWait);
        code_ = code;
        const u32 imm = code & 0xFFFFu;
        const u32 num = (code >> 16) & 0xFFu;
        next_word();
        cmd_ = (cmd_ & ~kCmdByte) | (code >> 24);
        if (!valid) {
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
            case C::FLUSHA: break;  // wait_clear() let it through
            case C::MSCAL:
            case C::MSCALF:
            case C::MSCNT: start_vu(c, imm); break;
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
                data = imm ? imm : 65536u;  // starting at the next word (file comment)
                up_nbytes_ = 0;
                break;
            default:  // UNPACK
                unpack_begin(code);
                if (unpack_drain() && words_left_ == 0) {  // no input at all (defensive: every UNPACK now reads input)
                    complete();
                    continue;
                }
                cmd_ |= kActive;
                continue;
        }
        if (data == 0) {
            complete();
            continue;
        }
        words_left_ = data;
        subpos_ = (c == C::MPG) ? subpos_ : 0u;
        cmd_ |= kActive;
    }
    return i;
}

bool Vif::catching_up() const { return cu_fn_ && vu_ && vu_->busy(); }

bool Vif::blocked() const {
    if (is_stalled(stat_, err_) || (cmd_ & kWait)) return true;
    const u32 c = cmd_ & 0x7Fu;  // a DIRECT whose data the GIF refused
    return (cmd_ & kActive) && (c == C::DIRECT || c == C::DIRECTHL) && (stat_ & V::stat::VGW);
}

size_t Vif::absorb(std::span<const u128> qw) {
    if (qw.empty() || !blocked()) return 0;
    const size_t n = std::min<size_t>(qw.size(), fifo_cap() - fifo_n_);
    for (size_t k = 0; k < n; ++k) fifo_[fifo_n_++] = qw[k];
    return n;
}

void Vif::drain_fifo() {
    if (fifo_n_ == 0) return;
    const size_t k = decode(std::span<const u128>(fifo_, fifo_n_));
    for (size_t j = k; j < fifo_n_; ++j) fifo_[j - k] = fifo_[j];
    fifo_n_ -= static_cast<u32>(k);
}

size_t Vif::push(std::span<const u128> qw) {
    if (in_push_) {  // re-entered from a hook fired inside this VIF's own decode
        g_counters.bump(Cat::unmapped, V::base(n_), "vif: re-entrant push refused");
        return 0;
    }
    in_push_ = true;
    drain_fifo();
    size_t n = 0;
    if (fifo_n_ == 0) n = decode(qw);
    n += absorb(qw.subspan(n));
    in_push_ = false;
    update_vps();
    return n;
}

// --- registers --------------------------------------------------------------------------

u32 Vif::read32(u32 addr) {
    const u32 off = addr - V::base(n_);
    if (off & 0xCu) return 0;
    switch (off & ~0xFu) {
        case V::STAT:
            // M8: FIFO occupancy, except in an FBRST-cleared stall (intstall).
            if (is_stalled(stat_, err_)) return stat_;
            return stat_ | ((fifo_count() << V::stat::FQC_SHIFT) & V::stat::FQC_MASK);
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
                if (dmac_) dmac_->kick(n_ ? ee::dmac::CH_VIF1 : ee::dmac::CH_VIF0);  // M12 S4: no stall poll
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
                if (!(cmd_ & kWait)) cmd_ &= ~kHold;
                update_vps();
                if (!in_push_) {
                    in_push_ = true;
                    drain_fifo();
                    in_push_ = false;
                }
                update_vps();
                if (dmac_) dmac_->kick(n_ ? ee::dmac::CH_VIF1 : ee::dmac::CH_VIF0);
                return;
            }
            update_vps();
            return;
        case V::ERR: {
            const bool was = stalled_;
            err_ = value & 7u;
            stalled_ = is_stalled(stat_, err_);
            // M12 S4: a channel held by an ER0/ER1 stall waits for this kick.
            if (was && !stalled_ && dmac_) dmac_->kick(n_ ? ee::dmac::CH_VIF1 : ee::dmac::CH_VIF0);
            return;
        }
        case V::MARK:
            mark_ = value & 0xFFFFu;
            stat_ &= ~V::stat::MRK;
            return;
        case V::STAT:
            // M8: FDR (VIF1) is the one writable STAT bit (ps2sdk screenshot.c).
            if (n_) stat_ = (stat_ & ~V::stat::FDR) | (value & V::stat::FDR);
            return;
        default: return;  // other registers are read-only from the EE
    }
}

void Vif::write128(u32 addr, const u128& v) {
    const u32 fifo = n_ ? V::VIF1_FIFO : V::VIF0_FIFO;
    if ((addr & ~0xFu) == fifo) {
        if (push(std::span<const u128>(&v, 1)) == 0) {
            // The VIF is blocked and its FIFO is full: the quadword is lost. Counted.
            g_counters.bump(Cat::unmapped, fifo, "vif: FIFO write with the FIFO full (dropped)");
            LOG_ONCE(vif, "%s: FIFO write with the FIFO full: dropped", name());
            if (fifo_n_ == 0) cmd_ &= ~kWposMask;  // the next FIFO quadword starts at word 0
        }
        return;
    }
    IoDevice::write128(addr, v);
}

u32 Vif::fifo_count() const {
    // M8 (lane L1): VIF -> memory (FDR): what the GS download has left.
    if (n_ && gif_ && (stat_ & V::stat::FDR) && fifo_n_ == 0)
        return static_cast<u32>(std::min<u64>(gif_->read_fifo_left(), kFifoMax));
    return fifo_n_;
}

void Vif::read128(u32 addr, u128& out) {
    if (n_ && (addr & ~0xFu) == V::VIF1_FIFO) {
        out = u128{};
        if (gif_ && (stat_ & V::stat::FDR)) gif_->read_fifo(std::span<u128>(&out, 1));
        return;
    }
    IoDevice::read128(addr, out);
}

void Vif::serialize(Stream& s) {
    if (!s.section_begin(n_ ? "VIF1" : "VIF0", 2)) return;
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
    // v2 (M5): UNPACK state and the FIFO.
    s.value(up_addr_);
    s.value(up_cyc_);
    s.value(up_left_);
    s.value(up_nbytes_);
    s.array(up_buf_);
    s.value(fifo_n_);
    for (u128& q : fifo_) s.quad(q);
    if (s.loading() && (up_nbytes_ > sizeof up_buf_ || fifo_n_ > fifo_cap())) {
        s.fail("vif: bad UNPACK/FIFO state");
        up_nbytes_ = 0;
        fifo_n_ = 0;
    }
    s.section_end();
}

}  // namespace ps2::vu
