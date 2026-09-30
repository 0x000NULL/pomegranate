// Vu core (M5, lane V): the pair loop, pipeline/stall model, program
// start/end, D/T interrupts, the VU0 -> VU1 register window and the XGKICK
// walker. Contract in vu.h; instruction semantics in vu_ops.h (lane O).
//
// Timing rules (ps2tek "VU Pipelining"; the ps2autotests oracles
// vu/lower/fdivdelay and vu/upper/clip pin them; everything TODO(verify)
// beyond what those rows show):
//   - One pair per EE cycle. A pair issued at clock t writes its VF result
//     at once; the register is ready for a reader issued at t + 4
//     (kFmacLatency). A pair whose upper or lower word reads a not-ready
//     register (vf0 never) stalls whole until the newest of them is ready
//     (fdivdelay "stalled (0/1/2)": MADD vf30 at t, CLIP vf30 issues at
//     t + 4). Hazards are per register, not per field (ps2tek checks
//     fields; vu_ops' OpRegs has no field mask - TODO(verify)), and ACC /
//     I / Q / P / R never stall (ps2tek).
//   - Flags: the MAC/status/clip values after a pair that changed them are
//     pushed to a ring with ready = t + 4 (kFlagLatency); a lower flag
//     reader sees the newest ring entry whose ready <= its clock
//     (clip.expected "Multi test": CLIPs at t..t+3, FCGET at t+4 sees only
//     the first). A pair pushes at most one entry, so with a latency of 4 at
//     most 4 entries are not yet visible and the 8-entry ring always holds a
//     visible one. Lower flag writes (FSSET/FCSET) and the FDIV D/I merge
//     use the same latency (TODO(verify)). While the unit is idle,
//     flags_visible() is the register file itself.
//   - FDIV: Q is written kDivLatency / kSqrtLatency / kRsqrtLatency (7, 7,
//     13) cycles after issue on the absolute clock - stalls in between do
//     not delay it (fdivdelay "stalled"). An upper reading Q at issue + 6
//     sees the old value, at issue + 7 the new one ("single delayed").
//     WAITQ stalls its pair until Q lands and the upper of the WAITQ pair
//     already sees the new Q ("single waitq": MULq + WAITQ -> new Q). A
//     second FDIV op stalls its pair until the first lands, then issues
//     with a full latency of its own ("multiple delayed (1)/(2)").
//   - EFU (P): same model; per ps2tek the EFU stall is one cycle shorter
//     than the latency, so WAITP / a second EFU op stall until ready - 1
//     and the P in flight lands then (no reader can tell within that pair).
//   - The whole pipeline drains at program end (Q/P land, flags are the
//     register values); the clock does not advance for it.
//   - VI writes commit at the end of the pair and the next pair's integer
//     ops read them (ps2tek: integer latency 1 through the bypass), except
//     that a conditional branch (IBEQ/IBNE/IBLTZ/IBGTZ/IBLEZ/IBGEZ) issued
//     on the cycle right after an integer calculation op (IADD, ISUB,
//     IADDI, IADDIU, ISUBIU, IAND, IOR) that wrote one of its operands
//     reads that register's value from BEFORE the write (branch_vi).
//     Evidence: Kingdom Hearts II's VU1 microcode (SLUS-21005) decrements a
//     vertex counter and branches on it in the next pair in two unrolled
//     loops (`iaddi vi2, vi2, -1` / `ibeq vi2, vi0, exit` with a
//     store in the delay slot; the skinning loop likewise with vi9); they
//     emit exactly N results for a count of N only with the old-value
//     read - with the new value they emit N - 1 and leave the last vertex
//     untransformed (world coordinates drawn as screen coordinates), and a
//     bone count of 1 decrements through 0 and spins for 65536 iterations,
//     writing past the output buffer. ps2autotests branch.expected pins
//     JALR to the NEW value (IADDI vi1, 6 then JALR vi1 jumps to 6), so
//     JR/JALR read vi directly. TODO(verify): whether other VI writers
//     (ILW/ILWR, LQI/LQD/SQI/SQD increments, MTIR, FS*/FM*/FC*, BAL/JALR
//     links) behave the same, and whether a stall between the two pairs
//     makes the branch see the new value (modelled: it does).
//   - E bit: the next pair (delay slot) executes, then the program ends;
//     TPC = the pair that would run next (the branch target when a branch
//     is pending). An E/D/T bit inside the E delay slot is ignored.
//     transfer.expected: E at pair 0x1D -> TPC 0x1F.
//   - Branch in a branch delay slot: the first target executes as the
//     second branch's delay slot, then the second target (TODO(verify)).
//   - D/T bits with FBRST DE/TE set: stop like E (after the slot), VPU_STAT
//     DSTOP/TSTOP, INTC VU0/VU1 raised at the end; with the enable clear
//     the bit is ignored.
//   - XGKICK starts a PATH1 transfer that proceeds concurrently: the first
//     quadword moves on the cycle after the XGKICK pair, then one every
//     kPath1CyclesPerQw cycles (TODO(verify) rate), each read from VU1
//     memory when it moves, so a later store to a quadword the GIF has not
//     reached yet is transferred (Ratchet & Clank writes the chain's EOP tag
//     in the E-bit delay slot after XGKICK). Due quadwords move at every
//     pair, at run_to (also after the program ended) and on gif_path_free;
//     a refused push resumes from its retry time. A second XGKICK while one is
//     pending executes its pair and then stalls the unit until the first
//     transfer completes (ps2tek: "the instruction after the second XGKICK
//     will stall"); the second transfer then starts.
#include "vu/vu.h"

#include <algorithm>
#include <bit>
#include <cstring>
#include <span>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_intc.h"
#include "ee/ee_regs.h"
#include "gs/gif.h"
#include "vu/vu_ops.h"

namespace ps2::vu {

namespace {

namespace GT = ::ps2::ee::giftag;

constexpr u32 kUpperI = 1u << 31;
constexpr u32 kUpperE = 1u << 30;
constexpr u32 kUpperM = 1u << 29;

/// "No time limit" for a transfer the unit waits on outside run_to (the EE
/// interlock, a VU1 start waiting for the running program): far enough that
/// every quadword is due, small enough that the rate arithmetic cannot
/// overflow.
constexpr Cycles kFarFuture = Cycles{1} << 60;
constexpr u32 kUpperD = 1u << 28;
constexpr u32 kUpperT = 1u << 27;

constexpr u32 kStatusDivBits = stat::I | stat::D;
constexpr u32 kStatusDivSticky = stat::IS | stat::DS;

// VU0 register window (quadword addresses, VU0 only).
constexpr u32 kWinMask = 0x7FFu;  ///< VU0 quadword addresses mirror every 32 KB (TODO(verify))
constexpr u32 kWinBase = 0x400u;
constexpr u32 kWinVi = 0x420u;
constexpr u32 kWinCtrl = 0x430u;
constexpr u32 kWinEnd = 0x440u;

void bump(u32 id, const char* name) { g_counters.bump(Cat::stub, id, name); }

#define VU_COUNT(what) bump(::ps2::fnv1a32("vu: " what), "vu: " what)

/// Quadwords of GIF data that follow a GIFtag (ps2tek "GIF"): PACKED
/// NLOOP * NREG, REGLIST ceil(NLOOP * NREG / 2), IMAGE NLOOP; NREG 0 = 16.
u32 giftag_data_qw(u64 lo) {
    const u32 nloop = static_cast<u32>((lo & GT::NLOOP_MASK) >> GT::NLOOP_SHIFT);
    const u32 flg = static_cast<u32>((lo & GT::FLG_MASK) >> GT::FLG_SHIFT);
    u32 nreg = static_cast<u32>((lo & GT::NREG_MASK) >> GT::NREG_SHIFT);
    if (nreg == 0) nreg = 16;
    switch (flg) {
        case GT::FLG_PACKED: return nloop * nreg;
        case GT::FLG_REGLIST: return (nloop * nreg + 1u) / 2u;
        default: return nloop;
    }
}

void commit_lower(Vu& vu, const LowerOut& lo) {
    VuRegs& r = vu.regs();
    if (lo.invalid) g_counters.bump(Cat::vu_op, fnv1a32("vu lower invalid"), "vu lower (invalid encoding)");
    if (lo.vf_write) {
        const unsigned vf = lo.vf & 31u;
        if (vf != 0) {
            for (unsigned c = 0; c < 4; ++c)
                if (lo.dest & (8u >> c)) r.vf[vf].w[c] = lo.vf_value.w[c];
            vu.vf_ready_[vf] = vu.clock_ + kFmacLatency;
        }
    }
    if (lo.vi_write) {
        const unsigned vi = lo.vi & 15u;
        if (vi != 0) r.vi[vi] = lo.vi_value;
    }
    if (lo.r_write) r.r = lo.r_value;
    if (lo.status_write) r.status = (r.status & stat::CURRENT_MASK) | (lo.status_value & stat::STICKY_MASK);
    if (lo.clip_write) r.clip = lo.clip_value & 0xFFFFFFu;
    if (lo.q_start) {
        vu.q_.active = true;
        vu.q_.ready = vu.clock_ + (lo.q_latency ? lo.q_latency : kDivLatency);
        vu.q_.value = lo.q_value;
        vu.q_.status_bits = lo.q_status;
        vu.vpu_stat_ |= vpu::FDIV_BUSY;
    }
    if (lo.p_start) {
        vu.p_.active = true;
        vu.p_.ready = vu.clock_ + (lo.p_latency ? lo.p_latency : 1u);
        vu.p_.value = lo.p_value;
        vu.p_.status_bits = 0;
        vu.vpu_stat_ |= vpu::EFU_BUSY;
    }
}

}  // namespace

Vu::Vu(unsigned n, VuRegs& regs, u8* micro, u8* data, ee::Intc& intc, gs::Gif* gif)
    : n_(n), r_(regs), micro_(micro), data_(data), intc_(intc), gif_(gif) {
    set_pair_cache(true);
}

void Vu::set_pair_cache(bool on) {
    if (on && !cache_)
        cache_ = std::make_unique<Decoded[]>(micro_size() / 8u);
    else if (!on)
        cache_.reset();
}

void Vu::decode_pair(Decoded& d, u64 raw) {
    const u32 lower = static_cast<u32>(raw), upper = static_cast<u32>(raw >> 32);
    d.raw = raw;
    d.valid = true;
    d.ibit = (upper & kUpperI) != 0;
    d.up = decode_upper(upper);
    u32 reads = d.up.vf_read;
    if (!d.ibit) reads |= lower_regs(lower).vf_read;
    d.vf_read = reads & ~1u;
    d.lower_nop = !d.ibit && lower_is_nop(lower);
}

// --- run state -------------------------------------------------------------------

void Vu::reset() {
    const Cycles keep = clock_;
    const bool was_running = running_;
    running_ = false;
    pc_ = next_pc_ = 0;
    branch_pending_ = end_pending_ = false;
    branch_target_ = end_bits_ = 0;
    std::memset(vf_ready_, 0, sizeof vf_ready_);
    q_ = p_ = Pending{};
    for (auto& f : flags_) f = FlagEntry{};
    flag_head_ = 0;
    vpu_stat_ = 0;
    if (kick_.active) VU_COUNT("reset dropped a pending XGKICK");
    kick_ = Kick{};
    kick_stall_ = false;
    kick_stall_qaddr_ = 0;
    vif_top_ = vif_itop_ = 0;
    ialu_valid_ = false;
    r_.reset();
    clock_ = keep;
    // A VIF waiting for this program (MSCAL) must not hang on a reset unit.
    if (was_running && end_fn_) end_fn_(end_self_, n_);
}

void Vu::seed_flags() {
    for (auto& f : flags_) f = FlagEntry{};
    flag_head_ = 0;
    push_flags(0);
}

void Vu::push_flags(Cycles ready) {
    FlagEntry& e = flags_[flag_head_ % kFlagRing];
    e.ready = ready;
    e.f = FlagSnapshot{r_.mac, r_.status, r_.clip};
    flag_head_ = (flag_head_ + 1u) % kFlagRing;
}

void Vu::start(u32 pc_dwords) {
    if (running_) VU_COUNT("start while running (restarted)");
    running_ = true;
    pc_ = next_pc_ = pc_dwords & pc_mask();
    branch_pending_ = end_pending_ = false;
    branch_target_ = end_bits_ = 0;
    ialu_valid_ = false;
    vpu_stat_ = (vpu_stat_ & ~(vpu::DSTOP | vpu::TSTOP)) | vpu::RUNNING;
    seed_flags();
    LOG(vu, "vu%u start pc %04x top %03x itop %03x", n_, pc_, vif_top_, vif_itop_);
}

void Vu::force_break() {
    if (!running_) return;
    r_.tpc = pc_;
    end_program(0);
}

void Vu::write_fbrst(u32 bits) {
    fbrst_enables_ = bits & (fbrst::DE | fbrst::TE);
    if (bits & fbrst::FB) force_break();
    if (bits & fbrst::RS) reset();
}

void Vu::run_to(Cycles t) {
    while (running_ && clock_ < t) {
        if (kick_stall_ && !resolve_kick_stall(t)) {
            clock_ = t;  // waiting for PATH1
            break;
        }
        step();
    }
    // An idle unit's transfer keeps moving up to t; a running one's is up to
    // date with its clock (step()).
    if (kick_.active) xgkick_continue(running_ ? clock_ : std::max(clock_, t));
    if (!running_ && clock_ < t) clock_ = t;
}

bool Vu::resolve_kick_stall(Cycles limit) {
    const Cycles end = xgkick_continue(limit);
    if (kick_stall_) return false;
    clock_ = std::max(clock_, end);
    return true;
}

bool Vu::run_to_idle(u64 max_pairs) {
    u64 n = 0;
    while (running_) {
        if (n >= max_pairs) {
            VU_COUNT("run_to_idle cap reached");
            break;
        }
        if (kick_stall_ && !resolve_kick_stall(clock_ + kFarFuture)) {
            VU_COUNT("run_to_idle blocked on XGKICK");
            break;
        }
        step();
        ++n;
    }
    return !running_;
}

bool Vu::run_to_mbit(u64 max_pairs) {
    u64 n = 0;
    while (running_) {
        if (n >= max_pairs) {
            VU_COUNT("run_to_mbit cap reached");
            return false;
        }
        if (kick_stall_ && !resolve_kick_stall(clock_ + kFarFuture)) {
            VU_COUNT("run_to_mbit blocked on XGKICK");
            return false;
        }
        u32 upper;
        std::memcpy(&upper, micro_ + (pc_ & pc_mask()) * 8u + 4u, 4);
        step();
        ++n;
        if (upper & kUpperM) return true;
    }
    return true;
}

// --- pipeline ----------------------------------------------------------------------

bool Vu::land_pending(bool force_p) {
    bool flags_changed = false;
    if (q_.active && clock_ >= q_.ready) {
        r_.q = q_.value;
        const u32 cur = q_.status_bits & kStatusDivBits;
        const u32 sticky = (cur << 6) | (q_.status_bits & kStatusDivSticky);
        r_.status = (r_.status & ~kStatusDivBits) | cur | sticky;
        q_.active = false;
        vpu_stat_ &= ~vpu::FDIV_BUSY;
        flags_changed = true;
    }
    if (p_.active && (force_p || clock_ >= p_.ready)) {
        r_.p = p_.value;
        p_.active = false;
        vpu_stat_ &= ~vpu::EFU_BUSY;
    }
    return flags_changed;
}

FlagSnapshot Vu::flags_visible() const {
    if (!running_) return FlagSnapshot{r_.mac, r_.status, r_.clip};
    for (unsigned k = 1; k <= kFlagRing; ++k) {
        const FlagEntry& e = flags_[(flag_head_ + kFlagRing - k) % kFlagRing];
        if (e.ready <= clock_) return e.f;
    }
    return flags_[flag_head_ % kFlagRing].f;  // unreachable with latency 4 < ring 8
}

u32 Vu::q_visible() const { return (q_.active && clock_ >= q_.ready) ? q_.value : r_.q; }
u32 Vu::p_visible() const { return (p_.active && clock_ >= p_.ready) ? p_.value : r_.p; }

void Vu::step() {
    if (kick_.active) xgkick_continue(clock_);
    pc_ &= pc_mask();
    u32 lower, upper;
    std::memcpy(&lower, micro_ + pc_ * 8u, 4);
    std::memcpy(&upper, micro_ + pc_ * 8u + 4u, 4);
    const u64 raw = u64{lower} | (u64{upper} << 32);
    Decoded scratch;
    Decoded* d = cache_ ? &cache_[pc_] : &scratch;
    if (!d->valid || d->raw != raw) decode_pair(*d, raw);
    const bool ibit = d->ibit;

    // FMAC read-after-write hazard: stall until every VF source is ready.
    u32 reads = d->vf_read;
    Cycles at = clock_;
    while (reads) {
        const unsigned i = static_cast<unsigned>(std::countr_zero(reads));
        at = std::max(at, vf_ready_[i]);
        reads &= reads - 1u;
    }
    clock_ = at;
    bool flags_changed = land_pending(false);

    LowerOut lo{};
    if (!ibit && !d->lower_nop) {
        exec_lower(*this, lower, lo);
        // FDIV / EFU unit busy and WAITQ / WAITP: the whole pair waits,
        // then the lower word is evaluated again at the new clock.
        Cycles wait = clock_;
        bool force_p = false;
        if ((lo.wait_q || lo.q_start) && q_.active) wait = std::max(wait, q_.ready);
        if ((lo.wait_p || lo.p_start) && p_.active) {
            wait = std::max(wait, p_.ready - 1);
            force_p = true;
        }
        if (wait != clock_ || force_p) {
            clock_ = wait;
            flags_changed |= land_pending(force_p);
            lo = LowerOut{};
            exec_lower(*this, lower, lo);
        }
    }

    UpperOut uo{};
    exec_upper(*this, upper, d->up, uo);
    if (uo.vf_written > 0 && uo.vf_written < 32) vf_ready_[uo.vf_written] = clock_ + kFmacLatency;
    flags_changed |= uo.flags_written || uo.clip_written;

    if (ibit) {
        r_.i = lower;
        ialu_valid_ = false;
    } else if (d->lower_nop) {
        ialu_valid_ = false;  // what committing an empty LowerOut does
    } else {
        // Remember an integer calculation write for the next pair's branch.
        ialu_valid_ = lo.int_alu && lo.vi_write && (lo.vi & 15u) != 0;
        if (ialu_valid_) {
            ialu_vi_ = static_cast<u8>(lo.vi & 15u);
            ialu_old_ = r_.vi[ialu_vi_];
            ialu_next_ = clock_ + 1;
        }
        commit_lower(*this, lo);
        flags_changed |= lo.status_write || lo.clip_write;
    }
    if (flags_changed) push_flags(clock_ + kFlagLatency);

    // Control flow: branch delay slot, E/D/T delay slot.
    const bool in_end_slot = end_pending_;
    u32 next = pc_ + 1u;
    if (branch_pending_) {
        next = branch_target_;
        branch_pending_ = false;
    }
    if (!ibit && lo.branch) {
        branch_pending_ = true;
        branch_target_ = lo.target & pc_mask();
    }
    if (!in_end_slot) {
        u32 bits = 0;
        bool stop = (upper & kUpperE) != 0;
        if ((upper & kUpperD) && (fbrst_enables_ & fbrst::DE)) {
            stop = true;
            bits |= vpu::DSTOP;
        }
        if ((upper & kUpperT) && (fbrst_enables_ & fbrst::TE)) {
            stop = true;
            bits |= vpu::TSTOP;
        }
        if (stop) {
            end_pending_ = true;
            end_bits_ = bits;
        }
    }
    pc_ = next & pc_mask();
    next_pc_ = pc_;
    ++pairs_;
    ++clock_;

    if (!ibit && lo.xgkick) {
        if (!gif_) {
            VU_COUNT("XGKICK on VU0");
        } else {
            if (kick_.active) xgkick_continue(clock_);
            if (kick_.active) {
                kick_stall_ = true;
                kick_stall_qaddr_ = lo.xgkick_qaddr;
            } else {
                xgkick_start(lo.xgkick_qaddr, clock_);  // clock_: the cycle after the XGKICK pair
            }
        }
    }

    if (in_end_slot) {
        r_.tpc = branch_pending_ ? branch_target_ : pc_;
        end_program(end_bits_);
    }
}

void Vu::end_program(u32 stop_bits) {
    drain_pipeline();
    running_ = false;
    end_pending_ = false;
    branch_pending_ = false;
    ialu_valid_ = false;
    end_bits_ = 0;
    vpu_stat_ = (vpu_stat_ & ~(vpu::RUNNING | vpu::FDIV_BUSY | vpu::EFU_BUSY)) | stop_bits;
    if (stop_bits & (vpu::DSTOP | vpu::TSTOP)) intc_.raise(n_ ? ee::intc::VU1 : ee::intc::VU0);
    if (end_fn_) end_fn_(end_self_, n_);
}

void Vu::drain_pipeline() {
    if (q_.active) {
        const Cycles keep = clock_;
        clock_ = std::max(clock_, q_.ready);
        land_pending(true);
        clock_ = keep;
    }
    if (p_.active) land_pending(true);
    // Every VF result and flag is final in the register file now.
    for (auto& t : vf_ready_) t = std::min(t, clock_);
    seed_flags();
}

// --- XGKICK -------------------------------------------------------------------------

void Vu::xgkick_start(u32 qaddr, Cycles at) {
    kick_ = Kick{};
    kick_.active = true;
    kick_.qaddr = qaddr & (data_size() / 16u - 1u);
    kick_.at = at;
    ++xgkicks_;
    xgkick_continue(at);
}

Cycles Vu::xgkick_continue(Cycles now) {
    if (!kick_.active || in_kick_ || !gif_) return -1;
    in_kick_ = true;
    // Refused last time: the path was blocked, so the transfer resumes from
    // this retry, not from where it would have been.
    if (kick_.refused) {
        kick_.at = std::max(kick_.at, now);
        kick_.refused = false;
    }
    const u32 nq = data_size() / 16u;
    bool done = false;
    for (;;) {
        if (kick_.qw_left == 0) {
            if (kick_.eop) {
                done = true;
                break;
            }
            if (kick_.walked >= nq) {
                VU_COUNT("XGKICK walk longer than data memory (cut)");
                done = true;
                break;
            }
            if (kick_.at > now) break;  // the next GIFtag is read when it moves
            u64 tag_lo;
            std::memcpy(&tag_lo, data_ + kick_.qaddr * 16u, 8);
            if (g_log.enabled(LogCh::vu)) {
                u64 tag_hi;
                std::memcpy(&tag_hi, data_ + kick_.qaddr * 16u + 8u, 8);
                LOG(vu, "vu1 xgkick tag @%03x %016llx %016llx", kick_.qaddr, static_cast<unsigned long long>(tag_lo),
                    static_cast<unsigned long long>(tag_hi));
            }
            u32 total = 1u + giftag_data_qw(tag_lo);
            kick_.eop = (tag_lo & GT::EOP) != 0;
            if (total > nq - kick_.walked) {
                VU_COUNT("XGKICK packet longer than data memory (cut)");
                total = nq - kick_.walked;
                kick_.eop = true;
            }
            kick_.qw_left = total;
        }
        if (kick_.at > now) break;
        // Quadwords due by `now`: one every kPath1CyclesPerQw from kick_.at.
        const u64 due = static_cast<u64>(now - kick_.at) / kPath1CyclesPerQw + 1u;
        const u32 n = static_cast<u32>(std::min<u64>(due, std::min(kick_.qw_left, nq - kick_.qaddr)));
        const u128* src = reinterpret_cast<const u128*>(data_ + kick_.qaddr * 16u);
        const u32 acc = static_cast<u32>(std::min<size_t>(gif_->push(1, std::span<const u128>(src, n)), n));
        kick_.qaddr = (kick_.qaddr + acc) & (nq - 1u);
        kick_.qw_left -= acc;
        kick_.walked += acc;
        kick_.at += static_cast<Cycles>(acc) * kPath1CyclesPerQw;
        if (acc < n) {  // refused / partial: retried later
            kick_.refused = true;
            break;
        }
    }
    const Cycles end = done ? kick_.at : -1;
    if (done) kick_ = Kick{};
    in_kick_ = false;
    if (done && kick_stall_) {
        kick_stall_ = false;
        xgkick_start(kick_stall_qaddr_, end);
    } else if (done && !running_ && end_fn_) {
        // The program ended before its transfer: a VIF1 MSCALF/FLUSH/FLUSHA
        // waiting on PATH1 may go on now.
        end_fn_(end_self_, n_);
    }
    return end;
}

void Vu::gif_path_free() { xgkick_continue(clock_); }

// --- data memory and the VU0 -> VU1 register window ------------------------------

u128 Vu::load_q(u32 qaddr) const {
    u128 v{};
    if (n_ == 0 && peer_) {
        const u32 q = qaddr & kWinMask;
        if (q >= kWinBase && q < kWinEnd) {
            const VuRegs& p = peer_->regs();
            if (q < kWinVi) return p.vf[q - kWinBase];
            if (q < kWinCtrl) {
                v.w[0] = p.vi[q - kWinVi];
                return v;
            }
            switch (q - kWinCtrl + 16u) {
                case ctrl::STATUS: v.w[0] = p.status; break;
                case ctrl::MAC: v.w[0] = p.mac; break;
                case ctrl::CLIP: v.w[0] = p.clip; break;
                case ctrl::R: v.w[0] = p.r; break;
                case ctrl::I: v.w[0] = p.i; break;
                case ctrl::Q: v.w[0] = p.q; break;
                case ctrl::P: v.w[0] = p.p; break;
                case ctrl::TPC: v.w[0] = p.tpc; break;
                case ctrl::CMSAR0: v.w[0] = p.cmsar0; break;
                case ctrl::FBRST: v.w[0] = 0; break;
                case ctrl::VPU_STAT: v.w[0] = peer_->vpu_stat(); break;
                case ctrl::CMSAR1: v.w[0] = p.cmsar1; break;
                default: break;
            }
            return v;
        }
    }
    const u32 off = (qaddr * 16u) & (data_size() - 1u);
    std::memcpy(&v, data_ + off, 16);
    return v;
}

void Vu::store_q(u32 qaddr, const u128& v, unsigned dest) {
    if (n_ == 0 && peer_) {
        const u32 q = qaddr & kWinMask;
        if (q >= kWinBase && q < kWinEnd) {
            VuRegs& p = peer_->regs();
            if (q < kWinVi) {
                const u32 vf = q - kWinBase;
                if (vf != 0)
                    for (unsigned c = 0; c < 4; ++c)
                        if (dest & (8u >> c)) p.vf[vf].w[c] = v.w[c];
                return;
            }
            if (!(dest & DX)) return;  // VI / control live in word x
            const u32 x = v.w[0];
            if (q < kWinCtrl) {
                const u32 vi = q - kWinVi;
                if (vi != 0) p.vi[vi] = static_cast<u16>(x);
                return;
            }
            // Writable like CTC2 (ee_cop2.cpp masks); the rest ignored.
            switch (q - kWinCtrl + 16u) {
                case ctrl::STATUS: p.status = (p.status & stat::CURRENT_MASK) | (x & stat::STICKY_MASK); break;
                case ctrl::CLIP: p.clip = x & 0xFFFFFFu; break;
                case ctrl::R: p.r = x & 0x7FFFFFu; break;
                case ctrl::I: p.i = x; break;
                case ctrl::Q: p.q = x; break;
                case ctrl::TPC: p.tpc = x & 0xFFFFu; break;
                default: VU_COUNT("VU0 window write to a read-only VU1 register"); break;
            }
            return;
        }
    }
    const u32 off = (qaddr * 16u) & (data_size() - 1u);
    for (unsigned c = 0; c < 4; ++c)
        if (dest & (8u >> c)) std::memcpy(data_ + off + 4 * c, &v.w[c], 4);
}

// --- save state ------------------------------------------------------------------------

void Vu::serialize(Stream& s) {
    if (!s.section_begin(n_ ? "VU1S" : "VU0S", 3)) return;
    s.value(running_);
    s.value(pc_);
    s.value(next_pc_);
    s.value(branch_pending_);
    s.value(branch_target_);
    s.value(end_pending_);
    s.value(end_bits_);
    s.value(clock_);
    s.array(vf_ready_);
    for (Pending* p : {&q_, &p_}) {
        s.value(p->active);
        s.value(p->ready);
        s.value(p->value);
        s.value(p->status_bits);
    }
    for (FlagEntry& f : flags_) {
        s.value(f.ready);
        s.value(f.f.mac);
        s.value(f.f.status);
        s.value(f.f.clip);
    }
    s.value(flag_head_);
    s.value(vpu_stat_);
    s.value(fbrst_enables_);
    s.value(kick_.active);
    s.value(kick_.qaddr);
    s.value(kick_.qw_left);
    s.value(kick_.eop);
    s.value(kick_.walked);
    s.value(kick_.at);       // v3 (M8): PATH1 transfer rate
    s.value(kick_.refused);
    s.value(kick_stall_);
    s.value(kick_stall_qaddr_);
    s.value(vif_top_);
    s.value(vif_itop_);
    s.value(ialu_valid_);
    s.value(ialu_vi_);
    s.value(ialu_old_);
    s.value(ialu_next_);
    s.value(pairs_);
    s.value(xgkicks_);
    s.section_end();
    if (s.loading()) {
        pc_ &= pc_mask();
        branch_target_ &= pc_mask();
        flag_head_ %= kFlagRing;
        kick_.qaddr &= data_size() / 16u - 1u;
        ialu_vi_ &= 15u;
        in_kick_ = false;
    }
}

}  // namespace ps2::vu
