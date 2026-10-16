// VU micro-mode core (M5, lane V): one implementation for VU0 and VU1,
// parameterized by the unit index (VU0: 4 KB micro / 4 KB data, VU1: 16 KB /
// 16 KB). Instruction semantics live in vu_ops.h (lane O); this class owns
// the pair loop, the pipeline/stall model, program start/end, the memories
// and XGKICK.
//
// Time. A Vu runs on the EE cycle timeline: one instruction pair per EE
// cycle (TODO(verify): the VU clock equals the EE clock; stalls add
// cycles). `run_to(t)` executes pairs while the unit is running and its
// clock is below t; an idle unit just moves its clock to t. The Machine
// calls run_to after every EE slice (like the IOP), and every EE-visible
// synchronisation point (VPU_STAT read, a COP2 `.I` interlock, VIF MSCAL /
// FLUSH*, BC2) catches the unit up first, so the EE never observes a VU
// that is "behind".
//
// Pair semantics (ps2tek "VU instruction set", TODO(verify) corner cases):
//   - The upper word (FMAC) and the lower word execute in the same cycle.
//     Both read the register file as it was before the pair; the core runs
//     lower first into a LowerOut (buffered), then upper directly on the
//     registers, then commits the LowerOut. When both write the same VF
//     register, the lower write wins.
//   - I bit (upper bit 31): the lower word is the 32-bit immediate loaded
//     into I after the pair; no lower instruction executes.
//   - E bit (upper bit 30): the program ends after the NEXT pair (the
//     delay slot) executes; VPU_STAT running clears, TPC = pc of the pair
//     after the slot, the pipeline drains (pending Q/P/flags land), the end
//     hook fires.
//   - M bit (29, VU0): no effect on the program itself; it releases an EE
//     QMTC2.I / CTC2.I waiting on the running program (run_to_mbit,
//     ee_cop2.cpp).
//   - D bit (28) / T bit (27): stop like E (D/T stop reported in VPU_STAT
//     bits 1/2) and raise INTC VU0/VU1 when FBRST DE/TE for that unit is
//     set; with the enable clear they are ignored.
//   - Branches have one delay slot. A branch inside a delay slot, or an
//     E-bit pair in a delay slot: TODO(verify), recorded in DECISIONS.
//
// Pipeline (the timing the ps2autotests oracles pin, vu/lower/fdivdelay and
// vu/upper/clip; everything else is 1 pair per cycle):
//   - FMAC results (upper writes, and lower LQ/LQI/LQD/MOVE/MR32/MFIR/MFP
//     VF writes) land immediately in the register file but a VF register
//     is not *ready* until kFmacLatency cycles later. A pair that reads a
//     not-ready register stalls (the clock advances) until it is ready.
//   - MAC / status / clip flags: the upper op updates VuRegs::mac/status/
//     clip at once (vu_alu does that), and the core records the new values
//     in a history ring with ready = now + kFlagLatency. Lower flag readers
//     (FSAND/FSEQ/FSOR/FMAND/FMEQ/FMOR/FCAND/FCEQ/FCOR/FCGET) see
//     `flags_visible()`, the newest entry that is ready.
//   - FDIV (DIV/SQRT/RSQRT): the result goes to a pending Q, visible (and
//     the status D/I bits merged) kDivLatency / kSqrtLatency /
//     kRsqrtLatency cycles later. WAITQ stalls until it lands; a second
//     FDIV while one is pending stalls until the first lands.
//   - EFU (E* ops, VU1 only): pending P with a per-op latency (vu_ops
//     returns it); WAITP / a second EFU op stall until it lands.
//   - Integer (VI) writes land at the end of the pair (no stall) and the
//     next pair's integer ops read them, but a conditional branch
//     (IB*) issued right after an integer calculation op (IADD, ISUB, IADDI,
//     IADDIU, ISUBIU, IAND, IOR) still reads that register's old value
//     (`branch_vi`; rule and evidence at the top of vu.cpp).
// At program end the pipeline drains, so the EE (CFC2) always sees the
// final values. The exact cycle rules derived from the oracles (Q lands on
// the absolute clock at issue + 7 / 13 regardless of stalls, the WAITQ pair's
// upper already sees the new Q, EFU stalls end one cycle before P lands,
// TPC after an E bit on a branch pair, XGKICK retry points) are written at
// the top of vu.cpp.
//
// XGKICK (VU1): `vi*16` (wrapping at 16 KB) is the start of a GIF packet
// chain in VU1 data memory. The transfer runs concurrently with the unit
// (ps2tek "XGKICK Pipeline") and PATH1 has no buffer (ps2tek "GIF PATH3
// Masking"), so the GIF reads each quadword from VU1 memory when it moves:
// one quadword every kPath1CyclesPerQw cycles from the end of the pair after
// the XGKICK pair (whose stores it sees), walking tags until EOP and pushing to Gif::push(1, ...). A
// store the program makes before the transfer reaches an address is seen
// (M8 lane L4: Ratchet & Clank's VU1 writes the list's last GIFtag, EOP,
// in the delay slot of `XGKICK` + E bit). A refused or partial push leaves
// the kick pending (resumed by `gif_path_free()`, the next pair or run_to)
// and the transfer resumes from the retry time. A second XGKICK while one
// is pending stalls the VU until the first completes. A kick still moving
// when its program has ended continues in run_to(); when it completes then,
// the end hook fires again so a VIF1 MSCALF/FLUSH waiting on PATH1 re-checks.
// A walk longer than the whole data memory is cut (counted).
//
// VU0 register window (ps2tek): VU0 lower LQ/SQ/ILW/ISW addresses
// 0x4000..0x43FF (quadword 0x400..0x43F) access VU1's VF00-31 (0x400..
// 0x41F), VI00-15 (0x420..0x42F, low 16 bits of word 0) and control
// registers (0x430..0x43F: status, MAC, clip, -, R, I, Q, P, -, -, TPC,
// ...), mirroring the CFC2 numbering 16..31. Other addresses wrap to the
// unit's data size.
//
// Pair decode cache (M9, DECISIONS #85). Each micro-memory pair has one
// pre-decoded entry: the VF registers the pair reads, the I bit, the upper
// op's decoded form and whether the lower word is a no-op. step() compares
// the entry's raw 64 bits with micro memory at every fetch and decodes
// again when they differ, so no writer (VIF MPG, EE stores through the
// host-mapped micro window, HLE copies, reset, state loads) needs an
// invalidation hook. The cache is derived data, never serialized;
// set_pair_cache(false) runs the uncached decoder (the lockstep tests).
#pragma once
#include <memory>

#include "common/types.h"
#include "vu/vu_ops.h"
#include "vu/vu_regs.h"

namespace ps2 {
class Stream;
class Scheduler;
}

namespace ps2::gs {
class Gif;
}

namespace ps2::ee {
class Intc;
}

namespace ps2::vu {

namespace jit {
class VuJit;
struct VuAccess;
}  // namespace jit

inline constexpr unsigned kFmacLatency = 4;  ///< VF write -> ready (TODO(verify))
inline constexpr unsigned kFlagLatency = 4;  ///< MAC/status/clip write -> visible to lower readers
inline constexpr unsigned kDivLatency = 7;   ///< DIV -> Q (ps2tek; fdivdelay pins it)
inline constexpr unsigned kSqrtLatency = 7;
inline constexpr unsigned kRsqrtLatency = 13;
/// PATH1 (XGKICK) transfer rate: EE cycles per quadword. TODO(verify): one
/// 128-bit GIF transfer per bus cycle (bus = EE / 2) is assumed.
inline constexpr unsigned kPath1CyclesPerQw = 2;

/// VPU_STAT bits for one unit (VU1's are these shifted left by 8).
namespace vpu {
inline constexpr u32 RUNNING = 1u << 0;  ///< VBS: executing a micro program
inline constexpr u32 DSTOP = 1u << 1;    ///< VDS: stopped by a D bit
inline constexpr u32 TSTOP = 1u << 2;    ///< VTS: stopped by a T bit
inline constexpr u32 FDIV_BUSY = 1u << 3;
inline constexpr u32 IBIT = 1u << 4;     ///< (unused)
inline constexpr u32 EFU_BUSY = 1u << 5; ///< VU1 only; (VU1 bit 11 = "VIF1/XGKICK busy" not modelled)
}  // namespace vpu

/// FBRST bits for one unit (VU1's are these shifted left by 8).
namespace fbrst {
inline constexpr u32 FB = 1u << 0;  ///< force break
inline constexpr u32 RS = 1u << 1;  ///< reset
inline constexpr u32 DE = 1u << 2;  ///< D-bit interrupt enable
inline constexpr u32 TE = 1u << 3;  ///< T-bit interrupt enable
}  // namespace fbrst

/// Flag values as a lower flag-reading instruction sees them.
struct FlagSnapshot {
    u32 mac = 0, status = 0, clip = 0;
};

class Vu {
public:
    /// n = 0 or 1. `micro` / `data` point at EeMemory's buffers (sizes by
    /// unit). `gif` is VU1's XGKICK target (null for VU0); `intc` gets
    /// VU0/VU1 D/T interrupts. `peer` (set_peer, VU0 only) is VU1 for the
    /// 0x4000 register window.
    Vu(unsigned n, VuRegs& regs, u8* micro, u8* data, ee::Intc& intc, gs::Gif* gif);
    ~Vu();
    Vu(const Vu&) = delete;
    Vu& operator=(const Vu&) = delete;

    void set_peer(Vu* vu1) { peer_ = vu1; }
    /// Called when a program ends (E bit, D/T stop, force break), after the
    /// pipeline drained, and again when an XGKICK transfer completes after
    /// its program ended. Machine routes it to the VIF (re-check VEW/VGW,
    /// kick DMAC).
    void set_end_hook(void* self, void (*fn)(void* self, unsigned n)) {
        end_self_ = self;
        end_fn_ = fn;
    }

    unsigned index() const { return n_; }
    u32 micro_size() const { return n_ ? 0x4000u : 0x1000u; }
    u32 data_size() const { return n_ ? 0x4000u : 0x1000u; }
    u8* micro() { return micro_; }
    /// M12 S6: micro memory was written (VIF MPG, the EE's window through
    /// the bus, Copy, ELF loads, reset, state loads, the tests' loaders).
    /// Every writer calls it; the check build's VU1 JIT aborts on one that
    /// did not (vu_jit.cpp, the shadow verify).
    void micro_written() { ++micro_epoch_; }
    u64 micro_epoch() const { return micro_epoch_; }
    u8* data() { return data_; }
    VuRegs& regs() { return r_; }
    const VuRegs& regs() const { return r_; }

    /// Power-on / FBRST RS: stop, clear the pipeline and registers (VuRegs::
    /// reset), clear VPU_STAT for this unit. Memories are untouched.
    void reset();
    /// Start a micro program at `pc_dwords` (instruction-pair index, the
    /// CMSAR / MSCAL immediate), masked to the micro size. A start while
    /// running is a caller bug (VIF waits, EE waits via interlock): counted,
    /// the running program is restarted at the new pc.
    /// Starts a program at `pc_dwords`. With a scheduler (set_scheduler), an
    /// idle unit's clock first moves up to the starter's time (M12 S4).
    void start(u32 pc_dwords);
    /// M12 S4 (DECISIONS #125): the machine's scheduler, whose now() is the
    /// starter's clock (the EE, a DMA step, VU1 itself). With one, an idle
    /// unit's clock stays where its program ended instead of following
    /// run_to's target, and start() moves it up to the starter's time.
    /// Without one (unit tests), the old rule: idle units follow run_to.
    void set_scheduler(const Scheduler* s) { sched_ = s; }
    /// The unit's clock, for Scheduler::set_clock while it runs.
    const Cycles* clock_ptr() const { return &clock_; }
    /// FBRST FB: stop now (VPU_STAT running clears, end hook fires).
    void force_break();
    bool busy() const { return running_; }
    /// Inside run_to / run_to_idle / run_to_mbit or an XGKICK transfer step
    /// (C2: a VIF1 catch-up must not run the unit from its own hooks).
    bool in_run() const { return in_run_ || in_kick_; }

    /// Execute until this unit's clock reaches `t` (EE cycles) or it stops.
    void run_to(Cycles t);
    /// Run until the program ends, at most `max_pairs` pairs (counted when the
    /// cap trips). For the COP2 interlock and tests. Returns !busy().
    bool run_to_idle(u64 max_pairs = kRunToIdleCap);
    static constexpr u64 kRunToIdleCap = 1u << 24;
    /// Run until a pair with the M bit (upper bit 29) has executed or the
    /// program ends, at most `max_pairs` pairs (counted when the cap
    /// trips): the QMTC2.I / CTC2.I interlock (ps2tek "VU Instruction
    /// Format": the M bit ends the interlock on a single QMTC2.I/CTC2.I).
    /// Returns true if the wait ended.
    bool run_to_mbit(u64 max_pairs = kRunToIdleCap);

    Cycles clock() const { return clock_; }
    void set_clock(Cycles t) { clock_ = t; }

    /// This unit's VPU_STAT bits (vpu::*, unshifted).
    u32 vpu_stat() const { return vpu_stat_; }
    /// Apply this unit's FBRST bits (fbrst::*, unshifted); DE/TE are kept.
    void write_fbrst(u32 bits);

    /// GIF PATH1 became free: retry a pending XGKICK (VU1).
    void gif_path_free();
    bool xgkick_pending() const { return kick_.active; }

    // --- used by vu_ops (lane O) -----------------------------------------------------

    /// Data memory quadword `qaddr` (address / 16). VU0: 0x400..0x43F is the
    /// VU1 register window, everything else wraps to 4 KB; VU1 wraps to 16 KB.
    u128 load_q(u32 qaddr) const;
    /// Store the lanes of `v` selected by `dest` (vu::Dest order) to `qaddr`.
    void store_q(u32 qaddr, const u128& v, unsigned dest);
    /// The flags a lower instruction sees this cycle.
    FlagSnapshot flags_visible() const;
    /// The current Q / P as a lower/upper instruction sees them this cycle
    /// (the pending value once it has landed).
    u32 q_visible() const;
    u32 p_visible() const;
    /// VI register `i` as a conditional branch (IBEQ .. IBGEZ) reads it:
    /// the value before the integer calculation op of the pair issued on
    /// the previous cycle, if that op wrote `i`; vi[i] otherwise.
    u16 branch_vi(unsigned i) const {
        i &= 15u;
        if (ialu_valid_ && ialu_vi_ == i && clock_ == ialu_next_) return ialu_old_;
        return r_.vi[i];
    }
    /// The pc (pair index) of the instruction being executed, for
    /// BAL/JALR link values and branch targets.
    u32 pc() const { return pc_; }
    /// VIF TOP / ITOP as XTOP / XITOP read them (the VIF sets them at MSCAL*).
    u32 vif_top() const { return vif_top_; }
    u32 vif_itop() const { return vif_itop_; }
    void set_vif_tops(u32 top, u32 itop) {
        vif_top_ = top;
        vif_itop_ = itop;
    }

    /// M9: turn the pair decode cache on (the default) or off. Either way
    /// the unit behaves identically; off decodes every pair at every step.
    void set_pair_cache(bool on);
    bool pair_cache() const { return cache_ != nullptr; }
    /// M9: use the specialized pair handlers (the default) or run every
    /// pair through the Generic one, the pre-M9 step() body (lockstep tests).
    void set_fast_pairs(bool on);
    bool fast_pairs() const { return fast_; }
    /// M9: run_to through the block JIT (vu/jit/vu_jit.h; VU1 only, and only
    /// with the fast pairs on). Behaves identically either way.
    void set_jit(bool on);
    bool jit() const { return jit_ != nullptr; }
    const jit::VuJit* jit_stats() const { return jit_.get(); }
    jit::VuJit* jit_diag() { return jit_.get(); }  ///< diagnostics switches (bench --jit-stats)

    // --- statistics ----------------------------------------------------------------
    u64 pairs() const { return pairs_; }
    u64 xgkicks() const { return xgkicks_; }

    void serialize(Stream& s);  ///< "VU0S" / "VU1S" v3 (pipeline + run state; not VuRegs)

private:
    friend class jit::VuJit;
    friend struct jit::VuAccess;
    /// Execute one pair at pc_ (including stalls), advancing clock_.
    void step();
    void end_program(u32 stop_bits);
    void drain_pipeline();
    /// Start a PATH1 transfer at `qaddr`; its first quadword moves at `at`.
    void xgkick_start(u32 qaddr, Cycles at);
    /// Move the pending transfer's quadwords due by `now` (as far as the GIF
    /// accepts). Returns the time the transfer that completed in this call
    /// ended (after its last quadword), or -1 if none did.
    Cycles xgkick_continue(Cycles now);
    /// A stalled second XGKICK: move the first transfer up to `limit`; if it
    /// completed, the unit resumes at its end (clock_) and the second one
    /// starts. False while it is still pending.
    bool resolve_kick_stall(Cycles limit);
    // Lane V helpers.
    u32 pc_mask() const { return micro_size() / 8u - 1u; }
    /// Land a pending Q (and P when ready or `force_p`); true if status changed.
    bool land_pending(bool force_p);
    /// M12 S5 (DECISIONS #126): a Generic lower op inside a VU1 JIT block
    /// (not XGKICK, not a branch), split around the upper op as step_body
    /// runs it. jit_lower_pre: exec_lower plus the FDIV / EFU / WAIT stall
    /// (the clock may move); true if a landing changed the flags.
    /// jit_lower_post: the integer-branch bookkeeping and commit_lower; true
    /// if it wrote status / clip. `jit_lo_` holds the op between the two
    /// (host side, never saved: it lives inside one pair).
    bool jit_lower_pre(u32 lower);
    bool jit_lower_post();
    LowerOut jit_lo_{};
    /// Push the current MAC/status/clip to the flag ring, visible at `ready`.
    void push_flags(Cycles ready);
    /// Reset the flag ring to one visible entry holding the register values.
    void seed_flags();

    /// One decoded pair (see "Pair decode cache" above).
    /// M9: the lower word's class for the specialized pair handlers
    /// (step_t). The fast classes have no Q/P, flag, WAIT or XGKICK effect;
    /// everything else (and the I bit) is Generic, the exec_lower path.
    enum class Lo : u8 { Nop, Generic, IAlu, LoadQ, StoreQ, MoveVf, Branch, Flags };
    /// The fast lower classes' operations (Decoded::op).
    struct FastOp {
        enum : u8 {
            IADD, ISUB, IADDI, IAND, IOR, IADDIU, ISUBIU,              // Lo::IAlu
            LQ, LQI, LQD, ILW, ILWR,                                   // Lo::LoadQ
            SQ, SQI, SQD, ISW, ISWR,                                   // Lo::StoreQ
            MOVE, MR32, MFIR, MTIR,                                    // Lo::MoveVf
            FCEQ, FCSET, FCAND, FCOR, FSEQ, FSSET, FSAND, FSOR, FMEQ, FMAND, FMOR, FCGET,  // Lo::Flags
            B, BAL, JR, JALR, IBEQ, IBNE, IBLTZ, IBGTZ, IBLEZ, IBGEZ,  // Lo::Branch
        };
    };
    struct Decoded;
    using PairFn = void (*)(Vu&, const Decoded&);
    struct Decoded {
        u64 raw = 0;  ///< lower | upper << 32, as in micro memory
        bool valid = false;
        bool ibit = false;
        bool lower_nop = false;  ///< lower_is_nop (never with the I bit)
        u32 vf_read = 0;         ///< VF registers the pair reads (vf0 cleared)
        UpperDecoded up{};
        PairFn fn = nullptr;     ///< step_t for (lo, up.nop)
        UpperFn upfn = nullptr;  ///< upper_fast_fn(up), null: exec_upper
        Lo lo = Lo::Generic;
        u8 op = 0;               ///< the fast class's operation (vu.cpp FastOp)
        u8 it = 0, is = 0, id = 0, ft = 0, fs = 0, dest = 0;
        u32 imm = 0;             ///< imm11 / imm15 / imm5 as the op needs it (sign-extended)
    };
    static void decode_pair(Decoded& d, u64 raw, bool fast);
    static void classify_lower(Decoded& d, u32 lower, bool fast);
    template <Lo L>
    static PairFn pick(bool unop);

public:
    template <Lo L, bool UNop>
    static void step_t(Vu& vu, const Decoded& d);

private:
    template <Lo L, bool UNop>
    void step_body(const Decoded& d);

    unsigned n_;
    VuRegs& r_;
    u8* micro_;
    u8* data_;
    ee::Intc& intc_;
    gs::Gif* gif_;
    Vu* peer_ = nullptr;
    void* end_self_ = nullptr;
    void (*end_fn_)(void*, unsigned) = nullptr;
    std::unique_ptr<Decoded[]> cache_;  ///< micro_size() / 8 entries, or null (off)
    bool fast_ = true;                  ///< specialized pair handlers (set_fast_pairs)
    std::unique_ptr<jit::VuJit> jit_;   ///< set_jit (derived, never saved)

public:
    // Pipeline and run state (lane V may add fields; all of it is serialized).
    // Public so vu_ops (lane O) and tests can inspect it; only the core
    // mutates it outside of LowerOut commits.
    struct Pending {
        bool active = false;
        Cycles ready = 0;
        u32 value = 0;
        u32 status_bits = 0;  ///< FDIV: D/I bits merged into status when it lands
    };
    struct FlagEntry {
        Cycles ready = 0;
        FlagSnapshot f{};
    };
    static constexpr unsigned kFlagRing = 8;

    bool running_ = false;
    u32 pc_ = 0;              ///< current pair index
    u32 next_pc_ = 0;
    bool branch_pending_ = false;
    u32 branch_target_ = 0;
    bool end_pending_ = false;  ///< E/D/T bit seen: stop after the delay-slot pair
    u32 end_bits_ = 0;
    Cycles clock_ = 0;
    const Scheduler* sched_ = nullptr;  ///< set_scheduler (wiring, not saved)
    Cycles vf_ready_[32]{};   ///< clock at which vf[i] is ready (FMAC latency)
    Pending q_{}, p_{};
    FlagEntry flags_[kFlagRing]{};
    unsigned flag_head_ = 0;
    u32 vpu_stat_ = 0;
    u32 fbrst_enables_ = 0;   ///< DE/TE bits
    struct Kick {
        bool active = false;
        u32 qaddr = 0;        ///< next quadword to push
        u32 qw_left = 0;      ///< data quadwords left in the current tag (0 = tag next)
        bool eop = false;     ///< the current tag has EOP
        Cycles at = 0;        ///< clock at which the next quadword moves
        bool refused = false; ///< the GIF refused the last push: resume from the retry time
        u32 walked = 0;       ///< quadwords walked (cap)
    } kick_{};
    bool kick_stall_ = false;  ///< a second XGKICK waits for kick_
    u32 kick_stall_qaddr_ = 0;
    u32 vif_top_ = 0, vif_itop_ = 0;
    // The last pair's integer calculation write, for branch_vi: register,
    // its value before the write, and the clock the next pair issues at
    // for the old value to apply (a stalled branch sees the new value).
    bool ialu_valid_ = false;
    u8 ialu_vi_ = 0;
    u16 ialu_old_ = 0;
    Cycles ialu_next_ = 0;
    /// M12 S6: bumped by every writer of micro memory (micro_written). The
    /// VU1 JIT's blocks compare one word on entry instead of their bytes.
    /// Derived (host-side), never saved: a load and a reset bump it.
    u64 micro_epoch_ = 1;  ///< 64-bit: never comes round again (H1)
    bool in_kick_ = false;     ///< re-entrancy guard for xgkick_continue (transient: false between calls, not saved)
    bool in_run_ = false;      ///< in_run() (transient, not saved)
    struct RunScope {
        bool& f;
        bool was;
        explicit RunScope(bool& flag) : f(flag), was(flag) { f = true; }
        ~RunScope() { f = was; }
    };

    u64 pairs_ = 0;
    u64 xgkicks_ = 0;
};

}  // namespace ps2::vu
