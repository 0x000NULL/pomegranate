#include "vu/jit/vu_jit.h"

#include <bit>
#include <cstddef>
#include <cstring>
#include <functional>
#include <vector>

#include "common/ps2float_avx512.h"
#include "ee/jit/x64_emitter.h"
#include "vu/jit/fmac_emit.h"
#include "vu/vu.h"
#include "vu/vu_ops.h"
#include "vu/vu_regs.h"

namespace ps2::vu::jit {

using namespace ::ps2::ee::jit;  // the x86-64 emitter and executable memory

namespace {

// Host register roles inside compiled code (callee-saved on SysV and Win64):
//   rbx  Vu* (M12 S6 measured a bias that put the run-state fields in 8-bit
//        reach at 5-7% slower, with the field reorder it needed: not kept)
//   rbp  the FMAC constant table (fmac_table(), M12 S3: a low register keeps the two-byte VEX form)
//   r12  the unit's clock (Vu::clock_ is stored before helper calls / exits)
//   r13  the current pair's "flags changed" (0/1)
//   r14  VuRegs* + kRegBias (M12 S6: the scalars, vi and vf0-vf9 in 8-bit reach)
//   r15  VU1 data memory
//   rsi  VU1 micro memory, for the check build's shadow verify only (helpers clobber it on SysV)
// Stack frame:
//   [rsp + 0..31]   Win64 shadow space for helper calls
//   [rsp + 32..39]  UpperOut for the upper op
//   [rsp + 48..63]  the lower op's VF / VI value read before the upper op
//   [rsp + 64..71]  the run_to target t
//   [rsp + 72]      u8 1 once a block was entered by chaining (M12 S5)
constexpr s32 kUo = 32;
constexpr s32 kTmp = 48;
constexpr s32 kT = 64;
constexpr s32 kChained = 72;
constexpr s32 kFrame = 88;  // 8 pushes + 88 + return address = 160: rsp 16-aligned at calls
constexpr Reg kSaved[] = {RBX, RBP, R12, R13, R14, R15, RSI, RDI};

#if defined(_WIN32)
constexpr Reg kArg0 = RCX, kArg1 = RDX, kArg2 = R8;
#else
constexpr Reg kArg0 = RDI, kArg1 = RSI, kArg2 = RDX;
#endif

static_assert(std::is_standard_layout_v<UpperOut> && offsetof(UpperOut, vf_written) == 0 &&
              sizeof(UpperOut::vf_written) == 4 && offsetof(UpperOut, acc_written) == 4 &&
              offsetof(UpperOut, flags_written) == 5 && offsetof(UpperOut, clip_written) == 6 && sizeof(UpperOut) == 8);
static_assert(std::is_standard_layout_v<VuRegs> && sizeof(u128) == 16);
/// M12 S6: R14 points this far into the VuRegs, so its first 256 bytes
/// (acc, the scalars, vi, vf0-vf9) take 8-bit displacements.
constexpr s32 kRegBias = 128;
static_assert(offsetof(VuRegs, vf) + 16 * 10 <= 2 * kRegBias);

constexpr u32 kUpperE = 1u << 30;
constexpr u32 kUpperD = 1u << 28;
constexpr u32 kUpperT = 1u << 27;

}  // namespace

/// Byte offsets of the Vu fields the generated code touches, from a live
/// unit (Vu is not standard layout).
struct Offs {
    s32 clock, pc, next_pc, running, branch_pending, branch_target, end_pending, end_bits, vf_ready;
    s32 q_active, p_active, q_ready, p_ready, q_value, flags, flag_head, kick_active, kick_refused, kick_at, kick_stall;
    s32 ialu_valid, ialu_vi, ialu_old, ialu_next, pairs;
    s32 micro_epoch;  ///< M12 S6
};

namespace {

// Helpers the generated code calls (plain functions, the host ABI).
void h_kick(Vu* vu);
u32 h_land(Vu* vu);
u32 h_lower_pre(Vu* vu, u32 lower);
u32 h_lower_post(Vu* vu);
void h_upper(Vu* vu, u32 op, UpperOut* out);
u32 h_flags(Vu* vu, u32 packed, u32 imm);

}  // namespace

/// Friend-side access to the Vu for the compiler and the helpers.
struct VuAccess {
    static Offs offsets(Vu& v) {
        const char* b = reinterpret_cast<const char*>(&v);
        auto off = [b](const void* p) { return static_cast<s32>(reinterpret_cast<const char*>(p) - b); };
        Offs o{};
        o.clock = off(&v.clock_);
        o.pc = off(&v.pc_);
        o.next_pc = off(&v.next_pc_);
        o.running = off(&v.running_);
        o.branch_pending = off(&v.branch_pending_);
        o.branch_target = off(&v.branch_target_);
        o.end_pending = off(&v.end_pending_);
        o.end_bits = off(&v.end_bits_);
        o.vf_ready = off(&v.vf_ready_[0]);
        o.q_active = off(&v.q_.active);
        o.p_active = off(&v.p_.active);
        o.q_ready = off(&v.q_.ready);
        o.p_ready = off(&v.p_.ready);
        o.q_value = off(&v.q_.value);
        o.flags = off(&v.flags_[0]);
        o.flag_head = off(&v.flag_head_);
        o.kick_active = off(&v.kick_.active);
        o.kick_refused = off(&v.kick_.refused);
        o.kick_at = off(&v.kick_.at);
        o.kick_stall = off(&v.kick_stall_);
        o.ialu_valid = off(&v.ialu_valid_);
        o.ialu_vi = off(&v.ialu_vi_);
        o.ialu_old = off(&v.ialu_old_);
        o.ialu_next = off(&v.ialu_next_);
        o.pairs = off(&v.pairs_);
        o.micro_epoch = off(&v.micro_epoch_);
        return o;
    }
    static void kick(Vu* v) { v->xgkick_continue(v->clock_); }
#if defined(PS2EMU_CHECK)
    /// M12 S6: a block's epoch matched but its pairs changed: a writer of
    /// micro memory skipped Vu::micro_written.
    [[noreturn]] static void shadow_fail(Vu* v) {
        std::fprintf(stderr, "VU%u JIT: micro memory changed without micro_written (pc %u)\n", v->n_, v->pc_);
        std::abort();
    }
#endif
    static u32 land(Vu* v) { return v->land_pending(false) ? 1u : 0u; }
    static u32 lower_pre(Vu* v, u32 lower) { return v->jit_lower_pre(lower) ? 1u : 0u; }
    static u32 lower_post(Vu* v) { return v->jit_lower_post() ? 1u : 0u; }
    /// Vu::step_body's Flags class: the value the reader sees and its
    /// commit (VI, or the sticky status / clip for FSSET / FCSET).
    static u32 flags(Vu* v, u32 packed, u32 imm) {
        const u32 op = packed & 0xFFu, it = (packed >> 8) & 15u, is = (packed >> 16) & 15u;
        const FlagSnapshot f = v->flags_visible();
        VuRegs& r = v->r_;
        auto set_vi = [&](u32 n, u32 val) {
            if (n != 0) r.vi[n] = static_cast<u16>(val);
        };
        switch (op) {
            case F::FCEQ: set_vi(1, (f.clip & 0xFFFFFFu) == imm ? 1u : 0u); return 0;
            case F::FCSET: r.clip = imm & 0xFFFFFFu; return 1;
            case F::FCAND: set_vi(1, (f.clip & imm) != 0 ? 1u : 0u); return 0;
            case F::FCOR: set_vi(1, ((f.clip | imm) & 0xFFFFFFu) == 0xFFFFFFu ? 1u : 0u); return 0;
            case F::FSEQ: set_vi(it, (f.status & 0xFFFu) == imm ? 1u : 0u); return 0;
            case F::FSSET: r.status = (r.status & stat::CURRENT_MASK) | (imm & stat::STICKY_MASK); return 1;
            case F::FSAND: set_vi(it, f.status & imm); return 0;
            case F::FSOR: set_vi(it, (f.status & 0xFFFu) | imm); return 0;
            case F::FMEQ: set_vi(it, (f.mac & 0xFFFFu) == r.vi[is] ? 1u : 0u); return 0;
            case F::FMAND: set_vi(it, f.mac & r.vi[is]); return 0;
            case F::FMOR: set_vi(it, (f.mac & 0xFFFFu) | r.vi[is]); return 0;
            default: set_vi(it, f.clip & 0xFFFu); return 0;  // FCGET
        }
    }
    static u8* micro(Vu& v) { return v.micro_; }
    static u64 micro_epoch(const Vu& v) { return v.micro_epoch_; }
    static u8* data(Vu& v) { return v.data_; }
    static VuRegs& regs(Vu& v) { return v.r_; }
    static u32 pc(const Vu& v) { return v.pc_; }
    static u32 pc_mask(const Vu& v) { return v.pc_mask(); }
    static void decode(Vu::Decoded& d, u64 raw) { Vu::decode_pair(d, raw, true); }
    using Decoded = Vu::Decoded;
    using Lo = Vu::Lo;
    using F = Vu::FastOp;
};

namespace {

void h_kick(Vu* vu) { VuAccess::kick(vu); }
u32 h_land(Vu* vu) { return VuAccess::land(vu); }
u32 h_lower_pre(Vu* vu, u32 lower) { return VuAccess::lower_pre(vu, lower); }
u32 h_lower_post(Vu* vu) { return VuAccess::lower_post(vu); }
void h_upper(Vu* vu, u32 op, UpperOut* out) { exec_upper(*vu, op, *out); }
u32 h_flags(Vu* vu, u32 packed, u32 imm) { return VuAccess::flags(vu, packed, imm); }

using Decoded = VuAccess::Decoded;
using Lo = VuAccess::Lo;
using F = VuAccess::F;

/// M12 S5: a Generic lower op run by the jit_lower_pre / jit_lower_post
/// helpers inside a block: every one but XGKICK (it can stall the unit on
/// PATH1) and the branch opcodes (never Generic with the fast decoder; kept
/// out in case).
bool helper_lower(const Decoded& d) {
    if (d.ibit || d.lo != Lo::Generic) return false;
    const u32 lower = static_cast<u32>(d.raw);
    const u32 op = lower >> 25;
    if (op >= 0x20u && op <= 0x2Fu) return false;  // B, BAL, JR, JALR, IBxx
    if (op == 0x40u && (lower & 0x3Fu) >= 0x3Cu && ((((lower >> 6) & 0x1Fu) << 2) | (lower & 3u)) == 0x6Cu)
        return false;  // XGKICK
    return true;
}

/// Can the JIT run this pair (see vu_jit.h)?
bool translatable(const Decoded& d) {
    const u32 upper = static_cast<u32>(d.raw >> 32);
    if (upper & (kUpperD | kUpperT)) return false;
    return d.ibit || d.lo != Lo::Generic || helper_lower(d);
}
bool is_branch(const Decoded& d) { return !d.ibit && d.lo == Lo::Branch; }

class Compiler {
public:
    Compiler(Vu& vu, const Offs& o, u64* upper_calls, const u8* const* chain, u64* chained, VuJit::Slot* slot)
        : vu_(vu),
          o_(o),
          mask_(VuAccess::pc_mask(vu)),
          upper_calls_(upper_calls),
          chain_(chain),
          chained_(chained),
          slot_(slot) {}

    /// Emits the block at `pc`; false if its first pair is not translated.
    bool build(u32 pc);
    X64& code() { return a_; }
    unsigned pairs() const { return pairs_; }
    /// Offset of the chain entry (verify on entry, after the prologue).
    u32 chain_off() const { return chain_off_; }

private:
    void call(const void* fn) {
        a_.mov_imm64(RAX, reinterpret_cast<u64>(fn));
        a_.call(RAX);
    }
    void flush_clock() { a_.store64(mem(RBX, o_.clock), R12); }
    /// The register file through R14, which points kRegBias past it.
    static Mem rg(s32 off) { return mem(R14, off - kRegBias); }
    Mem vi(unsigned n) const { return rg(static_cast<s32>(offsetof(VuRegs, vi) + 2u * (n & 15u))); }
    Mem vf(unsigned n, unsigned c) const {
        return rg(static_cast<s32>(offsetof(VuRegs, vf) + 16u * (n & 31u) + 4u * c));
    }
    /// eax = (vi[n] + imm) & 0xFFFF as a data offset: (qaddr * 16) & 0x3FFF.
    void qaddr_off(unsigned n, u32 imm, s32 add) {
        a_.movzx16(RAX, vi(n));
        const s32 k = static_cast<s32>(imm) + add;
        if (k != 0) a_.alu_imm(ADD, RAX, k, false);
        a_.alu_imm(AND, RAX, 0xFFFF, false);
        a_.shift_imm(SHL, RAX, 4, false);
        a_.alu_imm(AND, RAX, 0x3FF0, false);
    }
    /// vi[n] = low 16 bits of `r` (n != 0: set_vi).
    void set_vi(unsigned n, Reg r) {
        if ((n & 15u) != 0) a_.store16(vi(n), r);
    }
    /// The lanes of `dest` from [src + 4c] to vf[n]; vf_ready_[n] = clock + 4.
    void write_vf(unsigned n, unsigned dest, const Mem& src) {
        if ((n & 31u) == 0 || dest == 0) return;
        if (dest == 15u && avx_) {  // M12 S5: one 16-byte move
            a_.vmovdqu_load(3, src);
            a_.vmovdqu_store(vf(n, 0), 3);
        } else {
            for (unsigned c = 0; c < 4; ++c) {
                if (!(dest & (8u >> c))) continue;
                Mem s = src;
                s.disp += static_cast<s32>(4 * c);
                a_.load32(RCX, s);
                a_.store32(vf(n, c), RCX);
            }
        }
        a_.lea(RCX, mem(R12, 4));
        a_.store64(mem(RBX, static_cast<s32>(o_.vf_ready + 8 * (n & 31u))), RCX);
    }
    /// eax = branch_vi(n) as a signed 16-bit value.
    void branch_vi(unsigned n, Reg dst) {
        n &= 15u;
        const X64::Label use_new = a_.new_label(), done = a_.new_label();
        a_.cmp8_imm(mem(RBX, o_.ialu_valid), 0);
        a_.jcc8(CC_E, use_new);
        a_.cmp8_imm(mem(RBX, o_.ialu_vi), static_cast<u8>(n));
        a_.jcc8(CC_NE, use_new);
        a_.alu(CMP, R12, mem(RBX, o_.ialu_next), true);
        a_.jcc8(CC_NE, use_new);
        a_.movsx16_32(dst, mem(RBX, o_.ialu_old));
        a_.jmp8(done);
        a_.bind(use_new);
        a_.movsx16_32(dst, vi(n));
        a_.bind(done);
    }
    /// `exit`: this pair's exit stub (pc and pairs_ as before the pair).
    /// `last`: the block's last pair (it stores pc; the others leave it to
    /// the stubs and the next pair, M12 S5).
    void pair(u32 pc, const Decoded& d, bool delay_slot, bool last, X64::Label exit);
    /// The upper op through its handler (`count`: the handler-call statistic).
    void upper_call(const Decoded& d, u32 upper, bool count);
    /// M12 S5: cold paths emitted after the block's exit stubs, out of the
    /// hot instruction stream.
    std::vector<std::function<void()>> cold_;
    X64::Label push_ = 0;  ///< the block's flag-push subroutine, once has_push_
    bool has_push_ = false;
    /// M12 S6: one XGKICK body and one Q / P landing body per block, called
    /// from a short per-pair stub in the cold stream (a copy per pair before).
    X64::Label kick_sub_ = 0, land_sub_ = 0;
    bool has_kick_ = false, has_land_ = false;
    /// A helper call from inside a called subroutine: the return address
    /// takes 8 bytes, so 40 more keep rsp 16-aligned and give Win64 its
    /// shadow space clear of that address.
    static constexpr s32 kSubFrame = 40;
    bool ialu_zero_ = false;  ///< Vu::ialu_valid_ known 0 at this point of the block
    const bool avx_ = ps2f::avx512::enabled();  ///< VEX moves allowed (AVX-512 hosts have AVX)
    /// pc_ = next_pc_ = `pc` (the pair about to run).
    void store_pc(u32 pc) {
        a_.store32_imm(mem(RBX, o_.pc), pc);
        a_.store32_imm(mem(RBX, o_.next_pc), pc);
    }

    Vu& vu_;
    const Offs& o_;
    const u32 mask_;
    u64* upper_calls_;  ///< VuJit::upper_calls, or nullptr
    const u8* const* chain_;  ///< VuJit::chain_ (by pc)
    u64* chained_;            ///< VuJit::chained, or nullptr (stats off)
    VuJit::Slot* slot_;       ///< M12 S6: this version's identity (the chain entry addresses its epoch word)
    X64 a_;
    unsigned pairs_ = 0;
    u32 chain_off_ = 0;
};

void Compiler::upper_call(const Decoded& d, u32 upper, bool count) {
    flush_clock();  // Q-source ops read q_visible()
    a_.store32_imm(mem(RSP, kUo), 0xFFFFFFFFu);  // vf_written = -1
    a_.store32_imm(mem(RSP, kUo + 4), 0);        // acc / flags / clip written = false
    if (upper_calls_ && count) {
        a_.mov_imm64(RAX, reinterpret_cast<u64>(upper_calls_ + VuJit::upper_key(upper) * 4 + (d.upfn ? 1 : 0)));
        a_.alu_imm(ADD, mem(RAX), 1, true);
    }
    a_.mov64(kArg0, RBX);
    a_.mov_imm32(kArg1, upper);
    a_.lea(kArg2, mem(RSP, kUo));
    call(d.upfn ? reinterpret_cast<const void*>(d.upfn) : reinterpret_cast<const void*>(&h_upper));
    const X64::Label nw = a_.new_label();
    a_.movsxd(RAX, mem(RSP, kUo));
    a_.test(RAX, RAX, false);
    a_.jcc8(CC_LE, nw);
    a_.lea(RCX, mem(R12, 4));
    a_.store64(mem(RBX, RAX, 8, o_.vf_ready), RCX);
    a_.bind(nw);
    a_.movzx8(RAX, mem(RSP, kUo + 5));
    a_.alu(OR, R13, RAX, false);
    a_.movzx8(RAX, mem(RSP, kUo + 6));
    a_.alu(OR, R13, RAX, false);
}

void Compiler::pair(u32 pc, const Decoded& d, bool delay_slot, bool last, X64::Label exit) {
    const u32 lower = static_cast<u32>(d.raw), upper = static_cast<u32>(d.raw >> 32);
    const bool helper = helper_lower(d);    // M12 S5: FDIV / EFU / WAIT / XTOP / ... via helpers
    const Lo L = d.ibit ? Lo::Generic : d.lo;  // Generic here = the I-bit pair, or `helper`

    // run_to's loop condition (running_ and no XGKICK stall hold inside a block).
    a_.alu(CMP, R12, mem(RSP, kT), true);
    a_.jcc(CC_GE, exit);

    // step(): a due XGKICK transfer moves first (M12 S5: out of line).
    {
        const X64::Label cold = a_.new_label(), back = a_.new_label();
        a_.cmp8_imm(mem(RBX, o_.kick_active), 0);
        a_.jcc(CC_NE, cold);
        a_.bind(back);
        if (!has_kick_) {
            has_kick_ = true;
            kick_sub_ = a_.new_label();
            cold_.push_back([this] {
                // The transfer is due (the stub checked). eax = this pair's
                // pc on entry; eax = 1 on return when the block must be left
                // (the transfer changed the run state).
                const X64::Label done = a_.new_label();
                a_.bind(kick_sub_);
                flush_clock();
                a_.store32(mem(RBX, o_.pc), RAX);  // the transfer's hooks see the unit at this pair
                a_.store32(mem(RBX, o_.next_pc), RAX);
                a_.mov64(kArg0, RBX);
                a_.alu_imm(SUB, RSP, kSubFrame, true);
                call(reinterpret_cast<const void*>(&h_kick));
                a_.alu_imm(ADD, RSP, kSubFrame, true);
                a_.mov_imm32(RAX, 1);
                a_.cmp8_imm(mem(RBX, o_.running), 0);
                a_.jcc8(CC_E, done);
                a_.cmp8_imm(mem(RBX, o_.kick_stall), 0);
                a_.jcc8(CC_NE, done);
                a_.alu(XOR, RAX, RAX, false);
                a_.bind(done);
                a_.ret();
            });
        }
        cold_.push_back([this, cold, back, pc, exit] {
            // Not due yet (most pairs while a transfer runs): straight back.
            const X64::Label go = a_.new_label();
            a_.bind(cold);
            a_.cmp8_imm(mem(RBX, o_.kick_refused), 0);
            a_.jcc8(CC_NE, go);
            a_.alu(CMP, R12, mem(RBX, o_.kick_at), true);
            a_.jcc(CC_L, back);
            a_.bind(go);
            a_.mov_imm32(RAX, pc);
            a_.call(kick_sub_);
            a_.test(RAX, RAX, false);
            a_.jcc(CC_NE, exit);  // defensive: the transfer changed the run state
            a_.jmp(back);
        });
    }

    // FMAC hazard: stall until every VF source is ready.
    for (u32 reads = d.vf_read; reads; reads &= reads - 1u) {
        const unsigned i = static_cast<unsigned>(std::countr_zero(reads));
        const Mem m = mem(RBX, static_cast<s32>(o_.vf_ready + 8 * i));
        a_.alu(CMP, R12, m, true);
        a_.cmov(CC_L, R12, m, true);
    }

    // Pending Q / P land (flags changed when Q did). M12 S5: the helper
    // only when one is due (land_pending(false) does nothing before then).
    a_.alu(XOR, R13, R13, false);
    {
        const X64::Label cold = a_.new_label(), back = a_.new_label();
        a_.movzx8(RAX, mem(RBX, o_.q_active));
        a_.movzx8(RCX, mem(RBX, o_.p_active));
        a_.alu(OR, RAX, RCX, false);
        a_.jcc(CC_NE, cold);
        a_.bind(back);
        if (!has_land_) {
            has_land_ = true;
            land_sub_ = a_.new_label();
            cold_.push_back([this] {
                // r13 |= flags changed by a landed Q (R13 is 0 on entry).
                const X64::Label go = a_.new_label(), p = a_.new_label(), none = a_.new_label();
                a_.bind(land_sub_);
                a_.cmp8_imm(mem(RBX, o_.q_active), 0);
                a_.jcc8(CC_E, p);
                a_.alu(CMP, R12, mem(RBX, o_.q_ready), true);
                a_.jcc8(CC_GE, go);
                a_.bind(p);
                a_.cmp8_imm(mem(RBX, o_.p_active), 0);
                a_.jcc8(CC_E, none);
                a_.alu(CMP, R12, mem(RBX, o_.p_ready), true);
                a_.jcc8(CC_L, none);
                a_.bind(go);
                flush_clock();
                a_.mov64(kArg0, RBX);
                a_.alu_imm(SUB, RSP, kSubFrame, true);
                call(reinterpret_cast<const void*>(&h_land));
                a_.alu_imm(ADD, RSP, kSubFrame, true);
                a_.movzx8(R13, RAX);
                a_.bind(none);
                a_.ret();
            });
        }
        cold_.push_back([this, cold, back] {
            a_.bind(cold);
            a_.call(land_sub_);
            a_.jmp(back);
        });
    }

    // The lower op's reads of VF registers (before the upper op writes),
    // and its stores (the upper op never touches memory).
    const Mem tmp = mem(RSP, kTmp);
    if (helper) {
        // exec_lower and its stall: the clock may move.
        flush_clock();
        store_pc(pc);
        a_.mov64(kArg0, RBX);
        a_.mov_imm32(kArg1, lower);
        call(reinterpret_cast<const void*>(&h_lower_pre));
        a_.alu(OR, R13, RAX, false);
        a_.load64(R12, mem(RBX, o_.clock));
    } else if (L == Lo::StoreQ) {
        auto store_lanes = [&](bool from_vi) {
            // eax = data offset
            if (from_vi) a_.movzx16(RDX, vi(d.it));
            if (!from_vi && d.dest == 15u && avx_) {  // M12 S5: one 16-byte move
                a_.vmovdqu_load(3, vf(d.fs, 0));
                a_.vmovdqu_store(mem(R15, RAX, 1, 0), 3);
                return;
            }
            for (unsigned c = 0; c < 4; ++c) {
                if (!(d.dest & (8u >> c))) continue;
                if (!from_vi) a_.load32(RDX, vf(d.fs, c));
                a_.store32(mem(R15, RAX, 1, static_cast<s32>(4 * c)), RDX);
            }
        };
        switch (d.op) {
            case F::SQ: qaddr_off(d.it, d.imm, 0); store_lanes(false); break;
            case F::SQI: qaddr_off(d.it, 0, 0); store_lanes(false); break;
            case F::SQD: qaddr_off(d.it, 0, -1); store_lanes(false); break;
            case F::ISW: qaddr_off(d.is, d.imm, 0); store_lanes(true); break;
            default: qaddr_off(d.is, 0, 0); store_lanes(true); break;  // ISWR
        }
    } else if (L == Lo::MoveVf && (d.op == F::MOVE || d.op == F::MR32 || d.op == F::MTIR)) {
        if (d.op == F::MTIR) {
            a_.load32(RAX, vf(d.fs, d.imm & 3u));
            a_.store32(tmp, RAX);
        } else if (d.op == F::MOVE && avx_) {  // M12 S5: one 16-byte move
            a_.vmovdqu_load(3, vf(d.fs, 0));
            a_.vmovdqu_store(tmp, 3);
        } else {
            for (unsigned c = 0; c < 4; ++c) {
                a_.load32(RAX, vf(d.fs, d.op == F::MR32 ? (c + 1u) & 3u : c));
                Mem t = tmp;
                t.disp += static_cast<s32>(4 * c);
                a_.store32(t, RAX);
            }
        }
    }

    // The upper op: ADD/SUB/MUL/MADD/MSUB with ft, bc or I inline on
    // AVX-512 hosts (the handler as the cold path for unsafe lanes), else
    // the pair cache's handler or exec_upper.
    const FmacForm fm = fmac_form(upper);
    const bool inline_fmac = !d.up.nop && fm.ok && ps2f::avx512::enabled();
    X64::Label upper_done = 0;
    if (inline_fmac) {
        const X64::Label cold = a_.new_label();
        upper_done = a_.new_label();
        if (upper_calls_) {
            a_.mov_imm64(RAX, reinterpret_cast<u64>(upper_calls_ + VuJit::upper_key(upper) * 4 + 2));
            a_.alu_imm(ADD, mem(RAX), 1, true);
        }
        const Mem acc = rg(static_cast<s32>(offsetof(VuRegs, acc)));
        a_.vmovdqu_load(0, vf(fm.fs, 0));
        switch (fm.b) {
            case FmacForm::Ft: a_.vmovdqu_load(1, vf(fm.ft, 0)); break;
            case FmacForm::Bc: a_.vpbroadcastd(1, vf(fm.ft, fm.bc)); break;
            case FmacForm::Q: {
                // M12 S5 (#127): Vu::q_visible() - a pending FDIV result once due.
                const X64::Label rq = a_.new_label(), got = a_.new_label();
                a_.cmp8_imm(mem(RBX, o_.q_active), 0);
                a_.jcc8(CC_E, rq);
                a_.alu(CMP, R12, mem(RBX, o_.q_ready), true);
                a_.jcc8(CC_L, rq);
                a_.load32(RAX, mem(RBX, o_.q_value));
                a_.jmp8(got);
                a_.bind(rq);
                a_.load32(RAX, rg(static_cast<s32>(offsetof(VuRegs, q))));
                a_.bind(got);
                a_.vmovd_from(1, RAX);
                a_.vpbroadcastd(1, 1);
                break;
            }
            default: a_.vpbroadcastd(1, rg(static_cast<s32>(offsetof(VuRegs, i)))); break;
        }
        emit_fmac_fast(a_, fm.op, acc, cold, RBP);
        const bool to_acc = fm.fd == kAcc;
        emit_fmac_store(a_, fm.dest, to_acc || fm.fd != 0, to_acc ? acc : vf(fm.fd, 0),
                        rg(static_cast<s32>(offsetof(VuRegs, mac))),
                        rg(static_cast<s32>(offsetof(VuRegs, status))), RBP);
        if (!to_acc && fm.fd != 0 && fm.dest != 0) {
            a_.lea(RCX, mem(R12, 4));
            a_.store64(mem(RBX, static_cast<s32>(o_.vf_ready + 8 * fm.fd)), RCX);
        }
        a_.alu_imm(OR, R13, 1, false);  // flags_written
        // The cold path (an unsafe lane: the handler runs) out of line, M12 S5.
        cold_.push_back([this, cold, upper_done, d, upper] {
            a_.bind(cold);
            a_.vzeroupper();
            if (upper_calls_) {
                a_.mov_imm64(RAX, reinterpret_cast<u64>(upper_calls_ + VuJit::upper_key(upper) * 4 + 3));
                a_.alu_imm(ADD, mem(RAX), 1, true);
            }
            upper_call(d, upper, false);
            a_.jmp(upper_done);
        });
    }
    // M12 S5 (DECISIONS #127): FTOI / ITOF / ABS / CLIP inline (exact; the
    // pair cache's handlers instruction for instruction, fmac_emit.cpp).
    enum class Conv { None, Ftoi, Itof, Abs, Clip } conv = Conv::None;
    unsigned conv_shift = 0;
    if (!d.up.nop && !inline_fmac && (upper & 0x3Cu) == 0x3Cu) {
        static constexpr unsigned kShift[4] = {0, 4, 12, 15};
        switch (upper & 0x7FFu) {
            case 0x17C: case 0x17D: case 0x17E: case 0x17F:  // FTOI0/4/12/15
                conv = Conv::Ftoi;
                conv_shift = kShift[upper & 3u];
                break;
            case 0x13C: case 0x13D: case 0x13E: case 0x13F:  // ITOF0/4/12/15
                if (ps2f::avx512::enabled()) {
                    conv = Conv::Itof;
                    conv_shift = kShift[upper & 3u];
                }
                break;
            case 0x1FD: conv = Conv::Abs; break;
            case 0x1FF: conv = Conv::Clip; break;
            default: break;
        }
    }
    if (conv != Conv::None) {
        if (upper_calls_) {
            a_.mov_imm64(RAX, reinterpret_cast<u64>(upper_calls_ + VuJit::upper_key(upper) * 4 + 2));
            a_.alu_imm(ADD, mem(RAX), 1, true);
        }
        const unsigned fs = (upper >> 11) & 31u, ft = (upper >> 16) & 31u, dest = (upper >> 21) & 15u;
        a_.vmovdqu_load(0, vf(fs, 0));
        if (conv == Conv::Clip) {
            a_.vmovdqu_load(1, vf(ft, 0));
            emit_clip(a_, rg(static_cast<s32>(offsetof(VuRegs, clip))), RBP);
            a_.alu_imm(OR, R13, 1, false);  // clip_written: the flags change
        } else {
            switch (conv) {
                case Conv::Ftoi: emit_ftoi(a_, conv_shift, RBP); break;
                case Conv::Itof: emit_itof(a_, conv_shift, RBP); break;
                default: emit_abs(a_, RBP); break;
            }
            // store_dest / mark_written: fd = ft, vf0 never written.
            if (ft != 0 && dest != 0) {
                emit_dest_store(a_, dest, vf(ft, 0), RBP);
                a_.lea(RCX, mem(R12, 4));
                a_.store64(mem(RBX, static_cast<s32>(o_.vf_ready + 8 * ft)), RCX);
            }
        }
    }
    if (!d.up.nop && conv == Conv::None && !inline_fmac) upper_call(d, upper, true);
    if (inline_fmac) a_.bind(upper_done);

    // The lower op after the upper op, and its commit (Vu::step_body order:
    // integer-branch bookkeeping, VF write, VI write, flags).
    bool alu = false;  // ialu_valid_ after this pair
    switch (L) {
        case Lo::Generic:
            if (helper) {  // commit_lower (and ialu_valid_)
                flush_clock();
                a_.mov64(kArg0, RBX);
                call(reinterpret_cast<const void*>(&h_lower_post));
                a_.alu(OR, R13, RAX, false);
                break;
            }
            // I bit: the lower word is the immediate
            a_.store32_imm(rg(static_cast<s32>(offsetof(VuRegs, i))), lower);
            break;
        case Lo::Nop: break;
        case Lo::IAlu: {
            const unsigned n = (d.op == F::IADDI || d.op == F::IADDIU || d.op == F::ISUBIU) ? d.it : d.id;
            a_.movzx16(RAX, vi(d.is));
            switch (d.op) {
                case F::IADD: a_.movzx16(RCX, vi(d.it)); a_.alu(ADD, RAX, RCX, false); break;
                case F::ISUB: a_.movzx16(RCX, vi(d.it)); a_.alu(SUB, RAX, RCX, false); break;
                case F::IAND: a_.movzx16(RCX, vi(d.it)); a_.alu(AND, RAX, RCX, false); break;
                case F::IOR: a_.movzx16(RCX, vi(d.it)); a_.alu(OR, RAX, RCX, false); break;
                case F::ISUBIU: a_.alu_imm(SUB, RAX, static_cast<s32>(d.imm), false); break;
                default: a_.alu_imm(ADD, RAX, static_cast<s32>(d.imm), false); break;  // IADDI / IADDIU
            }
            if ((n & 15u) != 0) {
                alu = true;
                a_.store8_imm(mem(RBX, o_.ialu_valid), 1);
                a_.store8_imm(mem(RBX, o_.ialu_vi), static_cast<u8>(n & 15u));
                a_.movzx16(RCX, vi(n));
                a_.store16(mem(RBX, o_.ialu_old), RCX);
                a_.lea(RCX, mem(R12, 1));
                a_.store64(mem(RBX, o_.ialu_next), RCX);
                set_vi(n, RAX);
            }
            break;
        }
        case Lo::LoadQ: {
            const Mem src = mem(R15, RAX, 1, 0);
            switch (d.op) {
                case F::LQ: qaddr_off(d.is, d.imm, 0); write_vf(d.ft, d.dest, src); break;
                case F::LQI:
                    qaddr_off(d.is, 0, 0);
                    write_vf(d.ft, d.dest, src);
                    a_.movzx16(RAX, vi(d.is));
                    a_.alu_imm(ADD, RAX, 1, false);
                    set_vi(d.is, RAX);
                    break;
                case F::LQD:
                    qaddr_off(d.is, 0, -1);
                    write_vf(d.ft, d.dest, src);
                    a_.movzx16(RAX, vi(d.is));
                    a_.alu_imm(SUB, RAX, 1, false);
                    set_vi(d.is, RAX);
                    break;
                default: {  // ILW / ILWR: the first lane of dest (x when dest is 0)
                    unsigned c = 0;
                    while (c < 4 && !(d.dest & (8u >> c))) ++c;
                    if (c == 4) c = 0;
                    qaddr_off(d.is, d.op == F::ILW ? d.imm : 0u, 0);
                    a_.load32(RCX, mem(R15, RAX, 1, static_cast<s32>(4 * c)));
                    set_vi(d.it, RCX);
                    break;
                }
            }
            break;
        }
        case Lo::StoreQ:
            if (d.op == F::SQI || d.op == F::SQD) {
                a_.movzx16(RAX, vi(d.it));
                a_.alu_imm(d.op == F::SQI ? ADD : SUB, RAX, 1, false);
                set_vi(d.it, RAX);
            }
            break;
        case Lo::MoveVf:
            switch (d.op) {
                case F::MOVE:
                case F::MR32: write_vf(d.ft, d.dest, tmp); break;
                case F::MTIR:  // the next pair's branch reads the old value (branch_vi)
                    a_.load32(RAX, tmp);
                    if ((d.it & 15u) != 0) {
                        alu = true;
                        a_.store8_imm(mem(RBX, o_.ialu_valid), 1);
                        a_.store8_imm(mem(RBX, o_.ialu_vi), static_cast<u8>(d.it & 15u));
                        a_.movzx16(RCX, vi(d.it));
                        a_.store16(mem(RBX, o_.ialu_old), RCX);
                        a_.lea(RCX, mem(R12, 1));
                        a_.store64(mem(RBX, o_.ialu_next), RCX);
                    }
                    set_vi(d.it, RAX);
                    break;
                default:  // MFIR: vi[is] sign-extended to every lane of dest
                    a_.movsx16_32(RAX, vi(d.is));
                    a_.store32(tmp, RAX);
                    a_.store32(mem(RSP, kTmp + 4), RAX);
                    a_.store32(mem(RSP, kTmp + 8), RAX);
                    a_.store32(mem(RSP, kTmp + 12), RAX);
                    write_vf(d.ft, d.dest, tmp);
                    break;
            }
            break;
        case Lo::Branch: {
            const u32 rel = (pc + 1u + d.imm) & mask_;
            auto taken = [&](bool dyn_target) {
                a_.store8_imm(mem(RBX, o_.branch_pending), 1);
                if (!dyn_target) a_.store32_imm(mem(RBX, o_.branch_target), rel);
            };
            switch (d.op) {
                case F::B: taken(false); break;
                case F::BAL:
                    taken(false);
                    a_.mov_imm32(RAX, pc + 2u);
                    set_vi(d.it, RAX);
                    break;
                case F::JR:
                case F::JALR:
                    a_.movzx16(RAX, vi(d.is));
                    a_.alu_imm(AND, RAX, static_cast<s32>(mask_), false);
                    a_.store32(mem(RBX, o_.branch_target), RAX);
                    taken(true);
                    if (d.op == F::JALR) {
                        a_.mov_imm32(RAX, pc + 2u);
                        set_vi(d.it, RAX);
                    }
                    break;
                default: {  // IBEQ .. IBGEZ on branch_vi
                    const X64::Label no = a_.new_label();
                    branch_vi(d.is, RAX);
                    if (d.op == F::IBEQ || d.op == F::IBNE) {
                        branch_vi(d.it, RCX);
                        a_.alu(CMP, RAX, RCX, false);
                        a_.jcc8(d.op == F::IBEQ ? CC_NE : CC_E, no);
                    } else {
                        a_.test(RAX, RAX, false);
                        Cond skip = CC_GE;
                        switch (d.op) {
                            case F::IBLTZ: skip = CC_GE; break;  // take a < 0
                            case F::IBGTZ: skip = CC_LE; break;  // take a > 0
                            case F::IBLEZ: skip = CC_G; break;   // take a <= 0
                            default: skip = CC_L; break;         // IBGEZ: take a >= 0
                        }
                        a_.jcc8(skip, no);
                    }
                    taken(false);
                    a_.bind(no);
                    break;
                }
            }
            break;
        }
        case Lo::Flags: {
            flush_clock();  // flags_visible() reads the clock
            a_.mov64(kArg0, RBX);
            a_.mov_imm32(kArg1, u32{d.op} | (u32{d.it} << 8) | (u32{d.is} << 16));
            a_.mov_imm32(kArg2, d.imm);
            call(reinterpret_cast<const void*>(&h_flags));
            a_.alu(OR, R13, RAX, false);
            break;
        }
    }
    if (!alu && !helper) {
        // M12 S5: skipped when an earlier pair of this block already stored
        // it and nothing since could set it (only IAlu, MTIR and the helper do).
        if (!ialu_zero_) a_.store8_imm(mem(RBX, o_.ialu_valid), 0);
        ialu_zero_ = true;
    } else {
        ialu_zero_ = false;
    }

    // Flags changed: push_flags(clock + kFlagLatency).
    {
        const X64::Label none = a_.new_label();
        a_.test(R13, R13, false);
        a_.jcc8(CC_E, none);
        // M12 S5: one copy of the push per block, called (out of the hot stream).
        if (!has_push_) {
            has_push_ = true;
            push_ = a_.new_label();
            cold_.push_back([this] {
                a_.bind(push_);
                a_.load32(RAX, mem(RBX, o_.flag_head));
                a_.lea(RCX, mem(RAX, RAX, 2));  // * 3 (entries of 24 bytes)
                a_.lea(RDX, mem(R12, static_cast<s32>(kFlagLatency)));
                const s32 e = o_.flags;
                a_.store64(mem(RBX, RCX, 8, e + static_cast<s32>(offsetof(Vu::FlagEntry, ready))), RDX);
                const s32 f = e + static_cast<s32>(offsetof(Vu::FlagEntry, f));
                a_.load32(RDX, rg(static_cast<s32>(offsetof(VuRegs, mac))));
                a_.store32(mem(RBX, RCX, 8, f + static_cast<s32>(offsetof(FlagSnapshot, mac))), RDX);
                a_.load32(RDX, rg(static_cast<s32>(offsetof(VuRegs, status))));
                a_.store32(mem(RBX, RCX, 8, f + static_cast<s32>(offsetof(FlagSnapshot, status))), RDX);
                a_.load32(RDX, rg(static_cast<s32>(offsetof(VuRegs, clip))));
                a_.store32(mem(RBX, RCX, 8, f + static_cast<s32>(offsetof(FlagSnapshot, clip))), RDX);
                a_.alu_imm(ADD, RAX, 1, false);
                a_.alu_imm(AND, RAX, static_cast<s32>(Vu::kFlagRing - 1u), false);
                a_.store32(mem(RBX, o_.flag_head), RAX);
                a_.ret();
            });
        }
        a_.call(push_);
        a_.bind(none);
    }

    // Control flow: the delay slot takes the pending branch; E bit.
    const u32 next = (pc + 1u) & mask_;
    if (delay_slot) {
        const X64::Label nb = a_.new_label(), st = a_.new_label();
        a_.cmp8_imm(mem(RBX, o_.branch_pending), 0);
        a_.jcc8(CC_E, nb);
        a_.load32(RAX, mem(RBX, o_.branch_target));
        a_.store8_imm(mem(RBX, o_.branch_pending), 0);
        a_.jmp8(st);
        a_.bind(nb);
        a_.mov_imm32(RAX, next);
        a_.bind(st);
        a_.store32(mem(RBX, o_.pc), RAX);
        a_.store32(mem(RBX, o_.next_pc), RAX);
    } else if (last) {
        // M12 S5: only the last pair stores a static pc; an exit before
        // pair i goes through its stub, which stores pc i (and pairs_).
        a_.store32_imm(mem(RBX, o_.pc), next);
        a_.store32_imm(mem(RBX, o_.next_pc), next);
    }
    if (upper & kUpperE) {
        a_.store8_imm(mem(RBX, o_.end_pending), 1);
        a_.store32_imm(mem(RBX, o_.end_bits), 0);
    }
    a_.alu_imm(ADD, R12, 1, true);
}

bool Compiler::build(u32 pc0) {
    const u8* micro = VuAccess::micro(vu_);
    // The pairs of the block.
    Decoded ds[VuJit::kMaxPairs];
    bool slot[VuJit::kMaxPairs]{};
    u32 pcs[VuJit::kMaxPairs];
    unsigned n = 0;
    auto load = [&](u32 pc, Decoded& d) {
        u64 raw;
        std::memcpy(&raw, micro + pc * 8u, 8);
        VuAccess::decode(d, raw);
    };
    for (u32 pc = pc0 & mask_; n < VuJit::kMaxPairs; pc = (pc + 1u) & mask_) {
        Decoded& d = ds[n];
        load(pc, d);
        if (!translatable(d)) break;
        pcs[n++] = pc;
        const u32 upper = static_cast<u32>(d.raw >> 32);
        if (upper & kUpperE) break;
        if (is_branch(d)) {
            if (n == VuJit::kMaxPairs) break;
            const u32 spc = (pc + 1u) & mask_;
            Decoded& s = ds[n];
            load(spc, s);
            const u32 su = static_cast<u32>(s.raw >> 32);
            if (translatable(s) && !is_branch(s) && !(su & kUpperE)) {
                slot[n] = true;
                pcs[n++] = spc;
            }
            break;
        }
    }
    if (n == 0) return false;
    pairs_ = n;
    slot_->n = n;
    for (unsigned i = 0; i < n; ++i) {
        slot_->pcs[i] = pcs[i];
        slot_->raw[i] = ds[i].raw;
    }

    const X64::Label stale = a_.new_label(), exit = a_.new_label();
    for (Reg r : kSaved) a_.push(r);
    a_.alu_imm(SUB, RSP, kFrame, true);
    a_.mov64(RBX, kArg0);
    a_.store64(mem(RSP, kT), kArg1);
    a_.store8_imm(mem(RSP, kChained), 0);
    // The same for every block of this unit, so a chained block skips them.
#if defined(PS2EMU_CHECK)
    a_.mov_imm64(RSI, reinterpret_cast<u64>(micro));  // the shadow verify's base
#endif
    a_.mov_imm64(R14, reinterpret_cast<u64>(&VuAccess::regs(vu_)) + kRegBias);
    a_.mov_imm64(R15, reinterpret_cast<u64>(VuAccess::data(vu_)));
    a_.mov_imm64(RBP, reinterpret_cast<u64>(fmac_table()));
    a_.load64(R12, mem(RBX, o_.clock));
    // M12 S5: the chain entry. Verify on entry - M12 S6: one word, the
    // micro-memory epoch this version was last checked at (VuJit::Slot),
    // against the unit's; VuJit::run compares the bytes when they differ
    // (20-23 bytes a pair of compares before). The check build still
    // compares every pair and aborts on a writer that skipped
    // Vu::micro_written.
    chain_off_ = static_cast<u32>(a_.size());
    a_.mov_imm64(RCX, reinterpret_cast<u64>(&slot_->epoch));
    a_.load64(RAX, mem(RBX, o_.micro_epoch));
    a_.alu(CMP, RAX, mem(RCX), true);
    a_.jcc(CC_NE, stale);
#if defined(PS2EMU_CHECK)
    const X64::Label shadow = a_.new_label();
    for (unsigned i = 0; i < n; ++i) {
        a_.mov_imm64(RAX, ds[i].raw);
        a_.alu(CMP, RAX, mem(RSI, static_cast<s32>(pcs[i] * 8u)), true);
        a_.jcc(CC_NE, shadow);
    }
#endif
    X64::Label stubs[VuJit::kMaxPairs];
    for (unsigned i = 0; i < n; ++i) stubs[i] = a_.new_label();
    for (unsigned i = 0; i < n; ++i) pair(pcs[i], ds[i], slot[i], i + 1 == n, stubs[i]);
    a_.alu_imm(ADD, mem(RBX, o_.pairs), static_cast<s32>(n), true);
    // M12 S5 (DECISIONS #126): the block ran to its end. Go on to the block
    // at the new pc without leaving generated code when run_to and
    // VuJit::run would run one there (running, clock < t, no branch or end
    // pending, no XGKICK stall - none starts inside a block - and a block
    // compiled for that pc), at its chain entry: it verifies itself, and a
    // stale one returns kRan (the state is a pair boundary) for run() to
    // dispatch.
    a_.cmp8_imm(mem(RBX, o_.end_pending), 0);
    a_.jcc(CC_NE, exit);
    a_.cmp8_imm(mem(RBX, o_.branch_pending), 0);
    a_.jcc(CC_NE, exit);
    a_.alu(CMP, R12, mem(RSP, kT), true);
    a_.jcc(CC_GE, exit);
    a_.load32(RAX, mem(RBX, o_.pc));
    a_.alu_imm(AND, RAX, static_cast<s32>(mask_), false);
    a_.mov_imm64(RCX, reinterpret_cast<u64>(chain_));
    a_.load64(RAX, mem(RCX, RAX, 8, 0));
    a_.test(RAX, RAX, true);
    a_.jcc(CC_E, exit);
    if (chained_) {
        a_.mov_imm64(RCX, reinterpret_cast<u64>(chained_));
        a_.alu_imm(ADD, mem(RCX), 1, true);
    }
    a_.store8_imm(mem(RSP, kChained), 1);
#if defined(PS2EMU_CHECK)
    a_.mov_imm64(RSI, reinterpret_cast<u64>(micro));  // the shadow verify's base (caller-saved on SysV: helpers clobber it)
#endif
    a_.jmp(RAX);
    a_.bind(exit);
    flush_clock();
    a_.mov_imm32(RAX, VuJit::kRan);
    const X64::Label out = a_.new_label();
    a_.bind(out);
    a_.alu_imm(ADD, RSP, kFrame, true);
    for (size_t i = sizeof kSaved / sizeof kSaved[0]; i-- > 0;) a_.pop(kSaved[i]);
    a_.ret();
    // M12 S5: pair i's exit stub - the state as before pair i.
    for (unsigned i = 0; i < n; ++i) {
        a_.bind(stubs[i]);
        if (i != 0) a_.alu_imm(ADD, mem(RBX, o_.pairs), static_cast<s32>(i), true);
        if (i != 0) store_pc(pcs[i]);
        a_.jmp(exit);
    }
    for (auto& f : cold_) f();
    a_.bind(stale);
    a_.cmp8_imm(mem(RSP, kChained), 0);
    a_.jcc(CC_NE, exit);  // chained into a stale block: earlier blocks ran
    a_.mov_imm32(RAX, VuJit::kStale);
    a_.jmp(out);
#if defined(PS2EMU_CHECK)
    a_.bind(shadow);
    a_.mov64(kArg0, RBX);
    call(reinterpret_cast<const void*>(&VuAccess::shadow_fail));
#endif
    return a_.finish();
}

}  // namespace

VuJit::VuJit(Vu& vu)
    : vu_(vu),
      table_(std::make_unique<Entry[]>(vu.micro_size() / 8u)),
      chain_(std::make_unique<const u8*[]>(vu.micro_size() / 8u)) {}
VuJit::~VuJit() = default;

void VuJit::clear() {
    for (u32 i = 0; i < vu_.micro_size() / 8u; ++i) {
        table_[i] = Entry{};
        chain_[i] = nullptr;
    }
    arena_.reset();
    slots_.clear();
}

bool VuJit::verify(const Slot& s) {
    const u8* micro = VuAccess::micro(vu_);
    for (u32 i = 0; i < s.n; ++i)
        if (std::memcmp(micro + s.pcs[i] * 8u, &s.raw[i], 8) != 0) return false;
    return true;
}

void VuJit::front(Entry& e, u32 pc, unsigned w) {
    if (w != 0) {  // most recently run first
        const BlockFn f = e.fn[w];
        const u32 off = e.chain_off[w];
        Slot* const s = e.slot[w];
        for (unsigned k = w; k > 0; --k) {
            e.fn[k] = e.fn[k - 1];
            e.chain_off[k] = e.chain_off[k - 1];
            e.slot[k] = e.slot[k - 1];
        }
        e.fn[0] = f;
        e.chain_off[0] = off;
        e.slot[0] = s;
    }
    chain_[pc] = reinterpret_cast<const u8*>(reinterpret_cast<uintptr_t>(e.fn[0])) + e.chain_off[0];
}

bool VuJit::compile(Entry& e, u32 pc, bool retried) {
    if (!arena_.ready()) {
        if (init_failed_) return false;
        if (!arena_.init(kArenaBytes)) {
            init_failed_ = true;
            return false;
        }
    }
    const Offs o = VuAccess::offsets(vu_);
    if (upper_stats && !upper_calls) {
        upper_calls = std::make_unique<u64[]>(kUpperKeys * 4);
        not_run_by = std::make_unique<u64[]>(kLowerKeys);
    }
    Slot& s = slots_.emplace_back();
    Compiler c(vu_, o, upper_stats ? upper_calls.get() : nullptr, chain_.get(), upper_stats ? &chained : nullptr, &s);
    if (!c.build(pc)) {
        slots_.pop_back();
        std::memcpy(&e.raw0, VuAccess::micro(vu_) + pc * 8u, 8);
        e.interp = true;
        return false;
    }
    const u8* at = arena_.put(c.code().code.data(), c.code().size());
    if (!at) {  // full: start over (the slots go with the blocks, so build again)
        if (retried) return false;
        clear();
        ++arena_resets;
        return compile(e, pc, true);
    }
    for (unsigned w = kWays - 1; w > 0; --w) {
        e.fn[w] = e.fn[w - 1];
        e.chain_off[w] = e.chain_off[w - 1];
        e.slot[w] = e.slot[w - 1];
    }
    e.fn[0] = reinterpret_cast<BlockFn>(reinterpret_cast<uintptr_t>(at));
    e.chain_off[0] = c.chain_off();
    e.slot[0] = &s;
    s.epoch = VuAccess::micro_epoch(vu_);
    chain_[pc] = at + c.chain_off();
    e.interp = false;
    ++blocks_compiled;
    pairs_compiled += c.pairs();
    code_bytes += c.code().size();
    return true;
}

// The block is generated code: it has no function-type prefix for UBSan's
// -fsanitize=function to check (the check build).
#if defined(__clang__)
__attribute__((no_sanitize("function")))
#endif
bool VuJit::run(Cycles t) {
    const u32 pc = VuAccess::pc(vu_) & VuAccess::pc_mask(vu_);
    Entry& e = table_[pc];
    if (e.interp) {
        u64 raw;
        std::memcpy(&raw, VuAccess::micro(vu_) + pc * 8u, 8);
        if (raw == e.raw0) {
            ++not_run;
            if (not_run_by) ++not_run_by[lower_key(raw)];
            return false;
        }
        e.interp = false;
    }
    const u64 epoch = VuAccess::micro_epoch(vu_);
    for (unsigned w = 0; w < kWays && e.fn[w]; ++w) {
        Slot& s = *e.slot[w];
        if (s.epoch != epoch) {  // M12 S6: micro memory changed since this version was checked
            if (!verify(s)) continue;
            s.epoch = epoch;
        }
        if (e.fn[w](&vu_, t) != kRan) continue;  // cannot happen: just checked
        front(e, pc, w);
        ++blocks_run;
        return true;
    }
    if (e.fn[0]) ++stale;  // S6: not a first compile
    if (!compile(e, pc)) {
        ++not_run;
        if (not_run_by) {
            u64 raw;
            std::memcpy(&raw, VuAccess::micro(vu_) + pc * 8u, 8);
            ++not_run_by[lower_key(raw)];
        }
        return false;
    }
    if (e.fn[0](&vu_, t) != kRan) return false;  // cannot happen: just compiled from micro memory
    ++blocks_run;
    return true;
}

}  // namespace ps2::vu::jit
