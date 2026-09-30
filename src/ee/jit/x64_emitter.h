// A minimal x86-64 machine-code emitter for the EE block JIT (M7, lane J).
//
// Only the instruction forms the JIT compiler uses, encoded from the x86-64
// instruction format (REX / opcode / ModRM / SIB / displacement /
// immediate). Code is emitted into a byte vector; jumps use rel32 to labels
// that are bound later (fixups patched when the label is bound, or at
// finish()), so a block's code is position independent except for absolute
// helper addresses loaded with `mov r64, imm64`. The finished bytes are
// copied into executable memory by the caller (exec_mem.h).
#pragma once
#include <cstdint>
#include <cstring>
#include <vector>

#include "common/types.h"

namespace ps2::ee::jit {

enum Reg : u8 {
    RAX = 0, RCX = 1, RDX = 2, RBX = 3, RSP = 4, RBP = 5, RSI = 6, RDI = 7,
    R8 = 8, R9 = 9, R10 = 10, R11 = 11, R12 = 12, R13 = 13, R14 = 14, R15 = 15,
};

/// Condition codes (the low nibble of Jcc / SETcc / CMOVcc).
enum Cond : u8 {
    CC_O = 0x0, CC_NO = 0x1, CC_B = 0x2, CC_AE = 0x3, CC_E = 0x4, CC_NE = 0x5, CC_BE = 0x6, CC_A = 0x7,
    CC_S = 0x8, CC_NS = 0x9, CC_L = 0xC, CC_GE = 0xD, CC_LE = 0xE, CC_G = 0xF,
};

/// [base + index * scale + disp]; index = 0xFF for none.
struct Mem {
    u8 base;
    u8 index = 0xFF;
    u8 scale = 1;
    s32 disp = 0;
};
inline Mem mem(Reg base, s32 disp = 0) { return Mem{base, 0xFF, 1, disp}; }
inline Mem mem(Reg base, Reg index, u8 scale, s32 disp = 0) { return Mem{base, index, scale, disp}; }

/// ALU group-1 operation numbers (the /n of 81 /n and the base opcodes).
enum Alu : u8 { ADD = 0, OR = 1, AND = 4, SUB = 5, XOR = 6, CMP = 7 };
/// Shift group-2 operation numbers.
enum Shift : u8 { SHL = 4, SHR = 5, SAR = 7 };

class X64 {
public:
    using Label = u32;

    std::vector<u8> code;

    Label new_label() {
        labels_.push_back(kUnbound);
        return static_cast<Label>(labels_.size() - 1);
    }
    void bind(Label l) {
        labels_[l] = static_cast<s32>(code.size());
        for (Fixup& f : fixups_)
            if (f.label == l && !f.done) {
                patch(f.at, labels_[l]);
                f.done = true;
            }
    }
    /// True when every referenced label is bound.
    bool finish() const {
        for (const Fixup& f : fixups_)
            if (!f.done) return false;
        return true;
    }
    size_t size() const { return code.size(); }

    // --- raw bytes ------------------------------------------------------------
    void byte(u32 b) { code.push_back(static_cast<u8>(b)); }
    void d32(u32 v) {
        for (int i = 0; i < 4; ++i) byte(v >> (8 * i));
    }
    void d64(u64 v) {
        for (int i = 0; i < 8; ++i) byte(static_cast<u32>(v >> (8 * i)));
    }

    // --- moves ------------------------------------------------------------------
    void mov64(Reg d, Reg s) { rr(0x89, s, d, true); }
    void mov32(Reg d, Reg s) { rr(0x89, s, d, false); }
    void load64(Reg d, const Mem& m) { rm(0x8B, d, m, true); }
    void load32(Reg d, const Mem& m) { rm(0x8B, d, m, false); }
    void store64(const Mem& m, Reg s) { rm(0x89, s, m, true); }
    void store32(const Mem& m, Reg s) { rm(0x89, s, m, false); }
    void store16(const Mem& m, Reg s) {
        byte(0x66);
        rm(0x89, s, m, false);
    }
    /// Byte store of the low 8 bits of s (s must be RAX/RCX/RDX/RBX or R8-R15).
    void store8(const Mem& m, Reg s) { rm(0x88, s, m, false); }
    void movzx8(Reg d, const Mem& m) { rm2(0x0F, 0xB6, d, m, false); }
    void movzx16(Reg d, const Mem& m) { rm2(0x0F, 0xB7, d, m, false); }
    void movsx8_64(Reg d, const Mem& m) { rm2(0x0F, 0xBE, d, m, true); }
    void movsx16_64(Reg d, const Mem& m) { rm2(0x0F, 0xBF, d, m, true); }
    void movsxd(Reg d, const Mem& m) { rm(0x63, d, m, true); }
    void movsxd(Reg d, Reg s) { rr(0x63, d, s, true); }
    /// movzx r32, r8 (low byte of s; s in RAX..RBX or R8..R15).
    void movzx8(Reg d, Reg s) { rr2(0x0F, 0xB6, d, s, false); }
    void mov_imm32(Reg d, u32 v) {
        if (d >= 8) byte(0x41);
        byte(0xB8 + (d & 7));
        d32(v);
    }
    void mov_imm64(Reg d, u64 v) {
        if (v <= 0xFFFFFFFFull) {
            mov_imm32(d, static_cast<u32>(v));
            return;
        }
        byte(0x48 | (d >= 8 ? 1 : 0));
        byte(0xB8 + (d & 7));
        d64(v);
    }
    /// mov qword [m], sign-extended imm32.
    void store64_imm(const Mem& m, s32 v) {
        rm(0xC7, 0, m, true);
        d32(static_cast<u32>(v));
    }
    void store32_imm(const Mem& m, u32 v) {
        rm(0xC7, 0, m, false);
        d32(v);
    }
    void store8_imm(const Mem& m, u8 v) {
        rm(0xC6, 0, m, false);
        byte(v);
    }
    void lea(Reg d, const Mem& m, bool w = true) { rm(0x8D, d, m, w); }
    void movdqu_load(u8 x, const Mem& m) {
        byte(0xF3);
        rm2(0x0F, 0x6F, x, m, false);
    }
    void movdqu_store(const Mem& m, u8 x) {
        byte(0xF3);
        rm2(0x0F, 0x7F, x, m, false);
    }

    // --- ALU ----------------------------------------------------------------------
    /// d = d op s
    void alu(Alu op, Reg d, Reg s, bool w) { rr(static_cast<u8>(op * 8 + 1), s, d, w); }
    /// d = d op [m]
    void alu(Alu op, Reg d, const Mem& m, bool w) { rm(static_cast<u8>(op * 8 + 3), d, m, w); }
    /// [m] = [m] op s
    void alu_store(Alu op, const Mem& m, Reg s, bool w) { rm(static_cast<u8>(op * 8 + 1), s, m, w); }
    /// d = d op sign-extended imm32
    void alu_imm(Alu op, Reg d, s32 v, bool w) {
        if (v >= -128 && v <= 127) {
            rr(0x83, op, d, w);
            byte(static_cast<u32>(v));
        } else {
            rr(0x81, op, d, w);
            d32(static_cast<u32>(v));
        }
    }
    /// [m] = [m] op sign-extended imm32 (32 or 64 bit operand)
    void alu_imm(Alu op, const Mem& m, s32 v, bool w) {
        if (v >= -128 && v <= 127) {
            rm(0x83, op, m, w);
            byte(static_cast<u32>(v));
        } else {
            rm(0x81, op, m, w);
            d32(static_cast<u32>(v));
        }
    }
    /// cmp byte [m], imm8
    void cmp8_imm(const Mem& m, u8 v) {
        rm(0x80, 7, m, false);
        byte(v);
    }
    /// test byte [m], imm8
    void test8_imm(const Mem& m, u8 v) {
        rm(0xF6, 0, m, false);
        byte(v);
    }
    /// test r32, imm32 (only the low 8 bits matter to the callers).
    void test_imm(Reg r, u32 v) {
        rr(0xF7, 0, r, false);
        d32(v);
    }
    void test(Reg a, Reg b, bool w) { rr(0x85, b, a, w); }
    void not_(Reg r, bool w) { rr(0xF7, 2, r, w); }
    void shift_imm(Shift op, Reg r, u8 n, bool w) {
        if (n == 1) {
            rr(0xD1, op, r, w);
        } else {
            rr(0xC1, op, r, w);
            byte(n);
        }
    }
    /// shift r by CL
    void shift_cl(Shift op, Reg r, bool w) { rr(0xD3, op, r, w); }
    /// setcc on the low byte of r (RAX..RBX or R8..R15)
    void setcc(Cond c, Reg r) { rr2(0x0F, static_cast<u8>(0x90 + c), 0, r, false); }
    /// d = c ? [m] : d (M9, the VU JIT's hazard stall)
    void cmov(Cond c, Reg d, const Mem& m, bool w) { rm2(0x0F, static_cast<u8>(0x40 + c), d, m, w); }
    /// d = c ? s : d
    void cmov(Cond c, Reg d, Reg s, bool w) { rr2(0x0F, static_cast<u8>(0x40 + c), d, s, w); }
    /// movsx r32, word [m] (M9)
    void movsx16_32(Reg d, const Mem& m) { rm2(0x0F, 0xBF, d, m, false); }

    // --- control flow ------------------------------------------------------------------
    void jcc(Cond c, Label l) {
        byte(0x0F);
        byte(0x80 + c);
        ref(l);
    }
    void jmp(Label l) {
        byte(0xE9);
        ref(l);
    }
    void call(Reg r) { rr(0xFF, 2, r, false); }
    void jmp(Reg r) { rr(0xFF, 4, r, false); }
    /// jmp rel32 to an absolute address in the same executable arena;
    /// patched by link() once the code's final address is known.
    void jmp_abs(const u8* target) {
        byte(0xE9);
        externs_.push_back(Extern{code.size(), target});
        d32(0);
    }
    /// Patch every jmp_abs for code placed at `base`; false if a target is
    /// out of rel32 range.
    bool link(const u8* base) {
        for (const Extern& x : externs_) {
            const s64 rel = reinterpret_cast<s64>(x.target) - reinterpret_cast<s64>(base + x.at + 4);
            if (rel < INT32_MIN || rel > INT32_MAX) return false;
            const s32 r32 = static_cast<s32>(rel);
            std::memcpy(code.data() + x.at, &r32, 4);
        }
        return true;
    }
    /// mov r64, imm64 always in the 10-byte form (fixed-length sequences).
    void mov_imm64_fixed(Reg d, u64 v) {
        byte(0x48 | (d >= 8 ? 1 : 0));
        byte(0xB8 + (d & 7));
        d64(v);
    }
    void ret() { byte(0xC3); }
    void push(Reg r) {
        if (r >= 8) byte(0x41);
        byte(0x50 + (r & 7));
    }
    void pop(Reg r) {
        if (r >= 8) byte(0x41);
        byte(0x58 + (r & 7));
    }

private:
    static constexpr s32 kUnbound = -1;
    struct Fixup {
        size_t at;
        Label label;
        bool done;
    };

    void patch(size_t at, s32 target) {
        const s32 rel = target - static_cast<s32>(at + 4);
        std::memcpy(code.data() + at, &rel, 4);
    }
    void ref(Label l) {
        const size_t at = code.size();
        d32(0);
        if (labels_[l] != kUnbound)
            patch(at, labels_[l]);
        else
            fixups_.push_back(Fixup{at, l, false});
    }

    void rex(bool w, u32 r, u32 x, u32 b, bool force = false) {
        const u32 v = 0x40u | (w ? 8u : 0u) | ((r >> 3) & 1u) << 2 | ((x >> 3) & 1u) << 1 | ((b >> 3) & 1u);
        if (v != 0x40u || force) byte(v);
    }
    /// opcode with ModRM mod=11: reg field `r`, rm field `b`.
    void rr(u8 op, u32 r, u32 b, bool w) {
        rex(w, r, 0, b);
        byte(op);
        byte(0xC0u | ((r & 7u) << 3) | (b & 7u));
    }
    void rr2(u8 op0, u8 op1, u32 r, u32 b, bool w) {
        rex(w, r, 0, b);
        byte(op0);
        byte(op1);
        byte(0xC0u | ((r & 7u) << 3) | (b & 7u));
    }
    void rm(u8 op, u32 r, const Mem& m, bool w) {
        rex(w, r, m.index == 0xFF ? 0u : m.index, m.base);
        byte(op);
        modrm(r, m);
    }
    void rm2(u8 op0, u8 op1, u32 r, const Mem& m, bool w) {
        rex(w, r, m.index == 0xFF ? 0u : m.index, m.base);
        byte(op0);
        byte(op1);
        modrm(r, m);
    }
    void modrm(u32 r, const Mem& m) {
        u32 mod;
        if (m.disp == 0 && (m.base & 7u) != RBP)
            mod = 0;
        else if (m.disp >= -128 && m.disp <= 127)
            mod = 1;
        else
            mod = 2;
        const bool sib = m.index != 0xFF || (m.base & 7u) == RSP;
        byte((mod << 6) | ((r & 7u) << 3) | (sib ? 4u : (m.base & 7u)));
        if (sib) {
            const u32 ss = m.scale == 8 ? 3u : m.scale == 4 ? 2u : m.scale == 2 ? 1u : 0u;
            const u32 idx = m.index == 0xFF ? 4u : (m.index & 7u);
            byte((ss << 6) | (idx << 3) | (m.base & 7u));
        }
        if (mod == 1) byte(static_cast<u32>(m.disp));
        if (mod == 2) d32(static_cast<u32>(m.disp));
    }

    struct Extern {
        size_t at;
        const u8* target;
    };

    std::vector<s32> labels_;
    std::vector<Fixup> fixups_;
    std::vector<Extern> externs_;
};

}  // namespace ps2::ee::jit
