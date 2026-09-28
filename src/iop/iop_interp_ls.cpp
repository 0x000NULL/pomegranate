// R3000A loads and stores: LB/LH/LW/LBU/LHU, the unaligned LWL/LWR/SWL/SWR
// pairs, and SB/SH/SW. No LD/SD, LWC/SWC, LQ/SQ or LL/SC on the IOP (all
// MIPS II+/R5900/R5000-only); ps2autotests cpu/iop/lsu.c's "ld"/"sd" rows are
// a GAS pseudo-op (a plain lw/sw *pair* into a register and its neighbour,
// confirmed by lsu.expected's "ld +0: 88888888" = low_word ^ high_word of
// the tested pattern, not a real 64-bit load) - there is no single IOP
// opcode to implement for them.
//
// The bus does no alignment checking, so the traps are raised here: LH/LHU/
// SH need addr & 1 == 0, LW/SW need addr & 3 == 0; a misaligned access
// raises Address Error (load or store) with BadVAddr = the effective
// address and touches neither memory nor rt. LWL/LWR/SWL/SWR ignore the low
// address bits and never trap (standard MIPS I unaligned-access family).
//
// Formulas (little-endian, shift = (addr & 3) * 8), the classic MIPS I
// definitions ps2tek and every MIPS ISA manual give for these instructions:
//   LWL  rt = (word << (24 - shift)) | (rt & (0x00FFFFFF >> shift))
//   LWR  rt = (word >> shift)        | (rt & (0xFFFFFF00 << (24 - shift)))
//   SWL  mem = (rt >> (24 - shift))  | (mem & (0xFFFFFF00 << shift))
//   SWR  mem = (rt << shift)         | (mem & (0x00FFFFFF >> (24 - shift)))
// The full-width cases (shift 24 for L/SWL, shift 0 for L/SWR) are explicit
// branches so no shift ever reaches the operand width. Hardware-recorded
// (ps2autotests cpu/iop/lsu.expected) confirms these rows bit-exactly; unlike
// the R5900, the IOP has no partial-load sign-extension quirk to reproduce -
// registers are 32 bits wide everywhere.
//
// Loads (including LWL/LWR) go through set_load(): MIPS I load delay (see
// iop_interp.h). Stores write memory immediately and never touch gpr[].
//
// LWL/LWR merge into the value rt is *about to* hold: when the previous
// instruction's load to the same rt is still pending (this instruction is
// its delay slot), the merge base is that pending value, not the stale
// register. nocash psx-spx (CPU Load/Store, "Unaligned Load/Store"): "There's
// no delay required between lwl and lwr ... (although both access r2)" - the
// unaligned-word idiom `lwl r,3(x); lwr r,0(x)` compilers emit back to back
// (Sony's mc2_s1 3.64 copies the card spec with it; with the stale base it
// read back the register's old contents). TODO(verify): the same forwarding
// after a plain LB/LH/LW to rt is assumed (psx-spx only names the lwl/lwr pair).
#include "iop/iop_interp.h"
#include "iop/iop_regs.h"

namespace ps2::iop::interp {

namespace {

constexpr u32 sx8(u8 v) { return static_cast<u32>(static_cast<s32>(static_cast<s8>(v))); }
constexpr u32 sx16(u16 v) { return static_cast<u32>(static_cast<s32>(static_cast<s16>(v))); }

/// Raises the address error for a misaligned access; returns whether the
/// instruction must stop.
inline bool misaligned(IopCore& c, u32 addr, u32 mask, bool store) {
    if ((addr & mask) == 0u) return false;
    c.raise(store ? cop0::exc::ADDRESS_ERROR_STORE : cop0::exc::ADDRESS_ERROR_LOAD, addr);
    return true;
}

/// LWL/LWR merge base: rt's pending load value if the previous instruction
/// loaded rt (see the header comment), else rt.
inline u32 merge_base(const IopCore& c, u32 rt) {
    return (rt != 0 && c.s.load_delay_watch == rt) ? c.s.load_delay_val : c.s.gpr[rt];
}

}  // namespace

void exec_load_store(IopCore& c, u32 w) {
    const u32 rt = mips::rt(w);
    const u32 addr = gpr(c, mips::rs(w)) + static_cast<u32>(mips::simm(w));
    IopBus& bus = *c.bus;

    switch (mips::op(w)) {
        // --- aligned loads -----------------------------------------------------
        case opc::LB: set_load(c, rt, sx8(bus.read<u8>(addr))); break;
        case opc::LBU: set_load(c, rt, static_cast<u32>(bus.read<u8>(addr))); break;
        case opc::LH:
            if (misaligned(c, addr, 1u, false)) return;
            set_load(c, rt, sx16(bus.read<u16>(addr)));
            break;
        case opc::LHU:
            if (misaligned(c, addr, 1u, false)) return;
            set_load(c, rt, static_cast<u32>(bus.read<u16>(addr)));
            break;
        case opc::LW:
            if (misaligned(c, addr, 3u, false)) return;
            set_load(c, rt, bus.read<u32>(addr));
            break;

        // --- unaligned loads -------------------------------------------------
        case opc::LWL: {
            const u32 shift = (addr & 3u) * 8u;
            const u32 word = bus.read<u32>(addr & ~3u);
            const u32 old = merge_base(c, rt);
            const u32 r = (shift == 24u) ? word : ((word << (24u - shift)) | (old & (0x00FFFFFFu >> shift)));
            set_load(c, rt, r);
            break;
        }
        case opc::LWR: {
            const u32 shift = (addr & 3u) * 8u;
            const u32 word = bus.read<u32>(addr & ~3u);
            const u32 old = merge_base(c, rt);
            const u32 r = (shift == 0u) ? word : ((word >> shift) | (old & (0xFFFFFF00u << (24u - shift))));
            set_load(c, rt, r);
            break;
        }

        // --- aligned stores ------------------------------------------------------
        case opc::SB: bus.write<u8>(addr, static_cast<u8>(gpr(c, rt))); break;
        case opc::SH:
            if (misaligned(c, addr, 1u, true)) return;
            bus.write<u16>(addr, static_cast<u16>(gpr(c, rt)));
            break;
        case opc::SW:
            if (misaligned(c, addr, 3u, true)) return;
            bus.write<u32>(addr, gpr(c, rt));
            break;

        // --- unaligned stores ----------------------------------------------
        case opc::SWL: {
            const u32 shift = (addr & 3u) * 8u;
            const u32 aligned = addr & ~3u;
            const u32 val = gpr(c, rt);
            const u32 mem = bus.read<u32>(aligned);
            const u32 r = (shift == 24u) ? val : ((val >> (24u - shift)) | (mem & (0xFFFFFF00u << shift)));
            bus.write<u32>(aligned, r);
            break;
        }
        case opc::SWR: {
            const u32 shift = (addr & 3u) * 8u;
            const u32 aligned = addr & ~3u;
            const u32 val = gpr(c, rt);
            const u32 mem = bus.read<u32>(aligned);
            const u32 r = (shift == 0u) ? val : ((val << shift) | (mem & (0x00FFFFFFu >> (24u - shift))));
            bus.write<u32>(aligned, r);
            break;
        }

        default: reserved_instruction(c, w); break;
    }
}

}  // namespace ps2::iop::interp
