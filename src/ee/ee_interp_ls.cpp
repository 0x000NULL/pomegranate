// R5900 loads and stores: LB/LH/LW/LBU/LHU/LWU/LD, the unaligned
// LWL/LWR/LDL/LDR and SWL/SWR/SDL/SDR pairs, SB/SH/SW/SD and the 128-bit
// LQ/SQ.
//
// The bus does no alignment checking, so the traps are raised here:
// LH/LHU/SH need addr & 1 == 0, LW/LWU/SW addr & 3 == 0, LD/SD addr & 7 == 0;
// a misaligned access raises Address Error (load or store) with BadVAddr =
// the effective address and touches neither memory nor rt. Every access
// then checks for a TLB exception the same way (mem_fault, ee_cop0.h). LQ/SQ ignore the
// low 4 address bits and never trap (the bus masks them).
//
// Semantics pinned by hardware-recorded ps2autotests output (lsu.expected,
// little-endian byte order; shift = (addr & 3) * 8 with the aligned word):
//   LWL  rt = (word << (24 - shift)) | (rt & (0x00FFFFFF >> shift))
//   LWR  rt = (word >> shift)        | (rt & (0xFFFFFF00 << (24 - shift)))
//   SWL  mem = (rt >> (24 - shift))  | (mem & (0xFFFFFF00 << shift))
//   SWR  mem = (rt << shift)         | (mem & (0x00FFFFFF >> (24 - shift)))
// and the 64-bit forms with 56 in place of 24 and 8-byte alignment. The
// full-width cases (LWL/SWL shift 24, LWR/SWR shift 0 and the 64-bit
// equivalents) are explicit branches so no shift ever reaches the width.
//
// Sign extension [hw]: LWL always loads the byte holding bit 31, so its
// result is sign-extended like LW. LWR only does when it loads the whole
// word (shift 0); for a partial LWR the upper 32 bits of rt.d[0] are
// preserved (lsu.expected "lwr +1: ... 00001338 00234567" with rt =
// 0x0000133800001337). The MIPS64 ISA calls that case unpredictable; this
// is what the R5900 does.
#include "ee/ee_interp.h"
#include "ee/ee_regs.h"

namespace ps2::ee::interp {

namespace {

constexpr u64 sx8(u8 v) { return sx32(static_cast<u32>(static_cast<s32>(static_cast<s8>(v)))); }
constexpr u64 sx16(u16 v) { return sx32(static_cast<u32>(static_cast<s32>(static_cast<s16>(v)))); }

/// Raises the address error for a misaligned access, else the TLB
/// exception the access takes (mem_fault), and reports whether the
/// instruction must stop. Address errors are checked first.
inline bool misaligned(EeCore& c, u32 addr, u32 mask, bool store) {
    if ((addr & mask) == 0u) return mem_fault(c, addr, store);
    c.raise(store ? cop0::exc::ADDRESS_ERROR_STORE : cop0::exc::ADDRESS_ERROR_LOAD, addr);
    return true;
}

}  // namespace

PS2_EE_OP_INLINE void load_store_impl(EeCore& c, u32 w, u32 opcode) {
    const u32 rt = mips::rt(w);
    const u32 addr = gpr32(c, mips::rs(w)) + static_cast<u32>(mips::simm(w));
    EeBus& bus = *c.bus;

    switch (opcode) {
        // --- aligned loads -----------------------------------------------------
        case opc::LB:
            if (mem_fault(c, addr, false)) return;
            set_gpr64(c, rt, sx8(bus.read<u8>(addr)));
            break;
        case opc::LBU:
            if (mem_fault(c, addr, false)) return;
            set_gpr64(c, rt, static_cast<u64>(bus.read<u8>(addr)));
            break;
        case opc::LH:
            if (misaligned(c, addr, 1u, false)) return;
            set_gpr64(c, rt, sx16(bus.read<u16>(addr)));
            break;
        case opc::LHU:
            if (misaligned(c, addr, 1u, false)) return;
            set_gpr64(c, rt, static_cast<u64>(bus.read<u16>(addr)));
            break;
        case opc::LW:
            if (misaligned(c, addr, 3u, false)) return;
            set_gpr32(c, rt, bus.read<u32>(addr));
            break;
        case opc::LWU:
            if (misaligned(c, addr, 3u, false)) return;
            set_gpr64(c, rt, static_cast<u64>(bus.read<u32>(addr)));
            break;
        case opc::LD:
            if (misaligned(c, addr, 7u, false)) return;
            set_gpr64(c, rt, bus.read<u64>(addr));
            break;

        // --- unaligned 32-bit loads ----------------------------------------
        case opc::LWL: {
            if (mem_fault(c, addr, false)) return;
            const u32 shift = (addr & 3u) * 8u;
            const u32 word = bus.read<u32>(addr & ~3u);
            const u32 old = gpr32(c, rt);
            const u32 r = (shift == 24u) ? word : ((word << (24u - shift)) | (old & (0x00FFFFFFu >> shift)));
            set_gpr32(c, rt, r);
            break;
        }
        case opc::LWR: {
            if (mem_fault(c, addr, false)) return;
            const u32 shift = (addr & 3u) * 8u;
            const u32 word = bus.read<u32>(addr & ~3u);
            if (shift == 0u) {
                set_gpr32(c, rt, word);  // whole word: behaves as LW
            } else {
                const u32 old = gpr32(c, rt);
                const u32 r = (word >> shift) | (old & (0xFFFFFF00u << (24u - shift)));
                // Partial word: upper 32 bits of d[0] preserved [hw].
                c.s.gpr[rt].d[0] = (gpr64(c, rt) & 0xFFFFFFFF00000000ull) | static_cast<u64>(r);
            }
            break;
        }

        // --- unaligned 64-bit loads ----------------------------------------
        case opc::LDL: {
            if (mem_fault(c, addr, false)) return;
            const u32 shift = (addr & 7u) * 8u;
            const u64 dword = bus.read<u64>(addr & ~7u);
            const u64 old = gpr64(c, rt);
            const u64 r =
                (shift == 56u) ? dword : ((dword << (56u - shift)) | (old & (0x00FFFFFFFFFFFFFFull >> shift)));
            set_gpr64(c, rt, r);
            break;
        }
        case opc::LDR: {
            if (mem_fault(c, addr, false)) return;
            const u32 shift = (addr & 7u) * 8u;
            const u64 dword = bus.read<u64>(addr & ~7u);
            const u64 old = gpr64(c, rt);
            const u64 r =
                (shift == 0u) ? dword : ((dword >> shift) | (old & (0xFFFFFFFFFFFFFF00ull << (56u - shift))));
            set_gpr64(c, rt, r);
            break;
        }

        // --- aligned stores ------------------------------------------------------
        case opc::SB:
            if (mem_fault(c, addr, true)) return;
            bus.write<u8>(addr, static_cast<u8>(gpr32(c, rt)));
            break;
        case opc::SH:
            if (misaligned(c, addr, 1u, true)) return;
            bus.write<u16>(addr, static_cast<u16>(gpr32(c, rt)));
            break;
        case opc::SW:
            if (misaligned(c, addr, 3u, true)) return;
            bus.write<u32>(addr, gpr32(c, rt));
            break;
        case opc::SD:
            if (misaligned(c, addr, 7u, true)) return;
            bus.write<u64>(addr, gpr64(c, rt));
            break;

        // --- unaligned 32-bit stores ----------------------------------------
        case opc::SWL: {
            if (mem_fault(c, addr, true)) return;
            const u32 shift = (addr & 3u) * 8u;
            const u32 aligned = addr & ~3u;
            const u32 val = gpr32(c, rt);
            const u32 mem = bus.read<u32>(aligned);
            const u32 r = (shift == 24u) ? val : ((val >> (24u - shift)) | (mem & (0xFFFFFF00u << shift)));
            bus.write<u32>(aligned, r);
            break;
        }
        case opc::SWR: {
            if (mem_fault(c, addr, true)) return;
            const u32 shift = (addr & 3u) * 8u;
            const u32 aligned = addr & ~3u;
            const u32 val = gpr32(c, rt);
            const u32 mem = bus.read<u32>(aligned);
            const u32 r = (shift == 0u) ? val : ((val << shift) | (mem & (0x00FFFFFFu >> (24u - shift))));
            bus.write<u32>(aligned, r);
            break;
        }

        // --- unaligned 64-bit stores ----------------------------------------
        case opc::SDL: {
            if (mem_fault(c, addr, true)) return;
            const u32 shift = (addr & 7u) * 8u;
            const u32 aligned = addr & ~7u;
            const u64 val = gpr64(c, rt);
            const u64 mem = bus.read<u64>(aligned);
            const u64 r =
                (shift == 56u) ? val : ((val >> (56u - shift)) | (mem & (0xFFFFFFFFFFFFFF00ull << shift)));
            bus.write<u64>(aligned, r);
            break;
        }
        case opc::SDR: {
            if (mem_fault(c, addr, true)) return;
            const u32 shift = (addr & 7u) * 8u;
            const u32 aligned = addr & ~7u;
            const u64 val = gpr64(c, rt);
            const u64 mem = bus.read<u64>(aligned);
            const u64 r =
                (shift == 0u) ? val : ((val << shift) | (mem & (0x00FFFFFFFFFFFFFFull >> (56u - shift))));
            bus.write<u64>(aligned, r);
            break;
        }

        // --- quadword ----------------------------------------------------------------
        case opc::LQ: {
            if (mem_fault(c, addr, false)) return;
            u128 v;
            bus.read128(addr, v);
            set_gpr128(c, rt, v);
            break;
        }
        case opc::SQ:
            if (mem_fault(c, addr, true)) return;
            bus.write128(addr, gpr128(c, rt));
            break;

        default: reserved_instruction(c, w); break;
    }
}

void exec_load_store(EeCore& c, u32 w) { load_store_impl(c, w, mips::op(w)); }

namespace {
constexpr auto kLoadStoreOps = make_op_table<load_store_impl>(std::make_integer_sequence<u32, 64>{});
}  // namespace

const OpFn* load_store_ops() { return kLoadStoreOps.data(); }

}  // namespace ps2::ee::interp
