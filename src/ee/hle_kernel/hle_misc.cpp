// The remaining syscalls (lane P): Exit, GS CRT / IMR / H-V parameters,
// COP0 access (GetCop0, CpuConfig, KSeg0, cache), the TLB family (through
// the same COP0 table and bus overlay TLBWI uses, ee_cop0.h), OSD config 1
// and 2, Copy, _print, Deci2Call / MachineType / PSMode, the recorded-but-
// inert handler registrations (CPU timer, PGIF, SBUS, vector overrides),
// event flags (retail kernels do not implement them) and the reboot family
// (fatal). The SIF family lives in hle_sif.cpp (lane S).
//
// Rule (M2 plan, "Remaining syscalls"): every case either implements its
// contract or falls to the default (return false -> unimplemented_syscall);
// never a silent `return 0`. Values that hardware rows or ps2sdk do not
// pin carry the unverified-guess marker at the case.
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "common/bus.h"
#include "common/counters.h"
#include "common/log.h"
#include "common/sync_probe.h"
#include "common/savestate.h"
#include "ee/ee_cop0.h"
#include "ee/ee_core.h"
#include "ee/ee_interp.h"
#include "ee/ee_regs.h"
#include "ee/ee_sio.h"
#include "ee/hle_kernel/hle_kernel.h"
#include "gs/gs.h"

namespace ps2::ee {

namespace {

namespace nr {
constexpr s32 kResetEE = 0x01;
constexpr s32 kSetGsCrt = 0x02;
constexpr s32 kExit = 0x04;
constexpr s32 kLoadExecPS2 = 0x06;
constexpr s32 kExecPS2 = 0x07;
constexpr s32 kRFU009 = 0x09;
constexpr s32 kAddSbusIntcHandler = 0x0A;
constexpr s32 kRemoveSbusIntcHandler = 0x0B;
constexpr s32 kInterrupt2Iop = 0x0C;
constexpr s32 kSetVTLBRefillHandler = 0x0D;
constexpr s32 kSetVCommonHandler = 0x0E;
constexpr s32 kSetVInterruptHandler = 0x0F;
constexpr s32 kSetOsdConfigParam = 0x4A;
constexpr s32 kGetOsdConfigParam = 0x4B;
constexpr s32 kGetGsHParam = 0x4C;
constexpr s32 kGetGsVParam = 0x4D;
constexpr s32 kSetGsHParam = 0x4E;
constexpr s32 kSetGsVParam = 0x4F;
constexpr s32 kCreateEventFlag = 0x50;
constexpr s32 kDeleteEventFlag = 0x51;
constexpr s32 kSetEventFlag = 0x52;
constexpr s32 kISetEventFlag = 0x53;  // positive: the one i-syscall ps2sdk numbers positively
constexpr s32 kPutTLBEntry = 0x55;
constexpr s32 kSetTLBEntry = 0x56;
constexpr s32 kGetTLBEntry = 0x57;
constexpr s32 kProbeTLBEntry = 0x58;
constexpr s32 kExpandScratchPad = 0x59;
constexpr s32 kCopy = 0x5A;
constexpr s32 kKSeg0 = 0x60;
constexpr s32 kEnableCache = 0x61;
constexpr s32 kDisableCache = 0x62;
constexpr s32 kGetCop0 = 0x63;
constexpr s32 kFlushCache = 0x64;
constexpr s32 kCpuConfig = 0x66;
constexpr s32 kIGetCop0 = 0x67;
constexpr s32 kIFlushCache = 0x68;
constexpr s32 kICpuConfig = 0x6A;
constexpr s32 kSetCPUTimerHandler = 0x6C;
constexpr s32 kSetCPUTimer = 0x6D;
constexpr s32 kSetOsdConfigParam2 = 0x6E;
constexpr s32 kGetOsdConfigParam2 = 0x6F;
constexpr s32 kGsGetIMR = 0x70;
constexpr s32 kGsPutIMR = 0x71;
constexpr s32 kSetPgifHandler = 0x72;
constexpr s32 kPrint = 0x75;
constexpr s32 kExecOSD = 0x7B;
constexpr s32 kDeci2Call = 0x7C;
constexpr s32 kPSMode = 0x7D;
constexpr s32 kMachineType = 0x7E;
constexpr s32 kGetMemorySize = 0x7F;
constexpr s32 kInitTLB = 0x82;
constexpr s32 kExecPSX = 0x87;
}  // namespace nr

inline u32 arg(const EeCore& c, unsigned n) { return c.s.gpr[mips::kA0 + n].w[0]; }
inline u64 arg64(const EeCore& c, unsigned n) { return c.s.gpr[mips::kA0 + n].d[0]; }
inline void ret(EeCore& c, s32 v) { interp::set_gpr32(c, mips::kV0, static_cast<u32>(v)); }
inline void ret64(EeCore& c, u64 v) { interp::set_gpr64(c, mips::kV0, v); }

/// Reads a NUL-terminated guest string (bounded).
std::string read_guest_string(EeBus& bus, u32 addr, size_t limit) {
    std::string s;
    for (size_t i = 0; i < limit; ++i) {
        const u8 b = bus.read<u8>(addr + static_cast<u32>(i));
        if (b == 0) break;
        s.push_back(static_cast<char>(b));
    }
    return s;
}

/// The kernel's _print(fmt, ...): a minimal printf. Conversions %s %d %i
/// %u %x %X %c %p %%, with the flags `-`, `0`, ` `, `+`, a decimal width
/// and the l/ll/h length modifiers accepted and honoured for the integer
/// forms. Anything else is copied through literally. Arguments: $a1..$a3,
/// $t0..$t3 (the EE ABI passes eight integer arguments in registers, which
/// is why SetupThread's fifth argument travels in $t0), then 32-bit words
/// from $sp upwards. TODO(verify): the stack slot size of a variadic
/// callee (4 vs 8 bytes); no corpus program prints more than seven values.
std::string format_print(const EeCore& core, EeBus& bus, u32 fmt_addr) {
    constexpr size_t kMaxOut = 2048;
    const std::string fmt = read_guest_string(bus, fmt_addr, 4096);
    std::string out;
    unsigned argi = 0;
    auto next_arg = [&]() -> u32 {
        u32 v;
        if (argi < 7)
            v = core.s.gpr[mips::kA0 + 1 + argi].w[0];
        else
            v = bus.read<u32>(core.s.gpr[mips::kSp].w[0] + (argi - 7) * 4u);
        ++argi;
        return v;
    };
    char buf[64];
    for (size_t i = 0; i < fmt.size() && out.size() < kMaxOut; ++i) {
        const char ch = fmt[i];
        if (ch != '%') {
            out.push_back(ch);
            continue;
        }
        // %[flags][width][length]conv
        std::string spec = "%";
        size_t j = i + 1;
        while (j < fmt.size() && (fmt[j] == '-' || fmt[j] == '0' || fmt[j] == ' ' || fmt[j] == '+')) spec.push_back(fmt[j++]);
        while (j < fmt.size() && fmt[j] >= '0' && fmt[j] <= '9') spec.push_back(fmt[j++]);
        while (j < fmt.size() && (fmt[j] == 'l' || fmt[j] == 'h')) ++j;  // 32-bit values either way
        if (j >= fmt.size()) {
            out.append(fmt, i, std::string::npos);
            break;
        }
        const char conv = fmt[j];
        switch (conv) {
            case '%':
                out.push_back('%');
                break;
            case 's': {
                const u32 p = next_arg();
                const std::string s = p ? read_guest_string(bus, p, 1024) : std::string("(null)");
                spec.push_back('s');
                const int n = std::snprintf(nullptr, 0, spec.c_str(), s.c_str());
                if (n > 0) {
                    std::string tmp(static_cast<size_t>(n) + 1, '\0');
                    std::snprintf(tmp.data(), tmp.size(), spec.c_str(), s.c_str());
                    tmp.resize(static_cast<size_t>(n));
                    out += tmp;
                }
                break;
            }
            case 'd':
            case 'i':
                spec.push_back('d');
                std::snprintf(buf, sizeof buf, spec.c_str(), static_cast<s32>(next_arg()));
                out += buf;
                break;
            case 'u':
            case 'x':
            case 'X':
                spec.push_back(conv);
                std::snprintf(buf, sizeof buf, spec.c_str(), next_arg());
                out += buf;
                break;
            case 'c':
                spec.push_back('c');
                std::snprintf(buf, sizeof buf, spec.c_str(), static_cast<int>(next_arg() & 0xFFu));
                out += buf;
                break;
            case 'p':
                std::snprintf(buf, sizeof buf, "%08x", next_arg());
                out += buf;
                break;
            default:
                // Unknown conversion: copy the directive through untouched.
                out.append(fmt, i, j - i + 1);
                break;
        }
        i = j;
    }
    return out;
}

/// One log line per text line (Log::printf frames every call as a line).
void emit_print(const std::string& text) {
    size_t pos = 0;
    while (pos < text.size()) {
        size_t nl = text.find('\n', pos);
        const std::string line = text.substr(pos, nl == std::string::npos ? std::string::npos : nl - pos);
        if (!line.empty() || nl != std::string::npos) LOG(ee_stdout, "%s", line.c_str());
        if (nl == std::string::npos) break;
        pos = nl + 1;
    }
}

}  // namespace

void HleKernel::reset_misc() {
    std::memset(gs_hparam_, 0, sizeof gs_hparam_);
    gs_vparam_ = 0;
    cpu_timer_compare_ = 0;
    pgif_handler_ = 0;
    reset_ee_mask_ = 0;
    std::memset(sbus_handlers_, 0, sizeof sbus_handlers_);
    std::memset(exc_handlers_, 0, sizeof exc_handlers_);
    std::memset(intr_vector_handlers_, 0, sizeof intr_vector_handlers_);
}

bool HleKernel::on_exception(EeCore& core, u32 exccode) {
    const u32 fn = exccode < 16u ? exc_handlers_[exccode] : 0u;
    if (fn == 0u) return false;
    // The kernel's vector code jumps to the table entry with every guest
    // register intact but $k0 (ps2sdk ee/eedebug/src/ee_exceptions.S,
    // __ee_level1_ex_vector: "k0 is not preserved in l1 exceptions"); the
    // handler runs at EXL = 1 and ERETs to EPC itself.
    LOG(ee_exc, "exception %u vectored to guest handler %08x (epc %08x badvaddr %08x)", exccode, fn,
        core.s.cop0.r[cop0::EPC], core.s.cop0.r[cop0::BADVADDR]);
    core.s.next_pc = fn;
    return true;
}

bool HleKernel::dispatch_misc(EeCore& core, s32 number, Site site) {
    const u32 a0 = arg(core, 0), a1 = arg(core, 1), a2 = arg(core, 2), a3 = arg(core, 3);
    const u32 t0 = core.s.gpr[mips::kT0].w[0];
    u32* cop0r = core.s.cop0.r;
    switch (number) {
        // --- exit / reboot -------------------------------------------------------------
        case nr::kExit: {
            LOG(ee_kernel, "Exit(%d)", static_cast<s32>(a0));
            if (sio_) sio_->flush();
            ret(core, 0);
            core.request_stop(StopReason::ExitPort, a0);
            return true;
        }
        case nr::kExecPS2:
        case nr::kLoadExecPS2: {
            // ExecPS2(entry, gp, argc, argv) starts a program the caller has
            // already loaded; LoadExecPS2(filename, argc, argv) loads it
            // first (ps2sdk kernel.h, exit.c). The new program's argv is
            // argv as given, after the filename for LoadExecPS2 (EELOAD's
            // argv[0] convention). TODO(verify): ExecPS2's argv[0].
            const bool load = number == nr::kLoadExecPS2;
            const u32 n = load ? a1 : a2, list = load ? a2 : a3;
            std::vector<std::string> args;
            auto cstr = [this](u32 p) {
                std::string s;
                for (u32 i = 0; p && bus_ && i < 256; ++i) {
                    const u8 c = bus_->read<u8>(p + i);
                    if (!c) break;
                    s.push_back(static_cast<char>(c));
                }
                return s;
            };
            if (load) args.push_back(cstr(a0));
            for (u32 i = 0; i < n && i < kMaxExecArgs && list; ++i) args.push_back(cstr(bus_->read<u32>(list + i * 4)));
            u32 entry = a0, gp = a1;
            if (load) {
                std::string err = "no loader";
                entry = exec_load_ ? exec_load_(exec_ctx_, args[0], &err) : 0;
                gp = 0;
                LOG(ee_kernel, "_LoadExecPS2(\"%s\", %u args) -> entry %08x", args[0].c_str(), n, entry);
                if (!entry) {
                    if (sio_) sio_->flush();
                    ret(core, -1);
                    core.fatal(("LoadExecPS2 failed: " + args[0] + ": " + err).c_str());
                    return true;
                }
            } else {
                LOG(ee_kernel, "_ExecPS2(entry %08x, gp %08x, %u args)", entry, gp, n);
            }
            if (sio_) sio_->flush();
            g_counters.bump(Cat::progress, fnv1a32("ee exec"), "EE program exec (ExecPS2 / LoadExecPS2)");
            exec_program(core, entry, gp, args, site);
            return true;
        }
        case nr::kExecOSD:
        case nr::kExecPSX: {
            // No OSD and no PS1 mode to hand over to.
            const char* what = number == nr::kExecOSD ? "_ExecOSD" : "ExecPSX";
            g_counters.bump(Cat::progress, fnv1a32("ee reboot request"), "EE reboot request (ExecOSD / ExecPSX)");
            LOG(ee_kernel, "%s(%08x, %08x, %08x): reboot requested", what, a0, a1, a2);
            if (sio_) sio_->flush();
            ret(core, -1);
            core.fatal(number == nr::kExecOSD ? "reboot not supported (ExecOSD)" : "reboot not supported (ExecPSX)");
            return true;
        }

        // --- GS ------------------------------------------------------------------------
        case nr::kSetGsCrt:
            // SetGsCrt(interlace, mode, ffmd): stored for the GS (M4) to consume.
            gs_crt_interlace_ = a0;
            gs_crt_mode_ = a1;
            gs_crt_ffmd_ = a2;
            LOG(ee_kernel, "SetGsCrt(interlace=%u, mode=%u, ffmd=%u)", a0, a1, a2);
            ret(core, 0);
            return true;
        case nr::kGsGetIMR:
        case -nr::kGsGetIMR:
            // u64 GsGetIMR(void): the kernel's copy of the GS IMR privileged register.
            ret64(core, gs_imr_);
            return true;
        case nr::kGsPutIMR:
        case -nr::kGsPutIMR: {
            // u64 GsPutIMR(u64 imr): a u64 travels in $a0 as one 64-bit
            // register on the EE ABI. Returns the previous value
            // (TODO(verify): ps2sdk declares the u64 result, not its meaning).
            const u64 old = gs_imr_;
            gs_imr_ = arg64(core, 0);
            probe::touch(probe::Touch::Hle);
            if (gs_) gs_->put_imr(gs_imr_);
            LOG(ee_kernel, "GsPutIMR(%016llx) (was %016llx)", static_cast<unsigned long long>(gs_imr_),
                static_cast<unsigned long long>(old));
            ret64(core, old);
            return true;
        }
        case nr::kGetGsHParam:
            // GetGsHParam(int* p1, int* p2, int* p3, int* p4)
            if (bus_) {
                const u32 ptrs[4] = {a0, a1, a2, a3};
                for (unsigned i = 0; i < 4; ++i)
                    if (ptrs[i]) bus_->write<u32>(ptrs[i], gs_hparam_[i]);
            }
            ret(core, 0);
            return true;
        case nr::kGetGsVParam:
            ret(core, static_cast<s32>(gs_vparam_));
            return true;
        case nr::kSetGsHParam:
            gs_hparam_[0] = a0;
            gs_hparam_[1] = a1;
            gs_hparam_[2] = a2;
            gs_hparam_[3] = a3;
            ret(core, 0);
            return true;
        case nr::kSetGsVParam:
            gs_vparam_ = a0;
            ret(core, 0);
            return true;

        // --- OSD configuration ----------------------------------------------------------
        case nr::kSetOsdConfigParam:
            if (bus_) osd_config_ = bus_->read<u32>(a0);
            ret(core, 0);
            return true;
        case nr::kGetOsdConfigParam:
            if (bus_) bus_->write<u32>(a0, osd_config_);
            ret(core, 0);
            return true;
        case nr::kSetOsdConfigParam2:
        case nr::kGetOsdConfigParam2: {
            // (void* config, int size, int offset): `size` bytes at byte
            // `offset` of the 4-byte Config2Param (ps2sdk osd_config.h).
            if (bus_) {
                u8 b[4];
                std::memcpy(b, &osd_config2_, 4);
                for (u32 i = 0; i < a1 && a2 + i < 4; ++i) {
                    if (number == nr::kSetOsdConfigParam2)
                        b[a2 + i] = bus_->read<u8>(a0 + i);
                    else
                        bus_->write<u8>(a0 + i, b[a2 + i]);
                }
                std::memcpy(&osd_config2_, b, 4);
            }
            ret(core, 0);
            return true;
        }

        // --- memory / cache / COP0 ---------------------------------------------------------
        case nr::kCopy: {
            // Copy(dst, src, size): memcpy inside guest RAM, returns dst.
            if (bus_ && a2 != 0) {
                std::span<u8> d = bus_->host_span_w(a0, a2);  // M12 S6: VU1 micro memory goes byte-wise, through the bus
                std::span<u8> s = bus_->host_span(a1, a2);
                if (!d.empty() && !s.empty()) {
                    std::memmove(d.data(), s.data(), a2);
                } else {
                    for (u32 i = 0; i < a2; ++i) bus_->write<u8>(a0 + i, bus_->read<u8>(a1 + i));
                }
            }
            ret(core, static_cast<s32>(a0));
            return true;
        }
        case nr::kFlushCache:
        case -nr::kIFlushCache:
        case nr::kEnableCache:
        case nr::kDisableCache:
            // No cache model: the fixed page map is always coherent.
            ret(core, 0);
            return true;
        case nr::kKSeg0:
            // KSeg0(mode): the K0 field of Config (kseg0 cache mode).
            cop0r[cop0::CONFIG] = (cop0r[cop0::CONFIG] & ~7u) | (a0 & 7u);
            ret(core, 0);
            return true;
        case nr::kCpuConfig:
        case -nr::kICpuConfig:
            cop0r[cop0::CONFIG] = a0;
            LOG(ee_kernel, "CpuConfig(%08x)", a0);
            ret(core, 0);
            return true;
        case nr::kGetCop0:
        case -nr::kIGetCop0: {
            // GetCop0(reg): the register as MFC0 would read it.
            const u32 reg = a0 & 31u;
            u32 v;
            if (reg == cop0::COUNT)
                v = core.cop0_count();
            else if (reg == cop0::CAUSE)
                v = core.cop0_cause();
            else if (reg == cop0::PERF)
                v = core.s.cop0.pccr;
            else
                v = cop0r[reg];
            ret(core, static_cast<s32>(v));
            return true;
        }
        case nr::kGetMemorySize:
            ret(core, static_cast<s32>(kRamSize));
            return true;

        // --- TLB (the COP0 table and its bus overlay, ee_cop0.h) -------------------------
        //
        // Contracts from ps2sdk ee/kernel/src/tlbsrc/src/tlbsrc.c, the code the
        // kernel patch installs at 0x80075000; games that install that patch
        // run it themselves through SetSyscall, these serve games that call
        // the ROM kernel's entries directly.
        case nr::kPutTLBEntry:
        case -nr::kPutTLBEntry: {
            // PutTLBEntry(pagemask, entryhi, entrylo0, entrylo1) -> index:
            // TLBWR (a random index in [Wired, 47]) then TLBP, for EntryHi
            // EntryHi bits 31..28 = 0, 2, 3 or 4 only; -1 otherwise
            // ((EntryHi >> 24) & 0xF0, as the patch code at 0x80075038
            // tests it).
            s32 result = -1;
            switch ((a1 >> 24) & 0xF0u) {
                case 0x00:
                case 0x20:
                case 0x30:
                case 0x40: {
                    const TlbEntry e{a1, a2, a3, a0};
                    tlb_write_entry(core, tlb_random_index(core), e);
                    result = tlb_probe_index(core, a1);
                    break;
                }
                default: break;
            }
            LOG(ee_kernel, "PutTLBEntry(mask=%08x hi=%08x lo0=%08x lo1=%08x) -> %d", a0, a1, a2, a3, result);
            ret(core, result);
            return true;
        }
        case nr::kSetTLBEntry:
        case -nr::kSetTLBEntry: {
            // _SetTLBEntry(index, pagemask, entryhi, entrylo0, entrylo1) -> index
            if (a0 >= kTlbEntries) {
                ret(core, -1);
            } else {
                tlb_write_entry(core, a0, TlbEntry{a2, a3, t0, a1});
                LOG(ee_kernel, "SetTLBEntry(%u, mask=%08x hi=%08x lo0=%08x lo1=%08x)", a0, a1, a2, a3, t0);
                ret(core, static_cast<s32>(a0));
            }
            return true;
        }
        case nr::kGetTLBEntry:
        case -nr::kGetTLBEntry: {
            // GetTLBEntry(index, pagemask*, entryhi*, entrylo0*, entrylo1*) -> index
            if (a0 >= kTlbEntries) {
                ret(core, -1);
            } else {
                const TlbEntry& e = core.s.cop0.tlb[a0];
                if (bus_) {
                    if (a1) bus_->write<u32>(a1, e.page_mask);
                    if (a2) bus_->write<u32>(a2, e.entry_hi);
                    if (a3) bus_->write<u32>(a3, e.entry_lo0);
                    if (t0) bus_->write<u32>(t0, e.entry_lo1);
                }
                ret(core, static_cast<s32>(a0));
            }
            return true;
        }
        case nr::kProbeTLBEntry:
        case -nr::kProbeTLBEntry: {
            // ProbeTLBEntry(entryhi, pagemask*, entrylo0*, entrylo1*) -> index or -1
            // (TLBP: VPN2 under the entry's PageMask, ASID ignored, DECISIONS #31).
            const s32 result = tlb_probe_index(core, a0);
            if (result >= 0 && bus_) {
                const TlbEntry& e = core.s.cop0.tlb[result];
                if (a1) bus_->write<u32>(a1, e.page_mask);
                if (a2) bus_->write<u32>(a2, e.entry_lo0);
                if (a3) bus_->write<u32>(a3, e.entry_lo1);
            }
            ret(core, result);
            return true;
        }
        case nr::kExpandScratchPad: {
            // ExpandScratchPad(page) -> index / 0 / -1. Behaviour of the
            // kernel patch code the games copy to 0x800751A8 (determined from
            // how that code behaves in games; ps2sdk's tlbsrc.c
            // reconstruction differs in the no-entry path and the EntryLo
            // order): an unaligned page or one in 0x1000..0xFFFFF -> -1.
            // Probe 0x70004000 (right after the 16 KB scratchpad):
            //   no entry, page 0   -> 0
            //   no entry, page !=0 -> index = Wired, Wired + 1, map
            //   entry,    page 0   -> Wired - 1, entry made invalid at
            //                         EntryHi 0xE0010000 + (index-1) * 8 KB -> 0
            //   entry,    page !=0 -> map at that index
            // map: {PageMask 0, EntryHi 0x70004000, EntryLo0 = page,
            //       EntryLo1 = page + 0x1000, C=3 D V G} -> index.
            s32 result = -1;
            if ((a0 & 0xFFFu) == 0 && a0 - 1u > 0xFFFFEu) {
                constexpr u32 kHi = 0x70004000u;
                s32 index = tlb_probe_index(core, kHi);
                if (index < 0 && a0 == 0) {
                    result = 0;
                } else if (index >= 0 && a0 == 0) {
                    cop0r[cop0::WIRED] = cop0r[cop0::WIRED] - 1u;
                    const u32 hi = 0xE0010000u + (static_cast<u32>(index - 1) << 13);
                    tlb_write_entry(core, static_cast<u32>(index), TlbEntry{hi, 0, 0, 0});
                    result = 0;
                } else {
                    if (index < 0) {
                        index = static_cast<s32>(cop0r[cop0::WIRED] & 0x3Fu);
                        cop0r[cop0::WIRED] = cop0r[cop0::WIRED] + 1u;
                    }
                    const u32 lo0 = ((a0 & 0xFFFFF000u) >> 6) | 0x1Fu;
                    const u32 lo1 = (((a0 + 0x1000u) & 0xFFFFF000u) >> 6) | 0x1Fu;
                    tlb_write_entry(core, static_cast<u32>(index), TlbEntry{kHi, lo0, lo1, 0});
                    result = index;
                }
            }
            LOG(ee_kernel, "ExpandScratchPad(%08x) -> %d", a0, result);
            ret(core, result);
            return true;
        }
        case nr::kInitTLB:
            // _InitTLB: back to the kernel's standard layout.
            // TODO(verify): the return value (ps2sdk does not use it).
            tlb_seed_kernel_layout(core);
            ret(core, 0);
            return true;

        // --- recorded, inert registrations -----------------------------------------------
        case nr::kResetEE:
            reset_ee_mask_ = a0;
            STUB("ee.kernel", "ResetEE (recorded, no device reset)");
            ret(core, 0);
            return true;
        case nr::kRFU009:
            STUB("ee.kernel", "RFU009 (reserved syscall)");
            ret(core, 0);
            return true;
        case nr::kAddSbusIntcHandler:
            // AddSbusIntcHandler(cause, handler): SBUS interrupts come from
            // the IOP (M3); recorded so the registration is visible.
            STUB("ee.kernel", "SBUS INTC handlers (no IOP at M2)");
            if (a0 < 32) {
                sbus_handlers_[a0] = a1;
                ret(core, 0);
            } else {
                ret(core, -1);
            }
            return true;
        case nr::kRemoveSbusIntcHandler:
            STUB("ee.kernel", "SBUS INTC handlers (no IOP at M2)");
            if (a0 < 32) {
                sbus_handlers_[a0] = 0;
                ret(core, 0);
            } else {
                ret(core, -1);
            }
            return true;
        case nr::kInterrupt2Iop:
            STUB("ee.kernel", "Interrupt2Iop (no IOP at M2)");
            ret(core, 0);
            return true;
        case nr::kSetVTLBRefillHandler:
        case nr::kSetVCommonHandler: {
            // SetV*Handler(handler_num, handler): one table indexed by
            // Cause.ExcCode 1..15 behind both calls (ps2sdk
            // ee/kernel/src/getkernel.c GetExceptionHandler reads entry
            // `ex_cause_no` of the table SetVTLBRefillHandler's code
            // addresses; ee/eedebug/src/ee_debug.c sets 1..3 with
            // SetVTLBRefillHandler and 4..7, 10..13 with SetVCommonHandler).
            // on_exception vectors through it. The result is the previous
            // entry; ps2sdk's kernel.h declares both void, so its callers
            // never read it.
            const u32 old = (a0 >= 1u && a0 < 16u) ? exc_handlers_[a0] : 0u;
            if (a0 >= 1u && a0 < 16u) exc_handlers_[a0] = a1;
            LOG(ee_kernel, "SetV%sHandler(%u, fn=%08x) (was %08x)", number == nr::kSetVCommonHandler ? "Common" : "TLBRefill",
                a0, a1, old);
            ret(core, static_cast<s32>(old));
            return true;
        }
        case nr::kSetVInterruptHandler: {
            // Recorded by number 0..7 (getkernel.c GetInterruptHandler's
            // table); interrupts still run the INTC/DMAC chains.
            STUB("ee.kernel", "SetVInterruptHandler recorded, never vectored");
            const u32 old = a0 < 8u ? intr_vector_handlers_[a0] : 0u;
            if (a0 < 8u) intr_vector_handlers_[a0] = a1;
            LOG(ee_kernel, "SetVInterruptHandler(%u, fn=%08x) (was %08x)", a0, a1, old);
            ret(core, static_cast<s32>(old));
            return true;
        }
        case nr::kSetCPUTimerHandler:
            cpu_timer_handler_ = a0;
            STUB("ee.kernel", "CPU timer (Count/Compare) handler recorded, never called");
            ret(core, 0);
            return true;
        case nr::kSetCPUTimer:
            cpu_timer_compare_ = a0;
            STUB("ee.kernel", "CPU timer (Count/Compare) handler recorded, never called");
            ret(core, 0);
            return true;
        case nr::kSetPgifHandler:
            pgif_handler_ = a0;
            STUB("ee.kernel", "PGIF handler (PS1 mode) recorded, never called");
            ret(core, 0);
            return true;
        case nr::kPSMode:
            STUB("ee.kernel", "PSMode (PS1 mode) ignored");
            ret(core, 0);
            return true;

        // --- misc queries --------------------------------------------------------------------
        case nr::kDeci2Call:
            // No DECI2 (TOOL) hardware: every call fails. kputs (function
            // 16, args[0] = the string; ps2sdk ee/kernel/src/deci2.c) is
            // still echoed to ee.stdout - debug-built games report their
            // fatal errors through it.
            LOG(ee_kernel, "Deci2Call(%d, %08x) -> -1", static_cast<s32>(a0), a1);
            if (a0 == 16 && bus_) emit_print(read_guest_string(*bus_, bus_->read<u32>(a1), 1024));
            ret(core, -1);
            return true;
        case nr::kMachineType:
            // 0 = retail console (ps2tek: MachineType).
            ret(core, 0);
            return true;
        case nr::kPrint: {
            if (bus_) emit_print(format_print(core, *bus_, a0));
            ret(core, 0);
            return true;
        }

        // --- event flags: retail kernels return -1 ----------------------------------------
        case nr::kCreateEventFlag:
        case nr::kDeleteEventFlag:
        case nr::kSetEventFlag:
        case nr::kISetEventFlag:
            STUB("ee.kernel", "event flags (not implemented by retail kernels: -1)");
            ret(core, -1);
            return true;

        default:
            return false;
    }
}

void HleKernel::serialize_misc(Stream& st) {
    st.value(gs_crt_interlace_);
    st.value(gs_crt_mode_);
    st.value(gs_crt_ffmd_);
    st.value(gs_imr_);
    st.value(cpu_timer_handler_);
    st.value(osd_config_);
    st.value(osd_config2_);
    // lane P records
    st.array(gs_hparam_);
    st.value(gs_vparam_);
    st.value(cpu_timer_compare_);
    st.value(pgif_handler_);
    st.value(reset_ee_mask_);
    st.array(sbus_handlers_);
    st.array(exc_handlers_);
    st.array(intr_vector_handlers_);
}

}  // namespace ps2::ee
