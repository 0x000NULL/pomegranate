// HleKernel misc syscalls (lane P): the return contracts of every case in
// hle_misc.cpp, invoked directly through KernelHook::on_syscall with the
// registers set by hand (the KernelFixture pattern of hle_kernel_test.cpp).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "common/counters.h"
#include "common/log.h"
#include "common/mips_decode.h"
#include "common/savestate.h"
#include "ee/ee_regs.h"
#include "ee/hle_kernel/hle_kernel.h"
#include "machine/machine.h"

using namespace ps2;
using ps2::ee::HleKernel;

namespace {

struct KernelFixture {
    Machine m;
    KernelFixture() : m(MachineConfig{}) { g_counters.clear(); }

    ee::EeCore& core() { return m.core(); }
    HleKernel& k() { return m.kernel(); }

    /// SYSCALL with $v1 = n, $a0..$a3, $t0. Returns $v0 as a signed 32-bit value.
    s32 sys(s32 n, u32 a0 = 0, u32 a1 = 0, u32 a2 = 0, u32 a3 = 0, u32 t0 = 0) {
        auto& s = core().s;
        s.gpr[mips::kV1].d[0] = static_cast<u64>(static_cast<s64>(n));
        s.gpr[mips::kA0].d[0] = a0;
        s.gpr[mips::kA1].d[0] = a1;
        s.gpr[mips::kA2].d[0] = a2;
        s.gpr[mips::kA3].d[0] = a3;
        s.gpr[mips::kT0].d[0] = t0;
        s.gpr[mips::kV0].d[0] = 0xDEADBEEFDEADBEEFull;
        REQUIRE(k().on_syscall(core()));
        return static_cast<s32>(s.gpr[mips::kV0].w[0]);
    }
    u64 v0_64() { return core().s.gpr[mips::kV0].d[0]; }
    void set_a0_64(u64 v) { core().s.gpr[mips::kA0].d[0] = v; }

    void write_str(u32 at, const char* s) {
        EeBus& bus = m.bus();
        for (size_t i = 0; s[i]; ++i) bus.write<u8>(at + static_cast<u32>(i), static_cast<u8>(s[i]));
        bus.write<u8>(at + static_cast<u32>(std::strlen(s)), 0);
    }
};

constexpr u32 kScratch = 0x00020000u;  // free RAM for guest-side structs

/// Captures everything logged on ee.stdout during `fn`.
template <typename Fn>
std::string capture_stdout_log(Fn fn) {
    FILE* tmp = std::tmpfile();
    REQUIRE(tmp != nullptr);
    FILE* old_sink = g_log.sink();
    const bool was_enabled = g_log.enabled(LogCh::ee_stdout);
    g_log.set_sink(tmp);
    g_log.enable(LogCh::ee_stdout);
    fn();
    g_log.set_sink(old_sink);
    if (!was_enabled) g_log.disable(LogCh::ee_stdout);
    std::fflush(tmp);
    std::rewind(tmp);
    std::string out;
    char buf[256];
    size_t n;
    while ((n = std::fread(buf, 1, sizeof buf, tmp)) > 0) out.append(buf, n);
    std::fclose(tmp);
    return out;
}

}  // namespace

TEST_CASE("HLE misc: SetGsCrt stores its three parameters") {
    KernelFixture f;
    CHECK(f.sys(0x02, 1, 2, 0) == 0);
    CHECK(f.k().gs_crt_interlace() == 1);
    CHECK(f.k().gs_crt_mode() == 2);
    CHECK(f.k().gs_crt_ffmd() == 0);
    CHECK(f.sys(0x02, 0, 0x50, 1) == 0);
    CHECK(f.k().gs_crt_mode() == 0x50);
    CHECK(f.k().gs_crt_ffmd() == 1);
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("HLE misc: GsGetIMR / GsPutIMR are 64-bit and return the previous value") {
    KernelFixture f;
    CHECK(f.sys(0x70) == 0);
    CHECK(f.v0_64() == 0);
    f.set_a0_64(0xFF00000000007F00ull);
    f.core().s.gpr[mips::kV1].d[0] = 0x71;
    f.core().s.gpr[mips::kV0].d[0] = 0xDEADBEEFDEADBEEFull;
    REQUIRE(f.k().on_syscall(f.core()));
    CHECK(f.v0_64() == 0);  // previous value
    CHECK(f.k().gs_imr() == 0xFF00000000007F00ull);
    f.sys(-0x70);  // iGsGetIMR
    CHECK(f.v0_64() == 0xFF00000000007F00ull);
    // iGsPutIMR returns the old 64-bit value.
    f.set_a0_64(0x0000000000007400ull);
    f.core().s.gpr[mips::kV1].d[0] = static_cast<u64>(static_cast<s64>(-0x71));
    REQUIRE(f.k().on_syscall(f.core()));
    CHECK(f.v0_64() == 0xFF00000000007F00ull);
    CHECK(f.k().gs_imr() == 0x7400u);
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("HLE misc: GetGsHParam / GetGsVParam / SetGsHParam / SetGsVParam") {
    KernelFixture f;
    EeBus& bus = f.m.bus();
    CHECK(f.sys(0x4E, 11, 22, 33, 44) == 0);
    for (u32 i = 0; i < 4; ++i) bus.write<u32>(kScratch + i * 4, 0xFFFFFFFFu);
    CHECK(f.sys(0x4C, kScratch, kScratch + 4, kScratch + 8, kScratch + 12) == 0);
    CHECK(bus.read<u32>(kScratch) == 11);
    CHECK(bus.read<u32>(kScratch + 4) == 22);
    CHECK(bus.read<u32>(kScratch + 8) == 33);
    CHECK(bus.read<u32>(kScratch + 12) == 44);
    // Null pointers are skipped.
    bus.write<u32>(kScratch, 0);
    CHECK(f.sys(0x4C, 0, 0, 0, kScratch) == 0);
    CHECK(bus.read<u32>(kScratch) == 44);
    CHECK(f.sys(0x4D) == 0);
    CHECK(f.sys(0x4F, 7) == 0);
    CHECK(f.sys(0x4D) == 7);
    CHECK(f.k().gs_vparam() == 7);
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("HLE misc: GetCop0 / iGetCop0 read the register as MFC0 would; CpuConfig / KSeg0 write Config") {
    KernelFixture f;
    CHECK(static_cast<u32>(f.sys(0x63, ee::cop0::PRID)) == ee::cop0::PRID_R5900);
    CHECK(static_cast<u32>(f.sys(-0x67, ee::cop0::STATUS)) == f.core().s.cop0.r[ee::cop0::STATUS]);
    CHECK(static_cast<u32>(f.sys(0x63, ee::cop0::COUNT)) == f.core().cop0_count());
    f.core().s.cop0.pccr = 0x8000003Eu;
    CHECK(static_cast<u32>(f.sys(0x63, ee::cop0::PERF)) == 0x8000003Eu);
    CHECK(static_cast<u32>(f.sys(0x63, ee::cop0::CONFIG)) == ee::cop0::CONFIG_BOOT);
    CHECK(f.sys(0x66, 0x00071443u | 0x1000u) == 0);  // CpuConfig
    CHECK(f.core().s.cop0.r[ee::cop0::CONFIG] == (0x00071443u | 0x1000u));
    CHECK(f.sys(-0x6A, 0x00071440u) == 0);  // iCpuConfig
    CHECK(f.core().s.cop0.r[ee::cop0::CONFIG] == 0x00071440u);
    CHECK(f.sys(0x60, 2) == 0);  // KSeg0: K0 field
    CHECK(f.core().s.cop0.r[ee::cop0::CONFIG] == 0x00071442u);
    CHECK(f.sys(0x61, 1) == 0);  // EnableCache
    CHECK(f.sys(0x62, 1) == 0);  // DisableCache
    CHECK(f.sys(0x64) == 0);     // FlushCache
    CHECK(f.sys(-0x68) == 0);    // iFlushCache
    CHECK(static_cast<u32>(f.sys(0x7F)) == 0x02000000u);
    CHECK(!g_counters.any_unimpl());
    CHECK(g_counters.total(Cat::stub) == 0);
}

TEST_CASE("HLE misc: TLB syscalls go through the COP0 table and the bus overlay") {
    KernelFixture f;
    EeBus& bus = f.m.bus();
    auto& tlb = f.core().s.cop0.tlb;
    // _SetTLBEntry(index, pagemask, entryhi, entrylo0, entrylo1); both
    // halves invalid (V = 0), so the map is unchanged.
    CHECK(f.sys(0x56, 5, 0x00006000u, 0x00400003u, 0x00001234u, 0x00005678u) == 5);
    CHECK(tlb[5].page_mask == 0x00006000u);
    CHECK(tlb[5].entry_hi == 0x00400003u);
    CHECK(tlb[5].entry_lo0 == 0x00001234u);
    CHECK(tlb[5].entry_lo1 == 0x00005678u);
    CHECK(bus.tlb_overlay_pages() == 0);
    CHECK(f.sys(-0x56, 60, 0, 1, 2, 3) == -1);  // iSetTLBEntry out of range
    // GetTLBEntry(index, pagemask*, entryhi*, entrylo0*, entrylo1*)
    for (u32 i = 0; i < 4; ++i) bus.write<u32>(kScratch + i * 4, 0);
    CHECK(f.sys(0x57, 5, kScratch, kScratch + 4, kScratch + 8, kScratch + 12) == 5);
    CHECK(bus.read<u32>(kScratch) == 0x00006000u);
    CHECK(bus.read<u32>(kScratch + 4) == 0x00400003u);
    CHECK(bus.read<u32>(kScratch + 8) == 0x00001234u);
    CHECK(bus.read<u32>(kScratch + 12) == 0x00005678u);
    CHECK(f.sys(-0x57, 48, kScratch, 0, 0, 0) == -1);
    // ProbeTLBEntry(entryhi, pagemask*, entrylo0*, entrylo1*): VPN2 match under the mask
    for (u32 i = 0; i < 4; ++i) bus.write<u32>(kScratch + i * 4, 0);
    CHECK(f.sys(0x58, 0x00404000u, kScratch, kScratch + 4, kScratch + 8) == 5);  // bits 14..13 masked
    CHECK(bus.read<u32>(kScratch) == 0x00006000u);
    CHECK(bus.read<u32>(kScratch + 4) == 0x00001234u);
    CHECK(bus.read<u32>(kScratch + 8) == 0x00005678u);
    CHECK(f.sys(-0x58, 0x00800000u, 0, 0, 0) == -1);
    // PutTLBEntry(pagemask, entryhi, entrylo0, entrylo1): TLBWR (an index in
    // [Wired, 47]) then TLBP -> that index; segment 0x10 is refused.
    f.core().s.cop0.r[ee::cop0::WIRED] = 40;
    const s32 put = f.sys(0x55, 0, 0x00800001u, 0x00000011u, 0x00000012u);
    CHECK(put >= 40);
    CHECK(put <= 47);
    if (put >= 40 && put <= 47) CHECK(tlb[put].entry_hi == 0x00800001u);
    CHECK(f.sys(-0x55, 0, 0x10000000u, 0x00000013u, 0x00000014u) == -1);
    CHECK(f.sys(0x55, 0, 0x50000000u, 0, 0) == -1);  // only bits 31..28 = 0/2/3/4
    CHECK(f.sys(0x55, 0, 0x0F000000u, 0, 0) >= 40);  // bits 27..24 do not matter
    // ExpandScratchPad(page): no entry covers 0x70004000 yet, so it takes
    // index Wired (Wired + 1) and maps 0x70004000/0x70005000 onto RAM
    // page / page + 0x1000.
    f.core().s.cop0.r[ee::cop0::WIRED] = 20;
    bus.write<u32>(0x00200000u, 0xAAAA0000u);
    bus.write<u32>(0x00201000u, 0xBBBB0000u);
    CHECK(bus.entry(0x70004000u).kind == PageKind::Unmapped);  // unmapped before
    CHECK(f.sys(0x59, 0x00200000u) == 20);
    CHECK(f.core().s.cop0.r[ee::cop0::WIRED] == 21u);
    CHECK(bus.read<u32>(0x70004000u) == 0xAAAA0000u);
    CHECK(bus.read<u32>(0x70005000u) == 0xBBBB0000u);
    CHECK(f.sys(0x59, 0x00000800u) == -1);  // unaligned
    CHECK(f.sys(0x59, 0x00080000u) == -1);  // below 1 MB
    // ExpandScratchPad(0) with the entry present: Wired - 1, entry invalid.
    CHECK(f.sys(0x59, 0) == 0);
    CHECK(f.core().s.cop0.r[ee::cop0::WIRED] == 20u);
    CHECK(tlb[20].entry_lo0 == 0);
    CHECK(tlb[20].entry_hi == 0xE0010000u + (19u << 13));
    CHECK(bus.entry(0x70004000u).kind == PageKind::Unmapped);
    // _InitTLB: the kernel's standard layout.
    CHECK(f.sys(0x82) == 0);
    CHECK(tlb[0].entry_hi == 0x70000000u);
    CHECK(tlb[0].entry_lo0 == 0x80000007u);
    CHECK(tlb[47].entry_hi == 0xE0000000u + (47u << 13));
    CHECK(f.core().s.cop0.r[ee::cop0::WIRED] == 31u);
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("HLE misc: recorded-but-inert registrations return honestly and count as stubs") {
    KernelFixture f;
    CHECK(f.sys(0x01, 0x7F) == 0);  // ResetEE
    CHECK(f.sys(0x09) == 0);        // RFU009
    CHECK(f.sys(0x0A, 3, 0x00100300u) == 0);  // AddSbusIntcHandler
    CHECK(f.k().sbus_handler(3) == 0x00100300u);
    CHECK(f.sys(0x0A, 40, 0x00100300u) == -1);
    CHECK(f.sys(0x0B, 3) == 0);  // RemoveSbusIntcHandler
    CHECK(f.k().sbus_handler(3) == 0);
    CHECK(f.sys(0x0B, 40) == -1);
    CHECK(f.sys(0x0C, 5) == 0);  // Interrupt2Iop
    // SetV*Handler(num, fn) -> the previous handler; one table by ExcCode.
    CHECK(f.sys(0x0D, 2, 0x00100400u) == 0);
    CHECK(static_cast<u32>(f.sys(0x0D, 2, 0x00100404u)) == 0x00100400u);
    CHECK(f.k().exception_handler(2) == 0x00100404u);
    CHECK(f.sys(0x0E, 4, 0x00100500u) == 0);
    CHECK(f.k().exception_handler(4) == 0x00100500u);
    CHECK(f.sys(0x0E, 0, 0x00100510u) == 0);  // outside 1..15: not stored
    CHECK(f.k().exception_handler(0) == 0);
    CHECK(f.sys(0x0F, 3, 0x00100600u) == 0);
    CHECK(f.k().interrupt_vector_handler(3) == 0x00100600u);
    CHECK(f.sys(0x6C, 0x00100700u) == 0);  // SetCPUTimerHandler
    CHECK(f.k().cpu_timer_handler() == 0x00100700u);
    CHECK(f.sys(0x6D, 0x1000) == 0);  // SetCPUTimer
    CHECK(f.k().cpu_timer_compare() == 0x1000u);
    CHECK(f.sys(0x72, 0x00100800u) == 0);  // SetPgifHandler
    CHECK(f.k().pgif_handler() == 0x00100800u);
    CHECK(f.sys(0x7D) == 0);       // PSMode
    CHECK(f.sys(0x7C, 1, 2, 3) == -1);  // Deci2Call
    // Deci2Call kputs (16, {string}): echoed to ee.stdout, still fails.
    f.m.bus().write<u32>(kScratch + 0x40, kScratch);
    f.m.bus().write<u32>(kScratch, 0x000A6B6Fu);  // "ok\n"
    CHECK(f.sys(0x7C, 16, kScratch + 0x40) == -1);
    CHECK(f.sys(0x7E) == 0);       // MachineType: retail
    CHECK(g_counters.total(Cat::stub) >= 8);
    CHECK(!g_counters.any_unimpl());
    // reset() forgets the records.
    f.k().reset();
    CHECK(f.k().cpu_timer_handler() == 0);
    CHECK(f.k().pgif_handler() == 0);
    CHECK(f.k().interrupt_vector_handler(3) == 0);
    CHECK(f.k().exception_handler(4) == 0);
}

TEST_CASE("HLE misc: OSD config 2 is a 4-byte Config2Param addressed by size and offset") {
    KernelFixture f;
    EeBus& bus = f.m.bus();
    CHECK(f.k().osd_config2() == 0x00010200u);  // version 2, language English
    bus.write<u32>(kScratch, 0);
    CHECK(f.sys(0x6F, kScratch, 4, 0) == 0);  // GetOsdConfigParam2(config, size, offset)
    CHECK(bus.read<u32>(kScratch) == 0x00010200u);
    bus.write<u32>(kScratch, 0xAABBCCDDu);  // little-endian bytes DD CC BB AA
    CHECK(f.sys(0x6E, kScratch, 2, 1) == 0);  // SetOsdConfigParam2: config bytes 0..1 -> param bytes 1..2
    CHECK(f.k().osd_config2() == 0x00CCDD00u);
    bus.write<u32>(kScratch + 16, 0);
    CHECK(f.sys(0x6F, kScratch + 16, 1, 2) == 0);
    CHECK(bus.read<u32>(kScratch + 16) == 0xCCu);
    // Out-of-range bytes are ignored.
    CHECK(f.sys(0x6E, kScratch, 8, 0) == 0);
    CHECK(f.k().osd_config2() == 0xAABBCCDDu);
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("HLE misc: event flags return -1 and count as stubs, not as unimplemented") {
    KernelFixture f;
    CHECK(f.sys(0x50, kScratch) == -1);
    CHECK(f.sys(0x51, 1) == -1);
    CHECK(f.sys(0x52, 1, 0xFF) == -1);
    CHECK(f.sys(0x53, 1, 0xFF) == -1);
    CHECK(g_counters.total(Cat::stub) == 4);
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("HLE misc: LoadExecPS2 without a loader is fatal") {
    // DECISIONS #100: ExecPS2 / LoadExecPS2 run the new program (ee_exec_test.cpp,
    // tests/mips/ee/execps2.c); a kernel with no loader bound cannot load one.
    KernelFixture f;
    f.write_str(kScratch, "cdrom0:\\X.ELF;1");
    f.sys(0x06, kScratch, 0, 0);
    CHECK(f.core().s.stop == ee::StopReason::Fatal);
    CHECK(f.core().s.halted);
    CHECK(!g_counters.any_unimpl());
    g_counters.clear();
}

TEST_CASE("HLE misc: ExecOSD and ExecPSX are fatal after counting") {
    const s32 numbers[2] = {0x7B, 0x87};
    for (s32 n : numbers) {
        KernelFixture f;
        INFO("syscall " << n);
        f.sys(n, kScratch, 0, 0);
        CHECK(f.core().s.stop == ee::StopReason::Fatal);
        CHECK(f.core().s.halted);
        CHECK(g_counters.get(Cat::progress, fnv1a32("ee reboot request")) == 1);
        CHECK(!g_counters.any_unimpl());
    }
    g_counters.clear();
}

TEST_CASE("HLE misc: _print formats %s %d %u %x %X %c %p %% into the ee.stdout channel") {
    KernelFixture f;
    f.write_str(kScratch, "hello %s n=%d u=%u x=%x X=%X c=%c p=%p 100%%\n");
    f.write_str(kScratch + 0x100, "world");
    auto& s = f.core().s;
    // a1 = %s, a2 = %d, a3 = %u, t0 = %x, t1 = %X, t2 = %c, t3 = %p
    s.gpr[mips::kT0 + 1].d[0] = 0xBEEFu;
    s.gpr[mips::kT0 + 2].d[0] = static_cast<u64>('Q');
    s.gpr[mips::kT0 + 3].d[0] = 0x1234;
    const std::string out = capture_stdout_log([&] {
        CHECK(f.sys(0x75, kScratch, kScratch + 0x100, 0xFFFFFFF9u /* -7 */, 4000000000u, 0xBEEFu) == 0);
    });
    CHECK(out.find("hello world n=-7 u=4000000000 x=beef X=BEEF c=Q p=00001234 100%") != std::string::npos);
    CHECK(out.find("ee.stdout") != std::string::npos);
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("HLE misc: _print honours width / zero-pad flags, multiple lines, and stack arguments") {
    KernelFixture f;
    EeBus& bus = f.m.bus();
    f.write_str(kScratch, "[%5d|%-4d|%03d|%08x]\nline2 %d %d %d %d %d %s");
    f.write_str(kScratch + 0x100, "tail");
    auto& s = f.core().s;
    // a1..a3, t0..t3 are the first seven values; the rest come from the stack.
    s.gpr[mips::kT0 + 1].d[0] = 5;   // 5th value
    s.gpr[mips::kT0 + 2].d[0] = 6;   // 6th
    s.gpr[mips::kT0 + 3].d[0] = 7;   // 7th
    s.gpr[mips::kSp].d[0] = kScratch + 0x200;
    bus.write<u32>(kScratch + 0x200, 8);
    bus.write<u32>(kScratch + 0x204, 9);
    bus.write<u32>(kScratch + 0x208, kScratch + 0x100);
    const std::string out = capture_stdout_log([&] { CHECK(f.sys(0x75, kScratch, 42, 3, 7, 0xAB) == 0); });
    CHECK(out.find("[   42|3   |007|000000ab]") != std::string::npos);
    CHECK(out.find("line2 5 6 7 8 9 tail") != std::string::npos);
    // A null %s prints "(null)"; an unknown directive is copied through.
    f.write_str(kScratch, "%s %q %d");
    const std::string out2 = capture_stdout_log([&] { CHECK(f.sys(0x75, kScratch, 0, 12) == 0); });
    CHECK(out2.find("(null) %q 12") != std::string::npos);
}

TEST_CASE("HLE misc: serialize round trip keeps the GS / OSD / handler records") {
    KernelFixture f;
    f.sys(0x02, 1, 0x50, 1);
    f.set_a0_64(0x1234000000005678ull);
    f.core().s.gpr[mips::kV1].d[0] = 0x71;
    REQUIRE(f.k().on_syscall(f.core()));
    f.sys(0x4E, 1, 2, 3, 4);
    f.sys(0x4F, 9);
    f.sys(0x6C, 0x00100700u);
    f.sys(0x6D, 0x2000);
    f.sys(0x72, 0x00100800u);
    f.sys(0x0A, 7, 0x00100900u);
    f.sys(0x0E, 9, 0x00100A00u);
    f.sys(0x79, 0x80000001u, 0x00110000u);  // SifSetReg(SIF_SYSREG_MAINADDR, ...): a kernel software register
    MemoryStream save;
    f.k().serialize(save);
    REQUIRE(save.ok());

    KernelFixture g;
    MemoryStream load(save.data());
    g.k().serialize(load);
    REQUIRE_MESSAGE(load.ok(), load.error());
    CHECK(g.k().gs_crt_mode() == 0x50);
    CHECK(g.k().gs_crt_ffmd() == 1);
    CHECK(g.k().gs_imr() == 0x1234000000005678ull);
    CHECK(g.k().gs_hparam(0) == 1);
    CHECK(g.k().gs_hparam(3) == 4);
    CHECK(g.k().gs_vparam() == 9);
    CHECK(g.k().cpu_timer_handler() == 0x00100700u);
    CHECK(g.k().cpu_timer_compare() == 0x2000u);
    CHECK(g.k().pgif_handler() == 0x00100800u);
    CHECK(g.k().sbus_handler(7) == 0x00100900u);
    CHECK(g.k().exception_handler(9) == 0x00100A00u);
    CHECK(g.k().sif_sysreg_mainaddr() == 0x00110000u);
    g_counters.clear();
}
