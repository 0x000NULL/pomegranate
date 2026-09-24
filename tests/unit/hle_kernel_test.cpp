// HleKernel: every M1 syscall's return contract, the fioWrite signature
// scan and intercept, and the interrupt-acknowledge policy. Syscalls are
// invoked directly through KernelHook::on_syscall with the registers set
// by hand (no guest instructions needed), on a Machine so the real bus,
// INTC and SIO are behind the kernel.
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

    /// SYSCALL with $v1 = n, $a0..$a3, $t0 (SetupThread's 5th argument).
    /// Returns $v0 as a signed 32-bit value.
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
};

constexpr u32 kScratch = 0x00020000u;  // free RAM for guest-side structs

}  // namespace

TEST_CASE("HLE kernel: SetupThread returns the initial stack pointer") {
    KernelFixture f;
    // ps2sdk crt0: stack = -1 -> the stack region is the last stack_size
    // bytes of RDRAM (ps2tek "end of RDRAM - stack_size"; the heap ends at
    // its base, pinned by memory/ee/default: malloc(30 MB) succeeds with a
    // 128 KB stack). M6: $sp is near the region's top (RAM end - 0x200,
    // TODO(verify)), not its base - Tales of Legendia clears its heap and
    // would wipe a stack that started at the base.
    s32 sp = f.sys(0x3C, 0x00123450, 0xFFFFFFFFu, 0x20000, 0x00110000, 0x00100254);
    CHECK(static_cast<u32>(sp) == 0x02000000u - 0x200u);
    CHECK((static_cast<u32>(sp) & 0xF) == 0);
    CHECK(f.k().stack_top() == 0x01FE0000u);
    CHECK(f.k().root_func() == 0x00100254u);
    CHECK(f.k().thread_args() == 0x00110000u);
    CHECK(f.k().thread(1).root == 0x00100254u);
    // The result is a sign-extended 32-bit value like every $v0.
    CHECK(f.v0_64() == 0x0000000001FFFE00ull);
    // Explicit stack: top = stack + size, 16-byte aligned.
    sp = f.sys(0x3C, 0, 0x00200000, 0x1008, 0, 0);
    CHECK(static_cast<u32>(sp) == 0x00201000u);
}

TEST_CASE("HLE kernel: SetupHeap / EndOfHeap") {
    KernelFixture f;
    f.sys(0x3C, 0, 0xFFFFFFFFu, 0x20000, 0, 0);
    // size == -1: ps2tek "the end of the heap resides at the thread's stack
    // pointer" - the base of the stack region (see above).
    s32 end = f.sys(0x3D, 0x00180000, 0xFFFFFFFFu);
    CHECK(static_cast<u32>(end) == 0x01FE0000u);
    CHECK(f.k().heap_start() == 0x00180000u);
    CHECK(static_cast<u32>(f.sys(0x3E)) == 0x01FE0000u);
    // Explicit size.
    end = f.sys(0x3D, 0x00180000, 0x10000);
    CHECK(static_cast<u32>(end) == 0x00190000u);
    CHECK(static_cast<u32>(f.sys(0x3E)) == 0x00190000u);
}

TEST_CASE("HLE kernel: FlushCache, GetMemorySize, GetEntryAddress, SetSyscall") {
    KernelFixture f;
    CHECK(f.sys(0x64, 0) == 0);
    CHECK(f.sys(-0x68, 0) == 0);  // iFlushCache
    CHECK(static_cast<u32>(f.sys(0x7F)) == 0x02000000u);
    CHECK(static_cast<u32>(f.sys(0x5B, 0x10)) == EeBus::trampoline_addr(0x10));  // "call syscall 0x10" slot
    CHECK(f.sys(0x74, 0x80, 0x00100400) == 0);
    CHECK(f.k().syscall_override(0x80) == 0x00100400u);
    CHECK(f.k().syscall_override(0x81) == 0);
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("HLE kernel: semaphores that never block") {
    KernelFixture f;
    EeBus& bus = f.m.bus();
    // ee_sema_t { count, max_count, init_count, wait_threads, attr, option }
    bus.write<u32>(kScratch + 0, 0);
    bus.write<u32>(kScratch + 4, 3);
    bus.write<u32>(kScratch + 8, 2);
    bus.write<u32>(kScratch + 12, 0);
    bus.write<u32>(kScratch + 16, 0x11);
    bus.write<u32>(kScratch + 20, 0x22);
    const s32 id = f.sys(0x40, kScratch);
    REQUIRE(id >= 1);
    CHECK(f.k().sema(static_cast<unsigned>(id)).count == 2);
    CHECK(f.k().sema(static_cast<unsigned>(id)).max_count == 3);
    CHECK(f.k().sema(static_cast<unsigned>(id)).attr == 0x11);
    CHECK(f.k().sema(static_cast<unsigned>(id)).option == 0x22);
    const s32 id2 = f.sys(0x40, kScratch);
    CHECK(id2 == id + 1);

    CHECK(f.sys(0x44, static_cast<u32>(id)) == id);  // WaitSema: 2 -> 1
    CHECK(f.k().sema(static_cast<unsigned>(id)).count == 1);
    CHECK(f.sys(0x45, static_cast<u32>(id)) == id);  // PollSema: 1 -> 0
    CHECK(f.sys(0x45, static_cast<u32>(id)) == -1);  // PollSema on 0 fails
    CHECK(f.sys(-0x46, static_cast<u32>(id)) == -1); // iPollSema
    CHECK(f.sys(0x42, static_cast<u32>(id)) == id);  // SignalSema: 0 -> 1
    CHECK(f.k().sema(static_cast<unsigned>(id)).count == 1);
    CHECK(f.sys(-0x43, static_cast<u32>(id)) == id); // iSignalSema: 1 -> 2
    CHECK(f.k().sema(static_cast<unsigned>(id)).count == 2);
    CHECK(f.sys(0x44, static_cast<u32>(id)) == id);
    CHECK(f.sys(0x44, static_cast<u32>(id)) == id);
    CHECK(f.k().sema(static_cast<unsigned>(id)).count == 0);

    CHECK(f.sys(0x41, static_cast<u32>(id)) == id);  // DeleteSema
    CHECK(f.sys(0x41, static_cast<u32>(id)) == -1);  // twice: invalid
    CHECK(f.sys(0x42, static_cast<u32>(id)) == -1);  // signal a deleted one
    CHECK(f.sys(0x44, 0) == -1);
    CHECK(f.sys(0x44, 999) == -1);
    // The freed id is reused.
    CHECK(f.sys(0x40, kScratch) == id);
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("HLE kernel: WaitSema on a zero count blocks the calling thread (M2)") {
    KernelFixture f;
    EeBus& bus = f.m.bus();
    for (u32 i = 0; i < 6; ++i) bus.write<u32>(kScratch + i * 4, 0);
    bus.write<u32>(kScratch + 4, 1);
    const s32 id = f.sys(0x40, kScratch);
    REQUIRE(id >= 1);
    // A running main thread (Machine::load_elf does this) is what blocks.
    f.k().boot_main_thread(0x00100000, 0x01FFFFF0, 0);
    f.core().s.pc = 0x00100010;
    f.core().s.next_pc = 0x00100014;
    CHECK(f.sys(0x44, static_cast<u32>(id)) == id);
    CHECK(f.core().s.stop == ee::StopReason::Idle);  // nothing else runnable: the EE is parked
    CHECK(!f.core().s.halted);
    CHECK(f.core().s.idle);
    CHECK(f.k().current_thread() == 0);
    CHECK(f.k().thread(1).status == ee::ths::WAIT);
    CHECK(f.k().thread(1).wait_type == ee::tsw::SEMA);
    CHECK(f.k().thread(1).wait_id == static_cast<u16>(id));
    CHECK(f.k().thread(1).ctx.pc == 0x00100014u);  // resumes after the SYSCALL
    CHECK(f.k().sema(static_cast<unsigned>(id)).wait_threads == 1);
    // SignalSema (from the idle context, as an interrupt handler would) releases it.
    CHECK(f.sys(0x42, static_cast<u32>(id)) == id);
    CHECK(f.k().thread(1).status == ee::ths::RUN);
    CHECK(f.k().current_thread() == 1);
    CHECK(!f.core().s.idle);
    CHECK(f.core().s.next_pc == 0x00100014u);
    CHECK(static_cast<s32>(f.core().s.gpr[mips::kV0].w[0]) == id);  // WaitSema's result
    CHECK(f.k().sema(static_cast<unsigned>(id)).count == 0);
    CHECK(f.k().sema(static_cast<unsigned>(id)).wait_threads == 0);
}

TEST_CASE("HLE kernel: INTC handler registration and enable/disable") {
    KernelFixture f;
    const s32 h0 = f.sys(0x10, ee::intc::TIMER0, 0x00100200, 0);
    const s32 h1 = f.sys(0x10, ee::intc::TIMER1, 0x00100300, 0);
    CHECK(h0 == 0);
    CHECK(h1 == 1);
    CHECK(f.k().intc_has_handler(ee::intc::TIMER0));
    CHECK(f.k().intc_has_handler(ee::intc::TIMER1));
    CHECK(!f.k().intc_has_handler(ee::intc::VBLANK_START));
    CHECK(f.k().intc_handler(1).fn == 0x00100300u);
    CHECK(f.sys(0x10, 15, 0x00100400, 0) == -1);  // no such cause
    CHECK(f.sys(0x11, ee::intc::TIMER0, static_cast<u32>(h0)) == 0);
    CHECK(!f.k().intc_has_handler(ee::intc::TIMER0));
    CHECK(f.sys(0x11, ee::intc::TIMER0, static_cast<u32>(h0)) == -1);
    CHECK(f.sys(0x11, ee::intc::TIMER0, static_cast<u32>(h1)) == -1);  // wrong cause

    CHECK(!f.m.intc().enabled(ee::intc::TIMER1));
    CHECK(f.sys(0x14, ee::intc::TIMER1) == 1);
    CHECK(f.m.intc().enabled(ee::intc::TIMER1));
    CHECK(f.sys(0x15, ee::intc::TIMER1) == 1);
    CHECK(!f.m.intc().enabled(ee::intc::TIMER1));
    CHECK(f.sys(-0x1A, ee::intc::VBLANK_START) == 1);  // _iEnableIntc
    CHECK(f.m.intc().enabled(ee::intc::VBLANK_START));
    CHECK(f.sys(-0x1B, ee::intc::VBLANK_START) == 1);
    CHECK(!f.m.intc().enabled(ee::intc::VBLANK_START));

    // DMAC handlers are recorded and stub-counted.
    CHECK(f.sys(0x12, 2, 0x00100500, 0) == 0);
    CHECK(f.k().dmac_handler(0).fn == 0x00100500u);
    CHECK(f.sys(0x13, 2, 0) == 0);
    CHECK(f.sys(0x16, 2) == 1);
    CHECK(f.sys(0x17, 2) == 1);
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("HLE kernel: Exit stops the machine with the exit code") {
    KernelFixture f;
    f.sys(0x04, 3);
    CHECK(f.core().s.stop == ee::StopReason::ExitPort);
    CHECK(f.core().s.stop_code == 3);
    CHECK(f.core().s.halted);
}

TEST_CASE("HLE kernel: OSD config round trip and Copy") {
    KernelFixture f;
    EeBus& bus = f.m.bus();
    bus.write<u32>(kScratch, 0);
    CHECK(f.sys(0x4B, kScratch) == 0);
    CHECK(bus.read<u32>(kScratch) == HleKernel::kOsdConfigDefault);
    CHECK(HleKernel::kOsdConfigDefault == 0x00010010u);  // japLanguage=1, language=English
    bus.write<u32>(kScratch, 0x12345678u);
    CHECK(f.sys(0x4A, kScratch) == 0);
    bus.write<u32>(kScratch + 16, 0);
    CHECK(f.sys(0x4B, kScratch + 16) == 0);
    CHECK(bus.read<u32>(kScratch + 16) == 0x12345678u);

    for (u32 i = 0; i < 16; ++i) bus.write<u8>(kScratch + 0x100 + i, static_cast<u8>(0xA0 + i));
    for (u32 i = 0; i < 16; ++i) bus.write<u8>(kScratch + 0x200 + i, 0);
    CHECK(static_cast<u32>(f.sys(0x5A, kScratch + 0x200, kScratch + 0x100, 16)) == kScratch + 0x200);
    for (u32 i = 0; i < 16; ++i) CHECK(bus.read<u8>(kScratch + 0x200 + i) == static_cast<u8>(0xA0 + i));
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("HLE kernel: unknown syscalls return 0 and are counted by number") {
    KernelFixture f;
    // Numbers no family implements (ps2sdk lists them; no game in the corpus uses them).
    CHECK(f.sys(0x83, 0) == 0);    // FindAddress
    CHECK(f.sys(0x85, 1) == 0);    // SetMemoryMode
    CHECK(f.sys(0x83, 0) == 0);
    CHECK(g_counters.get(Cat::syscall, 0x83) == 2);
    CHECK(g_counters.get(Cat::syscall, 0x85) == 1);
    CHECK(g_counters.any_unimpl());
    CHECK(f.k().syscalls_seen() == 3);
    const auto ranked = g_counters.ranked(Cat::syscall);
    REQUIRE(ranked.size() == 2);
    if (ranked.size() == 2) {
        CHECK(ranked[0].name == "FindAddress");
        CHECK(ranked[1].name == "SetMemoryMode");
    }
    // BREAK is never handled here.
    CHECK(!f.k().on_break(f.core(), 7));
    g_counters.clear();
}

TEST_CASE("HLE kernel: find_fio_write locates the 9-word prologue") {
    std::vector<u32> words(64, 0);
    const u32 prologue[9] = {0x27bdff90u, 0xffb20050u, 0x0080902du, 0xffb10040u, 0x00c0882du,
                             0xffb00030u, 0xffbf0060u, 0x0c044d0cu, 0x00a0802du};
    for (unsigned i = 0; i < 9; ++i) words[10 + i] = prologue[i];
    std::vector<u8> ram(words.size() * 4);
    std::memcpy(ram.data(), words.data(), ram.size());
    CHECK(HleKernel::find_fio_write(ram, 0x00100000u, static_cast<u32>(ram.size())) == 0x00100000u + 40);
    // A different jal target still matches; a non-jal word 7 does not.
    words[17] = 0x0c000001u;
    std::memcpy(ram.data(), words.data(), ram.size());
    CHECK(HleKernel::find_fio_write(ram, 0x00100000u, static_cast<u32>(ram.size())) == 0x00100000u + 40);
    words[17] = 0x08000001u;
    std::memcpy(ram.data(), words.data(), ram.size());
    CHECK(HleKernel::find_fio_write(ram, 0x00100000u, static_cast<u32>(ram.size())) == 0);
    // Size limits the scan; a truncated prologue is not found.
    words[17] = prologue[7];
    std::memcpy(ram.data(), words.data(), ram.size());
    CHECK(HleKernel::find_fio_write(ram, 0x00100000u, 40 + 32) == 0);
    CHECK(HleKernel::find_fio_write(ram, 0x00100000u, 40 + 36) == 0x00100000u + 40);
    CHECK(HleKernel::find_fio_write(std::span<const u8>(ram.data(), 8), 0, 8) == 0);
}

TEST_CASE("HLE kernel: the fioWrite intercept writes fd 1/2 to SIO and returns to ra") {
    KernelFixture f;
    EeBus& bus = f.m.bus();
    const char* msg = "abc\n";
    for (u32 i = 0; i < 4; ++i) bus.write<u8>(kScratch + i, static_cast<u8>(msg[i]));
    f.k().set_fio_hook(0x00100100);
    CHECK(f.core().s.hook_pc == 0x00100100u);
    auto& s = f.core().s;
    s.gpr[mips::kA0].d[0] = 1;
    s.gpr[mips::kA1].d[0] = kScratch;
    s.gpr[mips::kA2].d[0] = 4;
    s.gpr[mips::kRa].d[0] = 0x00100200;
    f.k().on_pc_hit(f.core());
    CHECK(s.gpr[mips::kV0].d[0] == 4);
    CHECK(s.next_pc == 0x00100200u);
    CHECK(f.m.sio().captured() == "abc\n");
    // stderr too; other fds are refused.
    s.gpr[mips::kA0].d[0] = 2;
    s.gpr[mips::kA2].d[0] = 3;
    f.k().on_pc_hit(f.core());
    CHECK(f.m.sio().captured() == "abc\nabc");
    s.gpr[mips::kA0].d[0] = 5;
    f.k().on_pc_hit(f.core());
    CHECK(static_cast<s32>(s.gpr[mips::kV0].w[0]) == -1);
    CHECK(f.m.sio().captured() == "abc\nabc");
}

TEST_CASE("HLE kernel: serialize round trip keeps semaphores, handlers, heap and hook") {
    KernelFixture f;
    EeBus& bus = f.m.bus();
    for (u32 i = 0; i < 6; ++i) bus.write<u32>(kScratch + i * 4, 0);
    bus.write<u32>(kScratch + 4, 5);
    bus.write<u32>(kScratch + 8, 4);
    f.sys(0x3C, 0, 0xFFFFFFFFu, 0x20000, 0x00110000, 0x00100254);
    f.sys(0x3D, 0x00180000, 0xFFFFFFFFu);
    const s32 id = f.sys(0x40, kScratch);
    f.sys(0x10, ee::intc::TIMER1, 0x00100300, 0);
    f.sys(0x74, 0x80, 0x00100400);
    f.k().set_fio_hook(0x00100100);
    MemoryStream save;
    f.k().serialize(save);
    REQUIRE(save.ok());

    KernelFixture g;
    MemoryStream load(save.data());
    g.k().serialize(load);
    REQUIRE_MESSAGE(load.ok(), load.error());
    CHECK(g.k().sema(static_cast<unsigned>(id)).used == 1);
    CHECK(g.k().sema(static_cast<unsigned>(id)).count == 4);
    CHECK(g.k().sema(static_cast<unsigned>(id)).max_count == 5);
    CHECK(g.k().intc_has_handler(ee::intc::TIMER1));
    CHECK(g.k().heap_end() == 0x01FE0000u);
    CHECK(g.k().root_func() == 0x00100254u);
    // The syscall table lives in guest kernel RAM (DECISIONS #37): it travels
    // with the memory image, not with the HLEK section.
    CHECK(g.k().syscall_override(0x80) == 0);
    CHECK(f.k().syscall_override(0x80) == 0x00100400u);
    CHECK(g.k().fio_hook() == 0x00100100u);
    CHECK(g.core().s.hook_pc == 0x00100100u);
    // reset() forgets everything, including the core's hook_pc.
    g.k().reset();
    CHECK(!g.k().intc_has_handler(ee::intc::TIMER1));
    CHECK(g.k().sema(static_cast<unsigned>(id)).used == 0);
    CHECK(g.core().s.hook_pc == 0);
}
