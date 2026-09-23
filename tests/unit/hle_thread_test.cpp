// HLE kernel threads and semaphores (lane T, M2): every row of the M2
// plan's syscall table through a KernelFixture-style sys() helper on a
// Machine with a booted main thread, the hardware corner cases from
// ps2autotests kernel/ee/thread/*.expected (self ops -> -1, wakeup counts,
// DORMANT restart, priority reset on exit/terminate, the suspend/resume
// matrix, the self-suspend "bug"), the rules the corpus does not pin
// (FIFO waiters, clamp, -1 on DeleteSema/ReleaseWaitThread, preempted to
// the head), the harness flow (priority-0 main, test thread at 0x40, last
// exit -> exit port), frames/dispatch disabling, "HLEK" v2 round trips,
// and two hand-assembled guest programs on a Machine where a real context
// switch must be observed (SIO output order, state_hash determinism,
// save/load between switches).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstdio>
#include <string>
#include <vector>

#include "common/counters.h"
#include "common/log.h"
#include "common/mips_decode.h"
#include "common/savestate.h"
#include "ee/ee_regs.h"
#include "ee/hle_kernel/hle_kernel.h"
#include "ee/hle_kernel/hle_slots.h"
#include "machine/machine.h"
#include "support/elf_builder.h"
#include "support/mips_asm.h"

using namespace ps2;
using ps2::ee::HleKernel;
using ps2::ee::Site;
namespace ths = ps2::ee::ths;
namespace tsw = ps2::ee::tsw;
namespace as = ps2::test::mips_asm;
using ps2::test::build_elf32;
using ps2::test::ElfBuilderSegment;
using ps2::test::words_to_bytes;

namespace {

constexpr u32 kGp = 28;
constexpr u32 kScratch = 0x00020000u;   // ee_thread_t for CreateThread
constexpr u32 kStat = 0x00020100u;      // ee_thread_status_t / ee_sema_t for Refer*
constexpr u32 kSemaDesc = 0x00020200u;  // ee_sema_t for CreateSema
constexpr u32 kMainPc = 0x00100000u;
constexpr u32 kMainSp = 0x01FFFFF0u;
constexpr u32 kMainGp = 0x00140000u;
constexpr u32 kRoot = 0x00100800u;      // the program's ExitThread stub (SetupThread root)
constexpr u32 kFuncA = 0x00101000u, kFuncB = 0x00101100u, kFuncC = 0x00101200u;
constexpr u32 kStackA = 0x00200000u, kStackB = 0x00210000u;
constexpr u32 kStackSize = 0x4000u;

// Syscall numbers (ps2sdk).
namespace sc {
constexpr s32 CreateThread = 0x20, DeleteThread = 0x21, StartThread = 0x22, ExitThread = 0x23, ExitDeleteThread = 0x24,
              TerminateThread = 0x25, iTerminateThread = -0x26, DisableDispatchThread = 0x27,
              EnableDispatchThread = 0x28, ChangeThreadPriority = 0x29, iChangeThreadPriority = -0x2A,
              RotateThreadReadyQueue = 0x2B, iRotateThreadReadyQueue = -0x2C, ReleaseWaitThread = 0x2D,
              iReleaseWaitThread = -0x2E, GetThreadId = 0x2F, iGetThreadId = -0x2F, ReferThreadStatus = 0x30,
              iReferThreadStatus = -0x31, SleepThread = 0x32, WakeupThread = 0x33, iWakeupThread = -0x34,
              CancelWakeupThread = 0x35, iCancelWakeupThread = -0x36, SuspendThread = 0x37, iSuspendThread = -0x38,
              ResumeThread = 0x39, iResumeThread = -0x3A, SetupThread = 0x3C, CreateSema = 0x40, DeleteSema = 0x41,
              SignalSema = 0x42, iSignalSema = -0x43, WaitSema = 0x44, PollSema = 0x45, iPollSema = -0x46,
              ReferSemaStatus = 0x47, iReferSemaStatus = -0x48, iDeleteSema = -0x49;
}

struct ThreadStatus {
    u32 status, func, stack, stack_size, gp, init_prio, cur_prio, attr, option, wait_type, wait_id, wakeup_count;
};

/// A Machine whose kernel runs a main thread (as Machine::load_elf leaves
/// it) at priority `main_prio` with root kRoot (as crt0's SetupThread
/// leaves it). Syscalls are issued by setting the registers and calling
/// on_syscall directly: after a switch the core "is" the new thread, so
/// later sys() calls come from it.
struct ThreadFixture {
    Machine m;
    explicit ThreadFixture(s32 main_prio = 0x40) : m(MachineConfig{}) {
        g_counters.clear();
        k().boot_main_thread(kMainPc, kMainSp, kMainGp);
        auto& s = core().s;
        s.pc = kMainPc;
        s.next_pc = kMainPc + 4;
        s.gpr[mips::kSp].d[0] = kMainSp;
        s.gpr[kGp].d[0] = kMainGp;
        // SetupThread(gp, stack = -1, size, args, root): the root every thread inherits.
        sys(sc::SetupThread, kMainGp, 0xFFFFFFFFu, 0x20000, 0, kRoot);
        if (main_prio != 0) REQUIRE(sys(sc::ChangeThreadPriority, 0, static_cast<u32>(main_prio)) == 0);
    }

    ee::EeCore& core() { return m.core(); }
    HleKernel& k() { return m.kernel(); }
    EeBus& bus() { return m.bus(); }

    s32 sys(s32 n, u32 a0 = 0, u32 a1 = 0, u32 a2 = 0, u32 a3 = 0, u32 t0 = 0) {
        auto& s = core().s;
        s.gpr[mips::kV1].d[0] = static_cast<u64>(static_cast<s64>(n));
        s.gpr[mips::kA0].d[0] = a0;
        s.gpr[mips::kA1].d[0] = a1;
        s.gpr[mips::kA2].d[0] = a2;
        s.gpr[mips::kA3].d[0] = a3;
        s.gpr[mips::kT0].d[0] = t0;
        s.gpr[mips::kV0].d[0] = 0xDEADBEEFDEADBEEFull;
        const u32 caller = k().current_thread();
        REQUIRE(k().on_syscall(core()));
        // After a switch the core holds another thread's registers; the
        // caller sees its result when it resumes, from its saved context.
        if (k().current_thread() != caller && caller != 0)
            return static_cast<s32>(k().thread(caller).ctx.gpr[mips::kV0].w[0]);
        return static_cast<s32>(s.gpr[mips::kV0].w[0]);
    }

    /// CreateThread with an ee_thread_t written at kScratch (memset 0 like the tests).
    s32 create(u32 func, s32 prio, u32 stack = kStackA, u32 size = kStackSize, u32 gp = 0, u32 attr = 0,
               u32 option = 0) {
        for (u32 i = 0; i < 9; ++i) bus().write<u32>(kScratch + i * 4, 0);
        bus().write<u32>(kScratch + 0x04, func);
        bus().write<u32>(kScratch + 0x08, stack);
        bus().write<u32>(kScratch + 0x0C, size);
        bus().write<u32>(kScratch + 0x10, gp);
        bus().write<u32>(kScratch + 0x14, static_cast<u32>(prio));
        bus().write<u32>(kScratch + 0x1C, attr);
        bus().write<u32>(kScratch + 0x20, option);
        return sys(sc::CreateThread, kScratch);
    }
    s32 create_sema(s32 init, s32 max, u32 attr = 0, u32 option = 0) {
        bus().write<u32>(kSemaDesc + 0x00, 0);
        bus().write<u32>(kSemaDesc + 0x04, static_cast<u32>(max));
        bus().write<u32>(kSemaDesc + 0x08, static_cast<u32>(init));
        bus().write<u32>(kSemaDesc + 0x0C, 0);
        bus().write<u32>(kSemaDesc + 0x10, attr);
        bus().write<u32>(kSemaDesc + 0x14, option);
        return sys(sc::CreateSema, kSemaDesc);
    }
    /// ReferThreadStatus into kStat (zeroed first); the result is returned through `result`.
    ThreadStatus refer(u32 id, s32* result = nullptr, s32 number = sc::ReferThreadStatus) {
        for (u32 i = 0; i < 12; ++i) bus().write<u32>(kStat + i * 4, 0);
        const s32 r = sys(number, id, kStat);
        if (result) *result = r;
        ThreadStatus st{};
        u32* f[12] = {&st.status, &st.func,     &st.stack,     &st.stack_size, &st.gp,      &st.init_prio,
                      &st.cur_prio, &st.attr,   &st.option,    &st.wait_type,  &st.wait_id, &st.wakeup_count};
        for (u32 i = 0; i < 12; ++i) *f[i] = bus().read<u32>(kStat + i * 4);
        return st;
    }
    u32 current() { return k().current_thread(); }
    u8 status(u32 id) { return k().thread(id).status; }
    /// A syscall that switched threads leaves its caller's result in the
    /// caller's saved context (sys() returns the new thread's $v0).
    s32 saved_v0(s32 id) { return static_cast<s32>(k().thread(static_cast<unsigned>(id)).ctx.gpr[mips::kV0].w[0]); }
};

/// Silences the fatal dump while `fn` runs.
template <class F>
void quietly(F&& fn) {
    FILE* saved = g_log.sink();
    FILE* devnull = std::tmpfile();
    if (devnull) g_log.set_sink(devnull);
    fn();
    g_log.set_sink(saved);
    if (devnull) std::fclose(devnull);
}

}  // namespace

// --- CreateThread / DeleteThread -------------------------------------------------------------

TEST_CASE("HLE threads: CreateThread validates the struct, allocates ids and inherits the creator's root") {
    ThreadFixture f;
    CHECK(f.current() == 1);
    CHECK(f.k().thread(1).root == kRoot);
    CHECK(f.k().thread(1).cur_prio == 0x40);
    CHECK(f.sys(sc::GetThreadId) == 1);
    CHECK(f.sys(sc::iGetThreadId) == 1);

    const s32 a = f.create(kFuncA, 0x50, kStackA, kStackSize, 0x00150000, 0x11, 0x22);
    REQUIRE(a == 2);
    const HleKernel::Tcb& t = f.k().thread(2);
    CHECK(t.used == 1);
    CHECK(t.status == ths::DORMANT);
    CHECK(t.func == kFuncA);
    CHECK(t.stack == kStackA);
    CHECK(t.stack_size == kStackSize);
    CHECK(t.gp == 0x00150000u);
    CHECK(t.init_prio == 0x50);
    CHECK(t.cur_prio == 0x50);
    CHECK(t.attr == 0x11);
    CHECK(t.option == 0x22);
    CHECK(t.root == kRoot);
    CHECK(f.k().threads_created() == 2);
    CHECK(f.k().hle_active());
    // Next free id; the limits: priority 0..127, func != 0.
    CHECK(f.create(kFuncB, 0x7F) == 3);
    CHECK(f.create(kFuncB, 0x80) == -1);
    CHECK(f.create(kFuncB, -1) == -1);
    CHECK(f.create(0, 0x40) == -1);
    CHECK(f.create(kFuncB, 0) == 4);
    CHECK(f.k().threads_created() == 4);

    // A thread created by a child inherits the child's root (== the main root here).
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("HLE threads: DeleteThread deletes DORMANT threads only, never the caller") {
    ThreadFixture f;
    CHECK(f.sys(sc::DeleteThread, 1) == -1);          // self
    CHECK(f.sys(sc::DeleteThread, 0) == -1);          // 0 = self
    CHECK(f.sys(sc::DeleteThread, 0xFFFFFFFFu) == -1);
    CHECK(f.sys(sc::DeleteThread, 7) == -1);          // never created
    const s32 lo = f.create(kFuncA, 0x50);
    CHECK(f.sys(sc::DeleteThread, static_cast<u32>(lo)) == lo);  // before start
    CHECK(f.sys(sc::DeleteThread, static_cast<u32>(lo)) == -1);  // after delete
    CHECK(f.k().thread(static_cast<unsigned>(lo)).used == 0);
    CHECK(f.create(kFuncA, 0x50) == lo);                          // id reused
    CHECK(f.sys(sc::StartThread, static_cast<u32>(lo), 0) == lo);
    CHECK(f.sys(sc::DeleteThread, static_cast<u32>(lo)) == -1);  // READY
    CHECK(f.sys(sc::SuspendThread, static_cast<u32>(lo)) == lo);
    CHECK(f.sys(sc::DeleteThread, static_cast<u32>(lo)) == -1);  // SUSPEND
    CHECK(f.sys(sc::ResumeThread, static_cast<u32>(lo)) == lo);
    CHECK(f.sys(sc::DeleteThread, static_cast<u32>(lo)) == -1);  // READY again
    CHECK(f.sys(sc::TerminateThread, static_cast<u32>(lo)) == lo);
    CHECK(f.sys(sc::DeleteThread, static_cast<u32>(lo)) == lo);  // DORMANT after terminate
    CHECK(!g_counters.any_unimpl());
}

// --- StartThread -----------------------------------------------------------------------------

TEST_CASE("HLE threads: StartThread builds the entry context; a lower priority waits READY at the tail") {
    ThreadFixture f;
    const s32 a = f.create(kFuncA, 0x50, kStackA, 0x1008, 0x00150000);
    const s32 b = f.create(kFuncB, 0x50, kStackB, kStackSize);
    CHECK(f.sys(sc::StartThread, static_cast<u32>(a), 0x12345678u) == a);
    CHECK(f.current() == 1);  // no switch: 0x50 is a worse priority than 0x40
    CHECK(f.status(static_cast<u32>(a)) == ths::READY);
    const HleKernel::Tcb& t = f.k().thread(static_cast<unsigned>(a));
    CHECK(t.ctx.pc == kFuncA);
    CHECK(t.ctx.gpr[mips::kA0].d[0] == 0x12345678u);
    CHECK(t.ctx.gpr[mips::kSp].d[0] == ((kStackA + 0x1008u) & ~0xFu));
    CHECK(t.ctx.gpr[kGp].d[0] == 0x00150000u);
    CHECK(t.ctx.gpr[mips::kRa].d[0] == kRoot);
    CHECK(t.ctx.gpr[mips::kV0].d[0] == 0);
    CHECK(t.arg == 0x12345678u);
    CHECK(t.cur_prio == 0x50);
    // Second thread of the same priority queues behind the first.
    CHECK(f.sys(sc::StartThread, static_cast<u32>(b), 0) == b);
    CHECK(f.k().thread(static_cast<unsigned>(a)).q_next == static_cast<u16>(b));
    CHECK(f.k().thread(static_cast<unsigned>(b)).q_prev == static_cast<u16>(a));
    CHECK(f.k().thread(static_cast<unsigned>(b)).q_next == HleKernel::kNoLink);
    // Not DORMANT any more: -1 (READY, RUN, WAIT alike); invalid ids too.
    CHECK(f.sys(sc::StartThread, static_cast<u32>(a), 0) == -1);
    CHECK(f.sys(sc::StartThread, 1, 0) == -1);
    CHECK(f.sys(sc::StartThread, 0, 0) == -1);
    CHECK(f.sys(sc::StartThread, 200, 0) == -1);
    CHECK(f.k().thread_switches() == 0);
    // A thread with root 0 (freestanding program) returns into the kThreadReturn slot.
    ThreadFixture g(0);
    g.k().boot_main_thread(kMainPc, kMainSp, 0);  // root 0 again
    const s32 c = g.create(kFuncC, 0x40);
    CHECK(g.sys(sc::StartThread, static_cast<u32>(c), 0) == c);
    CHECK(g.k().thread(static_cast<unsigned>(c)).ctx.gpr[mips::kRa].w[0] == ee::slot::addr(ee::slot::kThreadReturn));
}

TEST_CASE("HLE threads: StartThread of a higher priority thread preempts; the parent goes to the head of its queue") {
    ThreadFixture f;
    const s32 peer = f.create(kFuncC, 0x40);  // same priority as main, started first
    CHECK(f.sys(sc::StartThread, static_cast<u32>(peer), 0) == peer);
    CHECK(f.current() == 1);
    const s32 hi = f.create(kFuncA, 0x30, kStackA, kStackSize, 0x00150000);
    auto& s = f.core().s;
    s.gpr[mips::kSp].d[0] = kMainSp - 0x100;
    s.gpr[16].d[0] = 0x5555;  // s0: preserved through the switch
    CHECK(f.sys(sc::StartThread, static_cast<u32>(hi), 0xABCDu) == hi);
    // The syscall result reached main's saved context, then the core became `hi`.
    CHECK(f.current() == static_cast<u32>(hi));
    CHECK(f.status(1) == ths::READY);
    CHECK(f.status(static_cast<u32>(hi)) == ths::RUN);
    CHECK(f.k().thread_switches() == 1);
    CHECK(s.next_pc == kFuncA);
    CHECK(s.gpr[mips::kA0].d[0] == 0xABCDu);
    CHECK(s.gpr[mips::kSp].d[0] == kStackA + kStackSize);
    CHECK(s.gpr[kGp].d[0] == 0x00150000u);
    CHECK(s.gpr[mips::kRa].d[0] == kRoot);
    CHECK(s.gpr[16].d[0] == 0);
    const HleKernel::Tcb& main = f.k().thread(1);
    CHECK(main.ctx.pc == kMainPc + 4);
    CHECK(static_cast<s32>(main.ctx.gpr[mips::kV0].w[0]) == hi);
    CHECK(main.ctx.gpr[16].d[0] == 0x5555);
    CHECK(main.ctx.gpr[mips::kSp].d[0] == kMainSp - 0x100);
    // Preempted -> head of the 0x40 queue, ahead of the peer that was already READY.
    CHECK(main.q_next == static_cast<u16>(peer));
    CHECK(main.q_prev == HleKernel::kNoLink);
    // ReferThreadStatus from the child sees the parent READY; GetThreadId is the child.
    CHECK(f.sys(sc::GetThreadId) == hi);
    s32 r;
    ThreadStatus st = f.refer(1, &r);
    CHECK(r == ths::READY);
    CHECK(st.cur_prio == 0x40);
    // ExitThread: back to main (head), the peer still waits.
    f.sys(sc::ExitThread);
    CHECK(f.current() == 1);
    CHECK(f.status(1) == ths::RUN);
    CHECK(f.status(static_cast<u32>(hi)) == ths::DORMANT);
    CHECK(f.status(static_cast<u32>(peer)) == ths::READY);
    CHECK(s.next_pc == kMainPc + 4);
    CHECK(static_cast<s32>(s.gpr[mips::kV0].w[0]) == hi);
    CHECK(s.gpr[16].d[0] == 0x5555);
    CHECK(s.gpr[mips::kSp].d[0] == kMainSp - 0x100);
    CHECK(f.k().thread_switches() == 2);
    CHECK(g_counters.get(Cat::progress, fnv1a32("thread switch")) == 2);
    CHECK(!g_counters.any_unimpl());
}

// --- ReferThreadStatus -------------------------------------------------------------------------

TEST_CASE("HLE threads: ReferThreadStatus writes the 0x30-byte struct; tid 0 = self; NULL struct; invalid") {
    ThreadFixture f;
    s32 r;
    ThreadStatus st = f.refer(0, &r);
    CHECK(r == ths::RUN);
    CHECK(st.status == ths::RUN);
    CHECK(st.func == kMainPc);
    CHECK(st.stack == 0x02000000u - 0x20000u);  // SetupThread(stack = -1): the stack pointer it returned
    CHECK(st.gp == kMainGp);
    CHECK(st.init_prio == 0);
    CHECK(st.cur_prio == 0x40);
    CHECK(st.wait_type == 0);
    CHECK(st.wakeup_count == 0);
    st = f.refer(1, &r, sc::iReferThreadStatus);
    CHECK(r == ths::RUN);
    CHECK(st.cur_prio == 0x40);
    // NULL struct: the status is returned, nothing is written.
    f.bus().write<u32>(kStat, 0x77777777u);
    CHECK(f.sys(sc::ReferThreadStatus, 0, 0) == ths::RUN);
    CHECK(f.bus().read<u32>(kStat) == 0x77777777u);
    CHECK(f.sys(sc::ReferThreadStatus, 0xFFFFFFFFu, kStat) == -1);
    CHECK(f.sys(sc::ReferThreadStatus, 9, kStat) == -1);
    CHECK(f.bus().read<u32>(kStat) == 0x77777777u);
    // The scratchpad works as a destination too (stat.cpp's SPR case).
    CHECK(f.sys(sc::ReferThreadStatus, 0, 0x70000000u) == ths::RUN);
    CHECK(f.bus().read<u32>(0x70000000u) == ths::RUN);
    CHECK(f.bus().read<u32>(0x70000018u) == 0x40);
    // A created thread: DORMANT, the struct echoes CreateThread's fields.
    const s32 lo = f.create(kFuncA, 0x50, kStackA, kStackSize, 0x00150000, 0x11, 0x22);
    st = f.refer(static_cast<u32>(lo), &r);
    CHECK(r == ths::DORMANT);
    CHECK(st.status == ths::DORMANT);
    CHECK(st.func == kFuncA);
    CHECK(st.stack == kStackA);
    CHECK(st.stack_size == kStackSize);
    CHECK(st.gp == 0x00150000u);
    CHECK(st.init_prio == 0x50);
    CHECK(st.cur_prio == 0x50);
    CHECK(st.attr == 0x11);
    CHECK(st.option == 0x22);
    CHECK(st.wait_type == 0);
    CHECK(st.wait_id == 0);
}

// --- ExitThread / ExitDeleteThread ----------------------------------------------------------------

TEST_CASE("HLE threads: ExitThread makes the thread DORMANT with its priority reset; it can be restarted") {
    ThreadFixture f;
    const s32 hi = f.create(kFuncA, 0x30);
    f.sys(sc::StartThread, static_cast<u32>(hi), 0);
    REQUIRE(f.current() == static_cast<u32>(hi));
    // exit.cpp: ChangeThreadPriority(self) then ExitThread -> current == initial again.
    CHECK(f.sys(sc::ChangeThreadPriority, 0, 0x20) == 0x30);
    s32 r;
    ThreadStatus st = f.refer(0, &r);
    CHECK(r == ths::RUN);
    CHECK(st.init_prio == 0x30);
    CHECK(st.cur_prio == 0x20);
    f.sys(sc::ExitThread);
    CHECK(f.current() == 1);
    st = f.refer(static_cast<u32>(hi), &r);
    CHECK(r == ths::DORMANT);
    CHECK(st.init_prio == 0x30);
    CHECK(st.cur_prio == 0x30);
    // "start after thread exited -> returned thread id"; "delete ... -> thread id"
    CHECK(f.sys(sc::StartThread, static_cast<u32>(hi), 0) == hi);
    CHECK(f.current() == static_cast<u32>(hi));
    f.sys(sc::ExitThread);
    CHECK(f.sys(sc::DeleteThread, static_cast<u32>(hi)) == hi);
    // ExitDeleteThread frees the slot: start/delete afterwards -> -1.
    const s32 hi2 = f.create(kFuncB, 0x30);
    CHECK(hi2 == hi);
    f.sys(sc::StartThread, static_cast<u32>(hi2), 0);
    REQUIRE(f.current() == static_cast<u32>(hi2));
    f.sys(sc::ExitDeleteThread, 5);
    CHECK(f.current() == 1);
    CHECK(f.k().thread(static_cast<unsigned>(hi2)).used == 0);
    CHECK(f.sys(sc::StartThread, static_cast<u32>(hi2), 0) == -1);
    CHECK(f.sys(sc::DeleteThread, static_cast<u32>(hi2)) == -1);
    CHECK(!f.core().s.halted);
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("HLE threads: the harness flow - the last live thread's exit stops the machine with crt0's exit code") {
    // common-ee.cpp on a priority-0 main: CreateThread(0x40), StartThread,
    // WaitSema(done); the test thread SignalSema's, main's _exit calls
    // ExitDeleteThread(retval), the test thread returns into _root ->
    // ExitThread, and nothing is left that could ever run.
    ThreadFixture f(0);
    const s32 done = f.create_sema(0, 1);
    const s32 test = f.create(kFuncA, 0x40);
    CHECK(f.sys(sc::StartThread, static_cast<u32>(test), 0) == test);
    CHECK(f.current() == 1);  // main (0) outranks the test thread (0x40)
    f.sys(sc::WaitSema, static_cast<u32>(done));
    CHECK(f.current() == static_cast<u32>(test));  // main blocked: the test thread runs
    CHECK(f.core().s.next_pc == kFuncA);
    CHECK(f.status(1) == ths::WAIT);
    CHECK(f.k().thread(1).wait_type == tsw::SEMA);
    CHECK(f.k().thread(1).wait_id == static_cast<u16>(done));
    CHECK(f.sys(sc::SignalSema, static_cast<u32>(done)) == done);
    CHECK(f.current() == 1);  // released and preempting; the test thread sits at the head of 0x40
    CHECK(f.status(static_cast<u32>(test)) == ths::READY);
    CHECK(static_cast<s32>(f.core().s.gpr[mips::kV0].w[0]) == done);  // WaitSema's own result
    f.sys(sc::ExitDeleteThread, 3);  // _exit(3)
    CHECK(f.k().thread(1).used == 0);
    CHECK(f.current() == static_cast<u32>(test));
    CHECK(!f.core().s.halted);
    f.sys(sc::ExitThread);  // _root
    CHECK(f.core().s.stop == ee::StopReason::ExitPort);
    CHECK(f.core().s.stop_code == 3);
    CHECK(f.core().s.halted);
    CHECK(f.current() == 0);
    CHECK(g_counters.get(Cat::progress, fnv1a32("all threads exited")) == 1);
    // A DORMANT (not deleted) thread left behind does not keep the program alive either.
    ThreadFixture g(0);
    const s32 t2 = g.create(kFuncA, 0x40);
    g.sys(sc::StartThread, static_cast<u32>(t2), 0);
    g.sys(sc::TerminateThread, static_cast<u32>(t2));
    g.sys(sc::ExitDeleteThread, 0);
    CHECK(g.core().s.stop == ee::StopReason::ExitPort);
    CHECK(g.core().s.stop_code == 0);
    // ...but a WAIT thread does: the EE idles (a handler could still wake it).
    ThreadFixture h(0);
    const s32 t3 = h.create(kFuncA, 0x40);
    const s32 sema = h.create_sema(0, 1);
    h.sys(sc::StartThread, static_cast<u32>(t3), 0);
    h.sys(sc::ChangeThreadPriority, 0, 0x50);  // main below the test thread -> it runs now
    REQUIRE(h.current() == static_cast<u32>(t3));
    h.sys(sc::WaitSema, static_cast<u32>(sema));
    REQUIRE(h.current() == 1);
    h.sys(sc::ExitDeleteThread, 0);
    CHECK(h.core().s.stop == ee::StopReason::Idle);
    CHECK(h.core().s.idle);
    CHECK(!h.core().s.halted);
    CHECK(h.current() == 0);
}

// --- SleepThread / WakeupThread ----------------------------------------------------------------

TEST_CASE("HLE threads: SleepThread/WakeupThread - counts on READY/SUSPEND/sema-WAIT, release from sleep") {
    ThreadFixture f;
    // self and tid 0 -> -1 (wakeup.expected), DORMANT -> -1, invalid -> -1.
    CHECK(f.sys(sc::WakeupThread, 0) == -1);
    CHECK(f.sys(sc::WakeupThread, 1) == -1);
    CHECK(f.sys(sc::WakeupThread, 0xFFFFFFFFu) == -1);
    const s32 lo = f.create(kFuncA, 0x50);
    CHECK(f.sys(sc::WakeupThread, static_cast<u32>(lo)) == -1);  // before start
    f.sys(sc::StartThread, static_cast<u32>(lo), 0);
    CHECK(f.sys(sc::WakeupThread, static_cast<u32>(lo)) == lo);  // READY: count 1
    s32 r;
    ThreadStatus st = f.refer(static_cast<u32>(lo), &r);
    CHECK(r == ths::READY);
    CHECK(st.wait_type == 0);
    CHECK(st.wakeup_count == 1);
    f.sys(sc::SuspendThread, static_cast<u32>(lo));
    CHECK(f.sys(sc::iWakeupThread, static_cast<u32>(lo)) == lo);  // SUSPEND: count 2
    st = f.refer(static_cast<u32>(lo), &r);
    CHECK(r == ths::SUSPEND);
    CHECK(st.wakeup_count == 2);
    f.sys(sc::TerminateThread, static_cast<u32>(lo));
    CHECK(f.sys(sc::WakeupThread, static_cast<u32>(lo)) == -1);  // DORMANT
    CHECK(f.refer(static_cast<u32>(lo)).wakeup_count == 0);      // cleared with the thread (TODO(verify))

    // A higher-priority thread that sleeps: WAIT/sleep; wakeup releases it
    // and it runs at once (wakeup.expected: the parent sees it DORMANT).
    const s32 hi = f.create(kFuncB, 0x30);
    f.sys(sc::StartThread, static_cast<u32>(hi), 0);
    REQUIRE(f.current() == static_cast<u32>(hi));
    CHECK(f.sys(sc::SleepThread) == hi);  // placeholder result; the thread is now blocked
    CHECK(f.current() == 1);
    st = f.refer(static_cast<u32>(hi), &r);
    CHECK(r == ths::WAIT);
    CHECK(st.wait_type == tsw::SLEEP);
    CHECK(st.wait_id == 0);
    CHECK(f.sys(sc::WakeupThread, static_cast<u32>(hi)) == hi);
    CHECK(f.current() == static_cast<u32>(hi));  // preempted main again
    CHECK(static_cast<s32>(f.core().s.gpr[mips::kV0].w[0]) == hi);  // SleepThread returned the thread id
    CHECK(f.refer(static_cast<u32>(hi)).wakeup_count == 0);
    // SleepThread with a pending count returns immediately and decrements.
    f.sys(sc::ExitThread);
    REQUIRE(f.current() == 1);
    f.sys(sc::StartThread, static_cast<u32>(hi), 0);
    REQUIRE(f.current() == static_cast<u32>(hi));
    f.sys(sc::ChangeThreadPriority, 0, 0x60);  // below main: main runs, hi READY
    REQUIRE(f.current() == 1);
    CHECK(f.sys(sc::WakeupThread, static_cast<u32>(hi)) == hi);
    CHECK(f.sys(sc::WakeupThread, static_cast<u32>(hi)) == hi);
    CHECK(f.refer(static_cast<u32>(hi)).wakeup_count == 2);
    // Let it run: main sleeps (nothing else at 0x40).
    f.sys(sc::SleepThread);
    REQUIRE(f.current() == static_cast<u32>(hi));
    CHECK(f.sys(sc::SleepThread) == hi);  // count 2 -> 1, no block
    CHECK(f.current() == static_cast<u32>(hi));
    CHECK(f.refer(0).wakeup_count == 1);
    CHECK(f.sys(sc::SleepThread) == hi);  // 1 -> 0
    CHECK(f.current() == static_cast<u32>(hi));
    CHECK(f.sys(sc::SleepThread) == hi);  // 0: blocks; main is asleep too -> idle
    CHECK(f.current() == 0);
    CHECK(f.core().s.idle);
    CHECK(f.core().s.stop == ee::StopReason::Idle);
    CHECK(f.core().s.next_pc == ee::slot::addr(ee::slot::kIdle));
    // From the idle context (as a handler would): wake main -> it runs again.
    CHECK(f.sys(sc::iWakeupThread, 1) == 1);
    CHECK(f.current() == 1);
    CHECK(!f.core().s.idle);
    CHECK(static_cast<s32>(f.core().s.gpr[mips::kV0].w[0]) == 1);
    CHECK(f.core().s.next_pc == kMainPc + 4);
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("HLE threads: CancelWakeupThread returns and clears the count; WAITSUSPEND sleep + wakeup -> SUSPEND") {
    ThreadFixture f;
    const s32 lo = f.create(kFuncA, 0x50);
    f.sys(sc::StartThread, static_cast<u32>(lo), 0);
    f.sys(sc::WakeupThread, static_cast<u32>(lo));
    f.sys(sc::WakeupThread, static_cast<u32>(lo));
    CHECK(f.sys(sc::CancelWakeupThread, static_cast<u32>(lo)) == 2);
    CHECK(f.sys(sc::CancelWakeupThread, static_cast<u32>(lo)) == 0);
    CHECK(f.sys(sc::iCancelWakeupThread, 0) == 0);  // self
    CHECK(f.sys(sc::CancelWakeupThread, 0xFFFFFFFFu) == -1);
    CHECK(f.refer(static_cast<u32>(lo)).wakeup_count == 0);

    // wakeup.expected "sleeping thread / wakeup after suspend": 0c -> 08, wait type 0, count 0.
    const s32 hi = f.create(kFuncB, 0x30);
    f.sys(sc::StartThread, static_cast<u32>(hi), 0);
    f.sys(sc::SleepThread);
    REQUIRE(f.current() == 1);
    CHECK(f.sys(sc::SuspendThread, static_cast<u32>(hi)) == hi);
    CHECK(f.status(static_cast<u32>(hi)) == ths::WAITSUSPEND);
    CHECK(f.sys(sc::WakeupThread, static_cast<u32>(hi)) == hi);
    s32 r;
    ThreadStatus st = f.refer(static_cast<u32>(hi), &r);
    CHECK(r == ths::SUSPEND);
    CHECK(st.wait_type == 0);
    CHECK(st.wakeup_count == 0);
    CHECK(f.current() == 1);
    // Resume: READY, preempts (higher priority), SleepThread's result is its id.
    CHECK(f.sys(sc::ResumeThread, static_cast<u32>(hi)) == hi);
    CHECK(f.current() == static_cast<u32>(hi));
    CHECK(static_cast<s32>(f.core().s.gpr[mips::kV0].w[0]) == hi);
}

// --- SuspendThread / ResumeThread --------------------------------------------------------------

TEST_CASE("HLE threads: suspend/resume matrix, including the self-suspend that keeps running") {
    ThreadFixture f;
    // suspend.expected: self -> id, status 08; RUN again after the next dispatch.
    CHECK(f.sys(sc::SuspendThread, 1) == 1);
    CHECK(f.sys(sc::ReferThreadStatus, 0, 0) == ths::SUSPEND);
    CHECK(f.current() == 1);
    CHECK(f.sys(sc::SuspendThread, 0) == -1);  // "again" -> -1
    CHECK(f.sys(sc::ResumeThread, 0) == -1);   // resume.expected: self -> -1
    // The intercepted fioWrite passes through the dispatcher (flushschedf).
    f.core().s.gpr[mips::kA0].d[0] = 1;
    f.core().s.gpr[mips::kA2].d[0] = 0;
    f.core().s.gpr[mips::kRa].d[0] = kMainPc + 0x40;
    f.k().on_pc_hit(f.core());
    CHECK(f.core().s.next_pc == kMainPc + 0x40);
    CHECK(f.sys(sc::ReferThreadStatus, 0, 0) == ths::RUN);
    CHECK(f.current() == 1);
    CHECK(f.k().thread_switches() == 0);

    // Worse-priority thread: before start -1; READY -> 08; again -1; resume -> 02; terminate -> -1.
    const s32 lo = f.create(kFuncA, 0x50);
    CHECK(f.sys(sc::SuspendThread, static_cast<u32>(lo)) == -1);
    CHECK(f.sys(sc::ResumeThread, static_cast<u32>(lo)) == -1);
    f.sys(sc::StartThread, static_cast<u32>(lo), 0);
    CHECK(f.sys(sc::ResumeThread, static_cast<u32>(lo)) == -1);  // READY: not suspended
    CHECK(f.sys(sc::SuspendThread, static_cast<u32>(lo)) == lo);
    CHECK(f.status(static_cast<u32>(lo)) == ths::SUSPEND);
    CHECK(f.k().thread(static_cast<unsigned>(lo)).q_prev == HleKernel::kNoLink);  // out of the ready queue
    CHECK(f.sys(sc::iSuspendThread, static_cast<u32>(lo)) == -1);
    CHECK(f.sys(sc::iResumeThread, static_cast<u32>(lo)) == lo);
    s32 r;
    ThreadStatus st = f.refer(static_cast<u32>(lo), &r);
    CHECK(r == ths::READY);
    CHECK(st.init_prio == 0x50);
    CHECK(st.cur_prio == 0x50);
    f.sys(sc::TerminateThread, static_cast<u32>(lo));
    CHECK(f.sys(sc::SuspendThread, static_cast<u32>(lo)) == -1);
    CHECK(f.sys(sc::ResumeThread, static_cast<u32>(lo)) == -1);

    // Sleeping thread: 04 -> 0c -> -1 -> 04; waiting thread the same with wait type 2.
    const s32 hi = f.create(kFuncB, 0x30);
    f.sys(sc::StartThread, static_cast<u32>(hi), 0);
    f.sys(sc::SleepThread);
    REQUIRE(f.current() == 1);
    CHECK(f.sys(sc::SuspendThread, static_cast<u32>(hi)) == hi);
    st = f.refer(static_cast<u32>(hi), &r);
    CHECK(r == ths::WAITSUSPEND);
    CHECK(st.wait_type == tsw::SLEEP);
    CHECK(f.sys(sc::SuspendThread, static_cast<u32>(hi)) == -1);
    CHECK(f.sys(sc::ResumeThread, static_cast<u32>(hi)) == hi);
    st = f.refer(static_cast<u32>(hi), &r);
    CHECK(r == ths::WAIT);
    CHECK(st.wait_type == tsw::SLEEP);
    CHECK(f.current() == 1);
    f.sys(sc::TerminateThread, static_cast<u32>(hi));

    const s32 sema = f.create_sema(0, 1);
    const s32 w = f.create(kFuncC, 0x30);
    f.sys(sc::StartThread, static_cast<u32>(w), 0);
    REQUIRE(f.current() == static_cast<u32>(w));
    f.sys(sc::WaitSema, static_cast<u32>(sema));
    REQUIRE(f.current() == 1);
    st = f.refer(static_cast<u32>(w), &r);
    CHECK(r == ths::WAIT);
    CHECK(st.wait_type == tsw::SEMA);
    CHECK(st.wait_id == static_cast<u32>(sema));
    CHECK(f.sys(sc::SuspendThread, static_cast<u32>(w)) == w);
    st = f.refer(static_cast<u32>(w), &r);
    CHECK(r == ths::WAITSUSPEND);
    CHECK(st.wait_type == tsw::SEMA);
    CHECK(st.wait_id == static_cast<u32>(sema));
    CHECK(f.k().sema(static_cast<unsigned>(sema)).wait_threads == 1);  // still a waiter
    CHECK(f.sys(sc::ResumeThread, static_cast<u32>(w)) == w);
    CHECK(f.status(static_cast<u32>(w)) == ths::WAIT);
    CHECK(f.sys(sc::SuspendThread, 0xFFFFFFFFu) == -1);
    CHECK(f.sys(sc::ResumeThread, 0xFFFFFFFFu) == -1);
    CHECK(!g_counters.any_unimpl());
}

// --- TerminateThread -----------------------------------------------------------------------------

TEST_CASE("HLE threads: terminate matrix - lists are left, priority reset, DORMANT restarts") {
    ThreadFixture f;
    CHECK(f.sys(sc::TerminateThread, 1) == -1);  // self
    CHECK(f.sys(sc::TerminateThread, 0) == -1);
    CHECK(f.sys(sc::TerminateThread, 0xFFFFFFFFu) == -1);
    const s32 lo = f.create(kFuncA, 0x50);
    CHECK(f.sys(sc::TerminateThread, static_cast<u32>(lo)) == -1);  // before start (DORMANT)
    f.sys(sc::StartThread, static_cast<u32>(lo), 0);
    CHECK(f.sys(sc::TerminateThread, static_cast<u32>(lo)) == lo);  // READY -> DORMANT
    CHECK(f.status(static_cast<u32>(lo)) == ths::DORMANT);
    CHECK(f.k().thread(static_cast<unsigned>(lo)).q_prev == HleKernel::kNoLink);
    CHECK(f.sys(sc::StartThread, static_cast<u32>(lo), 0) == lo);  // "start after terminate"
    f.sys(sc::SuspendThread, static_cast<u32>(lo));
    CHECK(f.sys(sc::iTerminateThread, static_cast<u32>(lo)) == lo);  // SUSPEND
    // terminate.expected: after ChangeThreadPriority(+0x20) the status is 02 / prio 60, terminate resets to 50.
    f.sys(sc::StartThread, static_cast<u32>(lo), 0);
    CHECK(f.sys(sc::ChangeThreadPriority, static_cast<u32>(lo), 0x60) == 0x50);
    s32 r;
    ThreadStatus st = f.refer(static_cast<u32>(lo), &r);
    CHECK(r == ths::READY);
    CHECK(st.init_prio == 0x50);
    CHECK(st.cur_prio == 0x60);
    CHECK(f.k().thread(static_cast<unsigned>(lo)).q_prev == HleKernel::kNoLink);  // alone in queue 0x60
    CHECK(f.sys(sc::TerminateThread, static_cast<u32>(lo)) == lo);
    st = f.refer(static_cast<u32>(lo), &r);
    CHECK(r == ths::DORMANT);
    CHECK(st.cur_prio == 0x50);
    CHECK(f.sys(sc::TerminateThread, static_cast<u32>(lo)) == -1);  // "terminate after terminate"

    // A sema waiter: terminating it leaves the waiter list (wait_threads back to 0).
    const s32 sema = f.create_sema(0, 1);
    const s32 w = f.create(kFuncC, 0x30);
    f.sys(sc::StartThread, static_cast<u32>(w), 0);
    f.sys(sc::WaitSema, static_cast<u32>(sema));
    REQUIRE(f.current() == 1);
    CHECK(f.k().sema(static_cast<unsigned>(sema)).wait_threads == 1);
    CHECK(f.sys(sc::TerminateThread, static_cast<u32>(w)) == w);
    CHECK(f.k().sema(static_cast<unsigned>(sema)).wait_threads == 0);
    CHECK(f.k().sema(static_cast<unsigned>(sema)).wait_head == HleKernel::kNoLink);
    st = f.refer(static_cast<u32>(w), &r);
    CHECK(r == ths::DORMANT);
    CHECK(st.wait_type == 0);
    CHECK(st.wait_id == 0);
    // A WAITSUSPEND waiter likewise.
    f.sys(sc::StartThread, static_cast<u32>(w), 0);
    f.sys(sc::WaitSema, static_cast<u32>(sema));
    f.sys(sc::SuspendThread, static_cast<u32>(w));
    CHECK(f.status(static_cast<u32>(w)) == ths::WAITSUSPEND);
    CHECK(f.sys(sc::TerminateThread, static_cast<u32>(w)) == w);
    CHECK(f.k().sema(static_cast<unsigned>(sema)).wait_threads == 0);
    // SignalSema afterwards finds no waiter and counts instead.
    CHECK(f.sys(sc::SignalSema, static_cast<u32>(sema)) == sema);
    CHECK(f.k().sema(static_cast<unsigned>(sema)).count == 1);
}

// --- ChangeThreadPriority / RotateThreadReadyQueue -------------------------------------------------

TEST_CASE("HLE threads: ChangeThreadPriority requeues READY threads, may preempt, returns the old priority") {
    ThreadFixture f;
    CHECK(f.sys(sc::ChangeThreadPriority, 0, 0x80) == -1);
    CHECK(f.sys(sc::ChangeThreadPriority, 0, 0xFFFFFFFFu) == -1);
    CHECK(f.sys(sc::ChangeThreadPriority, 0xFFFFFFFFu, 0x10) == -1);
    CHECK(f.sys(sc::ChangeThreadPriority, 9, 0x10) == -1);
    const s32 a = f.create(kFuncA, 0x50);
    const s32 b = f.create(kFuncB, 0x50);
    f.sys(sc::StartThread, static_cast<u32>(a), 0);
    f.sys(sc::StartThread, static_cast<u32>(b), 0);
    // a moves to 0x60: b heads the 0x50 queue alone.
    CHECK(f.sys(sc::iChangeThreadPriority, static_cast<u32>(a), 0x60) == 0x50);
    CHECK(f.k().thread(static_cast<unsigned>(b)).q_prev == HleKernel::kNoLink);
    CHECK(f.k().thread(static_cast<unsigned>(b)).q_next == HleKernel::kNoLink);
    CHECK(f.k().thread(static_cast<unsigned>(a)).cur_prio == 0x60);
    CHECK(f.k().thread(static_cast<unsigned>(a)).init_prio == 0x50);
    // Back to 0x50: behind b (tail).
    CHECK(f.sys(sc::ChangeThreadPriority, static_cast<u32>(a), 0x50) == 0x60);
    CHECK(f.k().thread(static_cast<unsigned>(b)).q_next == static_cast<u16>(a));
    // Raising a READY thread above the caller preempts the caller (its
    // result, the old priority, waits in its saved context).
    f.sys(sc::ChangeThreadPriority, static_cast<u32>(b), 0x30);
    CHECK(f.current() == static_cast<u32>(b));
    CHECK(f.status(1) == ths::READY);
    CHECK(f.saved_v0(1) == 0x50);
    // Lowering the current thread below a READY one switches too; the
    // caller's saved v0 carries the old priority and main comes back with its own.
    CHECK(f.sys(sc::ChangeThreadPriority, 0, 0x70) == 0x30);  // b's own old priority
    CHECK(f.current() == 1);
    CHECK(static_cast<s32>(f.k().thread(static_cast<unsigned>(b)).ctx.gpr[mips::kV0].w[0]) == 0x30);
    CHECK(f.k().thread(static_cast<unsigned>(b)).status == ths::READY);
    // Equal priority: the current thread keeps running.
    CHECK(f.sys(sc::ChangeThreadPriority, static_cast<u32>(a), 0x40) == 0x50);
    CHECK(f.current() == 1);
    CHECK(f.k().thread_switches() == 2);
}

TEST_CASE("HLE threads: RotateThreadReadyQueue yields to an equal-priority thread; 0 = own priority") {
    ThreadFixture f;
    const s32 a = f.create(kFuncA, 0x40);
    const s32 b = f.create(kFuncB, 0x40);
    f.sys(sc::StartThread, static_cast<u32>(a), 0);
    f.sys(sc::StartThread, static_cast<u32>(b), 0);
    CHECK(f.current() == 1);
    // Rotating another queue: head to tail, no switch.
    const s32 c = f.create(kFuncC, 0x50);
    const s32 d = f.create(kFuncC, 0x50);
    f.sys(sc::StartThread, static_cast<u32>(c), 0);
    f.sys(sc::StartThread, static_cast<u32>(d), 0);
    CHECK(f.sys(sc::RotateThreadReadyQueue, 0x50) == 0x50);
    CHECK(f.k().thread(static_cast<unsigned>(d)).q_next == static_cast<u16>(c));
    CHECK(f.k().thread(static_cast<unsigned>(c)).q_next == HleKernel::kNoLink);
    CHECK(f.current() == 1);
    CHECK(f.sys(sc::RotateThreadReadyQueue, 0x80) == -1);
    // Own priority: main goes to the tail behind a and b; a runs.
    f.sys(sc::RotateThreadReadyQueue, 0);
    CHECK(f.current() == static_cast<u32>(a));
    CHECK(f.saved_v0(1) == 0x40);
    CHECK(f.k().thread(static_cast<unsigned>(b)).q_next == 1);
    CHECK(f.status(1) == ths::READY);
    f.sys(sc::iRotateThreadReadyQueue, 0x40);
    CHECK(f.current() == static_cast<u32>(b));
    CHECK(f.saved_v0(a) == 0x40);
    CHECK(f.sys(sc::RotateThreadReadyQueue, 0) == 0x40);  // main's own result comes back with it
    CHECK(f.current() == 1);
    CHECK(f.saved_v0(b) == 0x40);
    CHECK(f.core().s.next_pc == kMainPc + 4);
    // Alone at its priority: rotating is a no-op that keeps running.
    ThreadFixture g;
    CHECK(g.sys(sc::RotateThreadReadyQueue, 0) == 0x40);
    CHECK(g.current() == 1);
    CHECK(g.status(1) == ths::RUN);
    CHECK(g.k().thread_switches() == 0);
    CHECK(g.k().thread(1).q_prev == HleKernel::kNoLink);
}

// --- ReleaseWaitThread ----------------------------------------------------------------------------

TEST_CASE("HLE threads: ReleaseWaitThread releases a WAIT thread with -1, WAITSUSPEND -> SUSPEND") {
    ThreadFixture f;
    CHECK(f.sys(sc::ReleaseWaitThread, 0) == -1);
    CHECK(f.sys(sc::ReleaseWaitThread, 0xFFFFFFFFu) == -1);
    const s32 lo = f.create(kFuncA, 0x50);
    f.sys(sc::StartThread, static_cast<u32>(lo), 0);
    CHECK(f.sys(sc::ReleaseWaitThread, static_cast<u32>(lo)) == -1);  // READY
    f.sys(sc::TerminateThread, static_cast<u32>(lo));
    const s32 sema = f.create_sema(0, 1);
    const s32 w = f.create(kFuncB, 0x30);
    f.sys(sc::StartThread, static_cast<u32>(w), 0);
    f.sys(sc::WaitSema, static_cast<u32>(sema));
    REQUIRE(f.current() == 1);
    f.sys(sc::ReleaseWaitThread, static_cast<u32>(w));
    CHECK(f.current() == static_cast<u32>(w));  // READY and higher: preempts
    CHECK(f.saved_v0(1) == w);
    CHECK(static_cast<s32>(f.core().s.gpr[mips::kV0].w[0]) == -1);  // its WaitSema returned -1
    CHECK(f.k().sema(static_cast<unsigned>(sema)).wait_threads == 0);
    CHECK(f.k().sema(static_cast<unsigned>(sema)).count == 0);
    f.sys(sc::SleepThread);
    REQUIRE(f.current() == 1);
    f.sys(sc::SuspendThread, static_cast<u32>(w));
    CHECK(f.sys(sc::iReleaseWaitThread, static_cast<u32>(w)) == w);
    CHECK(f.status(static_cast<u32>(w)) == ths::SUSPEND);
    CHECK(f.current() == 1);
    CHECK(static_cast<s32>(f.k().thread(static_cast<unsigned>(w)).ctx.gpr[mips::kV0].w[0]) == -1);
    f.sys(sc::ResumeThread, static_cast<u32>(w));
    CHECK(f.current() == static_cast<u32>(w));
    CHECK(f.saved_v0(1) == w);
    CHECK(static_cast<s32>(f.core().s.gpr[mips::kV0].w[0]) == -1);  // SleepThread returned -1
}

// --- semaphores ------------------------------------------------------------------------------------

TEST_CASE("HLE threads: semaphores - FIFO waiters, SignalSema/iSignalSema/DeleteSema release rules, clamp") {
    ThreadFixture f;
    const s32 sema = f.create_sema(0, 2, 0x11, 0x22);
    REQUIRE(sema >= 1);
    const s32 a = f.create(kFuncA, 0x30);
    const s32 b = f.create(kFuncB, 0x30);
    f.sys(sc::StartThread, static_cast<u32>(a), 0);
    REQUIRE(f.current() == static_cast<u32>(a));
    f.sys(sc::WaitSema, static_cast<u32>(sema));
    REQUIRE(f.current() == 1);
    f.sys(sc::StartThread, static_cast<u32>(b), 0);
    REQUIRE(f.current() == static_cast<u32>(b));
    f.sys(sc::WaitSema, static_cast<u32>(sema));
    REQUIRE(f.current() == 1);
    const HleKernel::Sema& s = f.k().sema(static_cast<unsigned>(sema));
    CHECK(s.wait_threads == 2);
    CHECK(s.wait_head == static_cast<u16>(a));
    CHECK(s.wait_tail == static_cast<u16>(b));
    // ReferSemaStatus / iReferSemaStatus struct.
    for (u32 i = 0; i < 6; ++i) f.bus().write<u32>(kStat + i * 4, 0xEEEEEEEEu);
    CHECK(f.sys(sc::ReferSemaStatus, static_cast<u32>(sema), kStat) == sema);
    CHECK(f.bus().read<u32>(kStat + 0x00) == 0);     // count
    CHECK(f.bus().read<u32>(kStat + 0x04) == 2);     // max_count
    CHECK(f.bus().read<u32>(kStat + 0x08) == 0);     // init_count
    CHECK(f.bus().read<u32>(kStat + 0x0C) == 2);     // wait_threads
    CHECK(f.bus().read<u32>(kStat + 0x10) == 0x11);  // attr
    CHECK(f.bus().read<u32>(kStat + 0x14) == 0x22);  // option
    CHECK(f.sys(sc::iReferSemaStatus, static_cast<u32>(sema), 0) == sema);
    CHECK(f.sys(sc::ReferSemaStatus, 0, kStat) == -1);
    CHECK(f.sys(sc::ReferSemaStatus, 250, kStat) == -1);
    // PollSema fails on 0 and never blocks.
    CHECK(f.sys(sc::PollSema, static_cast<u32>(sema)) == -1);
    CHECK(f.sys(sc::iPollSema, static_cast<u32>(sema)) == -1);
    CHECK(f.current() == 1);
    // iSignalSema releases the FIFO head (a) and reports -2; a preempts.
    f.sys(sc::iSignalSema, static_cast<u32>(sema));
    CHECK(f.current() == static_cast<u32>(a));
    CHECK(f.saved_v0(1) == -2);
    CHECK(static_cast<s32>(f.core().s.gpr[mips::kV0].w[0]) == sema);  // a's WaitSema result
    CHECK(s.wait_threads == 1);
    CHECK(s.wait_head == static_cast<u16>(b));
    CHECK(s.count == 0);
    f.sys(sc::ExitThread);
    REQUIRE(f.current() == 1);
    // SignalSema releases b and returns the id.
    CHECK(f.sys(sc::SignalSema, static_cast<u32>(sema)) == sema);
    CHECK(f.current() == static_cast<u32>(b));
    CHECK(static_cast<s32>(f.core().s.gpr[mips::kV0].w[0]) == sema);
    CHECK(s.wait_threads == 0);
    f.sys(sc::ExitThread);
    REQUIRE(f.current() == 1);
    // No waiter: the count grows and clamps at max_count, the id is still returned.
    CHECK(f.sys(sc::SignalSema, static_cast<u32>(sema)) == sema);
    CHECK(f.sys(sc::SignalSema, static_cast<u32>(sema)) == sema);
    CHECK(f.sys(sc::iSignalSema, static_cast<u32>(sema)) == sema);
    CHECK(s.count == 2);
    CHECK(f.sys(sc::WaitSema, static_cast<u32>(sema)) == sema);
    CHECK(f.sys(sc::PollSema, static_cast<u32>(sema)) == sema);
    CHECK(s.count == 0);
    CHECK(f.current() == 1);

    // DeleteSema releases every waiter with -1 (WAIT -> READY, WAITSUSPEND -> SUSPEND).
    f.sys(sc::StartThread, static_cast<u32>(a), 0);
    f.sys(sc::WaitSema, static_cast<u32>(sema));
    f.sys(sc::StartThread, static_cast<u32>(b), 0);
    f.sys(sc::WaitSema, static_cast<u32>(sema));
    REQUIRE(f.current() == 1);
    f.sys(sc::SuspendThread, static_cast<u32>(b));
    f.sys(sc::iDeleteSema, static_cast<u32>(sema));
    CHECK(f.current() == static_cast<u32>(a));
    CHECK(f.saved_v0(1) == sema);
    CHECK(static_cast<s32>(f.core().s.gpr[mips::kV0].w[0]) == -1);
    CHECK(f.status(static_cast<u32>(b)) == ths::SUSPEND);
    CHECK(static_cast<s32>(f.k().thread(static_cast<unsigned>(b)).ctx.gpr[mips::kV0].w[0]) == -1);
    CHECK(f.k().thread(static_cast<unsigned>(b)).wait_type == 0);
    CHECK(s.used == 0);
    CHECK(f.sys(sc::DeleteSema, static_cast<u32>(sema)) == -1);
    CHECK(f.sys(sc::WaitSema, static_cast<u32>(sema)) == -1);
    CHECK(f.sys(sc::SignalSema, static_cast<u32>(sema)) == -1);
    CHECK(f.sys(sc::WaitSema, 0) == -1);
    CHECK(f.sys(sc::WaitSema, 999) == -1);
    CHECK(!g_counters.any_unimpl());
}

// --- dispatch disabling and interrupt frames ----------------------------------------------------------

TEST_CASE("HLE threads: Disable/EnableDispatchThread defers a preemption until the depth returns to 0") {
    ThreadFixture f;
    const s32 hi = f.create(kFuncA, 0x30);
    CHECK(f.sys(sc::DisableDispatchThread) == 0);
    CHECK(f.sys(sc::DisableDispatchThread) == 0);
    CHECK(f.sys(sc::StartThread, static_cast<u32>(hi), 0) == hi);
    CHECK(f.current() == 1);  // higher priority, but dispatching is off
    CHECK(f.k().dispatch_pending());
    CHECK(f.status(static_cast<u32>(hi)) == ths::READY);
    CHECK(f.sys(sc::EnableDispatchThread) == 0);
    CHECK(f.current() == 1);  // depth 1
    CHECK(f.sys(sc::EnableDispatchThread) == 0);
    CHECK(f.current() == static_cast<u32>(hi));  // depth 0: the pending dispatch runs
    CHECK(!f.k().dispatch_pending());
    CHECK(f.status(1) == ths::READY);
    CHECK(static_cast<s32>(f.k().thread(1).ctx.gpr[mips::kV0].w[0]) == 0);  // Enable's own result
    // A blocking call always switches, disabled or not (the thread cannot go on).
    f.sys(sc::DisableDispatchThread);
    f.sys(sc::SleepThread);
    CHECK(f.current() == 1);
    CHECK(f.status(static_cast<u32>(hi)) == ths::WAIT);
    f.sys(sc::EnableDispatchThread);
    CHECK(f.current() == 1);
}

TEST_CASE("HLE threads: inside an interrupt frame i-variants only mark a dispatch and blocking calls are fatal") {
    ThreadFixture f;
    const s32 hi = f.create(kFuncA, 0x30);
    f.sys(sc::StartThread, static_cast<u32>(hi), 0);
    REQUIRE(f.current() == static_cast<u32>(hi));
    f.sys(sc::SleepThread);
    REQUIRE(f.current() == 1);
    // An INTC chain frame on top of main (as on_interrupt would push).
    REQUIRE(f.k().push_frame(f.core(), HleKernel::FrameKind::IntcChain, Site::BetweenInstructions) != nullptr);
    CHECK(f.k().frame_depth() == 1);
    CHECK(f.sys(sc::iWakeupThread, static_cast<u32>(hi)) == hi);
    CHECK(f.current() == 1);  // no switch inside the handler
    CHECK(f.k().dispatch_pending());
    CHECK(f.status(static_cast<u32>(hi)) == ths::READY);
    CHECK(f.sys(sc::iGetThreadId) == 1);
    // The pop dispatches: hi preempts main, whose frame-saved context is what was restored.
    f.k().pop_frame(f.core(), Site::BetweenInstructions);
    CHECK(f.k().frame_depth() == 0);
    CHECK(f.current() == static_cast<u32>(hi));
    CHECK(!f.k().dispatch_pending());
    CHECK(f.status(1) == ths::READY);
    // Between instructions the resume point is s.pc (no branch pending).
    CHECK(f.k().thread(1).ctx.pc == kMainPc);

    // Blocking inside a handler: fatal with a message, never a corrupt kernel.
    const s32 sema = f.create_sema(0, 1);
    REQUIRE(f.k().push_frame(f.core(), HleKernel::FrameKind::IntcChain, Site::BetweenInstructions) != nullptr);
    quietly([&] { f.sys(sc::WaitSema, static_cast<u32>(sema)); });
    CHECK(f.core().s.stop == ee::StopReason::Fatal);
    CHECK(f.core().s.halted);
    ThreadFixture g;
    REQUIRE(g.k().push_frame(g.core(), HleKernel::FrameKind::IntcChain, Site::BetweenInstructions) != nullptr);
    quietly([&] { g.sys(sc::SleepThread); });
    CHECK(g.core().s.stop == ee::StopReason::Fatal);
    ThreadFixture h;
    REQUIRE(h.k().push_frame(h.core(), HleKernel::FrameKind::IntcChain, Site::BetweenInstructions) != nullptr);
    quietly([&] { h.sys(sc::ExitThread); });
    CHECK(h.core().s.stop == ee::StopReason::Fatal);
    // ...whereas a SleepThread with a pending wakeup count does not block and is fine.
    ThreadFixture i;
    const s32 lo = i.create(kFuncA, 0x50);
    i.sys(sc::StartThread, static_cast<u32>(lo), 0);
    i.sys(sc::ChangeThreadPriority, 0, 0x60);
    REQUIRE(i.current() == static_cast<u32>(lo));
    i.sys(sc::WakeupThread, 1);
    i.sys(sc::ExitThread);
    REQUIRE(i.current() == 1);
    REQUIRE(i.k().push_frame(i.core(), HleKernel::FrameKind::IntcChain, Site::BetweenInstructions) != nullptr);
    CHECK(i.sys(sc::SleepThread) == 1);
    CHECK(i.core().s.stop != ee::StopReason::Fatal);
}

// --- save state ---------------------------------------------------------------------------------------

TEST_CASE("HLE threads: HLEK v2 round trip keeps threads, queues, waiters and the dispatcher state") {
    ThreadFixture f;
    const s32 sema = f.create_sema(0, 1);
    const s32 a = f.create(kFuncA, 0x30);
    const s32 b = f.create(kFuncB, 0x50);
    const s32 c = f.create(kFuncC, 0x50);
    f.sys(sc::StartThread, static_cast<u32>(a), 0x77);
    f.sys(sc::WaitSema, static_cast<u32>(sema));
    REQUIRE(f.current() == 1);
    f.sys(sc::StartThread, static_cast<u32>(b), 0);
    f.sys(sc::StartThread, static_cast<u32>(c), 0);
    f.sys(sc::WakeupThread, static_cast<u32>(c));
    f.sys(sc::DisableDispatchThread);
    f.sys(sc::ExitDeleteThread, 9);  // records the exit code, but b/c are alive: no stop
    MemoryStream save;
    f.k().serialize(save);
    REQUIRE(save.ok());

    ThreadFixture g(0);
    MemoryStream load(save.data());
    g.k().serialize(load);
    REQUIRE_MESSAGE(load.ok(), load.error());
    MemoryStream again;
    g.k().serialize(again);
    REQUIRE(again.ok());
    CHECK(again.data() == save.data());
    CHECK(g.k().current_thread() == f.k().current_thread());
    CHECK(g.k().thread(1).used == 0);
    CHECK(g.k().thread(static_cast<unsigned>(a)).status == ths::WAIT);
    CHECK(g.k().thread(static_cast<unsigned>(a)).wait_type == tsw::SEMA);
    CHECK(g.k().thread(static_cast<unsigned>(a)).wait_id == static_cast<u16>(sema));
    CHECK(g.k().thread(static_cast<unsigned>(a)).arg == 0x77);
    CHECK(g.k().thread(static_cast<unsigned>(a)).root == kRoot);
    CHECK(g.k().sema(static_cast<unsigned>(sema)).wait_head == static_cast<u16>(a));
    CHECK(g.k().sema(static_cast<unsigned>(sema)).wait_threads == 1);
    CHECK(g.k().thread(static_cast<unsigned>(c)).wakeup_count == 1);
    // main's ExitDeleteThread switched to b (head of 0x50); c waits behind it.
    CHECK(g.k().current_thread() == static_cast<u32>(b));
    CHECK(g.k().thread(static_cast<unsigned>(b)).status == ths::RUN);
    CHECK(g.k().thread(static_cast<unsigned>(c)).status == ths::READY);
    CHECK(g.k().thread(static_cast<unsigned>(c)).q_prev == HleKernel::kNoLink);
    CHECK(g.k().thread(static_cast<unsigned>(c)).q_next == HleKernel::kNoLink);
    CHECK(g.k().thread_switches() == f.k().thread_switches());
    CHECK(g.k().threads_created() == 4);
    // The loaded kernel keeps working: dispatching is still disabled (depth
    // 1 was saved), so the signal only marks a dispatch until Enable.
    g.core().s.pc = kFuncB;
    g.core().s.next_pc = kFuncB + 4;
    CHECK(g.sys(sc::SignalSema, static_cast<u32>(sema)) == sema);
    CHECK(g.k().thread(static_cast<unsigned>(a)).status == ths::READY);
    CHECK(g.k().dispatch_pending());
    g.sys(sc::EnableDispatchThread);  // the deferred dispatch: a preempts b
    CHECK(g.saved_v0(b) == 0);
    CHECK(g.k().thread(static_cast<unsigned>(a)).status != ths::WAIT);
    CHECK(g.k().thread(static_cast<unsigned>(a)).status == ths::RUN);  // 0x30 outranks b/c
}

TEST_CASE("HLE threads: a state with an out-of-range link fails to load") {
    // Build a state with thread 2 READY, then corrupt its q_prev to 0x300.
    ThreadFixture f;
    const s32 a = f.create(kFuncA, 0x50);
    f.sys(sc::StartThread, static_cast<u32>(a), 0x5A5A5A5Au);
    MemoryStream save;
    f.k().serialize(save);
    REQUIRE(save.ok());
    std::vector<u8> bytes = save.data();
    // Locate thread 2's record by its unique StartThread argument (the `arg`
    // field precedes root, wakeup_count, q_prev, q_next).
    const u8 pat[4] = {0x5A, 0x5A, 0x5A, 0x5A};
    size_t at = std::string::npos;
    for (size_t i = 0; i + 4 <= bytes.size(); ++i) {
        if (bytes[i] == pat[0] && bytes[i + 1] == pat[1] && bytes[i + 2] == pat[2] && bytes[i + 3] == pat[3]) {
            at = i;
            break;
        }
    }
    REQUIRE(at != std::string::npos);
    const size_t q_prev = at + 4 /*arg*/ + 4 /*root*/ + 4 /*wakeup_count*/;
    REQUIRE(bytes[q_prev] == 0xFF);
    REQUIRE(bytes[q_prev + 1] == 0xFF);
    bytes[q_prev] = 0x00;
    bytes[q_prev + 1] = 0x03;
    ThreadFixture g(0);
    MemoryStream load(bytes);
    g.k().serialize(load);
    CHECK(!load.ok());
    CHECK(load.error().find("link") != std::string::npos);
}

// --- guest programs on a Machine ------------------------------------------------------------------------

namespace {

constexpr u32 kBase = 0x00100000u;
constexpr u32 kTcbAddr = 0x00101000u;   // ee_thread_t for the second thread
constexpr u32 kTStack = 0x00102000u;    // its stack (0x1000 bytes)
constexpr u32 T1 = 9, T2 = 10, S0 = 16;

/// lui/ori pair loading a 32-bit constant.
void li32(std::vector<u32>& w, u32 reg, u32 v) {
    w.push_back(as::lui(reg, static_cast<s32>(v >> 16)));
    w.push_back(as::ori(reg, reg, static_cast<s32>(v & 0xFFFFu)));
}
void syscall_n(std::vector<u32>& w, s32 n) {
    w.push_back(as::addiu(mips::kV1, 0, n));
    w.push_back(as::syscall());
}
void putc_reg(std::vector<u32>& w, u32 reg) {
    li32(w, T1, ee::sio::TXFIFO);
    w.push_back(as::sb(reg, T1, 0));
}
void putc_imm(std::vector<u32>& w, char c) {
    w.push_back(as::addiu(T2, 0, c));
    putc_reg(w, T2);
}

/// Main: SetupThread(root = stub), ChangeThreadPriority(self, 0x40),
/// CreateThread(prio_b), StartThread(id, 'B'), print 'A'; if `sleep`:
/// SleepThread, print 'C'; exit port 0. Thread B: print a0; if `sleep`:
/// WakeupThread(1); return (root -> ExitThread).
std::vector<u8> two_thread_program(s32 prio_b, bool sleep) {
    u32 thread_b = 0, root = 0;
    std::vector<u32> main, tb, rs;
    auto build = [&]() {
        main.clear();
        tb.clear();
        rs.clear();
        // SetupThread(gp = 0, stack = -1, size = 0x10000, args = 0, root)
        main.push_back(as::addiu(mips::kA0, 0, 0));
        main.push_back(as::addiu(mips::kA1, 0, -1));
        main.push_back(as::lui(mips::kA2, 1));
        main.push_back(as::addiu(mips::kA3, 0, 0));
        li32(main, mips::kT0, root);
        syscall_n(main, sc::SetupThread);
        main.push_back(as::addu(mips::kSp, mips::kV0, 0));
        main.push_back(as::addiu(mips::kA0, 0, 0));
        main.push_back(as::addiu(mips::kA1, 0, 0x40));
        syscall_n(main, sc::ChangeThreadPriority);
        li32(main, mips::kA0, kTcbAddr);
        syscall_n(main, sc::CreateThread);
        main.push_back(as::addu(S0, mips::kV0, 0));
        main.push_back(as::addu(mips::kA0, S0, 0));
        main.push_back(as::addiu(mips::kA1, 0, 'B'));
        syscall_n(main, sc::StartThread);
        putc_imm(main, 'A');
        if (sleep) {
            syscall_n(main, sc::SleepThread);
            putc_imm(main, 'C');
        }
        li32(main, T1, ee::debug::EXIT_PORT);
        main.push_back(as::sw(0, T1, 0));
        main.push_back(as::nop());
        const u32 self = kBase + static_cast<u32>(main.size()) * 4;
        main.push_back(as::j_(self));
        main.push_back(as::nop());
        // thread B
        tb.push_back(as::addu(S0, mips::kA0, 0));
        putc_reg(tb, S0);
        if (sleep) {
            tb.push_back(as::addiu(mips::kA0, 0, 1));
            syscall_n(tb, sc::WakeupThread);
        }
        tb.push_back(as::jr(mips::kRa));
        tb.push_back(as::nop());
        // root stub: ExitThread
        syscall_n(rs, sc::ExitThread);
        rs.push_back(as::nop());
        const u32 self2 = root + static_cast<u32>(rs.size()) * 4;
        rs.push_back(as::j_(self2));
        rs.push_back(as::nop());
    };
    build();
    thread_b = kBase + static_cast<u32>(main.size()) * 4;
    root = thread_b + static_cast<u32>(tb.size()) * 4;
    build();  // now with the real addresses (sizes are unchanged)
    std::vector<u32> words = main;
    words.insert(words.end(), tb.begin(), tb.end());
    words.insert(words.end(), rs.begin(), rs.end());
    // Pad to the ee_thread_t at kTcbAddr.
    while (kBase + words.size() * 4 < kTcbAddr) words.push_back(0);
    const u32 tcb[9] = {0, thread_b, kTStack, 0x1000, 0, static_cast<u32>(prio_b), 0, 0, 0};
    for (u32 v : tcb) words.push_back(v);
    ElfBuilderSegment seg;
    seg.vaddr = kBase;
    seg.flags = kPfR | kPfW | kPfX;
    seg.bytes = words_to_bytes(words);
    seg.memsz = 0x4000;
    seg.section_name = ".text";
    return build_elf32(kBase, {seg});
}

MachineConfig quiet_cfg() {
    MachineConfig c;
    c.libc_fio_hook = false;
    return c;
}

}  // namespace

TEST_CASE("HLE threads: Machine - StartThread of a higher priority thread runs it first (SIO order B, A)") {
    Machine m(quiet_cfg());
    std::string err;
    REQUIRE_MESSAGE(m.load_elf(two_thread_program(0x20, false), "threads.elf", &err), err);
    RunBudget b;
    b.cycles = 100000;
    const RunResult r = m.run(b);
    CHECK(r.reason == StopReason::GuestExit);
    CHECK(r.exit_code == 0);
    CHECK(m.sio().captured() == "BA");
    CHECK(m.kernel().thread_switches() == 2);
    CHECK(m.kernel().thread(2).status == ths::DORMANT);
    CHECK(m.kernel().current_thread() == 1);
    CHECK(r.idle_cycles == 0);
    CHECK(!g_counters.any_unimpl());
    // A lower priority never runs before main exits.
    Machine n(quiet_cfg());
    REQUIRE(n.load_elf(two_thread_program(0x60, false), "threads2.elf", &err));
    const RunResult r2 = n.run(b);
    CHECK(r2.reason == StopReason::GuestExit);
    CHECK(n.sio().captured() == "A");
    CHECK(n.kernel().thread_switches() == 0);
    CHECK(n.kernel().thread(2).status == ths::READY);
}

TEST_CASE("HLE threads: Machine - sleep/wakeup across threads, determinism and save/load between switches") {
    const std::vector<u8> elf = two_thread_program(0x60, true);
    std::string err;
    Machine a(quiet_cfg());
    REQUIRE(a.load_elf(elf, "sleep.elf", &err));
    RunBudget budget;
    budget.cycles = 100000;
    const RunResult ra = a.run(budget);
    CHECK(ra.reason == StopReason::GuestExit);
    CHECK(a.sio().captured() == "ABC");
    CHECK(a.kernel().thread_switches() == 2);  // main -> B (sleep), B -> main (wakeup preempts)
    CHECK(a.kernel().thread(2).status == ths::READY);  // preempted, never finished
    CHECK(a.kernel().thread(1).wakeup_count == 0);
    CHECK(!g_counters.any_unimpl());

    // Determinism: a second machine ends in the same state.
    Machine b(quiet_cfg());
    REQUIRE(b.load_elf(elf, "sleep.elf", &err));
    const RunResult rb = b.run(budget);
    CHECK(rb.cycles == ra.cycles);
    CHECK(b.state_hash() == a.state_hash());

    // Save between the two switches (main asleep, B running), load into a
    // fresh machine, finish both: identical output and hash.
    Machine c(quiet_cfg());
    REQUIRE(c.load_elf(elf, "sleep.elf", &err));
    RunBudget part;
    part.cycles = 1;
    while (c.kernel().current_thread() != 2) {
        const RunResult step = c.run(part);
        REQUIRE(step.reason == StopReason::BudgetCycles);
        REQUIRE(c.core().s.cycles < 1000);
    }
    CHECK(c.kernel().thread(1).status == ths::WAIT);
    CHECK(c.sio().captured() == "A");
    std::vector<u8> state;
    REQUIRE(c.save_state(state, &err));
    Machine d(quiet_cfg());
    REQUIRE(d.load_elf(elf, "sleep.elf", &err));
    REQUIRE_MESSAGE(d.load_state(state, &err), err);
    CHECK(d.kernel().current_thread() == 2);
    CHECK(d.kernel().thread(1).status == ths::WAIT);
    CHECK(d.state_hash() == c.state_hash());
    const RunResult rc = c.run(budget);
    const RunResult rd = d.run(budget);
    CHECK(rc.reason == StopReason::GuestExit);
    CHECK(rd.reason == StopReason::GuestExit);
    CHECK(c.sio().captured() == "ABC");
    CHECK(d.sio().captured() == "ABC");
    CHECK(rc.cycles == rd.cycles);
    CHECK(rc.cycles == ra.cycles);
    CHECK(c.state_hash() == d.state_hash());
    CHECK(c.state_hash() == a.state_hash());
}
