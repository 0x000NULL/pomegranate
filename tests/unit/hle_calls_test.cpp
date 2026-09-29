// HLE kernel, lane C: calling guest code from the kernel. Handler chains
// (order, cancel, AddIntcHandler2), the interrupt frame contract (EIE,
// EXL, kernel stack, resume at a pending branch, no nesting even after
// `ei`), Sony's
// kernel-handler override path (SetSyscall 0x12C + `syscall -8`), alarms,
// SetSyscall overrides, GetEntryAddress slot calls, the idle context, frame
// overflow and a save state taken inside a frame. Guest handlers are
// hand-assembled with support/mips_asm.h and written straight into RAM of a
// Machine; syscalls are either executed by guest code or invoked through
// KernelHook::on_syscall with the registers set by hand.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_dmac.h"
#include "ee/ee_regs.h"
#include "ee/hle_kernel/hle_kernel.h"
#include "ee/hle_kernel/hle_slots.h"
#include "machine/machine.h"
#include "sif/sif.h"
#include "support/mips_asm.h"

using namespace ps2;
using ps2::ee::EeDmac;
using ps2::ee::HleKernel;
using ps2::ee::Site;
namespace as = ps2::test::mips_asm;
namespace slot = ps2::ee::slot;

namespace {

constexpr u32 kMain = 0x00100000u;         // the "thread": a spin loop counting in $t7
constexpr u32 kCodeBase = 0x00101000u;     // handlers, 0x100 bytes apart
constexpr u32 kResults = 0x00110000u;      // [0] = count, [1 + i] = handler number of call i
constexpr u32 kScratch = 0x00120000u;
constexpr u32 kEenull = 0x00082000u;       // where Sony's alarm patch copies EENULL

constexpr u32 AT = 1, V0 = 2, V1 = 3, A0 = 4, A1 = 5, A2 = 6, T0 = 8, T1 = 9, T2 = 10, T3 = 11, T4 = 12, T5 = 13,
              T6 = 14, T7 = 15, S0 = 16, K0 = 26, GP = 28, SP = 29, RA = 31;

constexpr s32 hi16(u32 v) { return static_cast<s32>((v >> 16) & 0xFFFFu); }
constexpr s32 lo16(u32 v) { return static_cast<s32>(v & 0xFFFFu); }

/// lui/ori a 32-bit constant into `reg`.
void li32(std::vector<u32>& w, u32 reg, u32 v) {
    w.push_back(as::lui(reg, hi16(v)));
    w.push_back(as::ori(reg, reg, lo16(v)));
}

/// The thread: `loop: addiu t7, t7, 1; j loop; nop`.
std::vector<u32> spin_loop() { return {as::addiu(T7, T7, 1), as::j_(kMain), as::nop()}; }

/// A chain handler: appends `number` to the results, records a0/a1/a2,
/// Status, sp and gp in parallel arrays (+0x100, +0x200, ...), returns
/// `verdict` in $v0. `prefix` runs first (e.g. `ei`).
std::vector<u32> handler(u32 number, u32 verdict, std::vector<u32> prefix = {}) {
    std::vector<u32> w = std::move(prefix);
    li32(w, T0, kResults);
    w.push_back(as::lw(T1, T0, 0));
    w.push_back(as::sll(T2, T1, 2));
    w.push_back(as::addu(T2, T2, T0));
    w.push_back(as::addiu(T3, 0, static_cast<s32>(number)));
    w.push_back(as::sw(T3, T2, 4));
    w.push_back(as::sw(A0, T2, 0x104));
    w.push_back(as::sw(A1, T2, 0x204));
    w.push_back(as::sw(A2, T2, 0x304));
    w.push_back(as::mfc0(T4, ee::cop0::STATUS));
    w.push_back(as::sw(T4, T2, 0x404));
    w.push_back(as::sw(SP, T2, 0x504));
    w.push_back(as::sw(GP, T2, 0x604));
    w.push_back(as::addiu(T1, T1, 1));
    w.push_back(as::sw(T1, T0, 0));
    li32(w, V0, verdict);
    w.push_back(as::jr(RA));
    w.push_back(as::nop());
    return w;
}

MachineConfig quiet_cfg() {
    MachineConfig c;
    c.libc_fio_hook = false;
    return c;
}

struct Fx {
    Machine m;
    /// `intc_latency`: the INT0 recognition window. The frame-contract tests
    /// use 0 (a line is taken at the boundary where it is first seen); the
    /// window tests at the end of this file use the kernel's default.
    explicit Fx(Cycles intc_latency = 0) : m(quiet_cfg()) {
        g_counters.clear();
        m.kernel().set_intc_latency(intc_latency);
        m.bus().write<u32>(kResults, 0);
    }

    ee::EeCore& core() { return m.core(); }
    ee::EeState& s() { return m.core().s; }
    HleKernel& k() { return m.kernel(); }
    EeBus& bus() { return m.bus(); }

    /// SYSCALL with $v1 = n and the arguments in $a0..$a3/$t0, invoked
    /// through the hook directly. Returns $v0 as a signed 32-bit value.
    s32 sys(s32 n, u32 a0 = 0, u32 a1 = 0, u32 a2 = 0, u32 a3 = 0, u32 t0 = 0) {
        auto& st = s();
        st.gpr[mips::kV1].d[0] = static_cast<u64>(static_cast<s64>(n));
        st.gpr[mips::kA0].d[0] = a0;
        st.gpr[mips::kA1].d[0] = a1;
        st.gpr[mips::kA2].d[0] = a2;
        st.gpr[mips::kA3].d[0] = a3;
        st.gpr[mips::kT0].d[0] = t0;
        st.gpr[mips::kV0].d[0] = 0xDEADBEEFDEADBEEFull;
        REQUIRE(k().on_syscall(core()));
        return static_cast<s32>(st.gpr[mips::kV0].w[0]);
    }

    void put(u32 addr, const std::vector<u32>& words) {
        for (u32 w : words) {
            bus().write<u32>(addr, w);
            addr += 4;
        }
    }
    /// Installs `code` at the idx-th handler slot; returns its address.
    u32 install(unsigned idx, const std::vector<u32>& code) {
        const u32 addr = kCodeBase + idx * 0x100u;
        put(addr, code);
        return addr;
    }
    void start(u32 pc) {
        s().pc = pc;
        s().next_pc = pc + 4;
        s().branch_pending = false;
        s().in_delay_slot = false;
    }
    /// The thread program: spin loop at kMain, boot Status, a known sp/gp,
    /// and the kernel active (SetupThread with the same gp).
    void boot_thread(u32 gp = 0x00ABCD00u, u32 sp = 0x01FFFF00u) {
        put(kMain, spin_loop());
        start(kMain);
        s().gpr[GP].d[0] = gp;
        s().gpr[SP].d[0] = sp;
        sys(0x3C, gp, 0xFFFFFFFFu, 0x1000, 0, 0);  // SetupThread: hle_active
        s().gpr[GP].d[0] = gp;
        s().gpr[SP].d[0] = sp;
    }
    u32 rd(u32 addr) { return bus().read<u32>(addr); }
    void wr(u32 addr, u32 v) { bus().write<u32>(addr, v); }

    /// Steps single instructions until a frame has been opened and closed
    /// again (or `max` steps). Returns false on a stop or the limit.
    bool run_frames(u64 max = 4000) {
        bool seen = false;
        for (u64 i = 0; i < max; ++i) {
            if (k().frame_depth() > 0)
                seen = true;
            else if (seen)
                return true;
            if (core().run_steps(1) != ee::StopReason::StepLimit) return false;
        }
        return false;
    }
    /// Raises INTC `line` (enabling it first) and runs the chain to its end.
    bool deliver(unsigned line) {
        m.intc().enable(line);
        m.intc().raise(line);
        return run_frames();
    }

    std::vector<u32> results() {
        std::vector<u32> out;
        const u32 n = rd(kResults);
        for (u32 i = 0; i < n && i < 64; ++i) out.push_back(rd(kResults + 4 + 4 * i));
        return out;
    }
    u32 rec_a0(u32 i) { return rd(kResults + 0x104 + 4 * i); }
    u32 rec_a1(u32 i) { return rd(kResults + 0x204 + 4 * i); }
    u32 rec_a2(u32 i) { return rd(kResults + 0x304 + 4 * i); }
    u32 rec_status(u32 i) { return rd(kResults + 0x404 + 4 * i); }
    u32 rec_sp(u32 i) { return rd(kResults + 0x504 + 4 * i); }
    u32 rec_gp(u32 i) { return rd(kResults + 0x604 + 4 * i); }
    u32 status() { return s().cop0.r[ee::cop0::STATUS]; }
};

/// Runs `fn` with the log sink pointed at a temp file (fatal dumps are noisy).
template <class F>
void muted(F&& fn) {
    FILE* saved = g_log.sink();
    FILE* devnull = std::tmpfile();
    if (devnull) g_log.set_sink(devnull);
    fn();
    g_log.set_sink(saved);
    if (devnull) std::fclose(devnull);
}

constexpr unsigned T0_LINE = ee::intc::TIMER0;
constexpr unsigned T1_LINE = ee::intc::TIMER1;
constexpr u32 kNext = 0xFFFFFFFFu;  // next = -1: append

}  // namespace

// --- handler chains ---------------------------------------------------------------------------

TEST_CASE("HLE calls: chain order for next = -1 / 0 / id and removal matches intc_order") {
    Fx f;
    f.boot_thread();
    u32 h[5];
    for (u32 i = 1; i <= 4; ++i) h[i] = f.install(i, handler(i, 0));

    SUBCASE("push back") {
        CHECK(f.sys(0x10, T0_LINE, h[1], kNext) == 0);
        CHECK(f.sys(0x10, T0_LINE, h[2], kNext) == 1);
        CHECK(f.sys(0x10, T0_LINE, h[3], kNext) == 2);
        REQUIRE(f.deliver(T0_LINE));
        CHECK(f.results() == std::vector<u32>{1, 2, 3});
        // Every handler sees the cause; a second interrupt runs the chain again.
        for (u32 i = 0; i < 3; ++i) CHECK(f.rec_a0(i) == T0_LINE);
        REQUIRE(f.deliver(T0_LINE));
        CHECK(f.results() == std::vector<u32>{1, 2, 3, 1, 2, 3});
    }
    SUBCASE("push front") {
        f.sys(0x10, T0_LINE, h[1], 0);
        f.sys(0x10, T0_LINE, h[2], 0);
        f.sys(0x10, T0_LINE, h[3], 0);
        REQUIRE(f.deliver(T0_LINE));
        CHECK(f.results() == std::vector<u32>{3, 2, 1});
    }
    SUBCASE("mixed front back") {
        f.sys(0x10, T0_LINE, h[1], kNext);
        f.sys(0x10, T0_LINE, h[2], 0);
        f.sys(0x10, T0_LINE, h[3], kNext);
        f.sys(0x10, T0_LINE, h[4], 0);
        REQUIRE(f.deliver(T0_LINE));
        CHECK(f.results() == std::vector<u32>{4, 2, 1, 3});
    }
    SUBCASE("relative: next = id inserts before that handler") {
        f.sys(0x10, T0_LINE, h[1], kNext);
        const s32 id2 = f.sys(0x10, T0_LINE, h[2], kNext);
        f.sys(0x10, T0_LINE, h[3], kNext);
        CHECK(f.sys(0x10, T0_LINE, h[4], static_cast<u32>(id2)) == 3);
        REQUIRE(f.deliver(T0_LINE));
        CHECK(f.results() == std::vector<u32>{1, 4, 2, 3});
        // An unknown / wrong-cause id fails.
        CHECK(f.sys(0x10, T0_LINE, h[4], 77) == -1);
        CHECK(f.sys(0x10, T1_LINE, h[4], static_cast<u32>(id2)) == -1);
    }
    SUBCASE("remove") {
        f.sys(0x10, T0_LINE, h[1], kNext);
        const s32 id2 = f.sys(0x10, T0_LINE, h[2], kNext);
        f.sys(0x10, T0_LINE, h[3], kNext);
        CHECK(f.sys(0x11, T0_LINE, static_cast<u32>(id2)) == 0);
        CHECK(f.sys(0x11, T0_LINE, static_cast<u32>(id2)) == -1);
        REQUIRE(f.deliver(T0_LINE));
        CHECK(f.results() == std::vector<u32>{1, 3});
        // The freed id is reused and appended.
        CHECK(f.sys(0x10, T0_LINE, h[4], kNext) == id2);
        REQUIRE(f.deliver(T0_LINE));
        CHECK(f.results() == std::vector<u32>{1, 3, 1, 3, 4});
    }
    SUBCASE("Enable/DisableIntcHandler skip a handler without unlinking it") {
        f.sys(0x10, T0_LINE, h[1], kNext);
        const s32 id2 = f.sys(0x10, T0_LINE, h[2], kNext);
        f.sys(0x10, T0_LINE, h[3], kNext);
        CHECK(f.sys(0x5D, static_cast<u32>(id2)) == 0);
        CHECK(f.k().intc_handler(static_cast<unsigned>(id2)).enabled == 0);
        REQUIRE(f.deliver(T0_LINE));
        CHECK(f.results() == std::vector<u32>{1, 3});
        CHECK(f.sys(-0x5C, static_cast<u32>(id2)) == 0);
        REQUIRE(f.deliver(T0_LINE));
        CHECK(f.results() == std::vector<u32>{1, 3, 1, 2, 3});
    }
    CHECK(f.k().frame_depth() == 0);
    CHECK(f.status() == ee::cop0::STATUS_BOOT);
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("HLE calls: a negative handler verdict cancels the rest of the chain") {
    Fx f;
    f.boot_thread();
    SUBCASE("-1 cancels (intc_order 'cancel')") {
        f.sys(0x10, T0_LINE, f.install(1, handler(1, 0)), kNext);
        f.sys(0x10, T0_LINE, f.install(2, handler(2, 0xFFFFFFFFu)), kNext);
        f.sys(0x10, T0_LINE, f.install(3, handler(3, 0)), kNext);
        REQUIRE(f.deliver(T0_LINE));
        CHECK(f.results() == std::vector<u32>{1, 2});
        REQUIRE(f.deliver(T0_LINE));
        CHECK(f.results() == std::vector<u32>{1, 2, 1, 2});
    }
    SUBCASE("intc_order 'return value': 0x89ABCDEF ends the chain, 0x76543210 does not") {
        f.sys(0x10, T0_LINE, f.install(1, handler(1, 0x01234567u)), kNext);
        f.sys(0x10, T0_LINE, f.install(2, handler(2, 0x76543210u)), kNext);
        f.sys(0x10, T0_LINE, f.install(3, handler(3, 0x89ABCDEFu)), kNext);
        f.sys(0x10, T0_LINE, f.install(4, handler(4, 0xDEADBEEFu)), kNext);
        REQUIRE(f.deliver(T0_LINE));
        CHECK(f.results() == std::vector<u32>{1, 2, 3});
    }
    CHECK(f.k().frame_depth() == 0);
}

TEST_CASE("HLE calls: AddIntcHandler2 passes (cause, arg, 0); the plain form leaves a1 alone") {
    Fx f;
    f.boot_thread();
    f.s().gpr[A1].d[0] = 0x77;
    f.s().gpr[A2].d[0] = 0x88;
    f.sys(0x10, T0_LINE, f.install(1, handler(1, 0)), kNext);
    f.sys(0x10, T0_LINE, f.install(2, handler(2, 0)), kNext, 0x00123400u);
    CHECK(f.k().intc_handler(1).has_arg == 1);
    CHECK(f.k().intc_handler(1).arg == 0x00123400u);
    CHECK(f.k().intc_handler(0).has_arg == 0);
    // sys() clobbered a1/a2 with the syscall arguments; restore the thread's.
    f.s().gpr[A1].d[0] = 0x77;
    f.s().gpr[A2].d[0] = 0x88;
    REQUIRE(f.deliver(T0_LINE));
    CHECK(f.results() == std::vector<u32>{1, 2});
    CHECK(f.rec_a0(0) == T0_LINE);
    CHECK(f.rec_a1(0) == 0x77);
    CHECK(f.rec_a2(0) == 0x88);
    CHECK(f.rec_a0(1) == T0_LINE);
    CHECK(f.rec_a1(1) == 0x00123400u);
    CHECK(f.rec_a2(1) == 0);
    // The thread's registers came back with the context.
    CHECK(f.s().gpr[A1].d[0] == 0x77);
    CHECK(f.s().gpr[A2].d[0] == 0x88);
}

// --- interrupt frame contract ------------------------------------------------------------------

TEST_CASE("HLE calls: handlers enter with EIE clear and EXL set on the kernel stack; the pop restores Status and the context") {
    Fx f;
    f.boot_thread(0x00ABCD00u, 0x01FFFF00u);
    f.sys(0x10, T0_LINE, f.install(1, handler(1, 0)), kNext);
    f.s().gpr[T7].d[0] = 0;
    // Let the thread spin a little first.
    REQUIRE(f.core().run_steps(9) == ee::StopReason::StepLimit);
    CHECK(f.s().gpr[T7].d[0] == 3);
    REQUIRE(f.deliver(T0_LINE));
    REQUIRE(f.results() == std::vector<u32>{1});
    const u32 st = f.rec_status(0);
    CHECK((st & ee::cop0::status::EIE) == 0);
    CHECK((st & ee::cop0::status::IE) != 0);
    CHECK((st & ee::cop0::status::EXL) != 0);  // inside the kernel's exception
    CHECK(f.rec_sp(0) == HleKernel::kIntrStackTop);
    CHECK(f.rec_gp(0) == 0x00ABCD00u);
    // After the pop: Status exactly as before, sp/gp back, the thread resumes.
    CHECK(f.status() == ee::cop0::STATUS_BOOT);
    CHECK(f.s().gpr[SP].d[0] == 0x01FFFF00u);
    CHECK(f.s().gpr[GP].d[0] == 0x00ABCD00u);
    CHECK(f.k().frame_depth() == 0);
    const u64 t7 = f.s().gpr[T7].d[0];
    REQUIRE(f.core().run_steps(3) == ee::StopReason::StepLimit);
    CHECK(f.s().gpr[T7].d[0] == t7 + 1);
    CHECK(!f.m.intc().pending(T0_LINE));
    CHECK(g_counters.get(Cat::progress, fnv1a32("intc handler call")) == 1);
}

TEST_CASE("HLE calls: a handler runs with the gp it was registered with, whatever the interrupted code holds") {
    // Ratchet & Clank's VU0 streaming loop uses $gp as scratch with
    // interrupts on; its VIF1 DMAC handler addresses flags gp-relative.
    Fx f;
    f.boot_thread(0x00ABCD00u, 0x01FFFF00u);
    f.sys(0x12, 1, f.install(1, handler(1, 0)), kNext);  // AddDmacHandler(ch1) with gp 0x00ABCD00
    f.sys(0x10, T0_LINE, f.install(2, handler(2, 0)), kNext);
    f.s().gpr[GP].d[0] = 0xFF;  // the interrupted code's scratch value
    REQUIRE(f.deliver(T0_LINE));
    CHECK(f.results() == std::vector<u32>{2});
    CHECK(f.rec_gp(0) == 0x00ABCD00u);
    CHECK(f.s().gpr[GP].d[0] == 0xFFu);  // restored by the pop
    CHECK(f.k().dmac_handler(0).gp == 0x00ABCD00u);
}

TEST_CASE("HLE calls: an interrupt delivered while a branch is pending resumes at the branch") {
    Fx f;
    f.boot_thread();
    // addiu t5,0,1; beq zero,zero,+2 (taken -> kMain+16); addiu t6,t6,1 (slot);
    // addiu t6,t6,100 (skipped); target: addiu t5,t5,1; self: j self; nop
    f.put(kMain, {as::addiu(T5, 0, 1), as::beq(0, 0, 2), as::addiu(T6, T6, 1), as::addiu(T6, T6, 100),
                  as::addiu(T5, T5, 1), as::j_(kMain + 20), as::nop()});
    f.start(kMain);
    f.s().gpr[T5].d[0] = 0;
    f.s().gpr[T6].d[0] = 0;
    f.sys(0x10, T0_LINE, f.install(1, handler(1, 0)), kNext);
    REQUIRE(f.core().run_steps(2) == ee::StopReason::StepLimit);  // addiu; beq (slot not yet run)
    REQUIRE(f.s().branch_pending);
    REQUIRE(f.s().pc == kMain + 8);
    f.m.intc().enable(T0_LINE);
    f.m.intc().raise(T0_LINE);
    // The next step delivers the interrupt: the frame's resume pc is the branch, not its slot.
    REQUIRE(f.core().run_steps(1) == ee::StopReason::StepLimit);
    REQUIRE(f.k().frame_depth() == 1);
    CHECK(f.k().frame(0).saved.pc == kMain + 4);
    CHECK(f.k().frame(0).has_saved == 1);
    CHECK_FALSE(f.s().branch_pending);
    CHECK(f.s().gpr[T6].d[0] == 0);  // the slot did not run before the handler
    REQUIRE(f.run_frames());
    CHECK(f.results() == std::vector<u32>{1});
    // Resumed at the branch: it re-executes, then its slot, then the target.
    CHECK(f.s().pc == kMain + 4);
    CHECK_FALSE(f.s().branch_pending);
    REQUIRE(f.core().run_steps(3) == ee::StopReason::StepLimit);
    CHECK(f.s().gpr[T6].d[0] == 1);
    CHECK(f.s().gpr[T5].d[0] == 2);
    CHECK(f.s().pc == kMain + 20);
}

TEST_CASE("HLE calls: a second line never nests inside a handler; it is taken after the pop") {
    Fx f;
    f.boot_thread();
    SUBCASE("ExitHandler-style `ei` inside the first handler sets EIE, but EXL holds the second line") {
        // Grand Theft Auto III's VIF1 DMAC handler shape: `sync; ei` early,
        // then more work. On the console EXL stays set until the kernel's
        // ERET, so nothing nests (DECISIONS #37 superseded, M8 lane L4).
        f.sys(0x10, T0_LINE, f.install(1, handler(1, 0, {as::ei(), as::nop(), as::nop()})), kNext);
        f.sys(0x10, T1_LINE, f.install(2, handler(2, 0)), kNext);
        f.m.intc().enable(T0_LINE);
        f.m.intc().enable(T1_LINE);
        f.m.intc().raise(T0_LINE);
        f.m.intc().raise(T1_LINE);
        unsigned max_depth = 0;
        for (unsigned i = 0; i < 400 && (f.results().size() < 2 || f.k().frame_depth() > 0); ++i) {
            REQUIRE(f.core().run_steps(1) == ee::StopReason::StepLimit);
            if (f.k().frame_depth() > max_depth) max_depth = f.k().frame_depth();
        }
        CHECK(max_depth == 1);
        CHECK(f.results() == std::vector<u32>{1, 2});  // TIMER1 waited for TIMER0's frame to pop
        CHECK(f.rec_sp(0) == HleKernel::kIntrStackTop);
        CHECK(f.rec_sp(1) == HleKernel::kIntrStackTop);
        CHECK((f.rec_status(0) & ee::cop0::status::EIE) != 0);  // after its `ei`
        CHECK((f.rec_status(0) & ee::cop0::status::EXL) != 0);  // still inside the exception
        CHECK((f.rec_status(1) & ee::cop0::status::EIE) == 0);
        CHECK((f.rec_status(1) & ee::cop0::status::EXL) != 0);
    }
    SUBCASE("without `ei` the second line waits for the pop: one frame per line") {
        f.sys(0x10, T0_LINE, f.install(1, handler(1, 0)), kNext);
        f.sys(0x10, T1_LINE, f.install(2, handler(2, 0)), kNext);
        f.m.intc().enable(T0_LINE);
        f.m.intc().enable(T1_LINE);
        f.m.intc().raise(T0_LINE);
        f.m.intc().raise(T1_LINE);
        unsigned max_depth = 0;
        for (unsigned i = 0; i < 400 && (f.results().size() < 2 || f.k().frame_depth() > 0); ++i) {
            REQUIRE(f.core().run_steps(1) == ee::StopReason::StepLimit);
            if (f.k().frame_depth() > max_depth) max_depth = f.k().frame_depth();
        }
        CHECK(max_depth == 1);
        CHECK(f.results() == std::vector<u32>{1, 2});  // lowest line first
        CHECK(f.rec_sp(0) == HleKernel::kIntrStackTop);
        CHECK(f.rec_sp(1) == HleKernel::kIntrStackTop);
    }
    CHECK(f.k().frame_depth() == 0);
    CHECK(f.status() == ee::cop0::STATUS_BOOT);
    CHECK(!f.m.intc().pending(T0_LINE));
    CHECK(!f.m.intc().pending(T1_LINE));
}

TEST_CASE("HLE calls: ResumeIntrDispatch from inside a handler ends the frame") {
    Fx f;
    f.boot_thread();
    // Handler: record 1, then `syscall 5`; the instructions after it never run.
    std::vector<u32> code = handler(1, 0);
    code.pop_back();  // nop
    code.pop_back();  // jr ra
    code.push_back(as::addiu(V1, 0, 5));
    code.push_back(as::syscall());
    li32(code, T0, kScratch);
    code.push_back(as::addiu(T3, 0, 0x0BAD));
    code.push_back(as::sw(T3, T0, 0));
    code.push_back(as::jr(RA));
    code.push_back(as::nop());
    f.sys(0x10, T0_LINE, f.install(1, code), kNext);
    f.wr(kScratch, 0);
    REQUIRE(f.deliver(T0_LINE));
    CHECK(f.results() == std::vector<u32>{1});
    CHECK(f.rd(kScratch) == 0);
    CHECK(f.k().frame_depth() == 0);
    CHECK(f.status() == ee::cop0::STATUS_BOOT);
    const bool in_loop = f.s().pc == kMain || f.s().pc == kMain + 4 || f.s().pc == kMain + 8;
    CHECK(in_loop);
    // Outside a frame it is a harmless no-op returning 0.
    CHECK(f.sys(0x05) == 0);
    CHECK(f.sys(-0x08) == 0);
}

TEST_CASE("HLE calls: on_interrupt owns only INTC lines and only once the kernel is active") {
    Fx f;
    f.put(kMain, spin_loop());
    f.start(kMain);
    f.m.intc().enable(T0_LINE);
    f.m.intc().raise(T0_LINE);
    CHECK_FALSE(f.k().hle_active());
    CHECK_FALSE(f.k().on_interrupt(f.core()));  // freestanding program: the real vector
    CHECK(f.m.intc().pending(T0_LINE));
    f.sys(0x3C, 0, 0xFFFFFFFFu, 0x1000, 0, 0);
    CHECK(f.k().hle_active());
    // Active, nothing registered: acknowledged and dropped, no frame.
    CHECK(f.k().on_interrupt(f.core()));
    CHECK_FALSE(f.m.intc().pending(T0_LINE));
    CHECK(f.k().frame_depth() == 0);
    // Only IP7 pending: not ours.
    f.s().cop0.r[ee::cop0::CAUSE] |= ee::cop0::cause::IP7;
    CHECK_FALSE(f.k().on_interrupt(f.core()));
    // A masked line is not touched.
    f.m.intc().disable(T0_LINE);
    f.m.intc().raise(T0_LINE);
    CHECK_FALSE(f.k().on_interrupt(f.core()));
    CHECK(f.m.intc().pending(T0_LINE));
}

// --- Sony's kernel-handler override (SetSyscall 0x12C + syscall -8) -----------------------------

TEST_CASE("HLE calls: kernel handler override for INTC 12 with an EENULL-style callback and syscall -8") {
    Fx f;
    f.boot_thread(0x00ABCD00u, 0x01FFFF00u);
    // Intc12Handler replica (ps2sdk srcfile alarm.c + dispatch.s
    // InvokeUserModeCallback): save ra/sp, EPC = EENULL, v1 = callback,
    // a0..a2 = (7, 8, 9), Status |= EXL|KSU(user), eret. ResumeIntrDispatch
    // returns to the instruction after the eret; then ExitHandler + jr ra.
    const u32 cb = kCodeBase + 0x200;
    const u32 resume = kCodeBase + 0x300;
    const u32 handler12 = kCodeBase + 0x100;
    std::vector<u32> h12;
    h12.push_back(as::addu(S0, RA, 0));  // the kernel's return slot, kept across the callback
    li32(h12, T0, kScratch);
    const size_t ra_patch = h12.size();  // dispatch_ra = the instruction after eret (patched below)
    li32(h12, T5, 0);
    h12.push_back(as::sw(T5, T0, 0));
    h12.push_back(as::sw(SP, T0, 8));
    li32(h12, T1, kEenull);
    h12.push_back(as::mtc0(T1, ee::cop0::EPC));
    li32(h12, V1, cb);
    h12.push_back(as::addiu(A0, 0, 7));
    h12.push_back(as::addiu(A1, 0, 8));
    h12.push_back(as::addiu(A2, 0, 9));
    h12.push_back(as::mfc0(T2, ee::cop0::STATUS));
    h12.push_back(as::ori(T2, T2, 0x12));
    h12.push_back(as::mtc0(T2, ee::cop0::STATUS));
    h12.push_back(as::eret());
    // ResumeIntrDispatch lands here (dispatch_ra).
    const u32 after_eret = handler12 + static_cast<u32>(h12.size()) * 4u;
    h12[ra_patch] = as::lui(T5, hi16(after_eret));
    h12[ra_patch + 1] = as::ori(T5, T5, lo16(after_eret));
    li32(h12, T0, kScratch);
    h12.push_back(as::addiu(T3, 0, 0x55));
    h12.push_back(as::sw(T3, T0, 0x10));
    h12.push_back(as::sync());
    h12.push_back(as::ei());
    h12.push_back(as::addu(RA, S0, 0));
    h12.push_back(as::jr(RA));
    h12.push_back(as::nop());
    REQUIRE(f.install(1, h12) == handler12);
    // EENULL (eenull.s): lui sp,8; jalr v1; addiu sp,sp,0x1fc0; addiu v1,zero,-8; syscall
    f.put(kEenull, {as::lui(SP, 8), as::jalr(RA, V1), as::addiu(SP, SP, 0x1FC0), as::addiu(V1, 0, -8), as::syscall()});
    // The user-mode callback records its arguments, sp and Status.
    std::vector<u32> cbc;
    li32(cbc, T0, kScratch);
    cbc.push_back(as::sw(A0, T0, 0x20));
    cbc.push_back(as::sw(A1, T0, 0x24));
    cbc.push_back(as::sw(A2, T0, 0x28));
    cbc.push_back(as::sw(SP, T0, 0x2C));
    cbc.push_back(as::mfc0(T4, ee::cop0::STATUS));
    cbc.push_back(as::sw(T4, T0, 0x30));
    cbc.push_back(as::jr(RA));
    cbc.push_back(as::nop());
    f.put(cb, cbc);
    // ResumeIntrDispatch (dispatch.s): Status &= 0xFFE4, restore ra/sp, jr ra.
    std::vector<u32> res;
    res.push_back(as::mfc0(AT, ee::cop0::STATUS));
    res.push_back(as::addiu(K0, 0, -0x1C));  // 0xFFFFFFE4
    res.push_back(as::and_(AT, AT, K0));
    res.push_back(as::mtc0(AT, ee::cop0::STATUS));
    li32(res, T0, kScratch);
    res.push_back(as::lw(RA, T0, 0));
    res.push_back(as::lw(SP, T0, 8));
    res.push_back(as::jr(RA));
    res.push_back(as::nop());
    f.put(resume, res);
    for (u32 i = 0; i < 0x40; i += 4) f.wr(kScratch + i, 0);

    CHECK(f.sys(0x74, 0x12C, handler12) == 0);
    CHECK(f.sys(0x74, 0x08, resume) == 0);
    CHECK(f.k().kernel_intc_override(12) == handler12);
    CHECK(f.k().syscall_override(8) == resume);
    CHECK(f.m.intc().enabled(ee::intc::TIMER3));  // the kernel keeps INTC 12 unmasked for alarms
    f.s().gpr[SP].d[0] = 0x01FFFF00u;
    f.m.intc().raise(ee::intc::TIMER3);
    REQUIRE(f.run_frames());
    CHECK(f.rd(kScratch + 0x20) == 7);
    CHECK(f.rd(kScratch + 0x24) == 8);
    CHECK(f.rd(kScratch + 0x28) == 9);
    CHECK(f.rd(kScratch + 0x2C) == HleKernel::kAlarmStackTop);
    const u32 cb_status = f.rd(kScratch + 0x30);
    CHECK((cb_status & ee::cop0::status::EIE) == 0);
    CHECK((cb_status & ee::cop0::status::EXL) == 0);
    CHECK((cb_status & ee::cop0::status::KSU_MASK) == ee::cop0::status::KSU_USER);
    CHECK(f.rd(kScratch + 0x10) == 0x55);  // back in the kernel handler after syscall -8
    // The abandoned override frame was discarded; the thread is back.
    CHECK(f.k().frame_depth() == 0);
    CHECK(f.status() == ee::cop0::STATUS_BOOT);
    CHECK(f.s().gpr[SP].d[0] == 0x01FFFF00u);
    CHECK(f.s().gpr[GP].d[0] == 0x00ABCD00u);
    const u64 t7 = f.s().gpr[T7].d[0];
    REQUIRE(f.core().run_steps(3) == ee::StopReason::StepLimit);
    CHECK(f.s().gpr[T7].d[0] == t7 + 1);
    CHECK(g_counters.get(Cat::progress, fnv1a32("kernel intc handler")) == 1);
    CHECK(!g_counters.any_unimpl());
}

// --- alarms ----------------------------------------------------------------------------------------

namespace {
/// Alarm callback: records (a0, a1, a2, sp, gp, Status) at kScratch and
/// bumps the count at kScratch + 0x18.
std::vector<u32> alarm_callback() {
    std::vector<u32> w;
    li32(w, T0, kScratch);
    w.push_back(as::sw(A0, T0, 0));
    w.push_back(as::sw(A1, T0, 4));
    w.push_back(as::sw(A2, T0, 8));
    w.push_back(as::sw(SP, T0, 0xC));
    w.push_back(as::sw(GP, T0, 0x10));
    w.push_back(as::mfc0(T4, ee::cop0::STATUS));
    w.push_back(as::sw(T4, T0, 0x14));
    w.push_back(as::lw(T5, T0, 0x18));
    w.push_back(as::addiu(T5, T5, 1));
    w.push_back(as::sw(T5, T0, 0x18));
    w.push_back(as::jr(RA));
    w.push_back(as::nop());
    return w;
}
}  // namespace

TEST_CASE("HLE calls: SetAlarm fires on the HBLANK grid with (id, target, common) on the dispatcher stack") {
    Fx f;
    f.boot_thread(0x00ABCD00u, 0x01FFFF00u);
    const u32 cb = f.install(1, alarm_callback());
    for (u32 i = 0; i < 0x20; i += 4) f.wr(kScratch + i, 0);
    const s64 now_tick = f.m.timers().ticks_at(3, f.s().cycles);
    const s32 id = f.sys(0xFC, 3, cb, 0x00C0FFEEu);
    REQUIRE(id == 0);
    CHECK(f.k().alarm(0).used == 1);
    CHECK(f.k().alarm(0).target_tick == now_tick + 3);
    CHECK(f.k().alarm(0).gp == 0x00ABCD00u);
    // A second alarm, released before it fires; releasing twice fails.
    const s32 id2 = f.sys(-0xFD, 50, cb, 1);
    REQUIRE(id2 == 1);
    CHECK(f.sys(0xFE, static_cast<u32>(id2)) == id2);
    CHECK(f.sys(-0xFF, static_cast<u32>(id2)) == -1);
    CHECK(f.k().alarm(1).used == 0);
    f.s().gpr[GP].d[0] = 0x00ABCD00u;
    f.s().gpr[SP].d[0] = 0x01FFFF00u;

    SUBCASE("delivered while the thread runs with interrupts enabled") {
        RunBudget b;
        b.cycles = 200'000;
        const RunResult r = f.m.run(b);
        CHECK(r.reason == StopReason::BudgetCycles);
        CHECK(f.rd(kScratch + 0x18) == 1);
        CHECK(f.rd(kScratch + 0) == 0);                                   // id
        CHECK(f.rd(kScratch + 4) == static_cast<u32>((now_tick + 3) & 0xFFFF));  // target (T3_COUNT + time)
        CHECK(f.rd(kScratch + 8) == 0x00C0FFEEu);                         // common
        CHECK(f.rd(kScratch + 0xC) == HleKernel::kAlarmStackTop);
        CHECK(f.rd(kScratch + 0x10) == 0x00ABCD00u);
        CHECK((f.rd(kScratch + 0x14) & ee::cop0::status::EIE) == 0);
        // Back in the thread with its context; the fired alarm is gone.
        CHECK(f.k().frame_depth() == 0);
        CHECK(f.status() == ee::cop0::STATUS_BOOT);
        CHECK(f.s().gpr[SP].d[0] == 0x01FFFF00u);
        CHECK(f.s().gpr[GP].d[0] == 0x00ABCD00u);
        CHECK(f.s().gpr[T7].d[0] > 1000);
        CHECK(f.sys(0xFE, 0) == -1);
        CHECK(f.k().alarm(0).used == 0);
        CHECK(g_counters.get(Cat::progress, fnv1a32("alarm callback")) == 1);
        // The id is free again.
        CHECK(f.sys(0xFC, 1000, cb, 0) == 0);
    }
    SUBCASE("held back while interrupts are disabled, delivered after they come back") {
        f.s().cop0.r[ee::cop0::STATUS] &= ~ee::cop0::status::EIE;
        RunBudget b;
        b.cycles = 200'000;
        f.m.run(b);
        CHECK(f.rd(kScratch + 0x18) == 0);
        CHECK(f.k().alarm(0).used == 1);
        f.s().cop0.r[ee::cop0::STATUS] |= ee::cop0::status::EIE;
        f.s().irq_recheck = true;
        f.m.run(b);
        CHECK(f.rd(kScratch + 0x18) == 1);
        CHECK(f.k().alarm(0).used == 0);
        CHECK(f.k().frame_depth() == 0);
    }
    SUBCASE("wakes the idle EE and parks it again afterwards") {
        f.k().go_idle(f.core(), Site::BetweenInstructions);
        REQUIRE(f.s().idle);
        RunBudget b;
        b.cycles = 200'000;
        const RunResult r = f.m.run(b);
        CHECK(r.reason == StopReason::BudgetCycles);
        CHECK(f.rd(kScratch + 0x18) == 1);
        CHECK(f.rd(kScratch + 0xC) == HleKernel::kAlarmStackTop);
        CHECK(f.s().idle);
        CHECK(f.k().frame_depth() == 0);
        CHECK(f.k().current_thread() == 0);
        CHECK(r.idle_cycles > 0);
        CHECK(r.idle_cycles < 200'000);  // the callback's instructions were not idle time
    }
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("HLE calls: the alarm table is bounded and the internal numbers alias the public ones") {
    Fx f;
    f.boot_thread();
    const u32 cb = f.install(1, alarm_callback());
    for (u32 i = 0; i < HleKernel::kMaxAlarms; ++i) CHECK(f.sys(i % 2 ? 0x18 : 0xFC, 100, cb, i) == static_cast<s32>(i));
    CHECK(f.sys(-0x1E, 100, cb, 0) == -1);
    CHECK(f.sys(0x19, 5) == 5);
    CHECK(f.sys(-0x1F, 5) == -1);
    CHECK(f.sys(0xFE, 64) == -1);
    CHECK(f.sys(0xFC, 100, cb, 0) == 5);
}

// --- SetSyscall overrides, GetEntryAddress ---------------------------------------------------------

TEST_CASE("HLE calls: a SetSyscall override runs in the caller's context and preserves $ra and $s0") {
    Fx f;
    f.boot_thread();
    // Override MachineType (0x7E) with a guest function returning 0x1234
    // that records the $ra it was entered with.
    std::vector<u32> ov;
    li32(ov, T0, kScratch);
    ov.push_back(as::sw(RA, T0, 0));
    ov.push_back(as::addiu(V0, 0, 0x1234));
    ov.push_back(as::jr(RA));
    ov.push_back(as::nop());
    const u32 fn = f.install(1, ov);
    CHECK(f.sys(0x74, 0x7E, fn) == 0);
    CHECK(f.k().syscall_override(0x7E) == fn);

    SUBCASE("through a SYSCALL instruction") {
        // main: li v1,0x7E; syscall; sw v0,4(t1); j self
        std::vector<u32> prog = {as::addiu(V1, 0, 0x7E), as::syscall()};
        li32(prog, T1, kScratch);
        prog.push_back(as::sw(V0, T1, 4));
        prog.push_back(as::j_(kMain + 20));
        prog.push_back(as::nop());
        f.put(kMain, prog);
        f.start(kMain);
        f.s().gpr[S0].d[0] = 0x55;
        f.s().gpr[RA].d[0] = 0x12345670u;
        f.wr(kScratch, 0);
        f.wr(kScratch + 4, 0);
        REQUIRE(f.core().run_steps(12) == ee::StopReason::StepLimit);
        CHECK(f.rd(kScratch) == slot::addr(slot::kSyscallReturn));
        CHECK(f.rd(kScratch + 4) == 0x1234);
        CHECK(f.s().gpr[RA].d[0] == 0x12345670u);
        CHECK(f.s().gpr[S0].d[0] == 0x55);
        CHECK(f.s().gpr[V0].w[0] == 0x1234);
        CHECK(f.k().frame_depth() == 0);
        CHECK(f.s().pc == kMain + 20);
    }
    SUBCASE("through the GetEntryAddress slot of the overridden number") {
        // main: t0 = GetEntryAddress(0x7E) (HLE); jalr t0; sw v0,4(t1); j self
        std::vector<u32> prog = {as::addiu(V1, 0, 0x5B), as::addiu(A0, 0, 0x7E), as::syscall(), as::addu(T0, V0, 0),
                                 as::jalr(RA, T0), as::nop()};
        li32(prog, T1, kScratch);
        prog.push_back(as::sw(V0, T1, 4));
        prog.push_back(as::j_(kMain + 36));
        prog.push_back(as::nop());
        f.put(kMain, prog);
        f.start(kMain);
        f.s().gpr[S0].d[0] = 0x66;
        f.wr(kScratch + 4, 0);
        REQUIRE(f.core().run_steps(17) == ee::StopReason::StepLimit);
        CHECK(f.rd(kScratch + 4) == 0x1234);
        CHECK(f.s().gpr[S0].d[0] == 0x66);
        CHECK(f.s().gpr[RA].d[0] == kMain + 24);  // jalr's link, restored on return
        CHECK(f.k().frame_depth() == 0);
        CHECK(f.s().pc == kMain + 36);
    }
    // SetSyscall(n, 0) puts the HLE implementation back.
    CHECK(f.sys(0x74, 0x7E, 0) == 0);
    CHECK(f.k().syscall_override(0x7E) == 0);
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("HLE calls: GetEntryAddress hands out trampoline slots that run the syscall and return through $ra") {
    Fx f;
    f.boot_thread();
    CHECK(static_cast<u32>(f.sys(0x5B, 0x7F)) == slot::addr(0x7F));
    CHECK(static_cast<u32>(f.sys(0x5B, 0)) == slot::addr(0));
    CHECK(static_cast<u32>(f.sys(0x5B, 0xEF)) == slot::addr(0xEF));
    CHECK(f.sys(0x5B, 0xF0) == 0);
    CHECK(f.sys(0x5B, 0xFFFFFFFFu) == 0);
    // main: v0 = GetEntryAddress(0x7F); jalr v0 -> GetMemorySize; sw v0; j self
    std::vector<u32> prog = {as::addiu(V1, 0, 0x5B), as::addiu(A0, 0, 0x7F), as::syscall(), as::addu(T0, V0, 0),
                             as::jalr(RA, T0), as::nop()};
    li32(prog, T1, kScratch);
    prog.push_back(as::sw(V0, T1, 0));
    prog.push_back(as::j_(kMain + 36));
    prog.push_back(as::nop());
    f.put(kMain, prog);
    f.start(kMain);
    f.wr(kScratch, 0);
    REQUIRE(f.core().run_steps(14) == ee::StopReason::StepLimit);
    CHECK(f.rd(kScratch) == 0x02000000u);
    CHECK(f.s().gpr[RA].d[0] == kMain + 24);
    CHECK(f.s().pc == kMain + 36);
    CHECK(f.k().frame_depth() == 0);
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("HLE calls: SetSyscall routes by magnitude, to the kernel INTC table, or is counted as a stub") {
    Fx f;
    CHECK(f.sys(0x74, static_cast<u32>(-0xFD), 0x00100400) == 0);  // kernel stubs negate the i-variants
    CHECK(f.k().syscall_override(0xFD) == 0x00100400u);
    CHECK(f.sys(0x74, 0x125, 0x00100500) == 0);
    CHECK(f.k().kernel_intc_override(5) == 0x00100500u);
    CHECK(f.k().syscall_override(0x25) == 0);
    const u64 stubs = g_counters.total(Cat::stub);
    CHECK(f.sys(0x74, 0x200, 0x00100600) == 0);
    CHECK(g_counters.total(Cat::stub) == stubs + 1);
    // SetVSyncFlag records both pointers.
    CHECK(f.sys(0x73, kScratch, kScratch + 0x10) == 0);
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("HLE calls: _EnableIntc/_DisableIntc and the DMAC twins report whether the mask bit changed") {
    Fx f;
    CHECK(f.sys(0x14, T1_LINE) == 1);
    CHECK(f.sys(0x14, T1_LINE) == 0);
    CHECK(f.m.intc().enabled(T1_LINE));
    CHECK(f.sys(-0x1B, T1_LINE) == 1);
    CHECK(f.sys(0x15, T1_LINE) == 0);
    CHECK(!f.m.intc().enabled(T1_LINE));
    CHECK(f.sys(-0x1A, T1_LINE) == 1);
    // _EnableDmac/_DisableDmac now toggle a real D_STAT CIM bit.
    const u32 cim2 = 1u << (16 + 2);
    CHECK(f.sys(0x16, 2) == 1);
    CHECK((f.m.dmac().stat() & cim2) != 0);
    CHECK(f.sys(-0x1C, 2) == 0);
    CHECK(f.sys(0x17, 2) == 1);
    CHECK((f.m.dmac().stat() & cim2) == 0);
    CHECK(f.sys(-0x1D, 2) == 0);
    CHECK(!g_counters.any_unimpl());
}

// --- DMAC chains --------------------------------------------------------------------------------------

TEST_CASE("HLE calls: start_dmac_chain walks the DMAC table with the same rules") {
    Fx f;
    f.boot_thread();
    CHECK(f.sys(0x12, 2, f.install(1, handler(1, 0)), kNext) == 0);
    CHECK(f.sys(0x12, 2, f.install(2, handler(2, 0)), 0, 0x00123400u) == 1);
    CHECK(f.sys(0x12, 2, f.install(3, handler(3, 0xFFFFFFFFu)), kNext) == 2);
    CHECK(f.sys(0x12, 2, f.install(4, handler(4, 0)), kNext) == 3);
    CHECK(f.sys(0x5F, 3) == 0);  // DisableDmacHandler(3)
    CHECK(f.k().dmac_handler(3).enabled == 0);
    CHECK_FALSE(f.k().start_dmac_chain(f.core(), 5, Site::BetweenInstructions));
    CHECK_FALSE(f.k().start_dmac_chain(f.core(), 16, Site::BetweenInstructions));
    REQUIRE(f.k().start_dmac_chain(f.core(), 2, Site::BetweenInstructions));
    REQUIRE(f.k().frame_depth() == 1);
    CHECK(f.k().frame(0).kind == HleKernel::FrameKind::DmacChain);
    REQUIRE(f.run_frames());
    CHECK(f.results() == std::vector<u32>{2, 1, 3});  // prepended 2, then 1, 3 cancels, 4 disabled anyway
    CHECK(f.rec_a0(0) == 2);
    CHECK(f.rec_a1(0) == 0x00123400u);
    CHECK(f.sys(0x13, 2, 1) == 0);
    CHECK(f.sys(0x13, 2, 1) == -1);
    CHECK(f.k().dmac_chain_head(2) == 0);
    CHECK(f.k().frame_depth() == 0);
}

// --- SIF0 -> ch5 -> DMAC interrupt delivery (real hardware, lane S) ------------------------------------

TEST_CASE("HLE calls: SIF0 lands in EE RAM, raises CIS5, and on_interrupt runs the ch5 handler chain") {
    Fx f;
    f.boot_thread();
    const u32 h = f.install(1, handler(7, 0));
    CHECK(f.sys(0x12, EeDmac::kChSif0, h, kNext) == 0);  // AddDmacHandler(ch5, h, append)
    CHECK(f.sys(0x16, EeDmac::kChSif0) == 1);            // _EnableDmac(ch5): CIM5 newly set
    CHECK(f.sys(0x78) == 0);                             // SifSetDChain: ch5 CHCR = 0x184
    CHECK(f.m.dmac().chcr(EeDmac::kChSif0) == 0x184u);

    // The fake IOP side (DECISIONS.md M3 f): raw bytes at IOP RAM offset 0,
    // queued directly through Sif::iop_set_dma with the EE tag's IRQ bit
    // (INT_O) set.
    u8 payload[16];
    for (unsigned i = 0; i < 16; ++i) payload[i] = static_cast<u8>(0x10 + i);
    std::memcpy(f.m.iop_mem().ram, payload, sizeof payload);
    sif::Transfer t;
    t.src = 0;
    t.dest = kScratch;
    t.bytes = 16;
    t.attr = sif::kAttrIntO;
    CHECK(f.m.sif_hw().iop_set_dma(&t, 1) == 1);
    CHECK(f.m.sif_hw().iop_dma_stat(1) == 0);  // moving: at the head

    // A save state mid-transfer (the DmaStep event is pending, nothing has
    // landed yet) reloads to the same hash and finishes identically.
    std::vector<u8> blob;
    std::string err;
    REQUIRE_MESSAGE(f.m.save_state(blob, &err), err);
    Fx g;
    REQUIRE_MESSAGE(g.m.load_state(blob, &err), err);
    CHECK(g.m.state_hash() == f.m.state_hash());

    RunBudget b;
    b.cycles = 10'000;
    CHECK(f.m.run(b).reason == StopReason::BudgetCycles);
    CHECK(g.m.run(b).reason == StopReason::BudgetCycles);
    CHECK(g.m.state_hash() == f.m.state_hash());

    // Data landed, the id is done, the handler ran, and ch5 stopped.
    u8 landed[16];
    for (unsigned i = 0; i < 16; ++i) landed[i] = f.m.bus().read<u8>(kScratch + i);
    CHECK(std::memcmp(landed, payload, sizeof payload) == 0);
    CHECK(f.m.sif_hw().iop_dma_stat(1) == -1);
    CHECK(f.results() == std::vector<u32>{7});
    CHECK((f.m.dmac().chcr(EeDmac::kChSif0) & ee::dmac::chcr::STR) == 0);  // stopped until re-armed
    CHECK(f.k().frame_depth() == 0);
    CHECK(!g_counters.any_unimpl());

    // Re-arming with SifSetDChain (what the guest handler does via
    // isceSifSetDChain) sets STR again.
    CHECK(f.sys(0x78) == 0);
    CHECK(f.m.dmac().chcr(EeDmac::kChSif0) == 0x184u);
}

TEST_CASE("HLE calls: SifSetDma copies EE -> IOP RAM, notifies the IopSink after the delay, and SifDmaStat transitions") {
    Fx f;
    f.boot_thread();
    struct Seen {
        int calls = 0;
        u32 dest = 0;
        u32 bytes = 0;
    } seen;
    f.m.sif_hw().set_iop_sink(sif::IopSink{&seen, [](void* self, const sif::Transfer& t) {
                                   auto* s = static_cast<Seen*>(self);
                                   ++s->calls;
                                   s->dest = t.dest;
                                   s->bytes = t.bytes;
                               }});
    // A guest SifDmaTransfer_t {src, dest, size, attr} at kScratch.
    const u32 kPayload = kScratch + 0x100;
    const u32 kIopDest = 0x1000;
    for (unsigned i = 0; i < 20; ++i) f.bus().write<u8>(kPayload + i, static_cast<u8>(0x30 + i));
    f.wr(kScratch, kPayload);
    f.wr(kScratch + 4, kIopDest);
    f.wr(kScratch + 8, 20);  // rounds up to 32 bytes
    f.wr(kScratch + 12, sif::kAttrIntO);

    const s32 id = f.sys(0x77, kScratch, 1);  // SifSetDma(list, 1)
    CHECK(id > 0);
    CHECK(f.sys(0x76, static_cast<u32>(id)) == id);  // SifDmaStat: still in flight

    RunBudget b;
    b.cycles = 10'000;
    CHECK(f.m.run(b).reason == StopReason::BudgetCycles);

    CHECK(seen.calls == 1);
    CHECK(seen.dest == kIopDest);
    CHECK(seen.bytes == 32);
    CHECK(f.sys(0x76, static_cast<u32>(id)) == -1);
    CHECK(f.sys(-0x76, static_cast<u32>(id)) == -1);
    for (unsigned i = 0; i < 20; ++i) CHECK(f.m.iop_mem().ram[kIopDest + i] == static_cast<u8>(0x30 + i));
    CHECK(!g_counters.any_unimpl());
}

// --- thread return slot, idle context ----------------------------------------------------------------

TEST_CASE("HLE calls: a thread entry returning through slot 0xF3 exits the thread") {
    Fx f;
    f.boot_thread();
    f.put(kMain, {as::jr(RA), as::nop(), as::nop()});
    f.k().boot_main_thread(kMain, 0x01FFFF00u, 0x00ABCD00u);
    f.start(kMain);
    f.s().gpr[RA].d[0] = slot::addr(slot::kThreadReturn);
    REQUIRE(f.k().current_thread() == 1);
    muted([&] { f.core().run_steps(3); });
    // The slot is consumed by thread_exit (lane T): the main thread is gone
    // and the kernel decides what runs next; never an unhandled Trampoline
    // stop, never a fatal.
    CHECK(f.s().stop != ee::StopReason::Trampoline);
    CHECK(f.s().stop != ee::StopReason::Fatal);
    CHECK(f.k().current_thread() == 0);
    CHECK(f.k().thread(1).status != ee::ths::RUN);
}

TEST_CASE("HLE calls: idle EE -> VBLANK -> chain -> pop -> idle again, with SetVSyncFlag written") {
    Fx f;
    f.boot_thread();
    f.sys(0x10, ee::intc::VBLANK_START, f.install(1, handler(1, 0)), kNext);
    CHECK(f.sys(0x73, kScratch, kScratch + 0x10) == 0);
    f.wr(kScratch, 0);
    f.wr(kScratch + 0x10, 0x11111111u);
    f.wr(kScratch + 0x14, 0x22222222u);
    CHECK(f.sys(0x14, ee::intc::VBLANK_START) == 1);
    f.k().go_idle(f.core(), Site::BetweenInstructions);
    REQUIRE(f.s().idle);
    REQUIRE(f.s().pc == slot::addr(slot::kIdle));
    RunBudget b;
    b.cycles = 6'000'000;  // one NTSC field is ~4.9 M cycles; VBLANK_START at line 240
    const RunResult r = f.m.run(b);
    CHECK(r.reason == StopReason::BudgetCycles);
    CHECK(f.results() == std::vector<u32>{1});
    CHECK(f.rec_a0(0) == ee::intc::VBLANK_START);
    CHECK(f.rec_sp(0) == HleKernel::kIntrStackTop);
    CHECK(f.rd(kScratch) == 1);           // *flag = 1
    // *csr = the GS CSR as the EE reads it (M4): VSINT set by this vblank,
    // FIFO empty, REV/ID; the upper word is 0.
    CHECK(f.rd(kScratch + 0x10) == static_cast<u32>(f.m.gs().csr()));
    CHECK((f.rd(kScratch + 0x10) & static_cast<u32>(ee::gs::csr::VSINT)) != 0);
    CHECK(f.rd(kScratch + 0x14) == 0);
    CHECK(f.s().idle);
    CHECK(f.k().frame_depth() == 0);
    CHECK(f.k().current_thread() == 0);
    CHECK(r.idle_cycles > 4'000'000);
    CHECK(r.idle_cycles < r.cycles);
    CHECK(g_counters.get(Cat::progress, fnv1a32("ee idle")) >= 2);  // parked, woken, parked again
    CHECK(!g_counters.any_unimpl());
}

TEST_CASE("HLE calls: a SetVSyncFlag registration is consumed by the VBLANK that writes it") {
    // libgraph's sceGsSyncV registers two slots of its own stack frame on
    // every call and never unregisters: a later VBON must not write into
    // whatever reuses that stack (Going Commando, lane R).
    Fx f;
    f.boot_thread();
    f.sys(0x10, ee::intc::VBLANK_START, f.install(1, handler(1, 0)), kNext);
    CHECK(f.sys(0x73, kScratch, kScratch + 0x10) == 0);
    f.wr(kScratch, 0);
    f.wr(kScratch + 0x10, 0x11111111u);
    CHECK(f.sys(0x14, ee::intc::VBLANK_START) == 1);
    f.k().go_idle(f.core(), Site::BetweenInstructions);
    RunBudget b;
    b.cycles = 6'000'000;  // the first VBLANK_START
    f.m.run(b);
    CHECK(f.results() == std::vector<u32>{1});
    CHECK(f.rd(kScratch) == 1);
    CHECK(f.rd(kScratch + 0x10) == static_cast<u32>(f.m.gs().csr()));
    // The slots are reused: the next VBLANK leaves them alone.
    f.wr(kScratch, 0x33333333u);
    f.wr(kScratch + 0x10, 0x44444444u);
    b.cycles = 5'000'000;  // one more field
    f.m.run(b);
    CHECK(f.results() == std::vector<u32>{1, 1});  // the chain still runs
    CHECK(f.rd(kScratch) == 0x33333333u);
    CHECK(f.rd(kScratch + 0x10) == 0x44444444u);
    CHECK(f.k().frame_depth() == 0);
}

// --- limits, save state ------------------------------------------------------------------------------

TEST_CASE("HLE calls: more than kMaxFrames nested frames is fatal") {
    Fx f;
    f.boot_thread();
    for (unsigned i = 0; i < HleKernel::kMaxFrames; ++i) {
        REQUIRE(f.k().push_frame(f.core(), HleKernel::FrameKind::IntcChain, Site::BetweenInstructions) != nullptr);
        CHECK(f.k().frame_depth() == i + 1);
    }
    muted([&] {
        CHECK(f.k().push_frame(f.core(), HleKernel::FrameKind::IntcChain, Site::BetweenInstructions) == nullptr);
    });
    CHECK(f.k().frame_depth() == HleKernel::kMaxFrames);
    CHECK(f.s().stop == ee::StopReason::Fatal);
    CHECK(f.s().halted);
    CHECK(g_counters.get(Cat::progress, fnv1a32("ee fatal")) == 1);
}

TEST_CASE("HLE calls: a trampoline return with no matching frame is fatal") {
    Fx f;
    f.boot_thread();
    f.put(kMain, {as::jr(RA), as::nop(), as::nop()});
    f.start(kMain);
    f.s().gpr[RA].d[0] = slot::addr(slot::kHandlerReturn);
    muted([&] { f.core().run_steps(3); });
    CHECK(f.s().stop == ee::StopReason::Fatal);
}

TEST_CASE("HLE calls: a save state taken inside a handler frame restores and finishes identically") {
    Fx a;
    a.boot_thread();
    a.sys(0x10, T0_LINE, a.install(1, handler(1, 0)), kNext);
    a.sys(0x10, T0_LINE, a.install(2, handler(2, 0)), kNext);
    a.m.intc().enable(T0_LINE);
    a.m.intc().raise(T0_LINE);
    // Deliver and run a few handler instructions: the frame is open.
    REQUIRE(a.core().run_steps(5) == ee::StopReason::StepLimit);
    REQUIRE(a.k().frame_depth() == 1);
    std::vector<u8> blob;
    std::string err;
    REQUIRE_MESSAGE(a.m.save_state(blob, &err), err);

    Fx b;
    REQUIRE_MESSAGE(b.m.load_state(blob, &err), err);
    CHECK(b.k().frame_depth() == 1);
    CHECK(b.k().frame(0).kind == HleKernel::FrameKind::IntcChain);
    CHECK(b.k().frame(0).saved.pc == a.k().frame(0).saved.pc);
    CHECK(b.k().frame(0).saved_status == ee::cop0::STATUS_BOOT);
    CHECK(b.k().intc_chain_head(T0_LINE) == 0);
    CHECK(b.m.state_hash() == a.m.state_hash());
    // Both finish the chain and land in the same place.
    REQUIRE(a.run_frames());
    REQUIRE(b.run_frames());
    CHECK(a.results() == std::vector<u32>{1, 2});
    CHECK(b.results() == std::vector<u32>{1, 2});
    CHECK(a.k().frame_depth() == 0);
    CHECK(b.k().frame_depth() == 0);
    CHECK(b.s().pc == a.s().pc);
    CHECK(b.status() == ee::cop0::STATUS_BOOT);
    CHECK(b.m.state_hash() == a.m.state_hash());

    // The kernel section alone round-trips too.
    MemoryStream save;
    a.k().serialize(save);
    REQUIRE(save.ok());
    {
        Fx c;
        MemoryStream load(save.data());
        c.k().serialize(load);
        REQUIRE_MESSAGE(load.ok(), load.error());
        CHECK(c.k().intc_handler(1).fn == a.k().intc_handler(1).fn);
    }
}

// --- INT0 recognition window (M8 lane V, BLOCKERS B3) -----------------------------------------
// A line is taken HleKernel::kIntcLatencyCycles after the dispatcher first
// sees it; the guest runs meanwhile, so a loop polling I_STAT with
// interrupts enabled and a handler installed sees the bit (GTA III/VC/SA,
// Bully). The chain still runs once, even when the poll acknowledged the
// line inside the window, and never inside a DI section.

namespace {

constexpr u32 kIStat = 0x1000F000u;
constexpr u32 kT0Bit = 1u << T0_LINE;

/// kMain: poll I_STAT for T0 (t5 = 1 when seen), W1C it, then `tail`, then
/// spin at the end.
std::vector<u32> poll_program(const std::vector<u32>& tail) {
    std::vector<u32> w;
    li32(w, T0, kIStat);                           // +0, +4
    w.push_back(as::lw(T1, T0, 0));                // +8  loop
    w.push_back(as::andi(T1, T1, kT0Bit));         // +12
    w.push_back(as::beq(T1, 0, -3));               // +16 -> +8
    w.push_back(as::nop());                        // +20
    w.push_back(as::addiu(T5, 0, 1));              // the poll saw the line
    w.push_back(as::addiu(T2, 0, kT0Bit));
    w.push_back(as::sw(T2, T0, 0));                // W1C
    for (u32 x : tail) w.push_back(x);
    const u32 self = kMain + 4u * static_cast<u32>(w.size());
    w.push_back(as::j_(self));
    w.push_back(as::nop());
    return w;
}

}  // namespace

TEST_CASE("HLE calls: INT0 window: a line is taken kIntcLatencyCycles after it is first seen") {
    Fx f(HleKernel::kIntcLatencyCycles);
    f.boot_thread();
    f.sys(0x10, T0_LINE, f.install(1, handler(1, 0)), kNext);
    f.m.intc().enable(T0_LINE);
    f.m.intc().raise(T0_LINE);
    const Cycles c0 = f.s().cycles;
    Cycles opened = 0;
    for (unsigned i = 0; i < 200 && f.k().frame_depth() == 0; ++i) {
        const ee::StopReason r = f.core().run_steps(1);
        REQUIRE((r == ee::StopReason::StepLimit || r == ee::StopReason::SliceDone));
        if (f.k().frame_depth() > 0) opened = f.s().cycles;
    }
    REQUIRE(f.k().frame_depth() == 1);
    // The step that took the line also ran the handler's first instruction.
    CHECK(opened - c0 == HleKernel::kIntcLatencyCycles + 1);
    REQUIRE(f.run_frames());
    CHECK(f.results() == std::vector<u32>{1});
    CHECK(!f.m.intc().pending(T0_LINE));
}

TEST_CASE("HLE calls: INT0 window: a poll sees the line and acknowledges it; the chain still runs once") {
    Fx f(HleKernel::kIntcLatencyCycles);
    f.boot_thread();
    f.sys(0x10, T0_LINE, f.install(1, handler(1, 0)), kNext);
    f.put(kMain, poll_program({}));
    f.start(kMain);
    f.s().gpr[T5].d[0] = 0;
    f.m.intc().enable(T0_LINE);
    RunBudget b;
    b.cycles = 100;
    f.m.run(b);  // polling, nothing raised
    CHECK(f.s().gpr[T5].d[0] == 0);
    f.m.intc().raise(T0_LINE);
    b.cycles = 10;
    f.m.run(b);  // inside the window
    CHECK(f.k().frame_depth() == 0);

    // A save state taken inside the window reloads to the same hash and
    // finishes identically.
    std::vector<u8> blob;
    std::string err;
    REQUIRE_MESSAGE(f.m.save_state(blob, &err), err);
    Fx g(HleKernel::kIntcLatencyCycles);
    REQUIRE_MESSAGE(g.m.load_state(blob, &err), err);
    CHECK(g.m.state_hash() == f.m.state_hash());

    b.cycles = 2000;
    f.m.run(b);
    g.m.run(b);
    CHECK(g.m.state_hash() == f.m.state_hash());
    for (Fx* x : {&f, &g}) {
        CHECK(x->s().gpr[T5].d[0] == 1);  // the poll saw the line
        CHECK(x->results() == std::vector<u32>{1});
        CHECK(x->rec_a0(0) == T0_LINE);
        CHECK(x->k().frame_depth() == 0);
        CHECK(!x->m.intc().pending(T0_LINE));
        CHECK(x->status() == ee::cop0::STATUS_BOOT);
    }
    CHECK(g_counters.get(Cat::progress, fnv1a32("intc handler call")) >= 1);
}

TEST_CASE("HLE calls: INT0 window: acknowledged inside a DI section, the chain runs after EI") {
    Fx f(HleKernel::kIntcLatencyCycles);
    f.boot_thread();
    f.sys(0x10, T0_LINE, f.install(1, handler(1, 0)), kNext);
    // After the W1C: di, 48 nops (the window ends in here), t6 = results
    // count, ei.
    std::vector<u32> tail{as::di(), as::sync()};
    for (int i = 0; i < 48; ++i) tail.push_back(as::nop());
    li32(tail, T3, kResults);
    tail.push_back(as::lw(T6, T3, 0));
    tail.push_back(as::ei());
    f.put(kMain, poll_program(tail));
    f.start(kMain);
    f.s().gpr[T5].d[0] = 0;
    f.s().gpr[T6].d[0] = 0xFFFF;
    f.m.intc().enable(T0_LINE);
    f.m.intc().raise(T0_LINE);
    RunBudget b;
    b.cycles = 2000;
    f.m.run(b);
    CHECK(f.s().gpr[T5].d[0] == 1);
    CHECK(f.s().gpr[T6].d[0] == 0);  // not inside the DI section
    CHECK(f.results() == std::vector<u32>{1});
    CHECK(f.k().frame_depth() == 0);
    CHECK(!f.m.intc().pending(T0_LINE));
}

TEST_CASE("HLE calls: INT0 window: an enabled line with no handler stays visible to the poll") {
    Fx f(HleKernel::kIntcLatencyCycles);
    f.boot_thread();
    f.put(kMain, poll_program({}));
    f.start(kMain);
    f.s().gpr[T5].d[0] = 0;
    f.m.intc().enable(T0_LINE);
    f.m.intc().raise(T0_LINE);
    RunBudget b;
    b.cycles = 2000;
    f.m.run(b);
    CHECK(f.s().gpr[T5].d[0] == 1);
    CHECK(f.results().empty());
    CHECK(f.k().frame_depth() == 0);
    CHECK(!f.m.intc().pending(T0_LINE));
}

TEST_CASE("HLE calls: INT0 window: SetVSyncFlag's flag and CSR are written when VBON is first seen, once") {
    // A newer-libgraph vsync wait: SetVSyncFlag(&flag, &csr) into its own
    // stack frame, poll I_STAT.VBON / flag, acknowledge, return. The kernel
    // must write the flag while that frame is live, not when a chain the
    // guest already acknowledged finally runs (Ratchet & Clank).
    constexpr unsigned VBON = ee::intc::VBLANK_START;
    Fx f(HleKernel::kIntcLatencyCycles);
    f.boot_thread();
    f.sys(0x10, VBON, f.install(1, handler(1, 0)), kNext);
    f.wr(kScratch, 0);
    f.sys(0x73, kScratch, kScratch + 8);  // SetVSyncFlag
    f.put(kMain, {as::j_(kMain), as::nop()});
    f.start(kMain);
    f.m.intc().enable(VBON);
    f.m.intc().raise(VBON);
    RunBudget b;
    b.cycles = 4;
    f.m.run(b);  // the window is open; the chain has not run
    CHECK(f.k().frame_depth() == 0);
    CHECK(f.results().empty());
    CHECK(f.rd(kScratch) == 1);
    // The guest acknowledges VBON itself inside the window and clears its flag.
    f.m.bus().write<u32>(kIStat, 1u << VBON);
    f.wr(kScratch, 0);
    b.cycles = 2000;
    f.m.run(b);
    CHECK(f.results() == std::vector<u32>{1});  // the chain still ran
    CHECK(f.rd(kScratch) == 0);                 // the flag was not written again
}
