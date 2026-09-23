// IOP HLE kernel (lane K, M3): thread scheduling, guest-call chains,
// interrupt frames, alarms, missing/unimplemented imports and save state,
// driven through hand-assembled guest code on a real Machine (the EE is
// parked; the IOP runs alone). Code lives at kCode (reserved with
// AllocSysMemory ALLOC_ADDRESS so the kernel never hands it out); import
// calls `jal` a stub table of `break 0x80000 | lib<<8 | ordinal`.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <vector>

#include "common/counters.h"
#include "iop/hle/iop_hle.h"
#include "iop/hle/iop_hle_kpriv.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"
#include "iop/irx.h"
#include "machine/machine.h"
#include "support/iop_asm.h"

using namespace ps2;
using namespace ps2::iop;
using namespace ps2::iop::hle;
namespace A = ps2::test::iop_asm;

namespace {

constexpr u32 kCode = 0x00080000u;
constexpr u32 kStubs = 0x0008F000u;
constexpr u32 kData = 0x00090000u;
constexpr u32 v0 = 2, a0 = 4, a1 = 5, a2 = 6, t0 = 8, t1 = 9, s0 = 16, ra = 31, zero = 0;
constexpr u32 TH_C = 0x02000000u;

struct Fix {
    MachineConfig cfg;
    Machine m{cfg};
    IopHle& h;
    std::vector<std::pair<u32, u32>> stubs;

    Fix() : h(m.iop_hle()) {
        g_counters.clear();
        m.core().s.idle = true;  // no EE program: the IOP runs alone
        REQUIRE(h.mem_alloc(0x20000, 2, kCode) == kCode);
    }
    void wr(u32 a, u32 v) { std::memcpy(m.iop_mem().ram + a, &v, 4); }
    u32 rd(u32 a) {
        u32 v;
        std::memcpy(&v, m.iop_mem().ram + a, 4);
        return v;
    }
    u32 stub(Lib lib, u16 ord) {
        const u32 code = import_trap_code(static_cast<u32>(lib), ord);
        for (const auto& s : stubs)
            if (s.first == code) return s.second;
        const u32 addr = kStubs + 8u * static_cast<u32>(stubs.size());
        wr(addr, encode_break(code));
        wr(addr + 4, 0);
        stubs.emplace_back(code, addr);
        return addr;
    }
    RunResult run(s64 cycles) {
        RunBudget b;
        b.cycles = cycles;
        return m.run(b);
    }
    s32 spawn(u32 entry, s32 prio, u32 arg = 0) {
        const s32 id = h.thread_create(TH_C, entry, prio, 0x800, 0, 0);
        REQUIRE(id > 0);
        REQUIRE(h.thread_start(static_cast<u32>(id), arg, Site::BetweenInstructions) == 0);
        return id;
    }
    const Tcb& tcb(s32 id) { return h.k.threads[(static_cast<u32>(id) >> 8) & 0xFF]; }
};

struct Code {
    Fix& f;
    u32 base;
    std::vector<u32> w;
    /// A thread entry keeps its $ra (the thread-exit trampoline) in $s0:
    /// every `jal` to an import stub overwrites $ra.
    Code(Fix& fx, u32 at, bool entry = true) : f(fx), base(at) {
        if (entry) op(A::or_(s0, ra, zero));
    }
    void op(u32 x) { w.push_back(x); }
    void li(u32 r, u32 v) {
        op(A::lui(r, static_cast<s32>(v >> 16)));
        op(A::ori(r, r, static_cast<s32>(v & 0xFFFF)));
    }
    void call(Lib lib, u16 ord) {
        op(A::jal(f.stub(lib, ord)));
        op(A::nop());
    }
    /// *addr = $v0
    void store_v0(u32 addr) {
        li(t0, addr);
        op(A::sw(v0, t0, 0));
    }
    /// seq = ++*kData; *(kData + slot) = seq
    void stamp(u32 slot) {
        li(t0, kData);
        op(A::lw(t1, t0, 0));
        op(A::nop());
        op(A::addiu(t1, t1, 1));
        op(A::sw(t1, t0, 0));
        op(A::sw(t1, t0, static_cast<s32>(slot)));
    }
    /// Return from a leaf (handler) / from a thread entry.
    void ret() {
        op(A::jr(ra));
        op(A::nop());
    }
    void exit() {
        op(A::jr(s0));
        op(A::nop());
    }
    void emit() {
        for (size_t i = 0; i < w.size(); ++i) f.wr(base + 4u * static_cast<u32>(i), w[i]);
    }
};

}  // namespace

TEST_CASE("IOP HLE: a blocked thread resumes with the waker's $v0 (thread_block/release seams)") {
    Fix f;
    Code c(f, kCode);
    c.call(Lib::thbase, ord::thbase::SleepThread);
    c.store_v0(kData);
    c.exit();
    c.emit();
    const s32 id = f.spawn(kCode, 20);
    CHECK(f.h.current_thread() == static_cast<u32>(id));
    f.run(200000);
    CHECK(f.tcb(id).status == ths::WAIT);
    CHECK(f.tcb(id).wait_type == wait::Sleep);
    CHECK(f.h.current_thread() == 0);  // idle
    f.h.thread_release(static_cast<u32>(id), 7, false);
    f.h.reschedule(Site::BetweenInstructions);
    f.run(200000);
    CHECK(f.rd(kData) == 7u);
    CHECK(f.tcb(id).status == ths::DORMANT);  // the entry returned: ExitThread
    CHECK(g_counters.total(Cat::iop_import) == 0);
}

TEST_CASE("IOP HLE: a preempted thread goes to the FRONT of its ready queue") {
    Fix f;
    // Y (prio 5): stamp slot 8, return.
    Code y(f, kCode + 0x400);
    y.stamp(8);
    y.exit();
    y.emit();
    // Z (prio 10): stamp slot 12, return.
    Code z(f, kCode + 0x800);
    z.stamp(12);
    z.exit();
    z.emit();
    const s32 yid = f.h.thread_create(TH_C, kCode + 0x400, 5, 0x800, 0, 0);
    REQUIRE(yid > 0);
    // X (prio 10): StartThread(Y) -> Y preempts; then stamp slot 4.
    Code x(f, kCode);
    x.li(a0, static_cast<u32>(yid));
    x.li(a1, 0);
    x.call(Lib::thbase, ord::thbase::StartThread);
    x.stamp(4);
    x.exit();
    x.emit();
    f.spawn(kCode, 10);           // X runs (from idle)
    f.spawn(kCode + 0x800, 10);   // Z: READY behind the running X
    f.run(300000);
    CHECK(f.rd(kData + 8) == 1u);   // Y first (more urgent)
    CHECK(f.rd(kData + 4) == 2u);   // X resumes before Z: it was queued at the front
    CHECK(f.rd(kData + 12) == 3u);
}

TEST_CASE("IOP HLE: CpuInvokeInKmode runs a guest function as a chain and returns its result") {
    Fix f;
    Code fn(f, kCode + 0x400, false);
    fn.op(A::addu(v0, a0, a1));
    fn.ret();
    fn.emit();
    Code c(f, kCode);
    c.li(a0, kCode + 0x400);
    c.li(a1, 5);
    c.li(a2, 7);
    c.call(Lib::intrman, ord::intrman::CpuInvokeInKmode);
    c.store_v0(kData);
    c.exit();
    c.emit();
    const s32 id = f.spawn(kCode, 20);
    f.run(200000);
    CHECK(f.rd(kData) == 12u);
    CHECK(f.tcb(id).status == ths::DORMANT);  // $ra survived the chain: the thread exited normally
    CHECK(f.tcb(id).in_call == 0);
}

TEST_CASE("IOP HLE: alarms re-arm with the handler's return value; DelayThread wakes on time") {
    Fix f;
    // handler(arg): ++*arg; return *arg < 3 ? 5000 : 0
    Code hd(f, kCode + 0x400, false);
    hd.op(A::lw(t0, a0, 0));
    hd.op(A::nop());
    hd.op(A::addiu(t0, t0, 1));
    hd.op(A::sw(t0, a0, 0));
    hd.op(A::slti(t1, t0, 3));
    hd.op(A::beq(t1, zero, 3));
    hd.op(A::nop());
    hd.op(A::ori(v0, zero, 5000));
    hd.ret();
    hd.op(A::ori(v0, zero, 0));
    hd.ret();
    hd.emit();
    f.wr(kData + 0x10, 5000);  // iop_sys_clock_t {lo, hi}
    f.wr(kData + 0x14, 0);
    Code c(f, kCode);
    c.li(a0, kData + 0x10);
    c.li(a1, kCode + 0x400);
    c.li(a2, kData + 0x20);
    c.call(Lib::thbase, ord::thbase::SetAlarm);
    c.store_v0(kData + 0x24);
    c.li(a0, 20000);  // 20 ms
    c.call(Lib::thbase, ord::thbase::DelayThread);
    c.stamp(4);
    c.exit();
    c.emit();
    const s32 id = f.spawn(kCode, 20);
    f.run(1000000);
    CHECK(f.rd(kData + 0x24) == 0u);   // SetAlarm -> KE_OK
    CHECK(f.rd(kData + 0x20) == 3u);   // three handler calls, then 0 released it
    CHECK(f.tcb(id).status == ths::WAIT);  // 20 ms have not passed yet
    CHECK(f.tcb(id).wait_type == wait::Delay);
    f.run(10000000);
    CHECK(f.rd(kData + 4) == 1u);
    CHECK(f.tcb(id).status == ths::DORMANT);
    CHECK_FALSE(kint::alarms_pending(f.h));
    CHECK(f.rd(kData + 0x20) == 3u);
}

TEST_CASE("IOP HLE: interrupt handler frames - a zero return leaves the line masked") {
    Fix f;
    // handler(arg): ++*arg; return *arg < 2
    Code hd(f, kCode + 0x400, false);
    hd.op(A::lw(t0, a0, 0));
    hd.op(A::nop());
    hd.op(A::addiu(t0, t0, 1));
    hd.op(A::sw(t0, a0, 0));
    hd.op(A::slti(v0, t0, 2));
    hd.ret();
    hd.emit();
    Code c(f, kCode);
    c.li(a0, intc::RTC0);
    c.li(a1, 0);
    c.li(a2, kCode + 0x400);
    c.li(7, kData + 0x40);
    c.call(Lib::intrman, ord::intrman::RegisterIntrHandler);
    c.store_v0(kData + 0x44);
    c.li(a0, intc::RTC0);
    c.call(Lib::intrman, ord::intrman::EnableIntr);
    c.call(Lib::thbase, ord::thbase::SleepThread);
    c.exit();
    c.emit();
    f.spawn(kCode, 20);
    f.run(100000);
    CHECK(f.rd(kData + 0x44) == 0u);
    CHECK((f.m.iop_intc().mask() & (1u << intc::RTC0)) != 0);
    f.m.iop_intc().raise(intc::RTC0);
    f.run(100000);
    CHECK(f.rd(kData + 0x40) == 1u);
    CHECK((f.m.iop_intc().mask() & (1u << intc::RTC0)) != 0);  // returned 1: re-enabled
    CHECK(f.h.k.frame_depth == 0);
    f.m.iop_intc().raise(intc::RTC0);
    f.run(100000);
    CHECK(f.rd(kData + 0x40) == 2u);
    CHECK((f.m.iop_intc().mask() & (1u << intc::RTC0)) == 0);  // returned 0: left masked
    CHECK((f.m.iop_intc().stat() & (1u << intc::RTC0)) == 0);  // acknowledged either way
}

TEST_CASE("IOP HLE: VBLANK wakes WaitVblankStart; the vblank library owns line 0 from boot") {
    Fix f;
    Code c(f, kCode);
    c.call(Lib::vblank, ord::vblank::WaitVblankStart);
    c.stamp(4);
    c.call(Lib::vblank, ord::vblank::WaitVblankStart);
    c.stamp(8);
    c.exit();
    c.emit();
    const s32 id = f.spawn(kCode, 20);
    f.run(1000);
    CHECK(f.tcb(id).wait_type == wait::EventFlag);
    f.run(20'000'000);  // > 3 NTSC fields
    CHECK(f.rd(kData + 4) == 1u);
    CHECK(f.rd(kData + 8) == 2u);
    CHECK(f.h.k.intr[intc::VBLANK].internal == ihle::VblankStart);
}

TEST_CASE("IOP HLE: unimplemented and missing imports are counted and return -1") {
    Fix f;
    const u32 missing = f.h.resolve_import("nosuchlb", 0x0101, 5, kStubs + 0x800);
    CHECK(missing == encode_break(kMissingTrapBase | 0));
    // A known library with an ordinal past its table is missing too; the
    // same (lib, ordinal) reuses its entry.
    CHECK(f.h.resolve_import("thbase", 0x0102, 60, kStubs + 0x808) == encode_break(kMissingTrapBase | 1));
    CHECK(f.h.resolve_import("nosuchlb", 0x0101, 5, kStubs + 0x810) == missing);
    // A major-version mismatch does not bind to the HLE table.
    CHECK(f.h.resolve_import("thbase", 0x0202, 4, kStubs + 0x818) == encode_break(kMissingTrapBase | 2));
    CHECK(f.h.resolve_import("thbase", 0x0101, 4, kStubs + 0x820) ==
          encode_break(import_trap_code(static_cast<u32>(Lib::thbase), 4)));
    f.wr(kStubs + 0x800, missing);
    f.wr(kStubs + 0x804, 0);
    Code c(f, kCode);
    c.op(A::jal(kStubs + 0x800));
    c.op(A::nop());
    c.store_v0(kData);
    c.call(Lib::thbase, ord::thbase::GetThreadCtx);  // in the table, not implemented
    c.store_v0(kData + 4);
    c.call(Lib::eesync, 1);  // "_retonly": returns, $v0 untouched
    c.store_v0(kData + 8);
    c.exit();
    c.emit();
    f.spawn(kCode, 20);
    f.run(100000);
    CHECK(f.rd(kData) == 0xFFFFFFFFu);
    CHECK(f.rd(kData + 4) == 0xFFFFFFFFu);
    CHECK(f.rd(kData + 8) == 0xFFFFFFFFu);  // still the -1 of the previous call
    CHECK(g_counters.total(Cat::iop_import) == 2);
    CHECK(f.h.event_log().find("import missing: nosuchlb") != std::string::npos);
}

TEST_CASE("IOP HLE: a save taken while a thread sleeps in DelayThread replays identically") {
    Fix f;
    Code c(f, kCode);
    c.li(a0, 3000);
    c.call(Lib::thbase, ord::thbase::DelayThread);
    c.stamp(4);
    c.li(a0, 1000);
    c.call(Lib::thbase, ord::thbase::DelayThread);
    c.stamp(8);
    c.exit();
    c.emit();
    f.spawn(kCode, 20);
    f.run(200000);
    REQUIRE(f.rd(kData + 4) == 0u);
    std::vector<u8> st;
    std::string err;
    REQUIRE_MESSAGE(f.m.save_state(st, &err), err);

    MachineConfig cfg2;
    Machine m2(cfg2);
    REQUIRE_MESSAGE(m2.load_state(st, &err), err);
    RunBudget b;
    b.cycles = 3'000'000;
    f.m.run(b);
    m2.run(b);
    u32 w1, w2;
    std::memcpy(&w1, f.m.iop_mem().ram + kData + 8, 4);
    std::memcpy(&w2, m2.iop_mem().ram + kData + 8, 4);
    CHECK(w1 == 2u);
    CHECK(w2 == 2u);
    CHECK(f.m.state_hash() == m2.state_hash());
}

TEST_CASE("IOP HLE: module_load_start runs the entry at priority 8 and records the module") {
    Fix f;
    // entry(argc, argv): return argc (1 = NO_RESIDENT_END -> freed).
    std::vector<u8> image;
    for (u32 w : {A::addu(v0, a0, zero), A::jr(ra), A::nop()})
        for (int i = 0; i < 4; ++i) image.push_back(static_cast<u8>(w >> (8 * i)));
    // .iopmod {mod_id, entry, gp, text, data, bss, u16 version, name}
    std::vector<u8> iopmod;
    auto put = [&](u32 v) {
        for (int i = 0; i < 4; ++i) iopmod.push_back(static_cast<u8>(v >> (8 * i)));
    };
    put(0xFFFFFFFFu);
    put(0);
    put(0);
    put(12);
    put(0);
    put(0);
    iopmod.push_back(0x02);
    iopmod.push_back(0x01);
    for (char ch : std::string("unit_mod")) iopmod.push_back(static_cast<u8>(ch));
    iopmod.push_back(0);
    // A minimal IRX: phdr0 = iopmod, phdr1 = the image (no relocations).
    std::vector<u8> elf(0x34 + 2 * 0x20, 0);
    auto w16 = [&](size_t o, u16 v) {
        elf[o] = static_cast<u8>(v);
        elf[o + 1] = static_cast<u8>(v >> 8);
    };
    auto w32 = [&](size_t o, u32 v) {
        for (int i = 0; i < 4; ++i) elf[o + i] = static_cast<u8>(v >> (8 * i));
    };
    elf[0] = 0x7F;
    elf[1] = 'E';
    elf[2] = 'L';
    elf[3] = 'F';
    elf[4] = 1;
    elf[5] = 1;
    elf[6] = 1;
    w16(16, kEtIrx);
    w16(18, 8);
    w32(20, 1);
    w32(24, 0);
    w32(28, 0x34);
    w16(40, 0x34);
    w16(42, 0x20);
    w16(44, 2);
    w16(46, 0x28);
    const u32 mod_off = static_cast<u32>(elf.size());
    const u32 img_off = mod_off + static_cast<u32>(iopmod.size());
    w32(0x34 + 0, kPtIopMod);
    w32(0x34 + 4, mod_off);
    w32(0x34 + 16, static_cast<u32>(iopmod.size()));
    w32(0x34 + 20, static_cast<u32>(iopmod.size()));
    w32(0x54 + 0, 1);
    w32(0x54 + 4, img_off);
    w32(0x54 + 16, static_cast<u32>(image.size()));
    w32(0x54 + 20, static_cast<u32>(image.size()));
    w32(0x54 + 28, 16);
    elf.insert(elf.end(), iopmod.begin(), iopmod.end());
    elf.insert(elf.end(), image.begin(), image.end());

    std::string err;
    const s32 id = f.h.module_load_start(elf, "host0:unit.irx", std::string("a\0b", 3), 0, Site::BetweenInstructions,
                                         &err);
    REQUIRE_MESSAGE(id > 0, err);
    CHECK(f.tcb(static_cast<s32>(f.h.current_thread())).prio == 8);
    f.run(100000);
    CHECK(f.h.event_log().find("module: load unit_mod 1.02") != std::string::npos);
    CHECK(f.h.event_log().find("module: start unit_mod -> result 3") != std::string::npos);  // argc = path + 2 args
    CHECK(f.h.module_summary().find("unit_mod") != std::string::npos);
    CHECK(f.h.current_thread() == 0);  // the HLE-owned entry thread is gone
}
