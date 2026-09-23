// Machine: boot seeding, a hand-built ELF that prints and exits, the
// unrouted-register stop, determinism (state hashes) and save/load
// mid-run. Guest code is assembled with tests/unit/support/mips_asm.h and
// wrapped by support/elf_builder.h.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <string>
#include <vector>

#include "common/counters.h"
#include "common/log.h"
#include "ee/ee_regs.h"
#include "machine/machine.h"
#include "support/elf_builder.h"
#include "support/mips_asm.h"

using namespace ps2;
namespace as = ps2::test::mips_asm;
using ps2::test::build_elf32;
using ps2::test::ElfBuilderSegment;
using ps2::test::words_to_bytes;

namespace {

constexpr u32 kBase = 0x00100000u;
constexpr u32 T0 = 8, T1 = 9, T2 = 10, T3 = 11;

std::vector<u8> make_elf(const std::vector<u32>& words, u32 entry = kBase) {
    ElfBuilderSegment seg;
    seg.vaddr = kBase;
    seg.flags = kPfR | kPfW | kPfX;
    seg.bytes = words_to_bytes(words);
    seg.memsz = static_cast<u32>(seg.bytes.size());
    seg.section_name = ".text";
    return build_elf32(entry, {seg});
}

/// Writes "hi\n" to SIO TXFIFO, then `code` to the exit port, then spins.
std::vector<u32> hi_program(u32 code, u32 spin_iterations = 0) {
    std::vector<u32> w;
    if (spin_iterations) {
        w.push_back(as::addiu(T3, 0, static_cast<s32>(spin_iterations)));
        // loop: addiu t3,t3,-1; bne t3,zero,loop; nop
        w.push_back(as::addiu(T3, T3, -1));
        w.push_back(as::bne(T3, 0, -2));
        w.push_back(as::nop());
    }
    w.push_back(as::lui(T0, 0x1000));
    w.push_back(as::ori(T0, T0, static_cast<s32>(ee::sio::TXFIFO & 0xFFFFu)));
    w.push_back(as::addiu(T1, 0, 'h'));
    w.push_back(as::sb(T1, T0, 0));
    w.push_back(as::addiu(T1, 0, 'i'));
    w.push_back(as::sb(T1, T0, 0));
    w.push_back(as::addiu(T1, 0, '\n'));
    w.push_back(as::sb(T1, T0, 0));
    w.push_back(as::lui(T0, 0x1000));
    w.push_back(as::ori(T0, T0, static_cast<s32>(ee::debug::EXIT_PORT & 0xFFFFu)));
    w.push_back(as::addiu(T1, 0, static_cast<s32>(code)));
    w.push_back(as::sw(T1, T0, 0));
    w.push_back(as::nop());
    // self: j self; nop
    const u32 self = kBase + static_cast<u32>(w.size()) * 4;
    w.push_back(as::j_(self));
    w.push_back(as::nop());
    return w;
}

MachineConfig quiet_cfg() {
    MachineConfig c;
    c.libc_fio_hook = false;
    return c;
}

}  // namespace

TEST_CASE("Machine: load_elf seeds the boot registers and argv block") {
    Machine m(quiet_cfg());
    std::string err;
    auto elf = make_elf(hi_program(0), kBase + 8);
    REQUIRE_MESSAGE(m.load_elf(elf, "cdrom0:\\TEST.ELF;1", &err), err);
    const auto& s = m.core().s;
    CHECK(s.pc == kBase + 8);
    CHECK(s.gpr[mips::kSp].d[0] == Machine::kBootStackTop);
    CHECK(s.gpr[mips::kA0].d[0] == 1);
    CHECK(s.gpr[mips::kA1].d[0] == Machine::kBootArgsAddr + 4);
    CHECK(s.gpr[28].d[0] == 0);
    CHECK(s.cop0.r[ee::cop0::STATUS] == ee::cop0::STATUS_BOOT);
    CHECK(s.cycles == 0);
    CHECK(m.bus().read<u32>(Machine::kBootArgsAddr) == 1);
    const u32 argv0 = m.bus().read<u32>(Machine::kBootArgsAddr + 4);
    CHECK(argv0 == Machine::kBootArgsAddr + 12);
    CHECK(m.bus().read<u32>(Machine::kBootArgsAddr + 8) == 0);
    CHECK(m.bus().read<u8>(argv0) == 'c');
    CHECK(m.bus().read<u8>(argv0 + 16) == ';');
    CHECK(m.bus().read<u8>(argv0 + 17) == '1');
    CHECK(m.bus().read<u8>(argv0 + 18) == 0);
    CHECK(m.elf_entry() == kBase + 8);
    CHECK(m.elf_sha256_hex().size() == 64);
    CHECK(m.fio_hook_pc() == 0);
    // The ELF bytes landed in RAM (and are visible through the kseg0 alias).
    CHECK(m.bus().read<u32>(kBase) == hi_program(0)[0]);
    CHECK(m.bus().read<u32>(0x80000000u | kBase) == hi_program(0)[0]);
}

TEST_CASE("Machine: rejects non-ELF and IRX inputs") {
    Machine m(quiet_cfg());
    std::string err;
    std::vector<u8> junk(64, 0);
    CHECK(!m.load_elf(junk, "x", &err));
    CHECK(!err.empty());
    ElfBuilderSegment seg;
    seg.vaddr = kBase;
    seg.bytes = words_to_bytes({as::nop()});
    seg.memsz = 4;
    seg.flags = kPfR | kPfX;
    auto irx = build_elf32(kBase, {seg}, kEtIrxRelocatable);
    err.clear();
    CHECK(!m.load_elf(irx, "x", &err));
    CHECK(err.find("ET_EXEC") != std::string::npos);
}

TEST_CASE("Machine: hand-built ELF prints to SIO and exits through the debug port") {
    Machine m(quiet_cfg());
    std::string err;
    REQUIRE(m.load_elf(make_elf(hi_program(7)), "hi.elf", &err));
    RunBudget b;
    b.cycles = 100000;
    RunResult r = m.run(b);
    CHECK(r.reason == StopReason::GuestExit);
    CHECK(r.exit_code == 7);
    CHECK(m.exit_code() == 7);
    CHECK(m.sio().captured() == "hi\n");
    CHECK(m.debug_exit().exited());
    CHECK(r.cycles < 100);
    // Running again reports the same terminal state.
    RunResult again = m.run(b);
    CHECK(again.reason == StopReason::GuestExit);
    CHECK(again.exit_code == 7);
}

TEST_CASE("Machine: cycle budget and frame budget stop a spinning guest") {
    Machine m(quiet_cfg());
    std::string err;
    std::vector<u32> spin = {as::j_(kBase), as::nop()};
    REQUIRE(m.load_elf(make_elf(spin), "spin.elf", &err));
    RunBudget b;
    b.cycles = 5000;
    RunResult r = m.run(b);
    CHECK(r.reason == StopReason::BudgetCycles);
    CHECK(r.cycles >= 5000);
    CHECK(r.cycles < 5000 + Scheduler::kMaxSlice);
    CHECK(m.sched().now() == m.core().s.cycles);

    RunBudget fb;
    fb.frames = 1;
    r = m.run(fb);
    CHECK(r.reason == StopReason::BudgetFrames);
    CHECK(r.frames == 1);
    CHECK(m.frames() == 1);
    // NTSC: one frame (field) is ~4.92M EE cycles.
    CHECK(r.cycles > 4'000'000);
    CHECK(r.cycles < 6'000'000);
}

TEST_CASE("Machine: polling an unrouted register stops with Unimpl under stop_on_unimpl") {
    MachineConfig cfg = quiet_cfg();
    cfg.stop_on_unimpl = true;
    Machine m(cfg);
    std::string err;
    // loop: lui t0,0x1000; lw t2, 0x3020(t0)  (GIF_STAT); j loop; nop
    std::vector<u32> prog = {as::lui(T0, 0x1000), as::lw(T2, T0, 0x3020), as::j_(kBase), as::nop()};
    REQUIRE(m.load_elf(make_elf(prog), "poll.elf", &err));
    g_counters.clear();
    RunBudget b;
    b.cycles = 1'000'000;
    RunResult r = m.run(b);
    CHECK(r.reason == StopReason::Unimpl);
    CHECK(g_counters.any_unimpl());
    CHECK(g_counters.total(Cat::unmapped) >= 1);
    CHECK(r.cycles <= Scheduler::kMaxSlice + 4);
    g_counters.clear();
}

TEST_CASE("Machine: determinism - two machines produce identical state hashes") {
    auto elf = make_elf(hi_program(3, 3000));
    Machine a(quiet_cfg()), b(quiet_cfg());
    std::string err;
    REQUIRE(a.load_elf(elf, "d.elf", &err));
    REQUIRE(b.load_elf(elf, "d.elf", &err));
    CHECK(a.state_hash() == b.state_hash());
    CHECK(a.config_hash() == b.config_hash());
    RunBudget mid;
    mid.cycles = 1234;
    RunResult ra = a.run(mid), rb = b.run(mid);
    CHECK(ra.reason == StopReason::BudgetCycles);
    CHECK(ra.cycles == rb.cycles);
    CHECK(a.state_hash() == b.state_hash());
    RunBudget rest;
    rest.cycles = 1'000'000;
    ra = a.run(rest);
    rb = b.run(rest);
    CHECK(ra.reason == StopReason::GuestExit);
    CHECK(rb.reason == StopReason::GuestExit);
    CHECK(ra.cycles == rb.cycles);
    CHECK(a.state_hash() == b.state_hash());
    CHECK(a.sio().captured() == "hi\n");
    CHECK(b.sio().captured() == "hi\n");
    // A different region changes the config hash but not the boot path.
    MachineConfig pal = quiet_cfg();
    pal.region = ee::Region::Pal;
    Machine c(pal);
    REQUIRE(c.load_elf(elf, "d.elf", &err));
    CHECK(c.config_hash() != a.config_hash());
}

TEST_CASE("Machine: save at 1000 cycles, load into a fresh machine, identical output and hash") {
    auto elf = make_elf(hi_program(9, 3000));
    std::string err;
    Machine a(quiet_cfg());
    REQUIRE(a.load_elf(elf, "s.elf", &err));
    RunBudget first;
    first.cycles = 1000;
    REQUIRE(a.run(first).reason == StopReason::BudgetCycles);
    std::vector<u8> state;
    REQUIRE_MESSAGE(a.save_state(state, &err), err);
    const u64 hash_at_save = a.state_hash();

    Machine b(quiet_cfg());
    REQUIRE(b.load_elf(elf, "s.elf", &err));
    REQUIRE_MESSAGE(b.load_state(state, &err), err);
    CHECK(b.state_hash() == hash_at_save);
    CHECK(b.core().s.cycles == a.core().s.cycles);
    CHECK(b.sched().now() == a.sched().now());

    RunBudget rest;
    rest.cycles = 1'000'000;
    RunResult ra = a.run(rest), rb = b.run(rest);
    CHECK(ra.reason == StopReason::GuestExit);
    CHECK(rb.reason == StopReason::GuestExit);
    CHECK(ra.exit_code == 9);
    CHECK(rb.exit_code == 9);
    CHECK(ra.cycles == rb.cycles);
    CHECK(a.sio().captured() == "hi\n");
    CHECK(b.sio().captured() == "hi\n");
    CHECK(a.state_hash() == b.state_hash());

    // A state from a different ELF is refused by the config hash.
    Machine c(quiet_cfg());
    REQUIRE(c.load_elf(make_elf(hi_program(1, 3000)), "other.elf", &err));
    err.clear();
    CHECK(!c.load_state(state, &err));
    CHECK(err.find("config hash") != std::string::npos);
    // Garbage is refused too.
    std::vector<u8> junk(16, 0xAB);
    err.clear();
    CHECK(!c.load_state(junk, &err));
    CHECK(!err.empty());
}

namespace {

/// Spins `spin` times, then `sw t1, 0(t0)` to `addr` (t1 = value), then
/// writes `code` to the exit port and parks.
std::vector<u32> touch_then_exit(u32 addr, u32 value, u32 code, u32 spin = 0) {
    std::vector<u32> w;
    if (spin) {
        w.push_back(as::addiu(T3, 0, static_cast<s32>(spin)));
        w.push_back(as::addiu(T3, T3, -1));
        w.push_back(as::bne(T3, 0, -2));
        w.push_back(as::nop());
    }
    w.push_back(as::lui(T0, static_cast<s32>(addr >> 16)));
    w.push_back(as::ori(T0, T0, static_cast<s32>(addr & 0xFFFFu)));
    w.push_back(as::addiu(T1, 0, static_cast<s32>(value)));
    w.push_back(as::sw(T1, T0, 0));
    w.push_back(as::lw(T2, T0, 0x30));  // SIF_SMFLG poll: reads 0
    w.push_back(as::lui(T0, 0x1000));
    w.push_back(as::ori(T0, T0, static_cast<s32>(ee::debug::EXIT_PORT & 0xFFFFu)));
    w.push_back(as::addiu(T1, 0, static_cast<s32>(code)));
    w.push_back(as::sw(T1, T0, 0));
    w.push_back(as::nop());
    const u32 self = kBase + static_cast<u32>(w.size()) * 4;
    w.push_back(as::j_(self));
    w.push_back(as::nop());
    return w;
}

}  // namespace

TEST_CASE("Machine: a SIF register write stops with SifBoundary under stop_at_sif") {
    MachineConfig cfg = quiet_cfg();
    cfg.stop_at_sif = true;
    Machine m(cfg);
    std::string err;
    // 4 spin instructions * 3 iterations land the sw at a known pc.
    REQUIRE(m.load_elf(make_elf(touch_then_exit(0x1000F200u, 0x00080000u, 5, 3)), "sif.elf", &err));
    g_counters.clear();
    FILE* old = g_log.sink();
    g_log.set_sink(nullptr);
    RunBudget b;
    b.cycles = 1'000'000;
    RunResult r = m.run(b);
    g_log.set_sink(old);
    CHECK(r.reason == StopReason::SifBoundary);
    CHECK(m.last_stop() == StopReason::SifBoundary);
    CHECK(r.first_sif == 0x1000F200u);
    CHECK(r.first_sif_kind == SifKind::Register);
    CHECK(m.first_sif() == 0x1000F200u);
    CHECK(m.first_sif_kind() == SifKind::Register);
    // The stop is exact: the sw is at word 7 (4 spin + lui/ori/addiu) and
    // the core stopped right after it, before the SMFLG poll ran.
    CHECK(r.first_sif_pc == kBase + 7 * 4);
    CHECK(m.core().s.pc == kBase + 8 * 4);
    CHECK(m.sif().hit());
    CHECK(m.sif().first_was_write());
    CHECK(g_counters.get(Cat::unmapped, 0x1000F200u) == 1);
    CHECK(g_counters.get(Cat::unmapped, 0x1000F230u) == 0);
    CHECK(g_counters.get(Cat::progress, fnv1a32("sif boundary")) == 1);
    CHECK(!m.debug_exit().exited());
    CHECK(!m.core().s.halted);
    CHECK(sif_boundary_text(r.first_sif_kind, r.first_sif) == "register SIF_MSCOM (0x1000f200)");
    // The boundary is final for this configuration: run() reports it again
    // without executing anything more.
    const Cycles at_stop = r.cycles;
    RunResult again = m.run(b);
    CHECK(again.reason == StopReason::SifBoundary);
    CHECK(again.cycles == at_stop);
    CHECK(again.first_sif == 0x1000F200u);
    // A save state taken at the boundary reloads to the same hash and the
    // same verdict.
    std::vector<u8> state;
    REQUIRE_MESSAGE(m.save_state(state, &err), err);
    Machine c(cfg);
    REQUIRE(c.load_elf(make_elf(touch_then_exit(0x1000F200u, 0x00080000u, 5, 3)), "sif.elf", &err));
    REQUIRE_MESSAGE(c.load_state(state, &err), err);
    CHECK(c.state_hash() == m.state_hash());
    CHECK(c.first_sif_kind() == SifKind::Register);
    CHECK(c.first_sif() == 0x1000F200u);
    CHECK(c.sif().hit());
    g_log.set_sink(nullptr);
    CHECK(c.run(b).reason == StopReason::SifBoundary);
    g_log.set_sink(old);
    g_counters.clear();
}

TEST_CASE("Machine: without stop_at_sif a SIF access is merely counted and the guest runs on") {
    Machine m(quiet_cfg());
    std::string err;
    REQUIRE(m.load_elf(make_elf(touch_then_exit(0x1000F200u, 0x00080000u, 5)), "sif.elf", &err));
    g_counters.clear();
    FILE* old = g_log.sink();
    g_log.set_sink(nullptr);
    RunBudget b;
    b.cycles = 1'000'000;
    RunResult r = m.run(b);
    g_log.set_sink(old);
    CHECK(r.reason == StopReason::GuestExit);
    CHECK(r.exit_code == 5);
    CHECK(r.first_sif_kind == SifKind::None);
    CHECK(r.first_sif == 0);
    CHECK(m.sif().hit());  // the device saw it ...
    CHECK(g_counters.get(Cat::unmapped, 0x1000F200u) == 1);  // ... and counted it like an unrouted block
    CHECK(g_counters.get(Cat::unmapped, 0x1000F230u) == 1);
    CHECK(g_counters.get(Cat::progress, fnv1a32("sif boundary")) == 0);
    CHECK(sif_boundary_text(SifKind::None, 0) == "none");
    g_counters.clear();
}

TEST_CASE("Machine: stop_on_unimpl still wins on a SIF register (counted under unmapped)") {
    MachineConfig cfg = quiet_cfg();
    cfg.stop_on_unimpl = true;
    cfg.stop_at_sif = true;
    Machine m(cfg);
    std::string err;
    REQUIRE(m.load_elf(make_elf(touch_then_exit(0x1000F230u, 0, 0)), "sif.elf", &err));
    g_counters.clear();
    FILE* old = g_log.sink();
    g_log.set_sink(nullptr);
    RunBudget b;
    b.cycles = 1'000'000;
    RunResult r = m.run(b);
    g_log.set_sink(old);
    CHECK(r.reason == StopReason::Unimpl);
    CHECK(g_counters.any_unimpl());
    CHECK(m.first_sif_kind() == SifKind::Register);  // recorded all the same
    CHECK(m.first_sif() == 0x1000F230u);
    g_counters.clear();
}

TEST_CASE("Machine: sif_boundary_text names syscalls by ps2sdk number and sign") {
    CHECK(sif_boundary_text(SifKind::Syscall, 0x77) == "syscall SifSetDma (0x77)");
    CHECK(sif_boundary_text(SifKind::Syscall, static_cast<u32>(-0x77)) == "syscall iSifSetDma (-0x77)");
    CHECK(sif_boundary_text(SifKind::Register, 0x1000F2F0u) == "register SIF+0xf0 (0x1000f2f0)");
}

TEST_CASE("Machine: run after reset() starts over") {
    Machine m(quiet_cfg());
    std::string err;
    REQUIRE(m.load_elf(make_elf(hi_program(0)), "hi.elf", &err));
    RunBudget b;
    b.cycles = 10000;
    REQUIRE(m.run(b).reason == StopReason::GuestExit);
    m.reset();
    CHECK(m.core().s.cycles == 0);
    CHECK(m.core().s.pc == 0);
    CHECK(m.sio().captured().empty());
    CHECK(m.frames() == 0);
    CHECK(m.elf_sha256_hex().empty());
}

TEST_CASE("Machine: the first Sif* syscall is the boundary under stop_at_sif and is not executed") {
    // addiu v1, zero, 0x79 (SifSetReg); syscall; then an infinite loop.
    const std::vector<u32> prog = {as::addiu(mips::kV1, 0, 0x79), as::syscall(), as::beq(0, 0, -1), as::nop()};
    FILE* old = g_log.sink();
    g_log.set_sink(nullptr);
    {
        MachineConfig cfg = quiet_cfg();
        cfg.stop_at_sif = true;
        Machine m(cfg);
        std::string err;
        REQUIRE(m.load_elf(make_elf(prog), "sifsys.elf", &err));
        g_counters.clear();
        RunBudget b;
        b.cycles = 100'000;
        RunResult r = m.run(b);
        CHECK(r.reason == StopReason::SifBoundary);
        CHECK(r.first_sif_kind == SifKind::Syscall);
        CHECK(r.first_sif == 0x79u);
        // Rewound onto the SYSCALL: nothing past the boundary ran or was counted.
        CHECK(m.core().s.pc == kBase + 4);
        CHECK(r.first_sif_pc == kBase + 4);
        CHECK(g_counters.total(Cat::syscall) == 0);
    }
    {
        // Without stop_at_sif the call is an ordinary unimplemented syscall.
        Machine m(quiet_cfg());
        std::string err;
        REQUIRE(m.load_elf(make_elf(prog), "sifsys.elf", &err));
        g_counters.clear();
        RunBudget b;
        b.cycles = 1'000;
        RunResult r = m.run(b);
        CHECK(r.reason == StopReason::BudgetCycles);
        CHECK(g_counters.get(Cat::syscall, 0x79u) == 1);
    }
    g_log.set_sink(old);
}
