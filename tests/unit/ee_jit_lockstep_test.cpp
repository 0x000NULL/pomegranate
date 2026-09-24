// Game-level lockstep of the EE JIT (M7, lane J): two Machines load the same
// Disgaea save state (runs/bench/disgaea5400.state, the 3D scene) with the
// scripted input, one interpreted and one with EeCore::jit on, and advance
// in the same short cycle budgets; after every step the whole EE state
// (registers, counters, delay state, pc ring, COP0/1/VU0) must match, EE
// RAM after every frame, and the whole-machine state_hash every
// kHashEvery frames and at the end. Needs the ISO in roms/ and the state
// file, so it is skipped by default; run it explicitly with the release
// test binary:
//   ps2emu_tests --test-case="EE jit: Disgaea lockstep" --no-skip
// (PS2EMU_LOCKSTEP_FRAMES overrides the frame count, default 300).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "common/input.h"
#include "common/memory.h"
#include "disc/block_device.h"
#include "disc/iso9660.h"
#include "disc/system_cnf.h"
#include "machine/machine.h"
#include "support/mips_bin.h"

using namespace ps2;
using ps2::test::find_repo_file;
using ps2::test::read_file_bytes;
using ps2::test::read_file_text;

namespace {

constexpr s64 kStepCycles = 4096;
constexpr u64 kHashEvery = 30;

std::unique_ptr<Machine> boot(const std::string& iso, const std::vector<u8>& state, const input::InputScript* script,
                              bool jit, std::string& err) {
    auto dev = disc::open_image(iso, &err);
    if (!dev) return nullptr;
    disc::Iso9660 fs;
    if (!fs.open(*dev, &err)) return nullptr;
    const disc::DirEntry* cnf = fs.find("SYSTEM.CNF");
    std::vector<u8> cnf_bytes;
    disc::SystemCnf sc;
    if (!cnf || !fs.read_file(*cnf, cnf_bytes) ||
        !disc::SystemCnf::parse(std::string_view(reinterpret_cast<const char*>(cnf_bytes.data()), cnf_bytes.size()), sc)) {
        err = "no SYSTEM.CNF BOOT2";
        return nullptr;
    }
    const disc::DirEntry* e = fs.find(sc.boot_path());
    std::vector<u8> elf;
    if (!e || !fs.read_file(*e, elf)) {
        err = "boot ELF unreadable";
        return nullptr;
    }
    MachineConfig cfg;
    cfg.libc_fio_hook = false;
    cfg.jit = jit;
    auto m = std::make_unique<Machine>(cfg);
    m->core().jit.enabled = jit;
    auto dev2 = disc::open_image(iso, &err);
    if (!dev2 || !m->attach_disc(std::move(dev2), &err)) return nullptr;
    if (!m->load_elf(elf, sc.boot2, &err)) return nullptr;
    if (!m->load_state(state, &err)) return nullptr;
    m->set_input(script);
    return m;
}

/// First differing EE field, or empty.
std::string ee_diff(const ee::EeState& a, const ee::EeState& b) {
    char buf[160];
    for (unsigned i = 0; i < 32; ++i)
        if (a.gpr[i].d[0] != b.gpr[i].d[0] || a.gpr[i].d[1] != b.gpr[i].d[1]) {
            std::snprintf(buf, sizeof buf, "r%u %016" PRIx64 "%016" PRIx64 " vs %016" PRIx64 "%016" PRIx64, i,
                          a.gpr[i].d[1], a.gpr[i].d[0], b.gpr[i].d[1], b.gpr[i].d[0]);
            return buf;
        }
#define PS2_CMP(expr)                                                     \
    if (!(a.expr == b.expr)) {                                            \
        std::snprintf(buf, sizeof buf, "%s differs", #expr);              \
        return buf;                                                       \
    }
    PS2_CMP(hi.d[0]) PS2_CMP(hi.d[1]) PS2_CMP(lo.d[0]) PS2_CMP(lo.d[1]) PS2_CMP(sa) PS2_CMP(pc) PS2_CMP(next_pc)
    PS2_CMP(delay_pc) PS2_CMP(branch_pending) PS2_CMP(in_delay_slot) PS2_CMP(cycles) PS2_CMP(instructions)
    PS2_CMP(pc_ring_pos) PS2_CMP(cop0.count_base) PS2_CMP(cop1.acc) PS2_CMP(cop1.fcr31) PS2_CMP(int_lines)
    PS2_CMP(halted) PS2_CMP(idle) PS2_CMP(cpcond0) PS2_CMP(stop) PS2_CMP(vu0.status) PS2_CMP(vu0.mac)
    PS2_CMP(vu0.clip) PS2_CMP(vu0.q) PS2_CMP(vu0.p) PS2_CMP(vu0.i) PS2_CMP(vu0.r)
#undef PS2_CMP
    if (std::memcmp(a.pc_ring, b.pc_ring, sizeof a.pc_ring) != 0) return "pc_ring differs";
    if (std::memcmp(a.cop0.r, b.cop0.r, sizeof a.cop0.r) != 0) return "cop0 differs";
    if (std::memcmp(a.cop1.fpr, b.cop1.fpr, sizeof a.cop1.fpr) != 0) return "fpr differs";
    if (std::memcmp(a.vu0.vf, b.vu0.vf, sizeof a.vu0.vf) != 0) return "vf differs";
    if (std::memcmp(a.vu0.vi, b.vu0.vi, sizeof a.vu0.vi) != 0) return "vi differs";
    if (std::memcmp(&a.vu0.acc, &b.vu0.acc, sizeof a.vu0.acc) != 0) return "acc differs";
    return {};
}

}  // namespace

TEST_CASE("EE jit: Disgaea lockstep" * doctest::skip()) {
    const auto iso = find_repo_file("roms/Disgaea - Hour of Darkness (USA).iso");
    const auto state_path = find_repo_file("runs/bench/disgaea5400.state");
    const auto input_path = find_repo_file("tests/regress/SLUS-20666/input.txt");
    if (iso.empty() || state_path.empty() || input_path.empty()) {
        MESSAGE("Disgaea ISO / runs/bench/disgaea5400.state / input not found; skipping");
        return;
    }
    std::vector<u8> state;
    REQUIRE(read_file_bytes(state_path, state));
    std::string text, err;
    REQUIRE(read_file_text(input_path, text));
    input::InputScript script;
    REQUIRE(script.parse(text, &err));
    u64 frames = 300;
    if (const char* f = std::getenv("PS2EMU_LOCKSTEP_FRAMES")) frames = std::strtoull(f, nullptr, 10);

    auto a = boot(iso.string(), state, &script, false, err);
    REQUIRE_MESSAGE(a, err);
    auto b = boot(iso.string(), state, &script, true, err);
    REQUIRE_MESSAGE(b, err);
    REQUIRE(a->state_hash() == b->state_hash());

    const u64 f0 = a->frames();
    u64 steps = 0, last_frame = f0, hashes = 0;
    bool same = true;
    while (a->frames() < f0 + frames && same) {
        RunBudget budget;
        budget.cycles = kStepCycles;
        const RunResult ra = a->run(budget);
        const RunResult rb = b->run(budget);
        ++steps;
        const std::string d = ee_diff(a->core().s, b->core().s);
        if (!d.empty() || ra.reason != rb.reason || a->frames() != b->frames()) {
            FAIL_CHECK("EE state diverged at step " << steps << " (frame " << a->frames() << ", cycle "
                                                  << a->core().s.cycles << ", pc " << a->core().s.pc << "): " << d);
            same = false;
            break;
        }
        if (a->frames() != last_frame) {
            last_frame = a->frames();
            if (std::memcmp(a->ee_mem().ram, b->ee_mem().ram, EeMemory::kRamSize) != 0) {
                FAIL_CHECK("EE RAM diverged by frame " << last_frame);
                same = false;
            } else if ((last_frame - f0) % kHashEvery == 0) {
                ++hashes;
                if (a->state_hash() != b->state_hash()) {
                    FAIL_CHECK("state_hash diverged at frame " << last_frame);
                    same = false;
                }
            }
        }
        if (ra.reason != StopReason::BudgetCycles) break;
    }
    CHECK(a->state_hash() == b->state_hash());
    MESSAGE("lockstep: " << (a->frames() - f0) << " frames, " << steps << " steps of " << kStepCycles
                         << " cycles, EE state equal after every step, RAM every frame, " << hashes + 1
                         << " state_hash checks; JIT dispatches " << b->core().jit.blocks_run << ", compiled "
                         << b->core().jit.blocks_compiled);
    CHECK(b->core().jit.blocks_run > 0);
}
