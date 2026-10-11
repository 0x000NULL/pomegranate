// EE block JIT (ee/jit/ee_jit.h), lockstep against plain stepping: every
// program runs in a reference core (EeCore::step for every instruction:
// no block cache, no JIT) and in JIT cores (with and without block
// chaining), over the same run_to() slices and host-side pokes between
// slices. The architectural state (GPRs, HI/LO, SA, pc/next_pc/delay
// state, cycles, instructions, the pc ring, COP0/COP1/VU0 registers, stop
// state) and guest memory must be identical after every slice. Slice
// targets on every cycle put a stop point on every instruction boundary.
// Also: the decoded-block cache's self-modifying-code / MMIO / TLB /
// interrupt cases, and a randomized program generator over every
// instruction class the JIT treats specially (inline, light helper, COP2
// no-sync bodies, full helper, slow paths, branches in delay slots).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <algorithm>
#include <cstring>
#include <functional>
#include <memory>
#include <vector>

#include "common/ps2float_avx512.h"
#include "ee/ee_cop2_host.h"
#include "ee/ee_regs.h"
#include "support/ee_fixture.h"
#include "support/mips_asm.h"

using namespace ps2;
using namespace ps2::ee;
using ps2::test::EeFixture;
namespace as = ps2::test::mips_asm;

namespace {

constexpr u32 kA0 = mips::kA0, kA1 = mips::kA1, kT0 = mips::kT0, kV0 = mips::kV0, kV1 = mips::kV1;
constexpr u32 kBase = EeFixture::kBase;
constexpr u32 kData = 0x00200000u;
constexpr u32 kDev = 0x10000000u;

/// A device page whose accesses rewrite a word of guest RAM, like a DMA
/// kicked (or a FIFO drained) by a register access, and read back a
/// counter (side effect visible to the program).
struct PokeDevice final : public MmioHandler {
    EeBus* bus = nullptr;
    u32 poke_addr = 0;
    u32 poke_word = 0;
    bool on_read = false;
    u32 reads = 0;
    u64 read(u32, unsigned) override {
        if (on_read && bus && poke_addr) bus->write<u32>(poke_addr, poke_word);
        return ++reads;
    }
    void write(u32, unsigned, u64) override {
        if (!on_read && bus && poke_addr) bus->write<u32>(poke_addr, poke_word);
    }
    const char* name() const override { return "test.poke"; }
};

enum class Mode { Plain, Jit, JitNoChain };

struct Rig {
    EeFixture f;
    PokeDevice dev;
    explicit Rig(Mode m, bool spin = false) {
        f.core.blocks.enabled = m != Mode::Plain;
        f.core.spin.enabled = spin;
        f.core.jit.enabled = m != Mode::Plain;
        f.core.jit.chaining = m == Mode::Jit;
        dev.bus = &f.bus;
        f.bus.map_mmio(kDev, 0x100u, &dev);
    }
};

void check_same(const EeState& a, const EeState& b) {
    for (unsigned i = 0; i < 32; ++i) {
        CHECK(a.gpr[i].d[0] == b.gpr[i].d[0]);
        CHECK(a.gpr[i].d[1] == b.gpr[i].d[1]);
    }
    CHECK(a.hi.d[0] == b.hi.d[0]);
    CHECK(a.hi.d[1] == b.hi.d[1]);
    CHECK(a.lo.d[0] == b.lo.d[0]);
    CHECK(a.lo.d[1] == b.lo.d[1]);
    CHECK(a.sa == b.sa);
    CHECK(a.pc == b.pc);
    CHECK(a.next_pc == b.next_pc);
    CHECK(a.delay_pc == b.delay_pc);
    CHECK(a.branch_pending == b.branch_pending);
    CHECK(a.in_delay_slot == b.in_delay_slot);
    CHECK(a.cycles == b.cycles);
    CHECK(a.instructions == b.instructions);
    CHECK(a.pc_ring_pos == b.pc_ring_pos);
    CHECK(std::memcmp(a.pc_ring, b.pc_ring, sizeof a.pc_ring) == 0);
    CHECK(std::memcmp(a.cop0.r, b.cop0.r, sizeof a.cop0.r) == 0);
    CHECK(a.cop0.count_base == b.cop0.count_base);
    CHECK(std::memcmp(a.cop1.fpr, b.cop1.fpr, sizeof a.cop1.fpr) == 0);
    CHECK(a.cop1.acc == b.cop1.acc);
    CHECK(a.cop1.fcr31 == b.cop1.fcr31);
    CHECK(std::memcmp(a.vu0.vf, b.vu0.vf, sizeof a.vu0.vf) == 0);
    CHECK(std::memcmp(a.vu0.vi, b.vu0.vi, sizeof a.vu0.vi) == 0);
    CHECK(std::memcmp(&a.vu0.acc, &b.vu0.acc, sizeof a.vu0.acc) == 0);
    CHECK(a.vu0.status == b.vu0.status);
    CHECK(a.vu0.mac == b.vu0.mac);
    CHECK(a.vu0.clip == b.vu0.clip);
    CHECK(a.vu0.q == b.vu0.q);
    CHECK(a.vu0.i == b.vu0.i);
    CHECK(a.vu0.p == b.vu0.p);
    CHECK(a.vu0.r == b.vu0.r);
    CHECK(a.irq_recheck == b.irq_recheck);
    CHECK(a.stop == b.stop);
    CHECK(a.stop_code == b.stop_code);
    CHECK(a.halted == b.halted);
}

bool same_memory(const Rig& a, const Rig& b) {
    return std::memcmp(a.f.mem.ram + kBase, b.f.mem.ram + kBase, 0x2000) == 0 &&
           std::memcmp(a.f.mem.ram + kData, b.f.mem.ram + kData, 0x1000) == 0 &&
           std::memcmp(a.f.mem.ram, b.f.mem.ram, 0x1000) == 0;
}

using Setup = std::function<void(Rig&, size_t)>;

struct RunStats {
    u64 instructions = 0;  // executed by the reference core
    u64 jit_blocks = 0;    // blocks entered by the dispatcher (chained rig)
};

/// Runs `prog` at kBase in a plain core and in both JIT modes; `between`
/// runs before slice i on every rig.
RunStats run_all(const std::vector<u32>& prog, const std::vector<Cycles>& targets, const Setup& between = {},
             bool spin = false) {
    auto plain = std::make_unique<Rig>(Mode::Plain, spin);
    auto jit = std::make_unique<Rig>(Mode::Jit, spin);
    auto nochain = std::make_unique<Rig>(Mode::JitNoChain, spin);
    Rig* rigs[] = {plain.get(), jit.get(), nochain.get()};
    for (Rig* r : rigs) r->f.load(prog);
    for (size_t i = 0; i < targets.size(); ++i) {
        StopReason sr[3];
        for (int k = 0; k < 3; ++k) {
            if (between) between(*rigs[k], i);
            sr[k] = rigs[k]->f.core.run_to(targets[i]);
        }
        for (int k = 1; k < 3; ++k) {
            INFO("slice " << i << " target " << targets[i] << " jit mode " << k);
            CHECK(sr[0] == sr[k]);
            check_same(plain->f.core.s, rigs[k]->f.core.s);
            CHECK(same_memory(*plain, *rigs[k]));
            CHECK(plain->dev.reads == rigs[k]->dev.reads);
        }
        if (plain->f.core.s.halted) break;
    }
    return RunStats{plain->f.core.s.instructions, jit->f.core.jit.blocks_run};
}

std::vector<Cycles> every_cycle(Cycles n) {
    std::vector<Cycles> t;
    for (Cycles c = 1; c <= n; ++c) t.push_back(c);
    return t;
}

}  // namespace

TEST_CASE("EE jit: mixed ALU/load/store/branch loop matches plain stepping at every stop point") {
    const std::vector<u32> prog = {
        as::addiu(kT0, 0, 40),       // 0
        as::addiu(kA0, kA0, 3),      // 4  loop:
        as::sll(kA1, kA0, 2),        // 8
        as::addu(kV0, kA1, kA0),     // c
        as::sll(0, kV0, 1),          // 10 (writes r0: a no-op)
        as::lw(kV1, 0, 0x200),       // 14
        as::addu(kV1, kV1, kV0),     // 18
        as::sw(kV1, 0, 0x200),       // 1c
        as::special(opc::special::MULT, kV1, kA0, 0),  // 20
        as::special(opc::special::MFLO, 0, 0, kA1),    // 24
        as::addiu(kT0, kT0, -1),     // 28
        as::bnel(kT0, 0, -11),       // 2c -> 4
        as::addiu(kA0, kA0, 1),      // 30 slot (skipped when not taken)
        as::addiu(kV0, kV0, 7),      // 34
        mips::enc_j(kBase + 0x40),   // 38
        as::nop(),                   // 3c
        as::addiu(kV0, kV0, 1),      // 40
        as::beq(0, 0, -1),           // 44 -> 44: park
        as::nop(),
    };
    run_all(prog, every_cycle(600));
    run_all(prog, {7, 100, 101, 333, 1000});
}

TEST_CASE("EE jit: Count == Compare inside a block is not run past") {
    std::vector<u32> prog;
    for (int i = 0; i < 40; ++i) prog.push_back(as::addiu(kA0, kA0, i + 1));
    prog.push_back(as::beq(0, 0, -41));
    prog.push_back(as::nop());
    for (u32 cmp : {1u, 2u, 5u, 17u, 31u, 32u, 33u, 64u, 100u}) {
        run_all(prog, {3, 50, 90, 200, 400}, [cmp](Rig& r, size_t i) {
            if (i == 0) r.f.set_cop0(cop0::COMPARE, cmp);
        });
    }
}

TEST_CASE("EE jit: a store rewriting a later instruction of the same block takes effect") {
    const u32 patched = as::addiu(kV0, kV0, 100);
    for (u32 op : {opc::SW, opc::SD, opc::SQ, opc::SB}) {
        std::vector<u32> prog = {
            as::lui(kA0, static_cast<s32>(kBase >> 16)),  // 0
            as::lui(kA1, static_cast<s32>(patched >> 16)),  // 4
            as::ori(kA1, kA1, static_cast<s32>(patched & 0xFFFFu)),  // 8
            as::i(op, kA0, kA1, op == opc::SB ? 0x13 : 0x10),  // c: over +0x10 (SB: its top byte)
            as::addiu(kV0, kV0, 1),     // 10: rewritten before it runs
            as::addiu(kV0, kV0, 1),     // 14
            as::addiu(kV0, kV0, 1),     // 18
            as::addiu(kV0, kV0, 1),     // 1c
            as::beq(0, 0, -1),          // 20
            as::nop(),
        };
        if (op == opc::SB) prog[2] = as::ori(kA1, 0, static_cast<s32>(patched >> 24));
        run_all(prog, {100});
        run_all(prog, every_cycle(20));
    }
}

TEST_CASE("EE jit: code rewritten by the host between slices is recompiled") {
    const std::vector<u32> prog = {
        as::addiu(kV0, kV0, 1), as::addiu(kV1, kV1, 2), as::beq(0, 0, -3), as::nop(),
    };
    run_all(prog, {100, 200, 300, 400}, [](Rig& r, size_t i) {
        if (i == 1) r.f.bus.write<u32>(kBase + 4, as::addiu(kV1, kV1, 50));
        if (i == 2) std::memset(r.f.mem.ram + kBase, 0, 8);  // raw host write, e.g. an ELF load
    });
    // A chained successor rewritten: the chain notices on entry.
    const std::vector<u32> two = {
        as::addiu(kV0, kV0, 1), mips::enc_j(kBase + 0x10), as::nop(), as::nop(),
        as::addiu(kV1, kV1, 1), mips::enc_j(kBase), as::nop(),
    };
    run_all(two, {50, 51, 52, 150, 300}, [](Rig& r, size_t i) {
        if (i == 3) r.f.bus.write<u32>(kBase + 0x10, as::addiu(kV1, kV1, 9));
    });
}

TEST_CASE("EE jit: an MMIO store or load whose handler rewrites the block takes effect") {
    for (bool on_read : {false, true}) {
        const std::vector<u32> prog = {
            as::lui(kA0, 0x1000),                 // 0
            on_read ? as::lw(kT0, kA0, 0) : as::sw(kT0, kA0, 0),  // 4: the device rewrites +0x0c
            as::addiu(kV0, kV0, 1),               // 8
            as::addiu(kV0, kV0, 1),               // c: becomes addiu v0,v0,64
            as::beq(0, 0, -1),                    // 10
            as::nop(),
        };
        run_all(prog, {3, 50}, [on_read](Rig& r, size_t i) {
            if (i != 0) return;
            r.dev.on_read = on_read;
            r.dev.poke_addr = kBase + 0x0C;
            r.dev.poke_word = as::addiu(kV0, kV0, 64);
        });
    }
}

TEST_CASE("EE jit: a TLB remap between slices is seen through the verified words") {
    const u32 va = 0x00400000u;
    const std::vector<u32> page_a = {as::addiu(kV0, kV0, 1), as::beq(0, 0, -2), as::nop()};
    const std::vector<u32> page_b = {as::addiu(kV0, kV0, 9), as::beq(0, 0, -2), as::nop()};
    auto setup = [&](Rig& r) {
        for (size_t k = 0; k < page_a.size(); ++k) {
            r.f.bus.write<u32>(0x00500000u + 4u * static_cast<u32>(k), page_a[k]);
            r.f.bus.write<u32>(0x00600000u + 4u * static_cast<u32>(k), page_b[k]);
        }
        r.f.bus.tlb_map(va, 0x1000u, 0x00500000u);
        r.f.core.s.pc = va;
        r.f.core.s.next_pc = va + 4u;
    };
    auto plain = std::make_unique<Rig>(Mode::Plain);
    auto jit = std::make_unique<Rig>(Mode::Jit);
    setup(*plain);
    setup(*jit);
    for (int step = 0; step < 4; ++step) {
        if (step == 2) {
            plain->f.bus.tlb_map(va, 0x1000u, 0x00600000u);
            jit->f.bus.tlb_map(va, 0x1000u, 0x00600000u);
        }
        plain->f.core.run_to(30 * (step + 1));
        jit->f.core.run_to(30 * (step + 1));
        check_same(plain->f.core.s, jit->f.core.s);
    }
    CHECK(jit->f.r64(kV0) == plain->f.r64(kV0));
    CHECK(jit->f.core.jit.blocks_compiled >= 2);
}

TEST_CASE("EE jit: interrupts, syscalls and exceptions inside blocks match plain stepping") {
    std::vector<u32> prog = {
        as::addiu(kA0, kA0, 1), as::syscall(), as::addiu(kA0, kA0, 2), as::addiu(kA1, kA1, 3),
        as::beq(0, 0, -5),      as::addiu(kV0, kV0, 1),
    };
    run_all(prog, {5, 17, 40, 41, 80, 200}, [](Rig& r, size_t i) {
        if (i == 0) {
            r.f.bus.write<u32>(0x200, as::addiu(kV1, kV1, 5));
            r.f.bus.write<u32>(0x204, as::beq(0, 0, -2));
            r.f.bus.write<u32>(0x208, as::nop());
            r.f.set_cop0(cop0::STATUS, cop0::status::IE | cop0::status::EIE | cop0::status::IM2);
        }
        if (i == 3) r.f.core.set_int_line(0, true);
    });
    // Faults in the middle of a block: misaligned load/store, overflow,
    // trap, reserved instruction; each stops at the same instruction with
    // the same state (the same fatal dump), also in a delay slot.
    const u32 faults[] = {as::lw(kT0, kA0, 0),  as::sw(kT0, kA0, 0), as::add(kT0, kA1, kA1),
                          as::addi(kT0, kA1, 0x7FFF), as::teq(0, 0), 0xEC000000u /* opcode 0x3B: reserved */};
    for (u32 fault : faults) {
        run_all({as::addiu(kA0, 0, 3), as::lui(kA1, 0x7FFF), as::ori(kA1, kA1, 0xFFFF), as::addiu(kV0, kV0, 1), fault,
                 as::addiu(kV0, kV0, 1)},
                {50});
        run_all({as::addiu(kA0, 0, 3), as::lui(kA1, 0x7FFF), as::ori(kA1, kA1, 0xFFFF), as::beq(0, 0, 1), fault,
                 as::addiu(kV0, kV0, 1)},
                {50});
    }
}

TEST_CASE("EE jit: hook_pc inside a block falls back to the interpreter for that pc") {
    const std::vector<u32> prog = {as::addiu(kV0, kV0, 1), as::addiu(kV0, kV0, 2), as::addiu(kV0, kV0, 4),
                                   as::beq(0, 0, -4), as::nop()};
    run_all(prog, {3, 40, 41, 100}, [](Rig& r, size_t i) {
        if (i == 1) {
            r.f.core.s.hook_pc = kBase + 4;
            r.f.set64(mips::kRa, kBase + 8);
        }
    });
}

TEST_CASE("EE jit: branch-likely, and-link, register jumps and branches in delay slots") {
    const std::vector<u32> prog = {
        as::addiu(kA0, 0, 5),                  // 0
        as::jal(kBase + 0x40),                 // 4: call f
        as::addiu(kA1, kA1, 1),                // 8  slot
        as::bgezal(kA0, 2),                    // c: taken, links
        as::addiu(kV0, kV0, 3),                // 10 slot
        as::nop(),                             // 14 (skipped)
        as::addiu(kA0, kA0, -1),               // 18
        as::bgtzl(kA0, -8),                    // 1c -> 0 while a0 > 0 (likely)
        as::addiu(kV1, kV1, 1),                // 20 slot
        as::beq(0, 0, 2),                      // 24
        as::bne(kA0, 0, 5),                    // 28 branch in the delay slot (inner overrides)
        as::nop(),                             // 2c
        as::addiu(kT0, kT0, 1),                // 30
        as::beq(0, 0, -1),                     // 34 park
        as::nop(),                             // 38
        as::nop(),                             // 3c
        as::addiu(kV0, kV0, 10),               // 40 f:
        as::jalr(kT0, mips::kRa),              // 44 return via jalr (links t0)
        as::bltzall(kA0, 1),                   // 48 slot: not taken, links ra, skips its slot
        as::nop(),
    };
    run_all(prog, every_cycle(300));
    run_all(prog, {9, 70, 200, 1000});
}

TEST_CASE("EE jit: COP1, COP2 macro, MMI and mul/div classes") {
    // No Cop2Host: VU0 never runs, the COP2 sync is a no-op.
    std::vector<u32> prog = {
        as::lui(kA0, static_cast<s32>(kData >> 16)),          // data pointer
        as::lui(kT0, 0x3FC0),                                 // 1.5f
        as::mtc1(kT0, 1),
        as::cop1_s(opc::cop1::s::ADD, 1, 1, 2),               // f2 = f1 + f1
        as::cop1_s(opc::cop1::s::MUL, 2, 1, 3),               // f3 = f1 * f2
        as::swc1(3, kA0, 0x40),
        as::lwc1(4, kA0, 0x40),
        as::mfc1(kV0, 4),
        as::lqc2(1, kA0, 0x80),
        as::lqc2(2, kA0, 0x90),
        as::cop2_s1(opc::cop2::s1::VADD, 0xF, 2, 1, 3),       // vf3 = vf1 + vf2
        as::cop2_s1(opc::cop2::s1::VMUL, 0xE, 3, 1, 4),       // vf4.xyz = vf1 * vf3
        as::cop2_s2(opc::cop2::s2::VMULAbc, 0xF, 2, 1),       // ACC = vf1 * vf2.x
        as::cop2_s1(opc::cop2::s1::VMADDbc | 1u, 0xF, 3, 4, 5),  // vf5 = ACC + vf4 * vf3.y
        as::cop2_s2(opc::cop2::s2::VDIV, 0x3 << 2, 5, 4),     // Q = vf4.w / vf5.x (fsf/ftf in dest)
        as::cop2_s1(opc::cop2::s1::VMULq, 0xF, 0, 5, 6),
        as::cop2_s2(opc::cop2::s2::VCLIP, 0xE, 6, 5),
        as::cop2_s2(opc::cop2::s2::VFTOI4, 0xF, 7, 6),
        as::qmfc2(kV1, 7),
        as::cfc2(kA1, 17),                                    // MAC
        as::cfc2(0, 16),                                      // STATUS into r0
        as::qmtc2(kV1, 8),
        as::sqc2(8, kA0, 0xA0),
        as::sqc2(0, kA0, 0xB0),                               // vf0 constant
        as::ctc2(kA1, 21),                                    // I
        as::cop2_s1(opc::cop2::s1::VADDi, 0xF, 0, 8, 9),
        // M12 S6: the inline COP2 paths - the no-ops, vf0 moves, MFC1 into
        // r0, and edge operands that send the inline FMAC to its cold path.
        as::cop2_s2(opc::cop2::s2::VNOP, 0, 0, 0),
        as::cop2_s2(opc::cop2::s2::VWAITQ, 0, 0, 0),
        as::qmfc2(kT0, 0),                                    // (0, 0, 0, 1.0)
        as::qmtc2(kT0, 0),                                    // ignored
        as::mfc1(0, 4),
        as::lqc2(10, kA0, 0x100),
        as::lqc2(11, kA0, 0x110),
        as::cop2_s1(opc::cop2::s1::VADD, 0xF, 11, 10, 12),
        as::cop2_s1(opc::cop2::s1::VMUL, 0xF, 11, 10, 13),
        as::cop2_s2(opc::cop2::s2::VMADDAbc | 2u, 0xB, 11, 12),  // ACC.xzw = ACC + vf12 * vf11.z
        as::cop2_s1(opc::cop2::s1::VSUBq, 0x5, 0, 13, 14),     // vf14.yw = vf13 - Q
        as::cop2_s2(opc::cop2::s2::VMSUBAbc | 3u, 0xF, 12, 13),
        as::qmfc2(kV1, 14),
        as::special(opc::special::MULT, kV0, kV1, kT0),
        as::special(opc::special::DIVU, kV1, kA1, 0),
        as::special(opc::special::MFHI, 0, 0, kA1),
        as::mmi2(opc::mmi::mmi2::PAND, kV1, kA1, kT0),
        as::mmi0(opc::mmi::mmi0::PADDW, kV1, kT0, kV0),
        as::mmi3(opc::mmi::mmi3::POR, kV0, kT0, 0),            // writes r0
        as::mult1(kV0, kV1, kA1),
        as::mflo1(kT0),
        as::sq(kV0, kA0, 0xC0),
        as::lq(kV1, kA0, 0xC0),
        as::beq(0, 0, -49),
        as::cop2_s1(opc::cop2::s1::VSUB, 0xF, 9, 3, 3),       // COP2 in a delay slot
    };
    auto init = [](Rig& r, size_t i) {
        if (i != 0) return;
        for (u32 k = 0; k < 64; ++k) r.f.bus.write<u32>(kData + 0x80 + 4 * k, 0x3F800000u + k * 0x00100000u);
        // Edge operands: a denormal, the 0xFF exponent, -0, MAX, the smallest normal.
        const u32 edge[8] = {0x00000001u, 0x7F800000u, 0x80000000u, 0x3F800000u,
                             0x7F7FFFFFu, 0x00800000u, 0xFF800000u, 0x40000000u};
        for (u32 k = 0; k < 8; ++k) r.f.bus.write<u32>(kData + 0x100 + 4 * k, edge[k]);
    };
    run_all(prog, every_cycle(250), init);
    run_all(prog, {5, 60, 61, 500, 3000}, init);
    // The SSE2 inline FMAC bodies too: a host without AVX-512 runs only those.
    const bool was = ps2f::avx512::enabled();
    ps2f::avx512::set_enabled(false);
    run_all(prog, {5, 60, 61, 500, 3000}, init);
    ps2f::avx512::set_enabled(was);
}

namespace {

/// VU0 busy until the first sync, which ends its program and asks the EE
/// to stop, as Machine's sync does when the end kicks a DMA whose event
/// lands inside the EE's slice (Machine::ee_horizon).
struct StopOnSync final : public Cop2Host {
    EeCore* core = nullptr;
    bool busy = true;
    void sync(Cycles) override {
        if (!busy) return;
        busy = false;
        core->request_stop(StopReason::SliceDone, 0);
    }
    bool vu0_busy() const override { return busy; }
    void vu0_wait() override {}
    void vu0_wait_mbit() override {}
    void vu0_start(u32) override {}
    void vu1_start(u32) override {}
    void write_fbrst(u32) override {}
    u32 vpu_stat() const override { return busy ? 1u : 0u; }
};

}  // namespace

TEST_CASE("EE jit: a stop asked for by the COP2 sync ends the run there, as stepping does") {
    const std::vector<u32> prog = {
        as::addiu(kV0, kV0, 1),
        as::cop2_s1(opc::cop2::s1::VADD, 0xF, 2, 1, 3),  // the first COP2 op of the run: syncs VU0
        as::addiu(kV0, kV0, 2),
        as::addiu(kV1, kV1, 3),
        as::beq(0, 0, -1),  // park
        as::nop(),
    };
    std::vector<std::unique_ptr<StopOnSync>> hosts;
    auto wire = [&](Rig& r, size_t i) {
        if (i != 0) return;
        hosts.push_back(std::make_unique<StopOnSync>());
        hosts.back()->core = &r.f.core;
        r.f.core.cop2 = hosts.back().get();
    };
    run_all(prog, {1000, 2000}, wire);
    hosts.clear();
    run_all(prog, every_cycle(40), wire);
}

TEST_CASE("EE jit: randomized programs match plain stepping") {
    // xorshift64 (test-only; deterministic).
    u64 seed = 0x9E3779B97F4A7C15ull;
    auto rnd = [&seed]() {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        return seed;
    };
    auto pick = [&rnd](u32 n) { return static_cast<u32>(rnd() % n); };
    // Data registers r1..r12; r20 = data pointer, r21 = code pointer,
    // r23 = device pointer, r24 = a valid instruction word, r31 = link.
    auto reg = [&]() { return pick(8) == 0 ? 0u : 1u + pick(12); };
    auto dst = [&]() { return pick(10) == 0 ? 0u : 1u + pick(12); };
    namespace sp = opc::special;
    RunStats total;
    int full_runs = 0;
    for (int prog_no = 0; prog_no < 60; ++prog_no) {
        const u32 len = 48 + pick(80);
        std::vector<u32> prog;
        for (u32 k = 0; k < len; ++k) {
            const u32 left = len - k;  // instructions after this one, incl. itself
            auto fwd = [&]() { return static_cast<s32>(1 + pick(left > 3 ? std::min(left - 2, 10u) : 1u)); };
            auto back = [&]() { return -static_cast<s32>(1 + pick(std::min(k + 1, 12u))); };
            const u32 c = pick(100);
            u32 w;
            if (c < 30) {
                static const u32 fns[] = {sp::SLL,  sp::SRL,  sp::SRA,   sp::SLLV,  sp::SRLV,  sp::SRAV,   sp::MOVZ,
                                          sp::MOVN, sp::MFHI, sp::MFLO,  sp::MTHI,  sp::MTLO,  sp::DSLLV,  sp::DSRLV,
                                          sp::DSRAV, sp::ADDU, sp::SUBU, sp::AND,   sp::OR,    sp::XOR,    sp::NOR,
                                          sp::MFSA, sp::MTSA, sp::SLT,   sp::SLTU,  sp::DADDU, sp::DSUBU,  sp::DSLL,
                                          sp::DSRL, sp::DSRA, sp::DSLL32, sp::DSRL32, sp::DSRA32, sp::SYNC};
                w = as::special(fns[pick(sizeof fns / sizeof fns[0])], reg(), reg(), dst(), pick(32));
            } else if (c < 45) {
                static const u32 ops[] = {opc::ADDIU, opc::SLTI, opc::SLTIU, opc::ANDI, opc::ORI,
                                          opc::XORI,  opc::LUI,  opc::DADDIU};
                w = as::i(ops[pick(8)], reg(), dst(), static_cast<s32>(static_cast<s16>(rnd())));
            } else if (c < 58) {
                static const u32 ops[] = {opc::LB, opc::LBU, opc::LH, opc::LHU, opc::LW, opc::LWU, opc::LD, opc::LQ,
                                          opc::SB, opc::SH,  opc::SW, opc::SD,  opc::SQ, opc::LWC1, opc::SWC1,
                                          opc::LWL, opc::LWR, opc::SWL, opc::SWR, opc::LDL, opc::SDR};
                const u32 op = ops[pick(sizeof ops / sizeof ops[0])];
                const u32 base = pick(20) == 0 ? 23u : 20u;  // sometimes the device page
                s32 off = static_cast<s32>(pick(0x100)) & ~0xF;
                if (pick(40) != 0) off |= static_cast<s32>(pick(16)) & ~7;  // mostly aligned
                else off |= static_cast<s32>(pick(16));
                if (op == opc::SQ || op == opc::LQ) off &= ~0xF;
                const bool fp = op == opc::LWC1 || op == opc::SWC1;
                w = as::i(op, base, fp ? pick(8) : (op >= opc::SB && op <= opc::SD ? reg() : dst()), off);
            } else if (c < 68) {
                switch (pick(8)) {
                    case 0: w = as::beq(reg(), reg(), pick(3) == 0 ? back() : fwd()); break;
                    case 1: w = as::bne(reg(), reg(), pick(3) == 0 ? back() : fwd()); break;
                    case 2: w = as::i(opc::BEQL + pick(4), reg(), 0, fwd()); break;
                    case 3: w = as::regimm(pick(2) ? opc::regimm::BLTZ + pick(4) : opc::regimm::BLTZAL + pick(4), reg(), fwd()); break;
                    case 4: w = as::jal(kBase + 4u * (k + static_cast<u32>(fwd()))); break;
                    case 5: w = mips::enc_j(kBase + 4u * (k + static_cast<u32>(fwd()))); break;
                    case 6: w = as::i(opc::BLEZ + pick(2), reg(), 0, fwd()); break;
                    default: w = pick(2) ? as::jr(mips::kRa) : as::jalr(1 + pick(12), mips::kRa); break;
                }
            } else if (c < 76) {
                switch (pick(8)) {
                    case 0: w = as::special(sp::MULT + pick(2), reg(), reg(), dst()); break;
                    case 1: w = as::special(sp::DIV + pick(2), reg(), reg(), 0); break;
                    case 2: w = as::mmi0(pick(8), reg(), reg(), dst()); break;
                    case 3: w = as::mmi2(opc::mmi::mmi2::PAND + pick(2), reg(), reg(), dst()); break;
                    case 4: w = as::mmi3(opc::mmi::mmi3::POR, reg(), reg(), dst()); break;
                    case 5: w = as::mtsab(reg(), static_cast<s32>(pick(32))); break;
                    case 6: w = as::mult1(reg(), reg(), dst()); break;
                    default: w = as::pmfhl(pick(3), dst()); break;
                }
            } else if (c < 86) {
                switch (pick(8)) {
                    case 0: w = as::qmtc2(reg(), 1 + pick(8)); break;
                    case 1: w = as::qmfc2(dst(), pick(9)); break;
                    case 2: w = as::cop2_s1(opc::cop2::s1::VADD + pick(8), 1 + pick(15), pick(9), pick(9), pick(9)); break;
                    case 3: w = as::cop2_s1(pick(0x1C), 1 + pick(15), pick(9), pick(9), pick(9)); break;
                    case 4: w = as::cop2_s2(pick(0x28), 1 + pick(15), pick(9), pick(9)); break;
                    case 5: w = as::cfc2(dst(), 16 + pick(4)); break;
                    case 6: w = pick(2) ? as::lqc2(pick(9), 20, static_cast<s32>(pick(16)) * 16) : as::sqc2(pick(9), 20, static_cast<s32>(pick(16)) * 16); break;
                    default: w = as::cop2_s2(opc::cop2::s2::VDIV + pick(3), pick(16), pick(9), pick(9)); break;
                }
            } else if (c < 92) {
                switch (pick(4)) {
                    case 0: w = as::mtc1(reg(), pick(8)); break;
                    case 1: w = as::mfc1(dst(), pick(8)); break;
                    case 2: w = as::cop1_s(pick(8), pick(8), pick(8), pick(8)); break;
                    default: w = as::bc1(pick(4), fwd()); break;
                }
            } else if (c < 94) {
                // Self-modifying code: a valid instruction over a later one.
                w = as::sw(24, 21, static_cast<s32>(4 * (k + static_cast<u32>(fwd()))));
            } else if (c < 95) {
                const u32 rare[] = {as::add(dst(), reg(), reg()), as::addi(dst(), reg(), 0x4000),
                                           as::dadd(dst(), reg(), reg()), as::tne(reg(), reg()), as::syscall()};
                w = rare[pick(5)];
            } else {
                w = as::nop();
            }
            prog.push_back(w);
        }
        prog.push_back(mips::enc_j(kBase));
        prog.push_back(as::addiu(1, 1, 1));
        auto init = [prog_no](Rig& r, size_t i) {
            if (i != 0) return;
            u64 s = 0x1234567ull + static_cast<u64>(prog_no) * 7919u;
            for (u32 n = 1; n <= 12; ++n) {
                s = s * 6364136223846793005ull + 1442695040888963407ull;
                r.f.core.s.gpr[n].d[0] = (n & 3) == 0 ? (s >> 40) : s;
                r.f.core.s.gpr[n].d[1] = s * 3u;
            }
            r.f.core.s.gpr[20].d[0] = kData;
            r.f.core.s.gpr[21].d[0] = kBase;
            r.f.core.s.gpr[23].d[0] = kDev;
            r.f.core.s.gpr[24].d[0] = as::addiu(3, 3, 7);
            r.f.core.s.gpr[31].d[0] = kBase + 8;
            for (u32 k = 0; k < 0x400; ++k) r.f.bus.write<u32>(kData + 4 * k, static_cast<u32>(k * 0x01010101u) ^ 0x3F800000u);
        };
        INFO("program " << prog_no);
        const RunStats st = run_all(prog, {1, 2, 3, 10, 33, 34, 100, 250, 251, 700, 1500, 4000}, init);
        total.instructions += st.instructions;
        total.jit_blocks += st.jit_blocks;
        if (st.instructions >= 4000) ++full_runs;
        if (prog_no % 10 == 0) run_all(prog, every_cycle(300), init);
        if (prog_no % 7 == 0) run_all(prog, {100, 2000, 8000}, init, /*spin=*/true);
    }
    MESSAGE("random programs: " << total.instructions << " instructions, " << total.jit_blocks
                                << " JIT dispatches, " << full_runs << "/60 ran all 4000 cycles");
    CHECK(full_runs >= 20);
    CHECK(total.jit_blocks > 1000);
}
