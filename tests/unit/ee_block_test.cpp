// Decoded-block cache (ee_block.h): every program runs twice, once through
// the block executor and once through plain EeCore::step (blocks.enabled =
// false; the idle-loop skip is off in both), over the same run_to() slices
// and host-side pokes between slices. The architectural state must be
// identical after every slice, including when guest code is rewritten by
// the program itself, by a host write between slices (DMA, HLE, ELF load),
// by an MMIO handler during a store or a load, or remapped by the TLB.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <functional>
#include <memory>
#include <vector>

#include "ee/ee_block.h"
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

/// A device page at 0x10000000 whose accesses rewrite a word of guest RAM,
/// like a DMA kicked (or a FIFO drained) by a register access.
struct PokeDevice final : public MmioHandler {
    EeBus* bus = nullptr;
    u32 poke_addr = 0;
    u32 poke_word = 0;
    bool on_read = false;
    u64 read(u32, unsigned) override {
        if (on_read && bus) bus->write<u32>(poke_addr, poke_word);
        return 0;
    }
    void write(u32, unsigned, u64) override {
        if (!on_read && bus) bus->write<u32>(poke_addr, poke_word);
    }
    const char* name() const override { return "test.poke"; }
};

struct Rig {
    EeFixture f;
    PokeDevice dev;
    explicit Rig(bool blocks) {
        f.core.blocks.enabled = blocks;
        f.core.spin.enabled = false;
        dev.bus = &f.bus;
        f.bus.map_mmio(0x10000000u, 0x100u, &dev);
    }
};

void check_same(const EeState& a, const EeState& b) {
    for (unsigned i = 0; i < 32; ++i) {
        CHECK(a.gpr[i].d[0] == b.gpr[i].d[0]);
        CHECK(a.gpr[i].d[1] == b.gpr[i].d[1]);
    }
    CHECK(a.hi.d[0] == b.hi.d[0]);
    CHECK(a.lo.d[0] == b.lo.d[0]);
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
    CHECK(a.irq_recheck == b.irq_recheck);
    CHECK(a.stop == b.stop);
    CHECK(a.halted == b.halted);
}

void run_both(const std::vector<u32>& prog, const std::vector<Cycles>& targets,
              const std::function<void(Rig&, size_t)>& between = [](Rig&, size_t) {}) {
    auto plain = std::make_unique<Rig>(false);
    auto fast = std::make_unique<Rig>(true);
    plain->f.load(prog);
    fast->f.load(prog);
    for (size_t i = 0; i < targets.size(); ++i) {
        between(*plain, i);
        between(*fast, i);
        const StopReason a = plain->f.core.run_to(targets[i]);
        const StopReason b = fast->f.core.run_to(targets[i]);
        CHECK(a == b);
        check_same(plain->f.core.s, fast->f.core.s);
        CHECK(std::memcmp(plain->f.mem.ram, fast->f.mem.ram, 0x10000) == 0);
    }
}

/// Every cycle target from 1 to n: stop points land on every instruction
/// boundary, inside stretches of simple instructions too.
std::vector<Cycles> every_cycle(Cycles n) {
    std::vector<Cycles> t;
    for (Cycles c = 1; c <= n; ++c) t.push_back(c);
    return t;
}

}  // namespace

TEST_CASE("EE block: mixed ALU/load/store/branch loop matches plain stepping at every stop point") {
    // loop: 6 simple ops, a load, a store, more simple ops, a likely branch
    // whose slot is skipped on exit, nops written to r0, mult/mflo.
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
    run_both(prog, every_cycle(600));
    run_both(prog, {7, 100, 101, 333, 1000});
}

TEST_CASE("EE block: Count == Compare inside a stretch of simple instructions is not run past") {
    std::vector<u32> prog;
    for (int i = 0; i < 40; ++i) prog.push_back(as::addiu(kA0, kA0, i + 1));
    prog.push_back(as::beq(0, 0, -41));
    prog.push_back(as::nop());
    for (u32 cmp : {1u, 2u, 5u, 17u, 31u, 32u, 33u, 64u, 100u}) {
        run_both(prog, {3, 50, 90, 200, 400}, [cmp](Rig& r, size_t i) {
            if (i == 0) r.f.set_cop0(cop0::COMPARE, cmp);
        });
    }
}

TEST_CASE("EE block: a store rewriting a later instruction of the same block takes effect") {
    // sw a1 over the instruction at +0x10 (addiu v0,v0,1 -> addiu v0,v0,100).
    const u32 patched = as::addiu(kV0, kV0, 100);
    const std::vector<u32> prog = {
        as::lui(kA0, static_cast<s32>(kBase >> 16)),  // 0
        as::lui(kA1, static_cast<s32>(patched >> 16)),  // 4
        as::ori(kA1, kA1, static_cast<s32>(patched & 0xFFFFu)),  // 8
        as::sw(kA1, kA0, 0x10),     // c
        as::addiu(kV0, kV0, 1),     // 10: rewritten before it runs
        as::addiu(kV0, kV0, 1),     // 14
        as::beq(0, 0, -1),          // 18
        as::nop(),
    };
    run_both(prog, {100});
    auto r = std::make_unique<Rig>(true);
    r->f.load(prog);
    r->f.core.run_to(100);
    CHECK(r->f.r64(kV0) == 101);
    run_both(prog, every_cycle(20));
}

TEST_CASE("EE block: code rewritten by the host between slices (DMA/HLE) is re-decoded") {
    const std::vector<u32> prog = {
        as::addiu(kV0, kV0, 1), as::addiu(kV1, kV1, 2), as::beq(0, 0, -3), as::nop(),
    };
    run_both(prog, {100, 200, 300, 400}, [](Rig& r, size_t i) {
        if (i == 1) r.f.bus.write<u32>(kBase + 4, as::addiu(kV1, kV1, 50));
        if (i == 2) std::memset(r.f.mem.ram + kBase, 0, 8);  // raw host write, e.g. an ELF load
    });
    auto r = std::make_unique<Rig>(true);
    r->f.load(prog);
    r->f.core.run_to(100);
    r->f.bus.write<u32>(kBase + 4, as::addiu(kV1, kV1, 50));
    const u64 before = r->f.r64(kV1);
    r->f.core.run_to(104);
    CHECK(r->f.r64(kV1) == before + 50);
}

TEST_CASE("EE block: an MMIO store or load whose handler rewrites the block takes effect") {
    for (bool on_read : {false, true}) {
        const std::vector<u32> prog = {
            as::lui(kA0, 0x1000),                 // 0
            on_read ? as::lw(kT0, kA0, 0) : as::sw(kT0, kA0, 0),  // 4: the device rewrites +0x0c
            as::addiu(kV0, kV0, 1),               // 8
            as::addiu(kV0, kV0, 1),               // c: becomes addiu v0,v0,64
            as::beq(0, 0, -1),                    // 10
            as::nop(),
        };
        run_both(prog, {3, 50}, [on_read](Rig& r, size_t i) {
            if (i != 0) return;
            r.dev.on_read = on_read;
            r.dev.poke_addr = kBase + 0x0C;
            r.dev.poke_word = as::addiu(kV0, kV0, 64);
        });
        auto r = std::make_unique<Rig>(true);
        r->dev.on_read = on_read;
        r->dev.poke_addr = kBase + 0x0C;
        r->dev.poke_word = as::addiu(kV0, kV0, 64);
        r->f.load(prog);
        r->f.core.run_to(50);
        CHECK(r->f.r64(kV0) == 65);
    }
}

TEST_CASE("EE block: a TLB remap between slices is seen through the verified words") {
    // Code at virtual 0x00400000; two physical pages hold different code.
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
    auto plain = std::make_unique<Rig>(false);
    auto fast = std::make_unique<Rig>(true);
    setup(*plain);
    setup(*fast);
    for (int step = 0; step < 4; ++step) {
        if (step == 2) {
            plain->f.bus.tlb_map(va, 0x1000u, 0x00600000u);
            fast->f.bus.tlb_map(va, 0x1000u, 0x00600000u);
        }
        plain->f.core.run_to(30 * (step + 1));
        fast->f.core.run_to(30 * (step + 1));
        check_same(plain->f.core.s, fast->f.core.s);
    }
    CHECK(fast->f.r64(kV0) == plain->f.r64(kV0));
}

TEST_CASE("EE block: interrupts, syscalls and exceptions inside blocks match plain stepping") {
    // Status: IE | EIE | IM2 so INT0 is deliverable; the vector at
    // 0x80000200 (RAM 0x200) holds an ERET-free handler that just loops.
    std::vector<u32> prog = {
        as::addiu(kA0, kA0, 1), as::syscall(), as::addiu(kA0, kA0, 2), as::addiu(kA1, kA1, 3),
        as::beq(0, 0, -5),      as::addiu(kV0, kV0, 1),
    };
    run_both(prog, {5, 17, 40, 41, 80, 200}, [](Rig& r, size_t i) {
        if (i == 0) {
            r.f.bus.write<u32>(0x200, as::addiu(kV1, kV1, 5));
            r.f.bus.write<u32>(0x204, as::beq(0, 0, -2));
            r.f.bus.write<u32>(0x208, as::nop());
            r.f.set_cop0(cop0::STATUS, cop0::status::IE | cop0::status::EIE | cop0::status::IM2);
        }
        if (i == 3) r.f.core.set_int_line(0, true);
    });
    // A misaligned load in the middle of a block raises (fatal) at the same
    // instruction with the same state.
    run_both({as::addiu(kA0, 0, 3), as::addiu(kA1, kA1, 1), as::lw(kT0, kA0, 0), as::addiu(kA1, kA1, 1)}, {50});
}

TEST_CASE("EE block: hook_pc inside a block falls back to step() for that pc") {
    const std::vector<u32> prog = {as::addiu(kV0, kV0, 1), as::addiu(kV0, kV0, 2), as::addiu(kV0, kV0, 4),
                                   as::beq(0, 0, -4), as::nop()};
    run_both(prog, {3, 40, 41, 100}, [](Rig& r, size_t i) {
        if (i == 1) {
            r.f.core.s.hook_pc = kBase + 4;
            r.f.set64(mips::kRa, kBase + 8);
        }
    });
}
