// M8 hang triage: the diagnostic recorders (common/triage.h), their
// wiring into the INTCs and the Machine, that they stay out of the state
// hash, and the report / verdict of machine/triage.h on a guest that parks
// both CPUs (a main thread that calls SleepThread with nobody to wake it).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <string>
#include <vector>

#include "common/triage.h"
#include "machine/machine.h"
#include "machine/triage.h"
// After machine.h: iop_regs.h opens ps2::iop::sif, which would shadow
// ::ps2::sif inside iop_hle.h.
#include "ee/ee_regs.h"
#include "iop/iop_regs.h"
#include "support/elf_builder.h"
#include "support/mips_asm.h"

using namespace ps2;
namespace as = ps2::test::mips_asm;
using ps2::test::build_elf32;
using ps2::test::ElfBuilderSegment;
using ps2::test::words_to_bytes;

namespace {

constexpr u32 kBase = 0x00100000u;
constexpr u32 V1 = 3;

std::vector<u8> make_elf(const std::vector<u32>& words) {
    ElfBuilderSegment seg;
    seg.vaddr = kBase;
    seg.flags = kPfR | kPfW | kPfX;
    seg.bytes = words_to_bytes(words);
    seg.memsz = static_cast<u32>(seg.bytes.size());
    seg.section_name = ".text";
    return build_elf32(kBase, {seg});
}

bool has_line(const std::string& text, const std::string& prefix) {
    size_t pos = 0;
    while (pos < text.size()) {
        size_t nl = text.find('\n', pos);
        if (nl == std::string::npos) nl = text.size();
        if (text.compare(pos, prefix.size(), prefix) == 0) return true;
        pos = nl + 1;
    }
    return false;
}

}  // namespace

TEST_CASE("triage: IrqLineStats counts raises and acks with the wired clock") {
    triage::IrqLineStats s;
    Cycles now = 100;
    s.clock = &now;
    CHECK(s.last_raise[3] == -1);
    s.on_raise(3);
    now = 150;
    s.on_raise(3);
    s.on_raise(40);  // out of range: ignored
    now = 170;
    s.on_ack((1u << 3) | (1u << 5));
    CHECK(s.raises[3] == 2);
    CHECK(s.last_raise[3] == 150);
    CHECK(s.acks[3] == 1);
    CHECK(s.acks[5] == 1);
    CHECK(s.last_ack[3] == 170);
    s.clear();
    CHECK(s.raises[3] == 0);
    CHECK(s.last_ack[3] == -1);
}

TEST_CASE("triage: RpcRing keeps the newest records in order and finds pending replies") {
    triage::RpcRing r;
    for (u32 i = 0; i < triage::RpcRing::kSize + 6; ++i) {
        triage::RpcRecord& rec = r.push(triage::rpc_kind::Call, static_cast<Cycles>(i));
        rec.pkt = 0x1000 + i;
        rec.cd = 0x2000;
    }
    CHECK(r.size() == triage::RpcRing::kSize);
    CHECK(r.at(0).seq == 7);
    CHECK(r.at(r.size() - 1).seq == triage::RpcRing::kSize + 6);
    CHECK(r.find_pending(0x1000, 0x2000) == nullptr);  // overwritten
    triage::RpcRecord* p = r.find_pending(0x1000 + triage::RpcRing::kSize + 5, 0x2000);
    REQUIRE(p != nullptr);
    p->state = triage::rpc_state::Done;
    CHECK(r.find_pending(0x1000 + triage::RpcRing::kSize + 5, 0x2000) == nullptr);
    r.clear();
    CHECK(r.size() == 0);
}

TEST_CASE("triage: INTC history is recorded but never enters the state hash") {
    MachineConfig cfg;
    Machine a(cfg), b(cfg);
    a.intc().raise(ee::intc::TIMER0);
    a.intc().ack(ee::intc::TIMER0);
    a.iop_intc().raise(iop::intc::CDVD);
    a.iop_intc().write(iop::intc::I_STAT, 4, ~iop::intc::bit(iop::intc::CDVD));
    CHECK(a.intc().diag().raises[ee::intc::TIMER0] == 1);
    CHECK(a.intc().diag().acks[ee::intc::TIMER0] == 1);
    CHECK(a.iop_intc().diag().raises[iop::intc::CDVD] == 1);
    CHECK(a.iop_intc().diag().acks[iop::intc::CDVD] == 1);
    CHECK(a.state_hash() == b.state_hash());
    a.reset();
    CHECK(a.intc().diag().raises[ee::intc::TIMER0] == 0);
}

TEST_CASE("triage: both CPUs parked -> a lost-wakeup verdict naming the sleeping EE thread") {
    MachineConfig cfg;
    Machine m(cfg);
    // main: SleepThread(); then spin (never reached: nothing wakes it).
    std::vector<u32> prog = {
        as::addiu(V1, 0, 0x32),
        as::syscall(),
        as::beq(0, 0, -1),
        as::nop(),
    };
    std::string err;
    REQUIRE(m.load_elf(make_elf(prog), "host:triage.elf", &err));
    RunBudget budget;
    budget.frames = 70;
    const u64 hash_before_report = [&] {
        m.run(budget);
        return m.state_hash();
    }();
    const std::string rep = triage_report(m);
    CHECK(m.state_hash() == hash_before_report);  // the report only reads
    CHECK(has_line(rep, "ee_threads: "));
    CHECK(has_line(rep, "ee_thread: 1 wait prio "));
    CHECK(rep.find("wait ee sleep") != std::string::npos);
    CHECK(has_line(rep, "iop_threads: "));
    CHECK(has_line(rep, "ee_intc: "));
    CHECK(has_line(rep, "ee_intc_line: 2 vblank_start "));
    CHECK(has_line(rep, "ee_dmac_ch: 5 sif0 "));
    CHECK(has_line(rep, "iop_intc: "));
    CHECK(has_line(rep, "iop_dmac: "));
    CHECK(has_line(rep, "iop_callbacks: "));
    CHECK(has_line(rep, "rpc_ee_to_iop_total: 0"));
    CHECK(has_line(rep, "rpc_iop_to_ee_total: 0"));
    CHECK(has_line(rep, "idle: "));
    CHECK(has_line(rep, "triage: lost wakeup: nobody signals ee thread 1 on ee sleep"));
    CHECK(m.triage_diag().frames >= 69);
}
