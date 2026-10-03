// DECISIONS #100: _LoadExecPS2 loads an ELF from the disc and starts it over
// the running program (argv = filename + the given args); a path the disc
// does not have stays the fatal stop it always was. _ExecPS2 itself is
// covered end to end by tests/mips/bin/ee_execps2.elf ("EE elf: own test
// programs").
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "disc/block_device.h"
#include "machine/machine.h"
#include "support/elf_builder.h"
#include "support/iso_builder.h"
#include "support/mips_asm.h"

using namespace ps2;
namespace A = ps2::test::mips_asm;

namespace {

constexpr u32 kA = 0x00100000u;       // boot program
constexpr u32 kB = 0x00200000u;       // the exec'd program
constexpr u32 kOut = 0x00300000u;     // where B records argc / argv
constexpr u32 kA0 = 4, kA1 = 5, kA2 = 6, kV1 = 3, kT0 = 8, kT1 = 9;

std::vector<u8> bytes_of(const std::vector<u32>& words) {
    std::vector<u8> b(words.size() * 4);
    std::memcpy(b.data(), words.data(), b.size());
    return b;
}

void li(std::vector<u32>& c, u32 reg, u32 v) {
    c.push_back(A::lui(reg, static_cast<s32>(v >> 16)));
    c.push_back(A::ori(reg, reg, static_cast<s32>(v & 0xFFFF)));
}

/// Exit-port write of `code` (tests/mips/ee/ps2test.h test_exit).
void exit_with(std::vector<u32>& c, u32 code) {
    li(c, kT0, 0x1000FFF0u);
    li(c, kT1, code);
    c.push_back(A::sw(kT1, kT0, 0));
    c.push_back(A::i(ps2::ee::opc::BEQ, 0, 0, -1));  // spin (never reached)
    c.push_back(A::nop());
}

/// A: LoadExecPS2(path, 1, {"arg"}); exit 99 if it returns.
std::vector<u8> boot_elf(const std::string& path) {
    std::vector<u32> c;
    const u32 data = kA + 0x400;  // path string; "arg" at +0x100; argv list at +0x180
    li(c, kA0, data);
    c.push_back(A::addiu(kA1, 0, 1));
    li(c, kA2, data + 0x180);
    c.push_back(A::addiu(kV1, 0, 6));
    c.push_back(A::syscall());
    c.push_back(A::nop());
    exit_with(c, 99);
    std::vector<u8> code = bytes_of(c);
    code.resize(0x600, 0);
    std::memcpy(&code[0x400], path.c_str(), path.size() + 1);
    std::memcpy(&code[0x500], "arg", 4);
    const u32 argv0 = data + 0x100;
    std::memcpy(&code[0x580], &argv0, 4);
    return test::build_elf32(kA, {{kA, kPfR | kPfX, code, static_cast<u32>(code.size()), ".text"}});
}

/// B: *kOut = a0 (argc), *(kOut + 4) = a1 (argv); exit 7.
std::vector<u8> exec_elf() {
    std::vector<u32> c;
    li(c, kT0, kOut);
    c.push_back(A::sw(kA0, kT0, 0));
    c.push_back(A::sw(kA1, kT0, 4));
    exit_with(c, 7);
    const std::vector<u8> code = bytes_of(c);
    return test::build_elf32(kB, {{kB, kPfR | kPfX, code, static_cast<u32>(code.size()), ".text"}});
}

struct Run {
    MachineConfig cfg;
    std::unique_ptr<Machine> m;
    RunResult r;

    explicit Run(const std::string& path) {
        cfg.libc_fio_hook = false;
        m = std::make_unique<Machine>(cfg);
        std::string err;
        std::vector<u8> iso = disc::testsupport::iso_of({{"B.ELF", exec_elf()}});
        REQUIRE(m->attach_disc(std::make_unique<disc::MemoryBlockDevice>(std::move(iso), disc::Media::DVD), &err));
        const std::vector<u8> a = boot_elf(path);
        REQUIRE_MESSAGE(m->load_elf(a, "cdrom0:\\A.ELF;1", &err), err);
        RunBudget budget;
        budget.frames = 5;
        r = m->run(budget);
    }
    u32 rd(u32 addr) const {
        u32 v;
        std::memcpy(&v, m->ee_mem().ram + addr, 4);
        return v;
    }
    std::string str(u32 addr) const { return reinterpret_cast<const char*>(m->ee_mem().ram + addr); }
};

}  // namespace

TEST_CASE("EE exec: LoadExecPS2 runs the disc ELF with argv = filename + args") {
    Run run("cdrom0:\\B.ELF;1");
    REQUIRE(run.r.reason == StopReason::GuestExit);
    CHECK(run.r.exit_code == 7);
    CHECK(run.rd(kOut) == 2);
    const u32 argv = run.rd(kOut + 4);
    CHECK(argv == Machine::kBootArgsAddr + 4);
    CHECK(run.str(run.rd(argv)) == "cdrom0:\\B.ELF;1");
    CHECK(run.str(run.rd(argv + 4)) == "arg");
    CHECK(run.rd(argv + 8) == 0);
    CHECK(run.m->core().s.gpr[29].w[0] == Machine::kBootStackTop);
}

TEST_CASE("EE exec: LoadExecPS2 of a file the disc does not have is fatal") {
    Run run("cdrom0:\\NOPE.ELF;1");
    CHECK(run.r.reason == StopReason::Fatal);
    CHECK(run.rd(kOut) == 0);
}
