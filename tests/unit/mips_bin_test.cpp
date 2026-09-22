// Cross-validates the static syscall scanner against real ps2dev codegen:
// tests/mips/bin/ee_syscalls_probe.elf is built from ee/syscalls_probe.c.
// Skips (with a message) if the committed ELFs are not reachable from the
// test's working directory.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstdio>
#include <filesystem>
#include <vector>

#include "common/elf.h"
#include "common/recon_scan.h"

namespace {

bool read_file(const std::filesystem::path& p, std::vector<ps2::u8>& out) {
    FILE* f = std::fopen(p.string().c_str(), "rb");
    if (!f) return false;
    std::fseek(f, 0, SEEK_END);
    long n = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    out.resize(n > 0 ? static_cast<size_t>(n) : 0);
    size_t got = out.empty() ? 0 : std::fread(out.data(), 1, out.size(), f);
    std::fclose(f);
    return got == out.size();
}

std::filesystem::path find_mips_bin(const char* name) {
    const char* candidates[] = {"tests/mips/bin", "../../../../tests/mips/bin", "../../../tests/mips/bin",
                                "/work/tests/mips/bin"};
    for (const char* c : candidates) {
        std::filesystem::path p = std::filesystem::path(c) / name;
        std::error_code ec;
        if (std::filesystem::exists(p, ec)) return p;
    }
    return {};
}

const ps2::SyscallHistEntry* find_entry(const ps2::SyscallHistogram& h, ps2::u32 number, bool ivariant) {
    for (const auto& e : h.entries)
        if (e.number == number && e.ivariant == ivariant) return &e;
    return nullptr;
}

}  // namespace

TEST_CASE("syscall scanner on real ps2dev codegen (ee_syscalls_probe.elf)") {
    auto p = find_mips_bin("ee_syscalls_probe.elf");
    if (p.empty()) {
        MESSAGE("tests/mips/bin/ee_syscalls_probe.elf not found; skipping");
        return;
    }
    std::vector<ps2::u8> data;
    REQUIRE(read_file(p, data));
    ps2::ElfFile elf;
    std::string err;
    REQUIRE(elf.parse(data, &err));
    CHECK(elf.entry() == 0x00100000u);

    auto h = ps2::scan_syscalls(elf);
    // See the comment block in tests/mips/ee/syscalls_probe.c.
    const auto* setup_thread = find_entry(h, 0x3C, false);
    const auto* setup_heap = find_entry(h, 0x3D, false);
    const auto* flush = find_entry(h, 0x64, false);
    const auto* iwakeup = find_entry(h, 0x34, true);
    const auto* create = find_entry(h, 0x20, false);
    REQUIRE(setup_thread);
    REQUIRE(setup_heap);
    REQUIRE(flush);
    REQUIRE(iwakeup);
    REQUIRE(create);
    CHECK(setup_thread->count == 1);
    CHECK(setup_heap->count == 1);
    CHECK(flush->count == 2);
    CHECK(iwakeup->count == 1);
    CHECK(create->count == 1);
    CHECK(h.unknown == 0);
    CHECK(h.total == 6);
    CHECK(h.distinct == 5);
    CHECK(std::string(flush->name ? flush->name : "") == "FlushCache");
    // ps2sdk names the interrupt-context stub "_iWakeupThread"; accept either spelling.
    const std::string iname = iwakeup->name ? iwakeup->name : "";
    CHECK(iname.find("iWakeupThread") != std::string::npos);
}

TEST_CASE("hello ELF layout (ee_hello.elf)") {
    auto p = find_mips_bin("ee_hello.elf");
    if (p.empty()) {
        MESSAGE("tests/mips/bin/ee_hello.elf not found; skipping");
        return;
    }
    std::vector<ps2::u8> data;
    REQUIRE(read_file(p, data));
    ps2::ElfFile elf;
    std::string err;
    REQUIRE(elf.parse(data, &err));
    CHECK(elf.entry() == 0x00100000u);
    REQUIRE(elf.segments().size() >= 1);
    const auto& seg = elf.segments()[0];
    CHECK(seg.vaddr == 0x00100000u);
    CHECK(seg.memsz > seg.filesz);  // 16 KB stack lives in .bss
    // No syscalls at all in hello: the scanner must report an empty histogram.
    auto h = ps2::scan_syscalls(elf);
    CHECK(h.total == 0);
}
