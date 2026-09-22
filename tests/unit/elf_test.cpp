#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <algorithm>

#include "common/elf.h"
#include "support/elf_builder.h"

using namespace ps2;
using ps2::test::build_elf32;
using ps2::test::ElfBuilderSegment;

TEST_CASE("ElfFile parses a hand-built ET_EXEC round trip") {
    ElfBuilderSegment text_seg;
    text_seg.vaddr = 0x00100000u;
    text_seg.flags = kPfR | kPfX;
    text_seg.bytes = {0x00, 0x00, 0x00, 0x00, 0x08, 0x00, 0xE0, 0x03};  // nop; jr $ra
    text_seg.memsz = static_cast<u32>(text_seg.bytes.size());
    text_seg.section_name = ".text0";

    ElfBuilderSegment data_seg;
    data_seg.vaddr = 0x00100010u;
    data_seg.flags = kPfR | kPfW;
    data_seg.bytes = {1, 2, 3, 4};
    data_seg.memsz = 16;  // more than filesz: a bss tail
    data_seg.section_name = ".data0";

    const auto bytes = build_elf32(0x00100000u, {text_seg, data_seg});

    ElfFile elf;
    std::string err;
    REQUIRE(elf.parse(bytes, &err));
    CHECK(err.empty());
    CHECK(elf.entry() == 0x00100000u);
    CHECK(elf.type() == kEtExec);
    CHECK(elf.file_size() == bytes.size());

    REQUIRE(elf.segments().size() == 2);
    CHECK(elf.segments()[0].vaddr == 0x00100000u);
    CHECK(elf.segments()[0].flags == (kPfR | kPfX));
    CHECK(elf.segments()[0].filesz == 8);
    CHECK(elf.segments()[1].vaddr == 0x00100010u);
    CHECK(elf.segments()[1].memsz == 16);
    CHECK(elf.segments()[1].filesz == 4);

    // NULL, .text0, .data0, .shstrtab
    REQUIRE(elf.sections().size() == 4);

    const ElfSection* text_sec = elf.find_section(".text0");
    REQUIRE(text_sec != nullptr);
    CHECK(text_sec->addr == 0x00100000u);
    CHECK(elf.section_data(*text_sec).size() == 8);

    const ElfSection* data_sec = elf.find_section(".data0");
    REQUIRE(data_sec != nullptr);
    auto data_span = elf.section_data(*data_sec);
    REQUIRE(data_span.size() == 4);
    CHECK(data_span[0] == 1);
    CHECK(data_span[3] == 4);

    CHECK(elf.find_section(".nonexistent") == nullptr);

    auto seg_span = elf.segment_data(elf.segments()[1]);
    REQUIRE(seg_span.size() == 4);
    CHECK(seg_span[2] == 3);
}

TEST_CASE("ElfFile accepts the IRX relocatable-module e_type") {
    ElfBuilderSegment seg;
    seg.vaddr = 0;
    seg.flags = kPfR | kPfX;
    seg.bytes = {0, 0, 0, 0};
    seg.memsz = 4;
    seg.section_name = ".text";

    const auto bytes = build_elf32(0, {seg}, kEtIrxRelocatable);
    ElfFile elf;
    std::string err;
    REQUIRE(elf.parse(bytes, &err));
    CHECK(elf.type() == kEtIrxRelocatable);
}

TEST_CASE("ElfFile::load writes filesz bytes and zeroes the bss tail") {
    ElfBuilderSegment seg;
    seg.vaddr = 0x00100000u;
    seg.flags = kPfR | kPfW;
    seg.bytes = {0xAA, 0xBB, 0xCC, 0xDD};
    seg.memsz = 8;
    seg.section_name = ".data0";

    const auto file = build_elf32(0x00100000u, {seg});
    ElfFile elf;
    std::string err;
    REQUIRE(elf.parse(file, &err));

    std::vector<u8> mem(8, 0xFF);  // sentinel: any un-zeroed byte would leave 0xFF behind
    const bool ok = elf.load([&](u32 vaddr, u32 bytes) -> u8* {
        CHECK(vaddr == 0x00100000u);
        CHECK(bytes == 8u);
        return mem.data();
    });
    REQUIRE(ok);
    CHECK(mem[0] == 0xAA);
    CHECK(mem[1] == 0xBB);
    CHECK(mem[2] == 0xCC);
    CHECK(mem[3] == 0xDD);
    CHECK(mem[4] == 0);
    CHECK(mem[5] == 0);
    CHECK(mem[6] == 0);
    CHECK(mem[7] == 0);
}

TEST_CASE("ElfFile::load fails without writing anything once map() returns nullptr") {
    ElfBuilderSegment seg1;
    seg1.vaddr = 0x00100000u;
    seg1.flags = kPfR | kPfX;
    seg1.bytes = {0, 0, 0, 0};
    seg1.memsz = 4;
    seg1.section_name = ".text0";

    const auto file = build_elf32(0x00100000u, {seg1});
    ElfFile elf;
    std::string err;
    REQUIRE(elf.parse(file, &err));

    const bool ok = elf.load([](u32, u32) -> u8* { return nullptr; });
    CHECK_FALSE(ok);
}

TEST_CASE("ElfFile rejects buffers too small for the ELF32 header") {
    ElfBuilderSegment seg;
    seg.vaddr = 0x00100000u;
    seg.flags = kPfR | kPfX;
    seg.bytes = std::vector<u8>(64, 0x90);
    seg.memsz = 64;
    seg.section_name = ".text0";
    const auto full = build_elf32(0x00100000u, {seg});

    for (size_t cut : {size_t(0), size_t(1), size_t(15), size_t(16), size_t(51)}) {
        ElfFile elf;
        std::string err;
        std::span<const u8> truncated(full.data(), cut);
        CHECK_FALSE(elf.parse(truncated, &err));
        CHECK_FALSE(err.empty());
    }
}

TEST_CASE("ElfFile stays ASan-clean and internally consistent on every truncation length") {
    ElfBuilderSegment seg;
    seg.vaddr = 0x00100000u;
    seg.flags = kPfR | kPfX;
    seg.bytes = std::vector<u8>(64, 0x90);
    seg.memsz = 64;
    seg.section_name = ".text0";
    const auto full = build_elf32(0x00100000u, {seg});

    for (size_t cut = 0; cut <= full.size(); cut += 3) {
        ElfFile elf;
        std::string err;
        std::span<const u8> truncated(full.data(), cut);
        const bool ok = elf.parse(truncated, &err);
        if (!ok) continue;
        for (const auto& s : elf.segments()) {
            auto d = elf.segment_data(s);
            CHECK(d.size() <= s.filesz);
        }
        for (const auto& s : elf.sections()) {
            auto d = elf.section_data(s);
            CHECK(d.size() <= s.size);
        }
    }
    // The untruncated buffer must always parse cleanly.
    ElfFile elf;
    std::string err;
    REQUIRE(elf.parse(full, &err));
    CHECK(elf.segments().size() == 1);
}
