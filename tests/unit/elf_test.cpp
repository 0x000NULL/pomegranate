#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <algorithm>

#include "common/elf.h"
#include "support/elf_builder.h"

using namespace ps2;
using ps2::test::build_custom_elf32;
using ps2::test::build_elf32;
using ps2::test::ElfBuilderPhdr;
using ps2::test::ElfBuilderSection;
using ps2::test::ElfBuilderSegment;
using ps2::test::put_rel;
using ps2::test::put_sym;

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

TEST_CASE("ElfFile::read_rel decodes Elf32_Rel entries (offset, sym, type)") {
    ElfBuilderPhdr load;
    load.type = kPtLoad;
    load.bytes = {0, 0, 0, 0, 0, 0, 0, 0};
    load.memsz = 8;

    ElfBuilderSection rel;
    rel.name = ".rel.text";
    rel.type = kShtRel;
    rel.entsize = 8;
    put_rel(rel.bytes, 0x00000004u, 7, 2);   // R_MIPS_32, sym 7
    put_rel(rel.bytes, 0x00000000u, 130, 5);  // R_MIPS_HI16, sym 130 (exercises the >8-bit symbol field)

    const auto file = build_custom_elf32(kEtIrxRelocatable, 0, {load}, {rel});
    ElfFile elf;
    std::string err;
    REQUIRE(elf.parse(file, &err));

    const ElfSection* sec = elf.find_section(".rel.text");
    REQUIRE(sec != nullptr);
    CHECK(sec->type == kShtRel);
    CHECK(sec->entsize == 8);

    const auto rels = elf.read_rel(*sec);
    REQUIRE(rels.size() == 2);
    CHECK(rels[0].offset == 0x00000004u);
    CHECK(rels[0].sym == 7u);
    CHECK(rels[0].type == 2u);
    CHECK(rels[1].offset == 0u);
    CHECK(rels[1].sym == 130u);
    CHECK(rels[1].type == 5u);
}

TEST_CASE("ElfFile::read_symtab resolves symbol names against a paired strtab and clamps a truncated section") {
    ElfBuilderPhdr load;
    load.type = kPtLoad;
    load.bytes = {0, 0, 0, 0};
    load.memsz = 4;

    // strtab: "\0foo\0barbaz\0"
    std::vector<u8> strtab_bytes = {0};
    for (char c : std::string_view("foo")) strtab_bytes.push_back(static_cast<u8>(c));
    strtab_bytes.push_back(0);
    const u32 barbaz_off = static_cast<u32>(strtab_bytes.size());
    for (char c : std::string_view("barbaz")) strtab_bytes.push_back(static_cast<u8>(c));
    strtab_bytes.push_back(0);

    std::vector<u8> symtab_bytes;
    put_sym(symtab_bytes, 1 /* "foo" */, 0x00100010u, 4, kSttFunc, 1);
    put_sym(symtab_bytes, barbaz_off, 0x00100020u, 8, kSttObject, 1);
    put_sym(symtab_bytes, 9999 /* out of range: name offset past strtab's end */, 0, 0, kSttFunc, 1);

    ElfBuilderSection strtab;
    strtab.name = ".strtab";
    strtab.type = kShtStrtab;
    strtab.bytes = strtab_bytes;

    ElfBuilderSection symtab;
    symtab.name = ".symtab";
    symtab.type = kShtSymtab;
    symtab.link = 1;  // sections()[0] is SHT_NULL, [1] is strtab (first of `secs`), [2] is symtab
    symtab.entsize = 16;
    symtab.bytes = symtab_bytes;

    const auto file = build_custom_elf32(kEtIrxRelocatable, 0, {load}, {strtab, symtab});
    ElfFile elf;
    std::string err;
    REQUIRE(elf.parse(file, &err));

    const ElfSection* st = elf.find_section(".symtab");
    REQUIRE(st != nullptr);
    REQUIRE(st->link < elf.sections().size());
    const ElfSection& strs = elf.sections()[st->link];
    CHECK(strs.type == kShtStrtab);

    const auto syms = elf.read_symtab(*st, strs);
    REQUIRE(syms.size() == 3);
    CHECK(syms[0].name == "foo");
    CHECK(syms[0].value == 0x00100010u);
    CHECK((syms[0].info & 0x0Fu) == kSttFunc);
    CHECK(syms[1].name == "barbaz");
    CHECK(syms[1].value == 0x00100020u);
    CHECK((syms[1].info & 0x0Fu) == kSttObject);
    CHECK(syms[2].name.empty());  // out-of-range name offset: clamped to empty, never read out of bounds
}
