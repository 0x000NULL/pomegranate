// Test-only ELF32 encoder: the inverse of common/elf.h's parser. Builds a
// minimal, structurally valid ELF32 image in memory from a list of PT_LOAD
// segments, with a section header table (.shstrtab plus one PROGBITS
// section per segment) so ElfFile::find_section()/section_data() have
// something to exercise too. Header-only, test-support code -- not part of
// the emulator core.
#pragma once
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

#include "common/elf.h"
#include "common/types.h"

namespace ps2::test {

struct ElfBuilderSegment {
    u32 vaddr = 0;
    u32 flags = ps2::kPfR;         // p_flags (kPfR | kPfW | kPfX)
    std::vector<u8> bytes;         // file-backed content; p_filesz = bytes.size()
    u32 memsz = 0;                 // p_memsz; must be >= bytes.size(), remainder is bss
    std::string section_name;      // name of the matching section (e.g. ".text0")
};

namespace detail {

inline void put_u16(std::vector<u8>& out, u16 v) {
    out.push_back(static_cast<u8>(v & 0xFFu));
    out.push_back(static_cast<u8>((v >> 8) & 0xFFu));
}

inline void put_u32(std::vector<u8>& out, u32 v) {
    out.push_back(static_cast<u8>(v & 0xFFu));
    out.push_back(static_cast<u8>((v >> 8) & 0xFFu));
    out.push_back(static_cast<u8>((v >> 16) & 0xFFu));
    out.push_back(static_cast<u8>((v >> 24) & 0xFFu));
}

}  // namespace detail

/// Builds a full ELF32 image (header + program headers + segment data +
/// .shstrtab + section headers) for `segs`, with entry point `entry`.
/// `e_type` defaults to ET_EXEC (2); pass ps2::kEtIrxRelocatable for an IRX
/// fixture.
inline std::vector<u8> build_elf32(u32 entry, const std::vector<ElfBuilderSegment>& segs,
                                    u16 e_type = ps2::kEtExec) {
    using namespace detail;

    const u16 phnum = static_cast<u16>(segs.size());
    constexpr u32 kEhdrSize = 52;
    constexpr u32 kPhdrSize = 32;
    constexpr u32 kShdrSize = 40;
    const u32 phoff = kEhdrSize;
    const u32 segs_start = phoff + static_cast<u32>(phnum) * kPhdrSize;

    // Segment data file offsets.
    std::vector<u32> seg_offsets(segs.size());
    u32 cursor = segs_start;
    for (size_t i = 0; i < segs.size(); ++i) {
        seg_offsets[i] = cursor;
        cursor += static_cast<u32>(segs[i].bytes.size());
    }

    // .shstrtab content: leading NUL (empty name for the SHT_NULL section),
    // then one NUL-terminated name per segment section, then ".shstrtab"
    // itself.
    std::vector<u8> shstrtab;
    shstrtab.push_back(0);
    std::vector<u32> name_offsets(segs.size());
    for (size_t i = 0; i < segs.size(); ++i) {
        name_offsets[i] = static_cast<u32>(shstrtab.size());
        for (char c : segs[i].section_name) shstrtab.push_back(static_cast<u8>(c));
        shstrtab.push_back(0);
    }
    const u32 shstrtab_name_off = static_cast<u32>(shstrtab.size());
    for (char c : std::string_view(".shstrtab")) shstrtab.push_back(static_cast<u8>(c));
    shstrtab.push_back(0);

    const u32 shstrtab_offset = cursor;
    cursor += static_cast<u32>(shstrtab.size());
    const u32 shoff = cursor;
    const u16 shnum = static_cast<u16>(segs.size() + 2);            // NULL + one per segment + .shstrtab
    const u16 shstrndx = static_cast<u16>(segs.size() + 1);

    std::vector<u8> out;
    out.reserve(shoff + static_cast<u32>(shnum) * kShdrSize);

    // --- ELF header ---
    const u8 ident[16] = {0x7Fu, 'E', 'L', 'F', 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    out.insert(out.end(), ident, ident + 16);
    put_u16(out, e_type);
    put_u16(out, ps2::kEmMips);
    put_u32(out, 1);  // e_version
    put_u32(out, entry);
    put_u32(out, phoff);
    put_u32(out, shoff);
    put_u32(out, 0);  // e_flags
    put_u16(out, static_cast<u16>(kEhdrSize));
    put_u16(out, static_cast<u16>(kPhdrSize));
    put_u16(out, phnum);
    put_u16(out, static_cast<u16>(kShdrSize));
    put_u16(out, shnum);
    put_u16(out, shstrndx);

    // --- program headers ---
    for (size_t i = 0; i < segs.size(); ++i) {
        const auto& s = segs[i];
        put_u32(out, ps2::kPtLoad);
        put_u32(out, seg_offsets[i]);
        put_u32(out, s.vaddr);
        put_u32(out, s.vaddr);  // paddr, unused by us
        put_u32(out, static_cast<u32>(s.bytes.size()));
        put_u32(out, s.memsz);
        put_u32(out, s.flags);
        put_u32(out, 4);  // align
    }

    // --- segment data ---
    for (const auto& s : segs) out.insert(out.end(), s.bytes.begin(), s.bytes.end());

    // --- .shstrtab bytes ---
    out.insert(out.end(), shstrtab.begin(), shstrtab.end());

    // --- section headers ---
    // index 0: SHT_NULL
    for (int i = 0; i < 10; ++i) put_u32(out, 0);
    // one PROGBITS section per segment
    for (size_t i = 0; i < segs.size(); ++i) {
        const auto& s = segs[i];
        put_u32(out, name_offsets[i]);                              // sh_name
        put_u32(out, 1);                                            // sh_type = SHT_PROGBITS
        put_u32(out, (s.flags & ps2::kPfX) ? 0x4u : 0u);             // sh_flags (SHF_EXECINSTR if executable)
        put_u32(out, s.vaddr);                                      // sh_addr
        put_u32(out, seg_offsets[i]);                                // sh_offset
        put_u32(out, static_cast<u32>(s.bytes.size()));              // sh_size
        put_u32(out, 0);                                            // sh_link
        put_u32(out, 0);                                            // sh_info
        put_u32(out, 4);                                            // sh_addralign
        put_u32(out, 0);                                            // sh_entsize
    }
    // .shstrtab section
    put_u32(out, shstrtab_name_off);
    put_u32(out, 3);  // SHT_STRTAB
    put_u32(out, 0);
    put_u32(out, 0);
    put_u32(out, shstrtab_offset);
    put_u32(out, static_cast<u32>(shstrtab.size()));
    put_u32(out, 0);
    put_u32(out, 0);
    put_u32(out, 1);
    put_u32(out, 0);

    return out;
}

/// Packs a sequence of 32-bit MIPS words into little-endian bytes, for
/// feeding hand-assembled (ps2::mips::enc_*) code into an ElfBuilderSegment.
inline std::vector<u8> words_to_bytes(const std::vector<u32>& words) {
    std::vector<u8> out;
    out.reserve(words.size() * 4);
    for (u32 w : words) {
        out.push_back(static_cast<u8>(w & 0xFFu));
        out.push_back(static_cast<u8>((w >> 8) & 0xFFu));
        out.push_back(static_cast<u8>((w >> 16) & 0xFFu));
        out.push_back(static_cast<u8>((w >> 24) & 0xFFu));
    }
    return out;
}

}  // namespace ps2::test
