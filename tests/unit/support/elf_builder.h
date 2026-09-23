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
#include "iop/irx.h"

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

// ===========================================================================
// IRX fixtures: a lower-level builder than build_elf32() (whose one-PT_LOAD-
// segment-per-section layout can't express phdr[0]'s .iopmod pseudo-segment
// or SHT_REL/SHT_SYMTAB/SHT_STRTAB sections), plus encoders for the pieces
// irx.cpp parses: ps2sdk's `struct iopmod`, Elf32_Rel entries, Elf32_Sym
// entries, and the irx_import_table/irx_export_table magic-word layouts
// (iop/kernel/include/irx.h).
// ===========================================================================

/// One custom program header for build_custom_elf32(): every Elf32_Phdr
/// field exposed directly (unlike ElfBuilderSegment, whose PT_LOAD-only
/// shape can't express the IRX .iopmod header, p_type 0x70000080, whose
/// fields are not a loadable segment at all).
struct ElfBuilderPhdr {
    u32 type = ps2::kPtLoad;
    u32 vaddr = 0;
    u32 paddr = 0;
    std::vector<u8> bytes;  // file-backed content; p_filesz = bytes.size()
    u32 memsz = 0;
    u32 flags = ps2::kPfR | ps2::kPfW | ps2::kPfX;
    u32 align = 4;
};

/// One custom section header for build_custom_elf32(): raw bytes plus every
/// sh_* field the caller cares about (needed for SHT_REL's sh_entsize and a
/// SHT_SYMTAB's sh_link to its string table).
struct ElfBuilderSection {
    std::string name;
    u32 type = 1;  // SHT_PROGBITS
    u32 flags = 0;
    u32 addr = 0;
    std::vector<u8> bytes;
    u32 link = 0;
    u32 info = 0;
    u32 addralign = 4;
    u32 entsize = 0;
};

/// Builds a fully custom ELF32 image: exact program headers (each with its
/// own file-backed bytes) and exact sections (ditto), laid out header ->
/// phdr table -> phdr bytes -> section bytes -> .shstrtab -> section header
/// table. Section 0 (SHT_NULL) and a trailing .shstrtab are synthesized;
/// `secs` becomes sections 1..N (so a section's index for sh_link purposes
/// is `1 + its position in secs`).
inline std::vector<u8> build_custom_elf32(u16 e_type, u32 entry, const std::vector<ElfBuilderPhdr>& phdrs,
                                           const std::vector<ElfBuilderSection>& secs) {
    using namespace detail;

    constexpr u32 kEhdrSize = 52;
    constexpr u32 kPhdrSize = 32;
    constexpr u32 kShdrSize = 40;
    const u16 phnum = static_cast<u16>(phdrs.size());
    const u32 phoff = kEhdrSize;

    u32 cursor = phoff + static_cast<u32>(phnum) * kPhdrSize;

    std::vector<u32> phdr_offsets(phdrs.size());
    for (size_t i = 0; i < phdrs.size(); ++i) {
        phdr_offsets[i] = cursor;
        cursor += static_cast<u32>(phdrs[i].bytes.size());
    }

    std::vector<u32> sec_offsets(secs.size());
    for (size_t i = 0; i < secs.size(); ++i) {
        sec_offsets[i] = cursor;
        cursor += static_cast<u32>(secs[i].bytes.size());
    }

    std::vector<u8> shstrtab;
    shstrtab.push_back(0);
    std::vector<u32> name_offsets(secs.size());
    for (size_t i = 0; i < secs.size(); ++i) {
        name_offsets[i] = static_cast<u32>(shstrtab.size());
        for (char c : secs[i].name) shstrtab.push_back(static_cast<u8>(c));
        shstrtab.push_back(0);
    }
    const u32 shstrtab_name_off = static_cast<u32>(shstrtab.size());
    for (char c : std::string_view(".shstrtab")) shstrtab.push_back(static_cast<u8>(c));
    shstrtab.push_back(0);

    const u32 shstrtab_offset = cursor;
    cursor += static_cast<u32>(shstrtab.size());
    const u32 shoff = cursor;
    const u16 shnum = static_cast<u16>(secs.size() + 2);  // NULL + secs + .shstrtab
    const u16 shstrndx = static_cast<u16>(secs.size() + 1);

    std::vector<u8> out;
    out.reserve(shoff + static_cast<u32>(shnum) * kShdrSize);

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

    for (size_t i = 0; i < phdrs.size(); ++i) {
        const auto& p = phdrs[i];
        put_u32(out, p.type);
        put_u32(out, phdr_offsets[i]);
        put_u32(out, p.vaddr);
        put_u32(out, p.paddr);
        put_u32(out, static_cast<u32>(p.bytes.size()));
        put_u32(out, p.memsz);
        put_u32(out, p.flags);
        put_u32(out, p.align);
    }

    for (const auto& p : phdrs) out.insert(out.end(), p.bytes.begin(), p.bytes.end());
    for (const auto& s : secs) out.insert(out.end(), s.bytes.begin(), s.bytes.end());
    out.insert(out.end(), shstrtab.begin(), shstrtab.end());

    for (int i = 0; i < 10; ++i) put_u32(out, 0);  // section 0: SHT_NULL
    for (size_t i = 0; i < secs.size(); ++i) {
        const auto& s = secs[i];
        put_u32(out, name_offsets[i]);
        put_u32(out, s.type);
        put_u32(out, s.flags);
        put_u32(out, s.addr);
        put_u32(out, sec_offsets[i]);
        put_u32(out, static_cast<u32>(s.bytes.size()));
        put_u32(out, s.link);
        put_u32(out, s.info);
        put_u32(out, s.addralign);
        put_u32(out, s.entsize);
    }
    put_u32(out, shstrtab_name_off);  // .shstrtab section
    put_u32(out, 3);                  // SHT_STRTAB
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

/// Encodes ps2sdk's `struct iopmod` (iop/system/loadcore/src/loadcore.c):
/// mod_id(4) EntryPoint(4) gp(4) text_size(4) data_size(4) bss_size(4)
/// version(2) name[] (irx.cpp reads at most 8 bytes of it). Pass
/// `mod_id = 0xFFFFFFFF` for "no module ID" (ps2sdk's sentinel).
inline std::vector<u8> build_iopmod(u32 mod_id, u32 entry, u32 gp, u32 text_size, u32 data_size, u32 bss_size,
                                     u16 version, std::string_view name) {
    using namespace detail;
    std::vector<u8> out;
    put_u32(out, mod_id);
    put_u32(out, entry);
    put_u32(out, gp);
    put_u32(out, text_size);
    put_u32(out, data_size);
    put_u32(out, bss_size);
    put_u16(out, version);
    for (char c : name) out.push_back(static_cast<u8>(c));
    return out;
}

/// Appends one Elf32_Rel entry (r_offset, r_info = (sym << 8) | type).
inline void put_rel(std::vector<u8>& out, u32 offset, u32 sym, u8 type) {
    using namespace detail;
    put_u32(out, offset);
    put_u32(out, (sym << 8) | type);
}

/// Appends one Elf32_Sym entry (name offset into a paired strtab, value,
/// size, info = (bind << 4) | type, other = 0, shndx).
inline void put_sym(std::vector<u8>& out, u32 name_off, u32 value, u32 size, u8 info, u16 shndx) {
    using namespace detail;
    put_u32(out, name_off);
    put_u32(out, value);
    put_u32(out, size);
    out.push_back(info);
    out.push_back(0);  // st_other
    put_u16(out, shndx);
}

/// Encodes a NUL-terminated name into an 8-byte irx_import_table/
/// irx_export_table name field, truncating past 8 chars.
inline void put_irx_name8(std::vector<u8>& out, std::string_view name) {
    char nm[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    for (size_t i = 0; i < name.size() && i < 8; ++i) nm[i] = name[i];
    out.insert(out.end(), nm, nm + 8);
}

/// Encodes an irx_import_table (iop/kernel/include/irx.h): magic, next
/// (unused, 0), version, mode (unused, 0), name[8], then one {jr $ra
/// (0x03E00008), addiu $zero,$zero,ordinal} stub pair per entry in
/// `ordinals`, terminated by a {0, 0} pair.
inline std::vector<u8> build_import_table(u16 version, std::string_view name, const std::vector<u16>& ordinals) {
    using namespace detail;
    std::vector<u8> out;
    put_u32(out, ps2::iop::kImportMagic);
    put_u32(out, 0);  // next
    put_u16(out, version);
    put_u16(out, 0);  // mode
    put_irx_name8(out, name);
    for (u16 ord : ordinals) {
        put_u32(out, 0x03E00008u);         // jr $ra
        put_u32(out, 0x24000000u | ord);   // addiu $zero,$zero,ordinal
    }
    put_u32(out, 0);
    put_u32(out, 0);
    return out;
}

/// Encodes an irx_export_table: magic, next (unused, 0), version, mode
/// (unused, 0), name[8], then one function-pointer word per entry in
/// `fptrs`, terminated by a 0 word.
inline std::vector<u8> build_export_table(u16 version, std::string_view name, const std::vector<u32>& fptrs) {
    using namespace detail;
    std::vector<u8> out;
    put_u32(out, ps2::iop::kExportMagic);
    put_u32(out, 0);  // next
    put_u16(out, version);
    put_u16(out, 0);  // mode
    put_irx_name8(out, name);
    for (u32 f : fptrs) put_u32(out, f);
    put_u32(out, 0);
    return out;
}

/// Assembles a minimal, structurally valid IRX: phdr[0] (.iopmod, built from
/// `iopmod_bytes` -- normally build_iopmod()'s output) + phdr[1] (PT_LOAD,
/// `image` bytes, `mem_size` >= image.size() with the remainder implicit
/// bss), plus any extra sections (SHT_REL / SHT_SYMTAB+SHT_STRTAB) the
/// caller built with put_rel()/put_sym()/ElfBuilderSection.
inline std::vector<u8> build_irx(u32 entry, std::vector<u8> iopmod_bytes, std::vector<u8> image, u32 mem_size,
                                  const std::vector<ElfBuilderSection>& extra_secs = {},
                                  u16 e_type = ps2::iop::kEtIrx) {
    ElfBuilderPhdr mod_phdr;
    mod_phdr.type = ps2::iop::kPtIopMod;
    mod_phdr.vaddr = 0;
    mod_phdr.paddr = 0;
    mod_phdr.memsz = static_cast<u32>(iopmod_bytes.size());
    mod_phdr.bytes = std::move(iopmod_bytes);

    ElfBuilderPhdr load_phdr;
    load_phdr.type = ps2::kPtLoad;
    load_phdr.vaddr = 0;
    load_phdr.paddr = 0;
    load_phdr.memsz = mem_size;
    load_phdr.bytes = std::move(image);

    return build_custom_elf32(e_type, entry, {mod_phdr, load_phdr}, extra_secs);
}

}  // namespace ps2::test
