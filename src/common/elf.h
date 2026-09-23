// ELF32 reader for EE boot ELFs (ET_EXEC) and IOP IRX relocatable modules
// (e_type 0xFF80). Public spec only (no BIOS/emulator code referenced).
// Bounds-checked throughout: every accessor clamps to the input buffer, so
// a truncated/fuzzed image never reads past the span it was given.
#pragma once
#include <cstddef>
#include <functional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "common/types.h"

namespace ps2 {

// ELF32 program header p_type values we care about.
inline constexpr u32 kPtLoad = 1;

// ELF32 program header p_flags bits.
inline constexpr u32 kPfX = 0x1;
inline constexpr u32 kPfW = 0x2;
inline constexpr u32 kPfR = 0x4;

// ELF32 section header sh_type values we care about.
inline constexpr u32 kShtSymtab = 2;   // symbol table
inline constexpr u32 kShtStrtab = 3;   // string table
inline constexpr u32 kShtNobits = 8;  // .bss: occupies no file bytes.
inline constexpr u32 kShtRel = 9;      // Elf32_Rel relocations (no addend field)

// ELF32 symbol st_info type (ELF32_ST_TYPE(info), low 4 bits) values we care about.
inline constexpr u8 kSttObject = 1;
inline constexpr u8 kSttFunc = 2;

inline constexpr u32 kEmMips = 8;         // e_machine
inline constexpr u16 kEtExec = 2;         // e_type: EE boot ELF
inline constexpr u16 kEtIrxRelocatable = 0xFF80;  // e_type: IOP IRX module (ps2tek/ps2sdk convention)
inline constexpr u16 kEtIrxRelocatableAlt = 0xFF81;  // e_type: IOP IRX module, alternate SCE type (ET_SCE_IOPRELEXEC2)

/// One ELF32 program header (PT_LOAD and friends).
struct ElfSegment {
    u32 type = 0;
    u32 flags = 0;
    u32 vaddr = 0;
    u32 paddr = 0;
    u32 filesz = 0;
    u32 memsz = 0;
    u32 offset = 0;
    u32 align = 0;
};

/// One ELF32 section header, with its name already resolved via .shstrtab.
struct ElfSection {
    std::string name;
    u32 type = 0;
    u32 flags = 0;
    u32 addr = 0;
    u32 offset = 0;
    u32 size = 0;
    u32 link = 0;       // sh_link (e.g. a SHT_SYMTAB's paired SHT_STRTAB index)
    u32 info = 0;       // sh_info
    u32 addralign = 0;  // sh_addralign
    u32 entsize = 0;    // sh_entsize (e.g. a SHT_REL's 8-byte Elf32_Rel stride)
};

/// One entry of a SHT_SYMTAB section (Elf32_Sym), with its name resolved
/// against the paired SHT_STRTAB section. See ElfFile::read_symtab().
struct ElfSymbol {
    std::string name;
    u32 value = 0;  // st_value
    u32 size = 0;   // st_size
    u8 info = 0;    // st_info: low nibble ELF32_ST_TYPE (kSttFunc/kSttObject/...), high nibble STB_* bind
    u16 shndx = 0;  // st_shndx
};

/// One entry of a SHT_REL section (Elf32_Rel: no addend field -- the addend
/// is implicit in the bytes at `offset`). See ElfFile::read_rel().
struct ElfRel {
    u32 offset = 0;  // r_offset
    u32 sym = 0;     // ELF32_R_SYM(r_info)
    u8 type = 0;     // ELF32_R_TYPE(r_info)
};

/// A parsed ELF32, little-endian, EM_MIPS file. Does not own the backing
/// bytes: the `std::span` passed to parse() must outlive this object and
/// every span returned by segment_data()/section_data().
class ElfFile {
public:
    /// Parses `data` in place. On failure returns false and, if `err` is
    /// non-null, sets a human-readable reason; never reads outside `data`
    /// regardless of what the header claims. Accepts ET_EXEC (2, EE boot
    /// ELFs) and the IRX relocatable-module type 0xFF80 (IOP modules);
    /// anything else (wrong magic, wrong class/endianness, wrong machine,
    /// truncated header/program-header/section-header tables) fails.
    bool parse(std::span<const u8> data, std::string* err = nullptr);

    u32 entry() const { return entry_; }
    u16 type() const { return type_; }
    u32 flags() const { return flags_; }
    const std::vector<ElfSegment>& segments() const { return segments_; }
    const std::vector<ElfSection>& sections() const { return sections_; }

    /// The segment's file-backed bytes (`filesz` of them). For a PT_LOAD
    /// segment with `memsz > filesz` the remainder is implicit zero (bss)
    /// and is not included here; see load(). Clamped to the input buffer.
    std::span<const u8> segment_data(const ElfSegment& seg) const;
    /// The section's file-backed bytes. SHT_NOBITS (.bss-like) sections
    /// occupy no file bytes and always return an empty span. Clamped to the
    /// input buffer.
    std::span<const u8> section_data(const ElfSection& sec) const;
    /// First section with this exact name, or nullptr.
    const ElfSection* find_section(std::string_view name) const;
    /// Size of the buffer parse() was given.
    size_t file_size() const { return data_.size(); }

    /// Reads every Elf32_Sym in `symtab` (a SHT_SYMTAB section), resolving
    /// each name against `strtab` (normally `sections()[symtab.link]`). A
    /// name offset past the end of `strtab`'s data yields an empty name;
    /// never reads outside either section's (already-clamped) bytes.
    std::vector<ElfSymbol> read_symtab(const ElfSection& symtab, const ElfSection& strtab) const;

    /// Reads every Elf32_Rel in `sec` (a SHT_REL section), 8 bytes per entry.
    /// Clamped to `sec`'s (already-clamped) file bytes; a short final entry
    /// is dropped rather than read out of range.
    std::vector<ElfRel> read_rel(const ElfSection& sec) const;

    /// Loads every PT_LOAD segment into memory through `map`, which must
    /// return a pointer to at least `bytes` (== the segment's memsz)
    /// writable bytes for `vaddr`, or nullptr to abort the whole load. This
    /// indirection keeps the ELF loader independent of the EE bus / page
    /// table: writes `filesz` bytes from the file then zero-fills the
    /// `memsz - filesz` bss tail. Segments with memsz == 0 are skipped.
    /// Returns false (without finishing later segments) if any map() call
    /// returns nullptr.
    bool load(const std::function<u8*(u32 vaddr, u32 bytes)>& map) const;

private:
    std::span<const u8> safe_subspan(u32 offset, u32 size) const;

    std::span<const u8> data_;
    u32 entry_ = 0;
    u16 type_ = 0;
    u32 flags_ = 0;
    std::vector<ElfSegment> segments_;
    std::vector<ElfSection> sections_;
};

}  // namespace ps2
