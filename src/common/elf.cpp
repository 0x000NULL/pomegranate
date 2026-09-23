#include "common/elf.h"

#include <algorithm>
#include <cstring>

namespace ps2 {

namespace {

// ELF32 fixed structure sizes (bytes).
constexpr size_t kEhdrSize = 52;
constexpr size_t kPhdrSize = 32;
constexpr size_t kShdrSize = 40;

u16 rd16(std::span<const u8> d, size_t off) {
    return static_cast<u16>(static_cast<u16>(d[off]) | (static_cast<u16>(d[off + 1]) << 8));
}

u32 rd32(std::span<const u8> d, size_t off) {
    return static_cast<u32>(d[off]) | (static_cast<u32>(d[off + 1]) << 8) | (static_cast<u32>(d[off + 2]) << 16) |
           (static_cast<u32>(d[off + 3]) << 24);
}

}  // namespace

std::span<const u8> ElfFile::safe_subspan(u32 offset, u32 size) const {
    if (static_cast<u64>(offset) > data_.size()) return {};
    const u64 avail = data_.size() - offset;
    const u32 clamped = static_cast<u32>(static_cast<u64>(size) < avail ? size : avail);
    return data_.subspan(offset, clamped);
}

bool ElfFile::parse(std::span<const u8> data, std::string* err) {
    auto fail = [&](const char* msg) {
        if (err) *err = msg;
        return false;
    };

    data_ = data;
    entry_ = 0;
    type_ = 0;
    flags_ = 0;
    segments_.clear();
    sections_.clear();

    if (data.size() < kEhdrSize) return fail("truncated: buffer shorter than the ELF32 header");

    static constexpr u8 kMagic[4] = {0x7Fu, static_cast<u8>('E'), static_cast<u8>('L'), static_cast<u8>('F')};
    if (std::memcmp(data.data(), kMagic, 4) != 0) return fail("bad ELF magic");
    if (data[4] != 1) return fail("not ELFCLASS32");
    if (data[5] != 1) return fail("not ELFDATA2LSB (little-endian)");

    const u16 e_type = rd16(data, 16);
    const u16 e_machine = rd16(data, 18);
    const u32 e_entry = rd32(data, 24);
    const u32 e_phoff = rd32(data, 28);
    const u32 e_shoff = rd32(data, 32);
    const u32 e_flags = rd32(data, 36);
    const u16 e_phentsize = rd16(data, 42);
    const u16 e_phnum = rd16(data, 44);
    const u16 e_shentsize = rd16(data, 46);
    const u16 e_shnum = rd16(data, 48);
    const u16 e_shstrndx = rd16(data, 50);

    if (e_machine != kEmMips) return fail("e_machine is not EM_MIPS");
    if (e_type != kEtExec && e_type != kEtIrxRelocatable && e_type != kEtIrxRelocatableAlt)
        return fail("e_type is neither ET_EXEC nor an IRX 0xFF80/0xFF81 type");

    entry_ = e_entry;
    type_ = e_type;
    flags_ = e_flags;

    // Program headers: required to be fully in-bounds, since these are what
    // the EE/IOP loaders actually act on. A truncated program header table
    // means the file cannot be loaded at all.
    if (e_phnum > 0) {
        if (e_phentsize < kPhdrSize) return fail("truncated: e_phentsize smaller than an ELF32 Phdr");
        const u64 need = static_cast<u64>(e_phoff) + static_cast<u64>(e_phnum) * e_phentsize;
        if (need > data.size()) return fail("truncated: program header table out of range");
        segments_.reserve(e_phnum);
        for (u16 i = 0; i < e_phnum; ++i) {
            const size_t base = static_cast<size_t>(e_phoff) + static_cast<size_t>(i) * e_phentsize;
            ElfSegment seg;
            seg.type = rd32(data, base + 0);
            seg.offset = rd32(data, base + 4);
            seg.vaddr = rd32(data, base + 8);
            seg.paddr = rd32(data, base + 12);
            seg.filesz = rd32(data, base + 16);
            seg.memsz = rd32(data, base + 20);
            seg.flags = rd32(data, base + 24);
            seg.align = rd32(data, base + 28);
            segments_.push_back(seg);
        }
    }

    // Section headers + .shstrtab: best-effort. A malformed or truncated
    // section table does not fail the whole parse (PT_LOAD segments above
    // are already captured), it just leaves sections() empty.
    if (e_shnum > 0 && e_shentsize >= kShdrSize) {
        const u64 need = static_cast<u64>(e_shoff) + static_cast<u64>(e_shnum) * e_shentsize;
        if (need <= data.size()) {
            struct RawShdr {
                u32 name = 0, type = 0, flags = 0, addr = 0, offset = 0, size = 0;
                u32 link = 0, info = 0, addralign = 0, entsize = 0;
            };
            std::vector<RawShdr> raw;
            raw.reserve(e_shnum);
            for (u16 i = 0; i < e_shnum; ++i) {
                const size_t base = static_cast<size_t>(e_shoff) + static_cast<size_t>(i) * e_shentsize;
                RawShdr r;
                r.name = rd32(data, base + 0);
                r.type = rd32(data, base + 4);
                r.flags = rd32(data, base + 8);
                r.addr = rd32(data, base + 12);
                r.offset = rd32(data, base + 16);
                r.size = rd32(data, base + 20);
                r.link = rd32(data, base + 24);
                r.info = rd32(data, base + 28);
                r.addralign = rd32(data, base + 32);
                r.entsize = rd32(data, base + 36);
                raw.push_back(r);
            }

            std::span<const u8> shstrtab;
            if (static_cast<size_t>(e_shstrndx) < raw.size()) {
                const RawShdr& s = raw[e_shstrndx];
                shstrtab = safe_subspan(s.offset, s.size);
            }

            sections_.reserve(raw.size());
            for (const auto& r : raw) {
                ElfSection sec;
                sec.type = r.type;
                sec.flags = r.flags;
                sec.addr = r.addr;
                sec.offset = r.offset;
                sec.size = r.size;
                sec.link = r.link;
                sec.info = r.info;
                sec.addralign = r.addralign;
                sec.entsize = r.entsize;
                if (!shstrtab.empty() && r.name < shstrtab.size()) {
                    size_t end = r.name;
                    while (end < shstrtab.size() && shstrtab[end] != 0) ++end;
                    sec.name.assign(reinterpret_cast<const char*>(shstrtab.data() + r.name), end - r.name);
                }
                sections_.push_back(std::move(sec));
            }
        }
    }

    return true;
}

std::span<const u8> ElfFile::segment_data(const ElfSegment& seg) const {
    return safe_subspan(seg.offset, seg.filesz);
}

std::span<const u8> ElfFile::section_data(const ElfSection& sec) const {
    if (sec.type == kShtNobits) return {};
    return safe_subspan(sec.offset, sec.size);
}

const ElfSection* ElfFile::find_section(std::string_view name) const {
    for (const auto& s : sections_) {
        if (std::string_view(s.name) == name) return &s;
    }
    return nullptr;
}

std::vector<ElfSymbol> ElfFile::read_symtab(const ElfSection& symtab, const ElfSection& strtab) const {
    std::vector<ElfSymbol> out;
    constexpr size_t kSymSize = 16;  // Elf32_Sym: name(4) value(4) size(4) info(1) other(1) shndx(2)
    const auto data = section_data(symtab);
    const auto strs = section_data(strtab);
    const size_t n = data.size() / kSymSize;
    out.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        const size_t base = i * kSymSize;
        ElfSymbol sym;
        const u32 name_off = rd32(data, base + 0);
        sym.value = rd32(data, base + 4);
        sym.size = rd32(data, base + 8);
        sym.info = data[base + 12];
        sym.shndx = rd16(data, base + 14);
        if (!strs.empty() && name_off < strs.size()) {
            size_t end = name_off;
            while (end < strs.size() && strs[end] != 0) ++end;
            sym.name.assign(reinterpret_cast<const char*>(strs.data() + name_off), end - name_off);
        }
        out.push_back(std::move(sym));
    }
    return out;
}

std::vector<ElfRel> ElfFile::read_rel(const ElfSection& sec) const {
    std::vector<ElfRel> out;
    constexpr size_t kRelSize = 8;  // Elf32_Rel: offset(4) info(4)
    const auto data = section_data(sec);
    const size_t n = data.size() / kRelSize;
    out.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        const size_t base = i * kRelSize;
        ElfRel r;
        r.offset = rd32(data, base + 0);
        const u32 info = rd32(data, base + 4);
        r.sym = info >> 8;
        r.type = static_cast<u8>(info & 0xFFu);
        out.push_back(r);
    }
    return out;
}

bool ElfFile::load(const std::function<u8*(u32 vaddr, u32 bytes)>& map) const {
    for (const auto& seg : segments_) {
        if (seg.type != kPtLoad) continue;
        if (seg.memsz == 0) continue;
        u8* dst = map(seg.vaddr, seg.memsz);
        if (!dst) return false;
        const auto src = segment_data(seg);
        const size_t copy_n = std::min<size_t>(src.size(), seg.memsz);
        if (copy_n > 0) std::memcpy(dst, src.data(), copy_n);
        if (seg.memsz > copy_n) std::memset(dst + copy_n, 0, seg.memsz - copy_n);
    }
    return true;
}

}  // namespace ps2
