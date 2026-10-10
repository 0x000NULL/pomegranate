// IRX loader (M3 lane L). Parses, relocates and links IOP IRX modules.
//
// Formats and semantics are pinned by two clean-room sources: irx.h (this
// project's frozen interface, already documenting the file layout and the
// magic-word table scan) and ps2sdk's iop/system/loadcore/src/loadcore.c
// (raw.githubusercontent.com/ps2dev/ps2sdk/master, checked for
// PCSX2/pcsx2/Play!/Dobie before use -- clean), whose ApplyElfRelSection is
// followed exactly for the relocation math (see the per-case comments
// below), and iop/kernel/include/irx.h for the import/export table struct
// layouts (irx_import_table / irx_export_table / irx_import_stub) and the
// `struct iopmod` phdr[0] layout (mod_id, EntryPoint, gp, text_size,
// data_size, bss_size, version, name).
#include "iop/irx.h"

#include <algorithm>
#include <cstring>
#include <optional>

#include "common/elf.h"
#include "common/memory.h"

namespace ps2::iop {

namespace {

// e_type 0xFF81 (ET_SCE_IOPRELEXEC2 in loadcore.c) -- irx_is_irx() already
// accepts both 0xFF80 and 0xFF81; this is just a local name for the second
// one where it's convenient to spell out.
constexpr u16 kEtIrxAlt = 0xFF81u;

u16 rd16(std::span<const u8> d, size_t off) {
    return static_cast<u16>(static_cast<u16>(d[off]) | (static_cast<u16>(d[off + 1]) << 8));
}

u32 rd32(std::span<const u8> d, size_t off) {
    return static_cast<u32>(d[off]) | (static_cast<u32>(d[off + 1]) << 8) | (static_cast<u32>(d[off + 2]) << 16) |
           (static_cast<u32>(d[off + 3]) << 24);
}

void wr32(std::span<u8> d, size_t off, u32 v) {
    d[off + 0] = static_cast<u8>(v & 0xFFu);
    d[off + 1] = static_cast<u8>((v >> 8) & 0xFFu);
    d[off + 2] = static_cast<u8>((v >> 16) & 0xFFu);
    d[off + 3] = static_cast<u8>((v >> 24) & 0xFFu);
}

/// NUL-trimmed name from at most 8 raw bytes (irx_import_table::name /
/// irx_export_table::name / .iopmod's modname[] are all treated this way).
std::string trimmed_name(std::span<const u8> bytes) {
    size_t len = 0;
    while (len < bytes.size() && bytes[len] != 0) ++len;
    return std::string(reinterpret_cast<const char*>(bytes.data()), len);
}

// --- .iopmod (phdr[0]) -----------------------------------------------------

struct IopMod {
    u32 mod_id_raw = 0;  // 0xFFFFFFFF == "no module ID" (ps2sdk's sentinel)
    u32 entry = 0;
    u32 gp = 0;
    u32 text_size = 0, data_size = 0, bss_size = 0;
    u16 version = 0;
    std::string name;
};

/// Reads ps2sdk's `struct iopmod` (iop/system/loadcore/src/loadcore.c) from
/// the file at `seg.offset` (phdr[0]'s own p_offset -- the standard field,
/// not a repurposed one; loadcore.c's ProbeExecutableObject reads it the
/// same way): mod_id(4) EntryPoint(4) gp(4) text_size(4) data_size(4)
/// bss_size(4) version(2) name[] (NUL-trimmed to at most 8 bytes here, as
/// for the import/export table names).
bool read_iopmod(std::span<const u8> file, const ElfSegment& seg, IopMod& out, std::string* err) {
    constexpr u64 kFixedSize = 26;
    if (static_cast<u64>(seg.offset) + kFixedSize > file.size()) {
        if (err) *err = "iopmod header (phdr[0]) truncated";
        return false;
    }
    out.mod_id_raw = rd32(file, seg.offset + 0);
    out.entry = rd32(file, seg.offset + 4);
    out.gp = rd32(file, seg.offset + 8);
    out.text_size = rd32(file, seg.offset + 12);
    out.data_size = rd32(file, seg.offset + 16);
    out.bss_size = rd32(file, seg.offset + 20);
    out.version = rd16(file, seg.offset + 24);

    const size_t name_off = static_cast<size_t>(seg.offset) + kFixedSize;
    const size_t name_avail = name_off < file.size() ? std::min<size_t>(8, file.size() - name_off) : 0;
    out.name = trimmed_name(file.subspan(name_off, name_avail));
    return true;
}

// --- structural parse (shared by irx_parse / irx_load) ---------------------

struct ParsedIrx {
    ElfFile elf;
    const ElfSegment* seg_mod = nullptr;   // phdr[0]: .iopmod
    const ElfSegment* seg_load = nullptr;  // phdr[1]: the one PT_LOAD image
    IopMod mod;
};

bool parse_structure(std::span<const u8> file, ParsedIrx& p, std::string* err) {
    if (!p.elf.parse(file, err)) return false;
    if (p.elf.type() != kEtIrx && p.elf.type() != kEtIrxAlt) {
        if (err) *err = "not an IRX module (e_type is neither 0xFF80 nor 0xFF81)";
        return false;
    }
    const auto& segs = p.elf.segments();
    if (segs.size() < 2) {
        if (err) *err = "IRX has fewer than the 2 required program headers";
        return false;
    }
    if (segs[0].type != kPtIopMod) {
        if (err) *err = "phdr[0] is not the .iopmod header (p_type != 0x70000080)";
        return false;
    }
    p.seg_mod = &segs[0];
    p.seg_load = &segs[1];
    if (static_cast<u64>(p.seg_load->offset) + p.seg_load->filesz > file.size()) {
        if (err) *err = "phdr[1] (load image) file range is beyond the file";
        return false;
    }
    return read_iopmod(file, *p.seg_mod, p.mod, err);
}

// --- import/export table scan (irx.h: magic-word scan of the loaded image) -

/// Tries to parse one import table (irx_import_table, iop/kernel/include/irx.h)
/// at `image[off..]`: magic(4) next(4) version(2) mode(2) name[8] (20 bytes),
/// then {jr $ra (0x03E00008), addiu $zero,$zero,ordinal} stub pairs until a
/// {0, 0} terminator. Returns nullopt (not a real table -- most likely a
/// coincidental magic-word match in data) if the run would go past `image`.
std::optional<IrxImport> try_parse_import(std::span<const u8> image, u32 addr_base, size_t off) {
    const size_t n = image.size();
    if (off + 20 > n) return std::nullopt;
    IrxImport imp;
    imp.addr = addr_base + static_cast<u32>(off);
    imp.version = rd16(image, off + 8);
    imp.name = trimmed_name(image.subspan(off + 12, 8));

    size_t p = off + 20;
    while (p + 8 <= n) {
        const u32 w0 = rd32(image, p);
        const u32 w1 = rd32(image, p + 4);
        if (w0 == 0 && w1 == 0) return imp;  // terminator: a complete, valid table
        IrxStub stub;
        stub.addr = addr_base + static_cast<u32>(p);
        stub.ordinal = static_cast<u16>(w1 & 0xFFFFu);
        imp.stubs.push_back(stub);
        p += 8;
    }
    return std::nullopt;  // ran off the end without a terminator
}

/// Tries to parse one export table (irx_export_table): magic(4) next(4)
/// version(2) mode(2) name[8] (20 bytes), then function-pointer words until a
/// 0 terminator.
std::optional<IrxExport> try_parse_export(std::span<const u8> image, u32 addr_base, size_t off) {
    const size_t n = image.size();
    if (off + 20 > n) return std::nullopt;
    IrxExport exp;
    exp.addr = addr_base + static_cast<u32>(off);
    exp.version = rd16(image, off + 8);
    exp.name = trimmed_name(image.subspan(off + 12, 8));

    size_t p = off + 20;
    u32 count = 0;
    while (p + 4 <= n) {
        if (rd32(image, p) == 0) {
            exp.count = static_cast<u16>(std::min<u32>(count, 0xFFFFu));
            return exp;
        }
        ++count;
        p += 4;
    }
    return std::nullopt;
}

/// Scans every 4-byte-aligned word of `image` (the loaded module, mem_size
/// bytes; ELF headers/tables are always word-aligned, so a 4-byte stride
/// never misses one) for the import (0x41E00000) and export (0x41C00000)
/// magic words, per irx.h. Never fails: a magic word whose table would run
/// past `image` is treated as a coincidental data match and skipped.
void scan_tables(std::span<const u8> image, u32 addr_base, IrxModule& out) {
    const size_t n = image.size();
    for (size_t off = 0; off + 4 <= n; off += 4) {
        const u32 word = rd32(image, off);
        if (word == kImportMagic) {
            if (auto imp = try_parse_import(image, addr_base, off)) out.imports.push_back(std::move(*imp));
        } else if (word == kExportMagic) {
            if (auto exp = try_parse_export(image, addr_base, off)) out.exports.push_back(std::move(*exp));
        }
    }
}

/// .symtab functions/objects into IrxModule::symbols (diagnostics only; see
/// the plan's "pc-ring dump" note). Missing .symtab/.strtab is not an error
/// -- most real IRX are stripped.
void read_symbols(const ElfFile& elf, u32 addr_base, IrxModule& out) {
    const ElfSection* symtab = elf.find_section(".symtab");
    if (!symtab) return;
    const auto& secs = elf.sections();
    const ElfSection* strtab = symtab->link < secs.size() ? &secs[symtab->link] : nullptr;
    if (!strtab) strtab = elf.find_section(".strtab");
    if (!strtab) return;

    for (const auto& sym : elf.read_symtab(*symtab, *strtab)) {
        const u8 stt = sym.info & 0x0Fu;
        if (stt != kSttFunc && stt != kSttObject) continue;
        if (sym.name.empty()) continue;
        IrxSymbol s;
        s.addr = addr_base + sym.value;
        s.size = sym.size;
        s.name = sym.name;
        out.symbols.push_back(std::move(s));
    }
}

// --- relocation --------------------------------------------------------
//
// Every case below is transcribed from ps2sdk's ApplyElfRelSection
// (iop/system/loadcore/src/loadcore.c), with the bit-twiddling replaced by
// arithmetically equivalent (and UB-free) closed forms:
//   - R_MIPS_26's "(offset & 0xF0000000) | (word<<2)" then "(x<<4)>>6" is
//     exactly "((offset & 0xF0000000 | word<<2) then >>2, masked to 26 bits)"
//     -- ((x << 4) >> 6) == (x >> 2) & 0x3FFFFFF for any u32 x.
//   - R_MIPS_HI16/MHI16's "((x >> 15) + 1) >> 1" is the standard MIPS ABI
//     "round toward the LO16's sign" formula, equal to (x >> 16) + bit15(x).
//   - MHI16's chain-link field ("*(u16*)datal << 16 >> 14" as a signed int)
//     is sign_extend16(field) * 4, in units of u32 elements (loadcore.c
//     applies it via `u32 *datal; datal += daddr;`, so the byte movement is
//     that count times 4 again).
// All memory access is bounds-checked before every read/write; a relocation
// (or its HI16/MHI16 pair) that would land outside the loaded image fails
// the whole load, per the IRX-loader hard rule (untrusted input never reads
// or writes out of range).

bool word_in_range(std::span<const u8> image, u32 off) { return static_cast<u64>(off) + 4 <= image.size(); }

/// (x >> 16) + bit15(x), i.e. the HI16 value that reconstructs `x` when
/// paired with a sign-extended 16-bit LO16.
u32 hi16_of(u32 x) { return (x >> 16) + ((x >> 15) & 1u); }

bool apply_rel_section(std::span<u8> image, u32 base, const std::vector<ElfRel>& rels, std::string* err) {
    for (size_t i = 0; i < rels.size(); ++i) {
        const ElfRel& r = rels[i];
        switch (r.type) {
            case 2: {  // R_MIPS_32: *word += base
                if (!word_in_range(image, r.offset)) {
                    if (err) *err = "R_MIPS_32 relocation offset out of range";
                    return false;
                }
                wr32(image, r.offset, rd32(image, r.offset) + base);
                break;
            }
            case 4: {  // R_MIPS_26: j/jal target field += base (same 256 MB region)
                if (!word_in_range(image, r.offset)) {
                    if (err) *err = "R_MIPS_26 relocation offset out of range";
                    return false;
                }
                const u32 word = rd32(image, r.offset);
                const u32 pre_target = (r.offset & 0xF0000000u) | ((word & 0x03FFFFFFu) << 2);
                const u32 new_target = base + pre_target;
                wr32(image, r.offset, (word & 0xFC000000u) | ((new_target >> 2) & 0x03FFFFFFu));
                break;
            }
            case 5: {  // R_MIPS_HI16: carries from the immediately following LO16 relocation
                if (!word_in_range(image, r.offset)) {
                    if (err) *err = "R_MIPS_HI16 relocation offset out of range";
                    return false;
                }
                if (i + 1 >= rels.size()) {
                    if (err) *err = "R_MIPS_HI16 has no following LO16 relocation to carry from";
                    return false;
                }
                const u32 lo_off = rels[i + 1].offset;
                if (!word_in_range(image, lo_off)) {
                    if (err) *err = "R_MIPS_HI16's LO16 carry offset out of range";
                    return false;
                }
                const s32 lo_signed = static_cast<s16>(rd32(image, lo_off) & 0xFFFFu);
                const u32 hi_field = rd32(image, r.offset) & 0xFFFFu;
                const u32 addend = (hi_field << 16) + static_cast<u32>(lo_signed);
                const u32 target = base + addend;
                wr32(image, r.offset, (rd32(image, r.offset) & 0xFFFF0000u) | (hi16_of(target) & 0xFFFFu));
                break;
            }
            case 6: {  // R_MIPS_LO16
                if (!word_in_range(image, r.offset)) {
                    if (err) *err = "R_MIPS_LO16 relocation offset out of range";
                    return false;
                }
                const u32 word = rd32(image, r.offset);
                const u32 lo16 = (base + word) & 0xFFFFu;  // upper 16 (opcode) bits vanish mod 2^16
                wr32(image, r.offset, (word & 0xFFFF0000u) | lo16);
                break;
            }
            case 250: {  // R_MIPSSCE_MHI16: one merged HI16 value patched across a linked chain
                if (i + 1 >= rels.size()) {
                    if (err) *err = "R_MIPSSCE_MHI16 has no addend entry to follow";
                    return false;
                }
                // ps2sdk stores the raw addend directly in the paired entry's
                // r_offset field here (unlike plain HI16, it does not point
                // at a LO16 site to dereference).
                const u32 addend = rels[i + 1].offset;
                const u32 hi16 = hi16_of(base + addend) & 0xFFFFu;

                u32 cur = r.offset;
                const size_t max_steps = image.size() / 4 + 4;
                size_t steps = 0;
                for (;;) {
                    if (!word_in_range(image, cur)) {
                        if (err) *err = "R_MIPSSCE_MHI16 chain offset out of range";
                        return false;
                    }
                    if (++steps > max_steps) {
                        if (err) *err = "R_MIPSSCE_MHI16 chain too long (cycle in malformed input?)";
                        return false;
                    }
                    const u16 link_field = static_cast<u16>(rd32(image, cur) & 0xFFFFu);
                    wr32(image, cur, (rd32(image, cur) & 0xFFFF0000u) | hi16);
                    const s64 elements = static_cast<s64>(static_cast<s16>(link_field)) * 4;
                    if (elements == 0) break;
                    const s64 next = static_cast<s64>(cur) + elements * 4;
                    if (next < 0 || next > 0xFFFFFFFFll) {
                        if (err) *err = "R_MIPSSCE_MHI16 chain link out of range";
                        return false;
                    }
                    cur = static_cast<u32>(next);
                }
                ++i;  // consume the paired addend entry
                break;
            }
            default:
                if (err) *err = "unsupported IRX relocation type " + std::to_string(static_cast<int>(r.type));
                return false;
        }
    }
    return true;
}

}  // namespace

bool irx_is_irx(std::span<const u8> file) {
    if (file.size() < 52) return false;
    if (file[0] != 0x7F || file[1] != 'E' || file[2] != 'L' || file[3] != 'F') return false;
    const u16 type = static_cast<u16>(file[16] | (file[17] << 8));
    return type == 0xFF80u || type == 0xFF81u;
}

bool irx_parse(std::span<const u8> file, IrxModule& out, std::string* err) {
    out = IrxModule{};
    ParsedIrx p;
    if (!parse_structure(file, p, err)) return false;

    out.name = p.mod.name;
    out.version = p.mod.version;
    out.entry = p.mod.entry;  // load-relative (base 0): irx_parse does not relocate
    out.gp = p.mod.gp;
    out.text_size = p.mod.text_size;
    out.data_size = p.mod.data_size;
    out.bss_size = p.mod.bss_size;
    out.mem_size = p.seg_load->memsz;
    if (out.mem_size > IopMemory::kRamSize) {  // it could never load; and img below is that big
        if (err) *err = "IRX larger than IOP RAM";
        return false;
    }
    out.file_image_size = p.seg_load->filesz;
    out.mod_id_addr = (p.mod.mod_id_raw == 0xFFFFFFFFu) ? 0u : p.mod.mod_id_raw;
    out.base = 0;

    if (out.mem_size == 0) return true;

    // A load-relative (base 0) copy of the image, bss zeroed, for table
    // scanning -- exactly what irx_load would produce at base 0, but without
    // touching caller memory or applying relocations (irx_parse promises
    // "without relocating").
    std::vector<u8> img(out.mem_size, 0);
    const auto src = p.elf.segment_data(*p.seg_load);
    const size_t copy_n = std::min(src.size(), img.size());
    if (copy_n) std::memcpy(img.data(), src.data(), copy_n);

    scan_tables(img, /*addr_base=*/0, out);
    read_symbols(p.elf, /*addr_base=*/0, out);
    return true;
}

bool irx_load(std::span<const u8> file, u32 base, std::span<u8> ram, IrxModule& out, std::string* err) {
    out = IrxModule{};
    ParsedIrx p;
    if (!parse_structure(file, p, err)) return false;

    const u32 mem_size = p.seg_load->memsz;
    if (mem_size > 0 && static_cast<u64>(base) + mem_size > ram.size()) {
        if (err) *err = "load image does not fit in RAM at the requested base";
        return false;
    }

    out.name = p.mod.name;
    out.version = p.mod.version;
    out.text_size = p.mod.text_size;
    out.data_size = p.mod.data_size;
    out.bss_size = p.mod.bss_size;
    out.mem_size = mem_size;
    out.file_image_size = p.seg_load->filesz;
    out.base = base;
    // ps2sdk's loadrelelf() adds text_start (== base) to these three fields
    // directly (they are not covered by any SHT_REL entry: the iopmod
    // struct lives outside the loaded image).
    out.entry = base + p.mod.entry;
    out.gp = base + p.mod.gp;
    out.mod_id_addr = (p.mod.mod_id_raw == 0xFFFFFFFFu) ? 0u : (base + p.mod.mod_id_raw);

    if (mem_size == 0) return true;

    const std::span<u8> image = ram.subspan(base, mem_size);
    const auto src = p.elf.segment_data(*p.seg_load);
    const size_t copy_n = std::min(src.size(), image.size());
    if (copy_n) std::memcpy(image.data(), src.data(), copy_n);
    if (image.size() > copy_n) std::memset(image.data() + copy_n, 0, image.size() - copy_n);

    for (const auto& sec : p.elf.sections()) {
        if (sec.type != kShtRel) continue;
        const auto rels = p.elf.read_rel(sec);
        if (!apply_rel_section(image, base, rels, err)) return false;
    }

    scan_tables(image, base, out);
    read_symbols(p.elf, base, out);
    return true;
}

void irx_link(const IrxModule& mod, std::span<u8> ram, const IrxResolver& resolve) {
    for (const IrxImport& imp : mod.imports) {
        for (const IrxStub& stub : imp.stubs) {
            if (static_cast<u64>(stub.addr) + 4 > ram.size()) continue;  // defensive; addr is already in-range
            const u32 word = resolve(imp.name, imp.version, stub.ordinal, stub.addr);
            if (word != 0) wr32(ram, stub.addr, word);
        }
    }
}

std::vector<u32> find_embedded_irx(std::span<const u8> blob) {
    std::vector<u32> hits;
    // ELF headers are always at least word-aligned in any real container
    // (PAK/IOPRP entries are aligned to 0x40/16 bytes); a 4-byte stride is
    // enough to find every one without an O(n) byte-by-byte scan.
    for (size_t off = 0; off + 52 <= blob.size(); off += 4) {
        const auto sub = blob.subspan(off);
        if (!irx_is_irx(sub)) continue;
        const u32 e_phoff = rd32(sub, 28);
        const u16 e_phentsize = rd16(sub, 42);
        const u16 e_phnum = rd16(sub, 44);
        if (e_phnum == 0 || e_phentsize < 32) continue;
        const u64 need = static_cast<u64>(e_phoff) + static_cast<u64>(e_phnum) * e_phentsize;
        if (need > sub.size()) continue;
        hits.push_back(static_cast<u32>(off));
    }
    return hits;
}

}  // namespace ps2::iop
