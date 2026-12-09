// IRX loader (the original spec 4.7; ps2sdk iop/kernel/include/irx.h,
// iop/system/loadcore/src/loadcore.c). Pure data: parses, relocates and links
// an IRX image in a caller-supplied IOP RAM span. It knows nothing about the
// HLE kernel - import resolution is a callback.
//
// Format: ELF32 LE, e_type 0xFF80 (0xFF81 accepted), e_machine 8, phdr[0]
// type 0x70000080 = .iopmod {u32 mod_id, entry, gp, text_size, data_size,
// bss_size; u16 version; char name[]}, phdr[1] = the one PT_LOAD image
// (memsz = text + data + bss). Relocations: every SHT_REL section, offsets
// relative to the load base: R_MIPS_32 (2), R_MIPS_26 (4), R_MIPS_HI16 (5,
// carry from the NEXT LO16), R_MIPS_LO16 (6), R_MIPSSCE_MHI16 (250, chained
// HI16 fixups). Anything else fails the load with a message.
// Tables are found by scanning the loaded text for their magic words:
//   export 0x41C00000, next, u16 version, u16 mode, char name[8], fptrs.., 0
//   import 0x41E00000, next, u16 version, u16 mode, char name[8],
//          stubs {0x03E00008 jr ra, 0x24000000|ordinal}.., 0, 0
// All header fields are untrusted: every offset/size is bounds-checked and a
// malformed image fails cleanly (never reads or writes out of range).
#pragma once
#include <functional>
#include <span>
#include <string>
#include <vector>

#include "common/types.h"

namespace ps2::iop {

inline constexpr u32 kExportMagic = 0x41C00000u;
inline constexpr u32 kImportMagic = 0x41E00000u;
inline constexpr u16 kEtIrx = 0xFF80u;
inline constexpr u32 kPtIopMod = 0x70000080u;

struct IrxStub {
    u32 addr = 0;     ///< absolute IOP address of the stub's first word
    u16 ordinal = 0;
};

struct IrxImport {
    u32 addr = 0;     ///< absolute address of the table's magic word
    std::string name; ///< up to 8 chars, NUL-trimmed
    u16 version = 0;  ///< (major << 8) | minor
    std::vector<IrxStub> stubs;
};

struct IrxExport {
    u32 addr = 0;     ///< absolute address of the table's magic word
    std::string name;
    u16 version = 0;
    u16 count = 0;    ///< number of function pointers (ordinals 0..count-1)
};

struct IrxSymbol {
    u32 addr = 0;
    u32 size = 0;
    std::string name;
};

/// What parse/load learned about a module. Addresses are absolute after
/// irx_load (base added), load-relative after irx_parse.
struct IrxModule {
    std::string name;       ///< iopmod name ("" allowed: ps2autotests IRX have none)
    u16 version = 0;
    u32 base = 0;
    u32 entry = 0;
    u32 gp = 0;
    u32 text_size = 0, data_size = 0, bss_size = 0;
    u32 mem_size = 0;       ///< bytes the image occupies once loaded (phdr[1].memsz)
    u32 file_image_size = 0;///< phdr[1].filesz
    u32 mod_id_addr = 0;    ///< iopmod mod_id pointer (IopModuleID_t*), 0 if none
    std::vector<IrxImport> imports;
    std::vector<IrxExport> exports;
    std::vector<IrxSymbol> symbols;  ///< .symtab functions/objects (diagnostics only)
};

/// True if `file` starts like an IRX (ELF magic, e_type 0xFF80/0xFF81).
bool irx_is_irx(std::span<const u8> file);

/// Parse headers, iopmod, sizes, symbols and (by scanning the file image)
/// the import/export tables, without relocating. Addresses are relative to
/// load base 0.
bool irx_parse(std::span<const u8> file, IrxModule& out, std::string* err);

/// Copy the image to `ram[base..]`, zero bss, apply relocations, and fill
/// `out` with absolute addresses. `ram` is the whole 2 MB IOP RAM.
bool irx_load(std::span<const u8> file, u32 base, std::span<u8> ram, IrxModule& out, std::string* err);

/// The word to write over an import stub's first word (`jr ra`), given the
/// library name, version and ordinal; return 0 to leave the stub unchanged.
using IrxResolver = std::function<u32(const std::string& lib, u16 version, u16 ordinal, u32 stub_addr)>;

/// Patch every import stub of a loaded module through `resolve`.
void irx_link(const IrxModule& mod, std::span<u8> ram, const IrxResolver& resolve);

/// `j target` encoding for LLE-to-LLE links (target in the same 256 MB region).
constexpr u32 encode_j(u32 target) { return 0x08000000u | ((target >> 2) & 0x03FFFFFFu); }
/// `break code`.
constexpr u32 encode_break(u32 code) { return ((code & 0xFFFFFu) << 6) | 0x0Du; }

/// Offsets of IRX images embedded anywhere in `blob` (recon: packed module
/// archives such as Disgaea's MODIRX.PAK). Each hit is an ELF header with
/// e_type 0xFF80/0xFF81 whose program headers fit inside `blob`.
std::vector<u32> find_embedded_irx(std::span<const u8> blob);

}  // namespace ps2::iop
