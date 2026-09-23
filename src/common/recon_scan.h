// Milestone 0 static recon scanners (PS2EMU_PROMPT.md section 3): a syscall
// histogram from `addiu $v1,$zero,N ... syscall` patterns in the ELF (the EE
// HLE to-do list, ranked), a prefixed-string scan for rom0:/cdrom0:/...
// paths (which HLE/IOP modules and disc files a game expects), a VU
// microcode heuristic, and an MPEG/PSS stream-header sniff (FMV at boot).
//
// Lives in src/common/ (not src/frontend/cli/recon/) so unit tests, which
// only link ps2emu_core, can exercise the scanning logic directly; the
// frontend/cli/recon/*.h wrappers just re-export these names for the CLI.
#pragma once
#include <array>
#include <cstddef>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "common/elf.h"
#include "common/types.h"
#include "iop/irx.h"

namespace ps2 {

// ===========================================================================
// Syscall histogram
// ===========================================================================

/// One distinct (number, ivariant) pair found in the ELF's code, with its
/// hit count and resolved ps2sdk name (nullptr if ee_syscall_name() does
/// not know this number).
struct SyscallHistEntry {
    u32 number = 0;      // always non-negative; see ee_syscall_table.h
    bool ivariant = false;
    u64 count = 0;
    const char* name = nullptr;
};

/// scan_syscalls() output. `entries` covers only syscalls whose $v1 value
/// was recovered; `unknown` counts `syscall` sites where it could not be
/// (no addiu/ori $v1,$zero,imm within the 6-instruction lookback window).
/// `distinct` == entries.size(); `total` == sum of entries' counts +
/// unknown.
struct SyscallHistogram {
    std::vector<SyscallHistEntry> entries;  // sorted by count desc, then number asc, then ivariant asc
    u64 distinct = 0;
    u64 total = 0;
    u64 unknown = 0;
};

/// Scans every executable PT_LOAD segment (PF_X set), or every PT_LOAD
/// segment if none is marked executable, for `syscall` instructions and the
/// EE syscall-number-in-$v1 idiom. See PS2EMU_PROMPT.md section 4.4 for the
/// calling convention this decodes.
SyscallHistogram scan_syscalls(const ElfFile& elf);

// ===========================================================================
// rom0:/cdrom0:/... string scan
// ===========================================================================

struct StringHit {
    std::string text;
    u64 count = 0;
};

/// scan_prefixed_strings() output, `strings` sorted by count desc (then text
/// asc for determinism).
struct StringScan {
    std::vector<StringHit> strings;
};

/// Default device-path prefixes recon looks for (ps2tek/ps2sdk IO device
/// names).
inline constexpr std::array<std::string_view, 10> kDefaultStringPrefixes = {
    "rom0:", "rom1:", "cdrom0:", "cdrom:", "host0:", "host:", "mc0:", "mc1:", "pfs0:", "hdd0:",
};

/// Finds maximal printable-ASCII runs (bytes 0x20..0x7E) of length 5..96
/// (inclusive) in `data` that start with one of `prefixes`, deduplicated
/// with occurrence counts.
StringScan scan_prefixed_strings(std::span<const u8> data,
                                  std::span<const std::string_view> prefixes = kDefaultStringPrefixes);

// ===========================================================================
// VU microcode heuristic
// ===========================================================================

struct VuSignature {
    u64 lower_nop_count = 0;    // words equal to 0x8000033C (VU lower NOP) anywhere in a PT_LOAD segment
    u64 upper_nop_count = 0;    // words equal to 0x000002FF (VU upper NOP) anywhere in a PT_LOAD segment
    u64 run_count = 0;          // qualifying 8-byte-aligned instruction-pair runs (see scan_vu_microcode)
    u64 estimated_bytes = 0;    // total bytes covered by qualifying runs
    bool has_vu_sections = false;  // ELF has a ".vutext" or ".vudata" section
};

/// Heuristic VU microcode detector. Scans every PT_LOAD segment's file data
/// (VU microcode blobs are ordinary uploaded data, not necessarily marked
/// PF_X) as a stream of 8-byte-aligned (lower u32, upper u32) instruction
/// pairs. A run of >= 16 consecutive pairs where every upper word has bits
/// 26:25 == 0, and at least one pair in the run has the E (end-of-program)
/// bit (upper bit 30) set, counts as one qualifying run; its length in bytes
/// is added to estimated_bytes.
VuSignature scan_vu_microcode(const ElfFile& elf);

// ===========================================================================
// MPEG / PSS stream header sniff
// ===========================================================================

struct MpegSignature {
    u64 pack_header_count = 0;       // 00 00 01 BA
    u64 sequence_header_count = 0;   // 00 00 01 B3
    u64 private_stream_count = 0;    // 00 00 01 BD or 00 00 01 BF
    bool starts_with_pack_header = false;
};

/// Byte-granularity scan (MPEG start codes are not word-aligned in general)
/// for MPEG-2 program-stream / PSS start codes in `data`.
MpegSignature scan_mpeg(std::span<const u8> data);

// ===========================================================================
// Embedded IRX scan (DECISIONS #41(a): packed module archives like
// Disgaea's \SYSTEM\MODIRX.PAK don't show up as loose *.IRX disc files)
// ===========================================================================

struct EmbeddedIrxHit {
    u32 offset = 0;  // byte offset of the IRX's ELF header within the scanned blob
    std::string name;
    u16 version = 0;  // (major << 8) | minor
};

struct EmbeddedIrxScan {
    std::vector<EmbeddedIrxHit> hits;  // in ascending offset order
};

/// Runs iop::find_embedded_irx() over `data` and parses each hit's .iopmod
/// name/version (iop::irx_parse on the sub-span starting at the hit). A hit
/// whose iopmod header itself fails to parse is skipped (find_embedded_irx()
/// already validated the ELF/phdr framing; this only adds the name/version).
EmbeddedIrxScan scan_embedded_irx(std::span<const u8> data);

}  // namespace ps2
