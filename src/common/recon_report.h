// ReconReport: the `ps2emu info` output for one disc/ELF image (the original spec
// section 3), plus its score and text/JSON/manifest-row writers. Populating
// the disc-level fields (format/media/SYSTEM.CNF/IRX listing/IOPRP/video
// files/sha256) is CLI glue and not implemented here; this header owns the
// struct, the score formula, and the writers, all of which unit tests
// exercise directly.
#pragma once
#include <cstdio>
#include <string>
#include <vector>

#include "common/recon_scan.h"
#include "common/types.h"

namespace ps2 {

/// One image's recon findings. Every field left at its default is simply
/// "unknown / not applicable" for that image (e.g. `chd_tracks` is empty for
/// a plain .iso).
struct ReconReport {
    std::string file_name;
    std::string format;       // "iso" | "bin+cue" | "chd"
    std::string sha256_hex;
    u64 raw_size = 0;         // bytes on disk
    std::string media;        // "CD" | "DVD"

    // SYSTEM.CNF.
    std::string boot2;   // BOOT2= value, e.g. "cdrom0:\SLUS_123.45;1"
    std::string ver;
    std::string vmode;   // "NTSC" | "PAL"
    std::string boot_id; // e.g. "SLUS_123.45"
    std::string boot_path;  // full BOOT2 path, argv[0] for the boot ELF
    std::string region;
    std::string volume_id;  // ISO9660 primary volume descriptor id

    // Boot ELF.
    u32 elf_size = 0;
    u32 elf_entry = 0;
    u32 elf_segments = 0;
    std::vector<std::string> elf_section_names;
    SyscallHistogram syscalls;
    StringScan strings;  // rom0:/cdrom0:/... strings found in the boot ELF

    // Disc contents.
    std::vector<std::string> disc_irx;      // *.IRX paths
    std::vector<std::string> disc_ioprp;    // IOPRP*.IMG paths
    std::vector<std::string> ioprp_modules; // "name size" lines, per IOPRP image
    /// IRX modules found embedded inside a packed disc file (DECISIONS
    /// #41(a): e.g. Disgaea's \SYSTEM\MODIRX.PAK), one "<file>+0x<off>:
    /// <iopmod name> <version>" line per hit, from scanning every disc file
    /// <= 64 MB whose extension is .PAK/.IMG/.BIN/.DAT (case-insensitive) --
    /// see cmd_info.cpp's recon_image() for the exact heuristic.
    std::vector<std::string> embedded_irx;
    std::vector<std::string> video_files;   // FMV candidate paths (.PSS/.MPG/.M2V/.IPU/.SFD/.BIK/.STR)
    MpegSignature mpeg;                     // sniffed from the first/largest video_files entry
    VuSignature vu;                         // sniffed from the boot ELF

    std::vector<std::string> notes;       // free-form recon notes / caveats
    std::vector<std::string> chd_tracks;  // track list, .chd images only

    int score = 0;
    /// "likely" | "possible" | "none" -- see compute_score().
    std::string fmv_at_boot = "none";
};

/// Computes and stores `report.score`, deriving and storing
/// `report.fmv_at_boot` along the way (both are outputs of this call, not
/// inputs). Also returns the score. Formula, applied to a fresh 100:
///   - PAL (case-insensitive substring in vmode or region): -30
///   - each disc IRX module beyond 3: -3, capped at -30 total
///   - fmv_at_boot == "likely": -25; == "possible": -10
///   - vu.estimated_bytes > 65536: -20; else > 16384: -10
///   - elf_size > 4 MiB (4*1024*1024): -10
///   - raw_size > 4.4e9: -10
///   - distinct syscalls beyond 30: -1 each
/// fmv_at_boot is "likely" if any string in `report.strings` case-
/// insensitively contains the basename of an entry in `report.video_files`,
/// "possible" if video_files is non-empty but no such string is found, else
/// "none".
int compute_score(ReconReport& report);

/// Human-readable report, sections in the order of the original spec section 3:
/// format/SYSTEM.CNF/boot path/region, disc IRX + IOPRP + rom0: strings,
/// syscall histogram, ELF size/sections/entry, VU/MPEG signatures, score.
void write_text(const ReconReport& report, FILE* out);

/// Hand-rolled, escaped JSON (no third-party JSON dependency).
void write_json(const ReconReport& report, FILE* out);

/// One markdown table row matching manifest_header()'s columns:
/// name | boot id | format | media | size MB | IRX count | video count | score | sha256
std::string manifest_row(const ReconReport& report);
std::string manifest_header();

}  // namespace ps2
