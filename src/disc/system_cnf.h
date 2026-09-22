// SYSTEM.CNF: the boot descriptor every PS2 disc carries at its root,
// `KEY = VALUE` lines naming the boot ELF and a couple of display hints.
#pragma once
#include <string>
#include <string_view>

namespace ps2::disc {

struct SystemCnf {
    std::string boot2;   // e.g. "cdrom0:\SLUS_200.62;1"
    std::string ver;     // e.g. "1.00"
    std::string vmode;   // e.g. "NTSC"

    /// The game's disc ID derived from BOOT2, e.g.
    /// "cdrom0:\SLUS_200.62;1" -> "SLUS-20062". Empty if BOOT2 is empty or
    /// not in the expected "LETTERS_NNN.NN" shape.
    std::string boot_id() const;

    /// The ISO9660 path part of BOOT2, e.g. "cdrom0:\SLUS_200.62;1" ->
    /// "\SLUS_200.62". Suitable for Iso9660::find().
    std::string boot_path() const;

    /// Region guessed from the boot_id() prefix: NTSC-U for SLUS/SCUS...,
    /// PAL for SLES/SCES, NTSC-J for SLPS/SLPM/SCPS/SCAJ, NTSC-K for SLKA,
    /// else "?".
    std::string region_guess() const;

    /// Parses `KEY = VALUE` lines (CR/LF or LF, case-insensitive keys,
    /// arbitrary spacing around '='). Returns true iff a BOOT2 line was
    /// found.
    static bool parse(std::string_view text, SystemCnf& out);
};

}  // namespace ps2::disc
