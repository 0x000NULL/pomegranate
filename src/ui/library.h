// The Library's data (docs/gui/SCREENS.md "01 Library"): finding disc
// images in the games folder, reading each one's serial and video mode
// from SYSTEM.CNF, an index cache so a known file is not re-read, and the
// text the shelf shows (title, region, tier sentence). The serial, title
// and region are interface text only: nothing here reaches the core.
#pragma once
#include <string>
#include <string_view>
#include <vector>

#include "common/types.h"

namespace ps2::ui {

/// A COMPAT.md row (generated at build time, cmake/compat_table.cmake).
struct CompatRow {
    const char* serial;
    const char* title;  // as the table writes it ("Disgaea - Hour of Darkness (USA)")
    int tier;           // tier reached, 0-3; -1 if the table has none
};
const std::vector<CompatRow>& compat_table();
const CompatRow* compat_row(std::string_view serial);

struct GameEntry {
    std::string path;  // as found under the games folder
    std::string file;  // file name
    u64 size = 0;      // bytes (a .cue: the .bin files it names are not added)
    s64 mtime = 0;     // file time, whatever unit the filesystem gives; compared only
    bool readable = false;
    std::string error;  // why it is not readable
    std::string serial;  // "SLUS-21005"
    std::string vmode;   // "NTSC", "PAL", ""
    std::string media;   // "DVD", "CD", ""
    std::string format;  // "CHD", "ISO", "BIN"
    // Derived (not cached):
    std::string title;  // display title
    int tier = -1;      // COMPAT tier reached, -1 not listed
};

/// "Disgaea - Hour of Darkness (USA)" -> "Disgaea · Hour of Darkness": tags in
/// () and [] removed, " - " becomes " · ", spaces trimmed.
std::string title_from_stem(std::string_view stem);
/// From the serial prefix (SLUS/SCUS NTSC-U, SLES/SCES PAL, SLPS/SLPM/SCPS
/// NTSC-J), else from VMODE, else "".
std::string region_of(std::string_view serial, std::string_view vmode);
/// DESIGN copy for the tier reached ("Reaches gameplay. ..."), "Not tested
/// yet." for -1.
const char* tier_sentence(int tier);
/// "CHD", "ISO", "BIN" for .chd, .iso, .cue (case-insensitive); "" otherwise.
std::string image_format(std::string_view path);
/// "2.9 GB", "650 MB".
std::string size_text(u64 bytes);
/// "DVD · NTSC-U · CHD · 2.9 GB" (missing parts left out).
std::string disc_line(const GameEntry& g);

/// Opens the image and reads SYSTEM.CNF (no ELF): fills serial, vmode,
/// media, format, readable / error. Path, size and mtime are the caller's.
void probe_image(GameEntry& g);

/// path, size, mtime -> what probe_image found; a tab-separated text file
/// in the cache folder.
class LibraryIndex {
public:
    void load(std::string_view text);
    std::string save() const;
    /// The cached entry for this file if its size and mtime match.
    const GameEntry* find(const std::string& path, u64 size, s64 mtime) const;
    void put(const GameEntry& g);

private:
    std::vector<GameEntry> rows_;
};

/// Every .iso / .chd / .cue directly in `dir` (not recursive), probed or
/// taken from the index (which is updated), titled and sorted by title.
/// `err` is set when the folder cannot be listed.
std::vector<GameEntry> scan_games(const std::string& dir, LibraryIndex& index, std::string* err);

/// Title and tier for a probed entry (COMPAT row by serial, else the stem).
void derive(GameEntry& g);

}  // namespace ps2::ui
