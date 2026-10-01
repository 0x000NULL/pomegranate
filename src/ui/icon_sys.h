// A save's title from its icon.sys (05 Memory cards). Layout per ps2sdk
// libmc.h mcIcon: "PS2D" at 0, the line-break offset (bytes into the
// title) at 6, the title at 0xC0 - 68 bytes of Shift-JIS, NUL-padded.
// Full-width ASCII (letters, digits, the common punctuation and the
// ideographic space) is mapped to ASCII; any other double-byte character
// becomes '?' (the GUI's fonts are Latin only).
#pragma once
#include <span>
#include <string>

#include "common/types.h"

namespace ps2::ui {

struct SaveTitle {
    std::string line1, line2;
};

/// False if `icon_sys` is not a PS2D file.
bool parse_icon_sys(std::span<const u8> icon_sys, SaveTitle& out);

/// Shift-JIS bytes to UTF-8 text with the mapping above.
std::string sjis_to_text(std::span<const u8> sjis);

}  // namespace ps2::ui
