// What a memory card image holds, for the Library's "Memory card" row and
// the 05 Memory cards screen: the saves (root directories) with their sizes
// and change times, read through mc::CardFs. Read-only here.
#pragma once
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "common/types.h"
#include "iop/memcard.h"

namespace ps2::ui {

struct CardSave {
    std::string folder;  // "BASLUS-21005KH2-01"
    u64 bytes = 0;       // sum of its files
    iop::mc::DateTime modified{};
};

/// The saves on a card image; empty if the image is not a formatted card.
std::vector<CardSave> card_saves(std::span<const u8> image);

/// Saves whose folder names this serial ("SLUS-21005" in "BASLUS-21005KH2-01").
std::vector<CardSave> saves_for(const std::vector<CardSave>& all, std::string_view serial);

/// "1,184 KB" (bytes rounded up to whole KB, thousands with a comma).
std::string kb_text(u64 bytes);

/// The Library row: "2 saves on card 1 · 1,184 KB", both cards counted
/// ("1 save on card 1, 1 on card 2 · 600 KB"); "" when neither has one.
std::string card_line(std::string_view serial, const std::vector<CardSave>& card1,
                      const std::vector<CardSave>& card2);

}  // namespace ps2::ui
