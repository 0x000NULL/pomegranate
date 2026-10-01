// Save-state slots 0-9 (docs/gui/SCREENS.md "03 Save states", M11): for an
// image stem, `<dir>/<stem>.s<N>.state` holds Machine::save_state()'s bytes
// unchanged (so `ps2emu run --load-state` reads it), `.s<N>.png` the full
// last frame and `.s<N>.toml` the metadata below. File I/O only; the clock
// is the caller's (`saved_at` is passed in).
#pragma once
#include <array>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include "common/types.h"
#include "ui/canvas.h"

namespace ps2::ui {

inline constexpr int kSlots = 10;

/// A local date and time, broken down by the frontend (the library never
/// reads a clock or a time zone).
struct LocalTime {
    int year = 1970, month = 1, day = 1, hour = 0, minute = 0;
};

struct SlotMeta {
    u64 frame = 0;         // Machine::frames() when saved
    u64 play_seconds = 0;  // frames / field rate
    s64 saved_at = 0;      // seconds since 1970 (UTC), for ordering
    LocalTime saved_local;  // the same instant, local, for display
    std::string app;        // app version string
    u32 format = 0;         // StateHeader::kFormatVersion
    std::string cards;      // "card 1 inside", "cards 1 and 2 inside", "no card"
};

struct SlotPaths {
    std::string state, png, meta;
};
SlotPaths slot_paths(const std::string& dir, const std::string& stem, int slot);

std::string slot_meta_text(const SlotMeta& m);
bool parse_slot_meta(std::string_view text, SlotMeta& out);

struct SlotInfo {
    bool used = false;
    SlotMeta meta;
    std::string state_path;
};
/// Which slots exist (a .state file) and their metadata (missing or bad
/// metadata leaves the defaults; the state still counts).
std::array<SlotInfo, kSlots> list_slots(const std::string& dir, const std::string& stem);
/// The most recently saved used slot, or -1.
int newest_slot(const std::array<SlotInfo, kSlots>& s);
/// The first unused slot, or -1.
int first_empty_slot(const std::array<SlotInfo, kSlots>& s);

/// Copies a pre-slots `<legacy_dir>/<stem>.state` (play's F5 file) to slot 0
/// in `dir` when slot 0 is empty; the old file is kept. True if it copied.
bool migrate_legacy_state(const std::string& legacy_dir, const std::string& dir, const std::string& stem);

/// Writes the three files of a slot (temp files, then renames).
bool write_slot(const std::string& dir, const std::string& stem, int slot, std::span<const u8> state,
                const Image& frame, const SlotMeta& meta, std::string* err);
bool delete_slot(const std::string& dir, const std::string& stem, int slot);

/// "today 21:40", "yesterday 21:40", "Sep 28 21:04" (other years: "Sep 28 2025").
std::string when_text(const LocalTime& t, const LocalTime& now);

/// The 4:3 thumbnail of a frame (tokens thumbnail: area average to 160x120).
Image thumbnail(const Image& frame);

/// Keeps one backup generation of a card file before a state load rewrites
/// it (`<card>.bak`, DECISIONS #94). False if the copy failed.
bool backup_card(const std::string& card_path);

}  // namespace ps2::ui
