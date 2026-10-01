// 01 Library (docs/gui/mockups/01-library.png, Paper): a shelf of disc-case
// spines and the selected game's open case and details. The frontend
// builds the model from ui/library.h scans, slot metadata and card counts;
// this file only lays it out and moves the selection.
#pragma once
#include <string>
#include <vector>

#include "ui/input.h"
#include "ui/layout.h"
#include "ui/painter.h"
#include "ui/widgets.h"

namespace ps2::ui {

struct LibraryItem {
    SpineModel spine;
    std::string title, serial, region;
    std::string disc;        // "DVD · NTSC-U · CHD · 2.9 GB"
    std::string last_state;  // "Slot 3 · FR 027 400 · 12:43 · today 21:40", "" none
    std::string card;        // "2 saves on card 1 · 1,184 KB", "" none
    std::string tested;      // tier sentence
    const Image* cover = nullptr;  // newest slot frame or quit capture; null: typographic
    bool readable = true;
    std::string error;  // why not readable
};

struct LibraryModel {
    std::vector<LibraryItem> items;
    std::string folder = "roms/";
    std::string notice;  // one line under the details (e.g. the last open error)
};

struct LibraryState {
    int selected = 0;  // index into the visible (filtered) list
    std::string find;
    int first_row = 0;  // shelf scroll, in rows
    Device device = Device::Key;
};

enum class LibraryCmd : u8 { None, Play, Resume, Settings, Cards, Quit };

/// Item indices that match `find` (title or serial, case-insensitive), in order.
std::vector<int> library_visible(const LibraryModel& m, const std::string& find);
/// The selected item's index in m.items, or -1.
int library_selected(const LibraryModel& m, const LibraryState& s);

LibraryCmd library_handle(LibraryState& s, const LibraryModel& m, const InputEv& ev);
void draw_library(Painter& p, const ScreenFrame& f, const LibraryModel& m, LibraryState& s);

}  // namespace ps2::ui
