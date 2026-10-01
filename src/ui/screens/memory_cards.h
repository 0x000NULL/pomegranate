// 05 Memory cards (docs/gui/mockups/05-memory-cards.png, Paper): the two
// card files on the left, the selected card's saves on the right. Copy,
// Delete and New card change card files, so they are refused while a game
// runs (the running Machine owns the inserted images); Check only reads.
#pragma once
#include <string>
#include <vector>

#include "ui/cards.h"
#include "ui/input.h"
#include "ui/layout.h"
#include "ui/painter.h"
#include "ui/svg.h"
#include "ui/widgets.h"

namespace ps2::ui {

struct CardRow {
    std::string title1, title2;  // icon.sys lines, or the folder name
    std::string folder;          // "BASLUS-21005KH2-01"
    std::string size;            // "592 KB"
    std::string changed;         // "today 21:12"
    Color chip = rgb(0xD6CDB9);  // the game's spine colour, else the line colour
};

struct CardInfo {
    std::string file;  // "Memory card 1.ps2"
    bool present = false;    // the file exists and is a formatted 8 MB card
    u32 free_kb = 0;
    std::vector<CardRow> rows;
};

struct CardsModel {
    CardInfo cards[2];
    bool read_only = false;  // a game is running
    std::string notice;      // the last action's result
    const Svg* drawing = nullptr;  // drawings/memory-card.svg
};

struct CardsState {
    int card = 0;
    int row = 0;
    bool confirm_delete = false;
    bool naming = false;  // New card: typing the file name
    std::string name;
    Device device = Device::Key;
};

struct CardsCmd {
    enum class Kind : u8 { None, Back, Check, New, Copy, Delete } kind = Kind::None;
    int card = 0, row = -1;
    std::string name;  // New: the file name
};

CardsCmd cards_handle(CardsState& s, const CardsModel& m, const InputEv& ev);
void draw_cards(Painter& p, const ScreenFrame& f, const CardsModel& m, const CardsState& s);

}  // namespace ps2::ui
