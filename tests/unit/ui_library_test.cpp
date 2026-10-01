// The GUI's Library data (src/ui/library.h, cards.h; M11): titles from file
// names and COMPAT rows, regions, the scan over a folder with the index
// cache, and the card-save counts. Screen navigation (screens/library.h).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstdio>
#include <filesystem>
#include <string>

#include "iop/memcard.h"
#include "support/iso_builder.h"
#include "ui/cards.h"
#include "ui/library.h"
#include "ui/screens/library.h"

using namespace ps2;
using namespace ps2::ui;

namespace {

std::filesystem::path temp_dir(const char* name) {
    std::error_code ec;
    std::filesystem::path p = std::filesystem::temp_directory_path(ec) / name;
    std::filesystem::remove_all(p, ec);
    std::filesystem::create_directories(p, ec);
    return p;
}

void write(const std::filesystem::path& p, const std::vector<u8>& bytes) {
    FILE* f = std::fopen(p.string().c_str(), "wb");
    REQUIRE(f != nullptr);
    std::fwrite(bytes.data(), 1, bytes.size(), f);
    std::fclose(f);
}

}  // namespace

TEST_CASE("ui library: titles, regions, formats and the COMPAT table") {
    CHECK(title_from_stem("Disgaea - Hour of Darkness (USA)") == "Disgaea \xC2\xB7 Hour of Darkness");
    CHECK(title_from_stem("Final Fantasy X ") == "Final Fantasy X");
    CHECK(title_from_stem("Need for Speed - Most Wanted - Black Edition (USA) [!]") ==
          "Need for Speed \xC2\xB7 Most Wanted \xC2\xB7 Black Edition");
    CHECK(title_from_stem("Game (En,Fr) (Disc 1)") == "Game");
    CHECK(region_of("SLUS-21005", "NTSC") == "NTSC-U");
    CHECK(region_of("SCES-50490", "") == "PAL");
    CHECK(region_of("SLPM-12345", "") == "NTSC-J");
    CHECK(region_of("", "PAL") == "PAL");
    CHECK(region_of("", "") == "");
    CHECK(image_format("a/b/Game.CHD") == "CHD");
    CHECK(image_format("x.iso") == "ISO");
    CHECK(image_format("x.cue") == "BIN");
    CHECK(image_format("x.bin") == "");
    CHECK(image_format("x.7z") == "");
    CHECK(size_text(u64(3) << 30) == "3.0 GB");
    CHECK(size_text(650ull << 20) == "650 MB");
    CHECK(std::string(tier_sentence(2)) == "Reaches gameplay. Longer play not yet tested.");
    CHECK(std::string(tier_sentence(-1)) == "Not tested yet.");

    // The generated table holds every COMPAT row.
    REQUIRE(compat_table().size() >= 30);
    const CompatRow* kh2 = compat_row("SLUS-21005");
    REQUIRE(kh2 != nullptr);
    CHECK(std::string(kh2->title) == "Kingdom Hearts II");
    CHECK(kh2->tier >= 2);
    CHECK(compat_row("SLUS-99999") == nullptr);

    GameEntry g;
    g.serial = "SLUS-20666";
    g.file = "whatever.iso";
    derive(g);
    CHECK(g.title == "Disgaea \xC2\xB7 Hour of Darkness");
    g.serial = "SLUS-99999";
    g.file = "My Game (USA).iso";
    derive(g);
    CHECK(g.title == "My Game");
    CHECK(g.tier == -1);
    g.media = "DVD", g.vmode = "NTSC", g.format = "ISO", g.size = u64(1) << 30;
    CHECK(disc_line(g) == "DVD \xC2\xB7 NTSC-U \xC2\xB7 ISO \xC2\xB7 1.0 GB");
}

TEST_CASE("ui library: scanning a folder reads SYSTEM.CNF once and caches it") {
    const auto dir = temp_dir("ps2emu_ui_scan");
    write(dir / "Test Game (USA).iso", disc::testsupport::build_test_iso());
    write(dir / "broken.iso", std::vector<u8>(64 * 2048, 0));
    write(dir / "notes.txt", {'x'});
    LibraryIndex index;
    std::string err;
    std::vector<GameEntry> games = scan_games(dir.string(), index, &err);
    REQUIRE(games.size() == 2);
    const GameEntry* ok = games[0].readable ? &games[0] : &games[1];
    const GameEntry* bad = games[0].readable ? &games[1] : &games[0];
    CHECK(ok->serial == "SLUS-12345");
    CHECK(ok->vmode == "NTSC");
    CHECK(ok->format == "ISO");
    CHECK(ok->title == "Test Game");
    CHECK_FALSE(bad->readable);
    CHECK_FALSE(bad->error.empty());

    // The index round-trips, and a cached entry is used without re-reading.
    LibraryIndex again;
    again.load(index.save());
    const GameEntry* hit = again.find(ok->path, ok->size, ok->mtime);
    REQUIRE(hit != nullptr);
    CHECK(hit->serial == "SLUS-12345");
    CHECK(again.find(ok->path, ok->size + 1, ok->mtime) == nullptr);
    GameEntry fake = *hit;
    fake.serial = "SLUS-00001";  // a stale cache would show this
    again.put(fake);
    games = scan_games(dir.string(), again, &err);
    bool saw = false;
    for (const GameEntry& g : games) saw |= g.serial == "SLUS-00001";
    CHECK(saw);  // same size and mtime: the cache wins, nothing re-read

    CHECK(scan_games((dir / "missing").string(), index, &err).empty());
    CHECK_FALSE(err.empty());
    std::error_code ec;
    std::filesystem::remove_all(dir, ec);
}

TEST_CASE("ui cards: a fresh card has no saves; sizes and lines") {
    const std::vector<u8> img = iop::mc::format_image();
    CHECK(card_saves(img).empty());
    CHECK(card_saves(std::vector<u8>(100, 0)).empty());
    CHECK(kb_text(1) == "1 KB");
    CHECK(kb_text(1212416) == "1,184 KB");
    std::vector<CardSave> c1 = {{"BASLUS-21005KH2-01", 600 * 1024, {}}, {"BASLUS-21005KH2-SYS", 584 * 1024, {}},
                                {"BASLUS-20666DIS03", 10, {}}};
    CHECK(saves_for(c1, "SLUS-21005").size() == 2);
    CHECK(card_line("SLUS-21005", c1, {}) == "2 saves on card 1 \xC2\xB7 1,184 KB");
    CHECK(card_line("SLUS-20666", {}, c1) == "1 save on card 2 \xC2\xB7 1 KB");
    CHECK(card_line("SLUS-99999", c1, c1).empty());
}

TEST_CASE("ui library screen: moving, finding and commands") {
    LibraryModel m;
    for (const char* t : {"Alpha", "Beta", "Gamma"}) {
        LibraryItem it;
        it.title = t;
        it.serial = std::string("SLUS-0000") + t[0];
        m.items.push_back(it);
    }
    m.items[1].last_state = "Slot 0";
    LibraryState s;
    CHECK(library_handle(s, m, {Act::Right, Device::Key, {}}) == LibraryCmd::None);
    CHECK(s.selected == 1);
    CHECK(library_handle(s, m, {Act::Down, Device::Pad, {}}) == LibraryCmd::None);
    CHECK(s.selected == 2);  // clamped
    CHECK(s.device == Device::Pad);
    CHECK(library_handle(s, m, {Act::F7, Device::Key, {}}) == LibraryCmd::None);  // Gamma has no state
    s.selected = 1;
    CHECK(library_handle(s, m, {Act::F7, Device::Key, {}}) == LibraryCmd::Resume);
    CHECK(library_handle(s, m, {Act::Confirm, Device::Key, {}}) == LibraryCmd::Play);
    CHECK(library_selected(m, s) == 1);
    // Typing filters by title or serial; Esc clears the filter, then quits.
    library_handle(s, m, {Act::Text, Device::Key, "gam"});
    CHECK(library_visible(m, s.find).size() == 1);
    CHECK(library_selected(m, s) == 2);
    library_handle(s, m, {Act::Backspace, Device::Key, {}});
    CHECK(s.find == "ga");
    CHECK(library_handle(s, m, {Act::Back, Device::Key, {}}) == LibraryCmd::None);
    CHECK(s.find.empty());
    CHECK(library_handle(s, m, {Act::Back, Device::Key, {}}) == LibraryCmd::Quit);
    library_handle(s, m, {Act::Text, Device::Key, "zzz"});
    CHECK(library_selected(m, s) == -1);
    CHECK(library_handle(s, m, {Act::Confirm, Device::Key, {}}) == LibraryCmd::None);
    CHECK(library_handle(s, m, {Act::Tab, Device::Key, {}}) == LibraryCmd::Cards);
    CHECK(library_handle(s, m, {Act::F2, Device::Key, {}}) == LibraryCmd::Settings);
}
