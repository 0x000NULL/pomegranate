// Save-state slots and the Paused / Save states screens' logic (src/ui,
// M11 G3): file names, metadata round trip, legacy migration, listing,
// dates, the card backup, and what each key does on each screen.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

#include "ui/screens/bench.h"
#include "ui/screens/paused.h"
#include "ui/screens/save_states.h"
#include "ui/slots.h"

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

void write_text(const std::filesystem::path& p, const std::string& s) {
    FILE* f = std::fopen(p.string().c_str(), "wb");
    REQUIRE(f != nullptr);
    std::fwrite(s.data(), 1, s.size(), f);
    std::fclose(f);
}

std::string read_text(const std::filesystem::path& p) {
    std::string out;
    FILE* f = std::fopen(p.string().c_str(), "rb");
    if (!f) return out;
    char buf[4096];
    size_t n;
    while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) out.append(buf, n);
    std::fclose(f);
    return out;
}

}  // namespace

TEST_CASE("ui slots: names, metadata, listing, legacy copy and delete") {
    const SlotPaths p = slot_paths("st", "Kingdom Hearts II", 3);
    CHECK(p.state == "st/Kingdom Hearts II.s3.state");
    CHECK(p.png == "st/Kingdom Hearts II.s3.png");
    CHECK(p.meta == "st/Kingdom Hearts II.s3.toml");

    SlotMeta m;
    m.frame = 27400, m.play_seconds = 763, m.saved_at = 1790000000;
    m.saved_local = {2026, 10, 1, 21, 40};
    m.app = "ps2emu M11", m.format = 1, m.cards = "card 1 inside";
    SlotMeta back;
    REQUIRE(parse_slot_meta(slot_meta_text(m), back));
    CHECK(back.frame == 27400);
    CHECK(back.play_seconds == 763);
    CHECK(back.saved_at == 1790000000);
    CHECK(back.saved_local.hour == 21);
    CHECK(back.saved_local.minute == 40);
    CHECK(back.app == "ps2emu M11");
    CHECK(back.format == 1);
    CHECK(back.cards == "card 1 inside");
    CHECK_FALSE(parse_slot_meta("# nothing\n", back));

    const auto dir = temp_dir("ps2emu_ui_slots");
    const auto states = dir / "states";
    // play's old single file is copied (not moved) into slot 0, once.
    write_text(dir / "Game.state", "OLD");
    CHECK(migrate_legacy_state(dir.string(), states.string(), "Game"));
    CHECK(read_text(states / "Game.s0.state") == "OLD");
    CHECK(std::filesystem::exists(dir / "Game.state"));
    CHECK_FALSE(migrate_legacy_state(dir.string(), states.string(), "Game"));  // slot 0 taken

    const std::vector<u8> st = {1, 2, 3};
    Image frame{4, 3, std::vector<u32>(12, 0xFF102030u)};
    m.saved_at = 100;
    REQUIRE(write_slot(states.string(), "Game", 2, st, frame, m, nullptr));
    m.saved_at = 200;
    REQUIRE(write_slot(states.string(), "Game", 5, st, frame, m, nullptr));
    auto slots = list_slots(states.string(), "Game");
    CHECK(slots[0].used);
    CHECK(slots[2].used);
    CHECK(slots[5].used);
    CHECK_FALSE(slots[1].used);
    CHECK(slots[5].meta.frame == 27400);
    CHECK(newest_slot(slots) == 5);
    CHECK(first_empty_slot(slots) == 1);
    CHECK(std::filesystem::exists(states / "Game.s2.png"));
    CHECK(delete_slot(states.string(), "Game", 5));
    CHECK_FALSE(std::filesystem::exists(states / "Game.s5.png"));
    slots = list_slots(states.string(), "Game");
    CHECK(newest_slot(slots) == 2);

    // The card backup is one generation, overwritten each time.
    write_text(dir / "Memory card 1.ps2", "CARD-A");
    CHECK(backup_card((dir / "Memory card 1.ps2").string()));
    write_text(dir / "Memory card 1.ps2", "CARD-B");
    CHECK(backup_card((dir / "Memory card 1.ps2").string()));
    CHECK(read_text(dir / "Memory card 1.ps2.bak") == "CARD-B");
    CHECK(backup_card((dir / "missing.ps2").string()));  // nothing to keep is fine
    std::error_code ec;
    std::filesystem::remove_all(dir, ec);
}

TEST_CASE("ui slots: saved-at text and thumbnails") {
    const LocalTime now{2026, 10, 1, 22, 0};
    CHECK(when_text({2026, 10, 1, 21, 40}, now) == "today 21:40");
    CHECK(when_text({2026, 9, 30, 21, 40}, now) == "yesterday 21:40");
    CHECK(when_text({2026, 9, 28, 21, 4}, now) == "Sep 28 21:04");
    CHECK(when_text({2025, 12, 31, 23, 59}, {2026, 1, 1, 0, 1}) == "yesterday 23:59");
    CHECK(when_text({2024, 5, 2, 8, 0}, now) == "May 2 2024");
    const Image big{640, 448, std::vector<u32>(640 * 448, 0xFF0000FFu)};
    const Image t = thumbnail(big);
    CHECK(t.w == 160);
    CHECK(t.h == 120);
    CHECK(t.px[0] == 0xFF0000FFu);
}

TEST_CASE("ui paused: menu, slot picking, confirmations, a stopped game") {
    PausedModel m;
    m.title = "Game";
    m.slots[3].used = true;
    m.slots[4].used = true;
    m.slots[4].card_newer = true;
    PausedState s;
    using K = PausedCmd::Kind;
    CHECK(paused_handle(s, m, {Act::Back, Device::Key, {}}).kind == K::Resume);
    paused_handle(s, m, {Act::Down, Device::Key, {}});
    CHECK(s.item == PausedItem::Save);
    paused_handle(s, m, {Act::Confirm, Device::Key, {}});
    CHECK(s.mode == PausedMode::Save);
    paused_handle(s, m, {Act::L1, Device::Pad, {}});
    CHECK(s.slot == 9);  // wraps
    paused_handle(s, m, {Act::R1, Device::Pad, {}});
    paused_handle(s, m, {Act::Down, Device::Pad, {}});
    CHECK(s.slot == 5);
    PausedCmd c = paused_handle(s, m, {Act::Confirm, Device::Pad, {}});
    CHECK(c.kind == K::Save);
    CHECK(c.slot == 5);
    // Load: an empty slot does nothing, a used one loads, a newer card asks first.
    s.item = PausedItem::Load;
    paused_handle(s, m, {Act::Confirm, Device::Key, {}});
    CHECK(s.mode == PausedMode::Load);
    s.slot = 0;
    CHECK(paused_handle(s, m, {Act::Confirm, Device::Key, {}}).kind == K::None);
    s.slot = 3;
    c = paused_handle(s, m, {Act::Confirm, Device::Key, {}});
    CHECK(c.kind == K::Load);
    CHECK(c.slot == 3);
    paused_handle(s, m, {Act::Confirm, Device::Key, {}});  // Load again
    s.slot = 4;
    CHECK(paused_handle(s, m, {Act::Confirm, Device::Key, {}}).kind == K::None);
    CHECK(s.mode == PausedMode::ConfirmLoad);
    CHECK(paused_handle(s, m, {Act::Back, Device::Key, {}}).kind == K::None);
    CHECK(s.mode == PausedMode::Load);
    paused_handle(s, m, {Act::Confirm, Device::Key, {}});
    c = paused_handle(s, m, {Act::Confirm, Device::Key, {}});
    CHECK(c.kind == K::Load);
    CHECK(c.slot == 4);
    // Quit and Reset confirm.
    s = {};
    s.item = PausedItem::Quit;
    CHECK(paused_handle(s, m, {Act::Confirm, Device::Key, {}}).kind == K::None);
    CHECK(s.mode == PausedMode::ConfirmQuit);
    CHECK(paused_handle(s, m, {Act::Confirm, Device::Key, {}}).kind == K::Quit);
    s.item = PausedItem::Reset;
    paused_handle(s, m, {Act::Confirm, Device::Key, {}});
    CHECK(paused_handle(s, m, {Act::Back, Device::Key, {}}).kind == K::None);
    CHECK(s.mode == PausedMode::Menu);
    CHECK(paused_handle(s, m, {Act::Tab, Device::Key, {}}).kind == K::States);
    CHECK(paused_handle(s, m, {Act::F10, Device::Key, {}}).kind == K::Bench);
    // A stopped game: only Load, Reset and Quit, and Back does not resume.
    m.stopped = "Stopped: Fatal";
    s = {};
    CHECK(paused_handle(s, m, {Act::Back, Device::Key, {}}).kind == K::None);
    CHECK(s.item == PausedItem::Load);
    paused_handle(s, m, {Act::Down, Device::Key, {}});
    CHECK(s.item == PausedItem::Reset);
    paused_handle(s, m, {Act::Down, Device::Key, {}});
    CHECK(s.item == PausedItem::Quit);
    paused_handle(s, m, {Act::Down, Device::Key, {}});
    CHECK(s.item == PausedItem::Load);  // wraps past the disabled ones
}

TEST_CASE("ui save states: choose, load, save over, delete with a confirm") {
    StatesModel m;
    m.slots[1].used = true;
    m.slots[2].used = true;
    m.slots[2].card_newer = true;
    StatesState s;
    using K = StatesCmd::Kind;
    CHECK(states_handle(s, m, {Act::F7, Device::Key, {}}).kind == K::None);  // slot 0 empty
    CHECK(states_handle(s, m, {Act::F5, Device::Key, {}}).kind == K::Save);
    states_handle(s, m, {Act::Right, Device::Key, {}});
    StatesCmd c = states_handle(s, m, {Act::Confirm, Device::Key, {}});
    CHECK(c.kind == K::Load);
    CHECK(c.slot == 1);
    states_handle(s, m, {Act::Delete, Device::Key, {}});
    CHECK(s.confirm_delete);
    c = states_handle(s, m, {Act::Delete, Device::Key, {}});
    CHECK(c.kind == K::Delete);
    CHECK(c.slot == 1);
    states_handle(s, m, {Act::Delete, Device::Key, {}});
    CHECK(states_handle(s, m, {Act::Back, Device::Key, {}}).kind == K::None);  // kept
    CHECK_FALSE(s.confirm_delete);
    states_handle(s, m, {Act::Right, Device::Key, {}});
    CHECK(states_handle(s, m, {Act::F7, Device::Key, {}}).kind == K::None);
    CHECK(s.confirm_load);
    CHECK(states_handle(s, m, {Act::Confirm, Device::Key, {}}).kind == K::Load);
    states_handle(s, m, {Act::Down, Device::Key, {}});
    CHECK(s.slot == 7);
    m.can_save = false;
    CHECK(states_handle(s, m, {Act::F5, Device::Key, {}}).kind == K::None);
    CHECK(states_handle(s, m, {Act::Back, Device::Key, {}}).kind == K::Back);
}

TEST_CASE("ui bench: keys") {
    using K = ps2::ui::BenchCmd;
    CHECK(bench_handle({Act::F10, Device::Key, {}}) == K::Close);
    CHECK(bench_handle({Act::Back, Device::Pad, {}}) == K::Close);
    CHECK(bench_handle({Act::Pause, Device::Key, {}}) == K::Pause);
    CHECK(bench_handle({Act::Step, Device::Key, {}}) == K::Step);
    CHECK(bench_handle({Act::Hash, Device::Key, {}}) == K::Hash);
    CHECK(bench_handle({Act::F8, Device::Key, {}}) == K::Dump);
    CHECK(bench_handle({Act::F12, Device::Key, {}}) == K::Shot);
    CHECK(bench_handle({Act::Up, Device::Key, {}}) == K::None);
}
