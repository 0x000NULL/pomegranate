// The card file-system writer (iop/memcard_write.h, M11 G5): saves created,
// copied and deleted on card images read back through CardFs and the ECC
// check, free space accounted for, failures leaving the image unchanged;
// plus icon.sys titles (ui/icon_sys.h) and the 05 screen's keys.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <string>
#include <vector>

#include "iop/memcard.h"
#include "iop/memcard_write.h"
#include "ui/cards.h"
#include "ui/icon_sys.h"
#include "ui/screens/memory_cards.h"

using namespace ps2;
namespace mc = ps2::iop::mc;

namespace {

std::vector<u8> bytes(size_t n, u8 seed) {
    std::vector<u8> v(n);
    for (size_t i = 0; i < n; ++i) v[i] = u8(seed + i * 7 + (i >> 9));
    return v;
}

const mc::DateTime kWhen{0, 30, 12, 21, 1, 10, 2026};

/// A save the way a game lays it out: three files of 33 KB, 964 B, 346 KB.
std::vector<mc::CardWriter::File> sample_files() {
    return {{"icon.ico", bytes(33112, 1)}, {"icon.sys", bytes(964, 2)}, {"BASLUS-2066600", bytes(346176, 3)}};
}

}  // namespace

TEST_CASE("memcard write: a created save reads back, ECC clean, space accounted") {
    std::vector<u8> img = mc::format_image();
    const u32 free0 = mc::free_clusters(mc::CardFs(img));
    CHECK(free0 > 7900);
    mc::CardWriter w(img);
    REQUIRE(w.ok());
    std::string err;
    REQUIRE(w.create_save("BASLUS-2066600", sample_files(), kWhen, &err));
    const mc::CardFs fs(img);
    REQUIRE(fs.ok());
    // Root: ".", "..", the folder; the folder with the game's conventions.
    const auto root = fs.list(fs.super().rootdir_cluster);
    REQUIRE(root.size() == 3);
    CHECK(root[0].length == 3);
    CHECK(root[2].name == "BASLUS-2066600");
    CHECK(root[2].mode == 0x8427);
    CHECK(root[2].length == 5);
    const auto ents = fs.list(root[2].cluster, root[2].length);
    REQUIRE(ents.size() == 5);
    CHECK(ents[0].name == ".");
    CHECK(ents[0].cluster == fs.super().rootdir_cluster);
    CHECK(ents[0].dir_entry == 2);
    CHECK(ents[1].name == "..");
    for (const auto& f : sample_files()) {
        mc::DirEntry e;
        REQUIRE(fs.find("/BASLUS-2066600/" + f.name, e));
        CHECK(e.mode == 0x8497);
        CHECK(fs.read_file(e) == f.data);
        CHECK(e.modified == kWhen);
    }
    const mc::CheckResult c = mc::check_image(img);
    CHECK(c.superblock);
    CHECK(c.uncorrectable == 0);
    CHECK(c.corrected == 0);
    // 33 + 1 + 339 file clusters, 3 directory clusters, 1 more root cluster.
    CHECK(mc::free_clusters(fs) == free0 - (33 + 1 + 339 + 3 + 1));
    const auto saves = ps2::ui::card_saves(img);
    REQUIRE(saves.size() == 1);
    CHECK(saves[0].bytes == 33112u + 964u + 346176u);
    // A second folder of the same name is refused; the image is unchanged.
    const std::vector<u8> before = img;
    CHECK_FALSE(w.create_save("BASLUS-2066600", sample_files(), kWhen, &err));
    CHECK(img == before);
}

TEST_CASE("memcard write: a superblock pointing off the card is refused, not followed") {
    std::vector<u8> src = mc::format_image();
    {
        mc::CardWriter w(src);
        std::string err;
        REQUIRE(w.create_save("BASLUS-2066600", sample_files(), kWhen, &err));
    }
    auto patched = [](u32 at, u32 v) {
        std::vector<u8> img = mc::format_image();
        for (int b = 0; b < 4; ++b) img[at + b] = u8(v >> (8 * b));
        mc::page_spare(img.data(), img.data() + mc::kPageData);  // ECC must not undo the patch
        return img;
    };
    for (const auto& [at, v] : {std::pair<u32, u32>{0x03C, 8191u}, {0x038, 0xFFFFFFF0u}}) {
        std::vector<u8> to = patched(at, v);
        const std::vector<u8> before = to;
        mc::CardWriter w(to);
        std::string err;
        CHECK_FALSE(w.copy_save(src, "BASLUS-2066600", &err));
        CHECK(to == before);
    }
}

TEST_CASE("memcard write: delete frees everything and the slot is reused") {
    std::vector<u8> img = mc::format_image();
    const u32 free0 = mc::free_clusters(mc::CardFs(img));
    mc::CardWriter w(img);
    std::string err;
    REQUIRE(w.create_save("A", sample_files(), kWhen, &err));
    REQUIRE(w.create_save("B", {{"x", bytes(2048, 9)}}, kWhen, &err));
    REQUIRE(w.delete_save("A", &err));
    CHECK_FALSE(w.delete_save("A", &err));
    mc::DirEntry e;
    CHECK_FALSE(mc::CardFs(img).find("/A/icon.sys", e));
    CHECK(mc::CardFs(img).find("/B/x", e));
    // Only B (2 data + 2 directory clusters) and the root's second cluster remain.
    CHECK(mc::free_clusters(mc::CardFs(img)) == free0 - (2 + 2 + 1));
    // A new save takes A's old root slot (index 2), not a new one.
    REQUIRE(w.create_save("C", {{"y", bytes(10, 4)}}, kWhen, &err));
    const auto root = mc::CardFs(img).list(mc::CardFs(img).super().rootdir_cluster);
    CHECK(root.size() == 4);
    CHECK(root[2].name == "C");
    CHECK(mc::check_image(img).uncorrectable == 0);
}

TEST_CASE("memcard write: copy between cards, and a full card fails cleanly") {
    std::vector<u8> a = mc::format_image(), b = mc::format_image();
    std::string err;
    mc::CardWriter wa(a);
    REQUIRE(wa.create_save("BASLUS-21005KH2-01", sample_files(), kWhen, &err));
    mc::CardWriter wb(b);
    REQUIRE(wb.copy_save(a, "BASLUS-21005KH2-01", &err));
    mc::DirEntry e;
    REQUIRE(mc::CardFs(b).find("/BASLUS-21005KH2-01/BASLUS-2066600", e));
    CHECK(mc::CardFs(b).read_file(e) == sample_files()[2].data);
    CHECK_FALSE(wb.copy_save(a, "BASLUS-21005KH2-01", &err));  // already there
    CHECK_FALSE(wb.copy_save(a, "NOPE", &err));
    // Fill b until a copy cannot fit: the failed copy leaves b as it was.
    int n = 0;
    while (wb.create_save("FILL" + std::to_string(n), {{"f", bytes(400 * 1024, u8(n))}}, kWhen, &err)) ++n;
    CHECK(n > 10);
    const std::vector<u8> full = b;
    mc::CardWriter wb2(b);
    CHECK_FALSE(wb2.copy_save(a, "BASLUS-21005KH2-01X", &err));  // not on a
    std::vector<u8> a2 = a;
    mc::CardWriter wa2(a2);
    REQUIRE(wa2.create_save("BIG", {{"big", bytes(380 * 1024, 7)}}, kWhen, &err));
    CHECK_FALSE(wb2.copy_save(a2, "BIG", &err));
    CHECK(b == full);
    CHECK(mc::check_image(b).uncorrectable == 0);
}

TEST_CASE("ui icon.sys: Shift-JIS titles with the line break") {
    std::vector<u8> f(964, 0);
    f[0] = 'P', f[1] = 'S', f[2] = '2', f[3] = 'D';
    // "Disgaea(1) " / "Ep.1 LV1" in full-width Shift-JIS, the break 22 bytes in.
    const u8 title[] = {0x82, 0x63, 0x82, 0x89, 0x82, 0x93, 0x82, 0x87, 0x82, 0x81, 0x82, 0x85, 0x82, 0x81,
                        0x81, 0x69, 0x82, 0x50, 0x81, 0x6A, 0x81, 0x40, 0x82, 0x64, 0x82, 0x90, 0x81, 0x44,
                        0x82, 0x50, 0x81, 0x40, 0x82, 0x6B, 0x82, 0x75, 0x82, 0x50};
    std::copy(std::begin(title), std::end(title), f.begin() + 0xC0);
    f[6] = 22;
    ps2::ui::SaveTitle t;
    REQUIRE(ps2::ui::parse_icon_sys(f, t));
    CHECK(t.line1 == "Disgaea(1)");
    CHECK(t.line2 == "Ep.1 LV1");
    const u8 kana[] = {'A', 0x83, 0x41, 0xB1, 'B', 0};
    CHECK(ps2::ui::sjis_to_text(kana) == "A??B");
    f[0] = 'X';
    CHECK_FALSE(ps2::ui::parse_icon_sys(f, t));
}

TEST_CASE("ui memory cards screen: choose, copy, delete with a confirm, read-only, new card") {
    using namespace ps2::ui;
    CardsModel m;
    m.cards[0].present = m.cards[1].present = true;
    m.cards[0].rows.resize(3);
    CardsState s;
    using K = CardsCmd::Kind;
    cards_handle(s, m, {Act::Up, Device::Key, {}});
    CHECK(s.row == 2);  // wraps
    CardsCmd c = cards_handle(s, m, {Act::Copy, Device::Key, {}});
    CHECK(c.kind == K::Copy);
    CHECK(c.row == 2);
    cards_handle(s, m, {Act::Delete, Device::Key, {}});
    CHECK(s.confirm_delete);
    c = cards_handle(s, m, {Act::Delete, Device::Key, {}});
    CHECK(c.kind == K::Delete);
    cards_handle(s, m, {Act::Delete, Device::Key, {}});
    CHECK(cards_handle(s, m, {Act::Back, Device::Key, {}}).kind == K::None);  // kept
    CHECK(cards_handle(s, m, {Act::Tab, Device::Key, {}}).kind == K::None);
    CHECK(s.card == 1);
    CHECK(cards_handle(s, m, {Act::Copy, Device::Key, {}}).kind == K::None);  // card 2 is empty
    CHECK(cards_handle(s, m, {Act::F5, Device::Key, {}}).kind == K::Check);
    cards_handle(s, m, {Act::F9, Device::Key, {}});
    CHECK(s.naming);
    s.name = "Spare.ps2";
    c = cards_handle(s, m, {Act::Confirm, Device::Key, {}});
    CHECK(c.kind == K::New);
    CHECK(c.name == "Spare.ps2");
    m.read_only = true;
    s.card = 0;
    CHECK(cards_handle(s, m, {Act::Copy, Device::Key, {}}).kind == K::None);
    CHECK(cards_handle(s, m, {Act::Delete, Device::Key, {}}).kind == K::None);
    CHECK_FALSE(s.confirm_delete);
    cards_handle(s, m, {Act::F9, Device::Key, {}});
    CHECK_FALSE(s.naming);
    CHECK(cards_handle(s, m, {Act::Back, Device::Key, {}}).kind == K::Back);
}
