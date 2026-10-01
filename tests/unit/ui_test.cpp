// The GUI library (src/ui, M11): canvas coverage, the SVG subset, text,
// layout maths, tokens.h against docs/gui/tokens.json, and the screen
// goldens. Golden screens are compared with a small tolerance (anti-aliased
// edges may differ by a unit between compilers); on a mismatch or a missing
// golden the render is written to runs/golden/ui/<name>.png for a look. A
// golden is committed only after it has been compared with its mockup.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

#include "support/mips_bin.h"
#include "ui/assets.h"
#include "ui/canvas.h"
#include "ui/font.h"
#include "ui/image_io.h"
#include "ui/layout.h"
#include "ui/samples.h"
#include "ui/svg.h"
#include "ui/tokens.h"
#include "ui/widgets.h"

using namespace ps2;
using namespace ps2::ui;
using ps2::test::find_repo_file;
using ps2::test::read_file_bytes;
using ps2::test::read_file_text;

namespace {

u8 red(const Canvas& c, int x, int y) { return u8(c.pixels()[size_t(y) * size_t(c.width()) + size_t(x)]); }

/// Sum of red over the canvas / 255: the painted area when drawing pure red
/// on black.
double painted(const Canvas& c) {
    double s = 0;
    for (u32 p : c.pixels()) s += double(p & 0xFF) / 255.0;
    return s;
}

// ---- a minimal JSON reader for tokens.json --------------------------------

struct J {
    enum class T { Null, Num, Str, Arr, Obj } t = T::Null;
    double num = 0;
    std::string str;
    std::vector<std::unique_ptr<J>> arr;
    std::map<std::string, std::unique_ptr<J>> obj;
    const J& operator[](const std::string& k) const {
        static const J none;
        auto it = obj.find(k);
        return it == obj.end() ? none : *it->second;
    }
    const J& operator[](size_t i) const {
        static const J none;
        return i < arr.size() ? *arr[i] : none;
    }
};

struct JParser {
    const std::string& s;
    size_t i = 0;
    bool ok = true;
    void ws() {
        while (i < s.size() && (s[i] == ' ' || s[i] == '\n' || s[i] == '\r' || s[i] == '\t')) ++i;
    }
    std::string string() {
        std::string out;
        ++i;  // opening quote
        while (i < s.size() && s[i] != '"') {
            if (s[i] == '\\' && i + 1 < s.size()) ++i;
            out += s[i++];
        }
        ++i;
        return out;
    }
    std::unique_ptr<J> value() {
        ws();
        auto v = std::make_unique<J>();
        if (i >= s.size()) {
            ok = false;
            return v;
        }
        const char c = s[i];
        if (c == '{') {
            v->t = J::T::Obj;
            ++i;
            ws();
            while (i < s.size() && s[i] != '}') {
                ws();
                std::string k = string();
                ws();
                ++i;  // ':'
                v->obj[k] = value();
                ws();
                if (i < s.size() && s[i] == ',') ++i;
                ws();
            }
            ++i;
        } else if (c == '[') {
            v->t = J::T::Arr;
            ++i;
            ws();
            while (i < s.size() && s[i] != ']') {
                v->arr.push_back(value());
                ws();
                if (i < s.size() && s[i] == ',') ++i;
                ws();
            }
            ++i;
        } else if (c == '"') {
            v->t = J::T::Str;
            v->str = string();
        } else {
            v->t = J::T::Num;
            char* end = nullptr;
            v->num = std::strtod(s.c_str() + i, &end);
            if (end == s.c_str() + i) ok = false;
            i = size_t(end - s.c_str());
        }
        return v;
    }
};

Color hex(const J& j) {
    REQUIRE(j.t == J::T::Str);
    return rgb(u32(std::strtoul(j.str.c_str() + 1, nullptr, 16)));
}

void check_theme(const J& j, const tok::Theme& t) {
    CHECK(hex(j["bg"]) == t.bg);
    CHECK(hex(j["bg2"]) == t.bg2);
    CHECK(hex(j["fg"]) == t.fg);
    CHECK(hex(j["fg2"]) == t.fg2);
    CHECK(hex(j["line"]) == t.line);
    CHECK(hex(j["spot"]) == t.spot);
}

float n(const J& j) {
    REQUIRE(j.t == J::T::Num);
    return float(j.num);
}

// ---- goldens ----------------------------------------------------------------

void dump(const std::string& name, const Canvas& c) {
    std::filesystem::path runs = find_repo_file("runs");
    if (runs.empty()) return;
    std::filesystem::path dir = runs / "golden" / "ui";
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    Image img{c.width(), c.height(), c.pixels()};
    std::vector<u8> png;
    if (!encode_png(img, png)) return;
    const std::string path = (dir / (name + ".png")).string();
    if (FILE* fp = std::fopen(path.c_str(), "wb")) {
        std::fwrite(png.data(), 1, png.size(), fp);
        std::fclose(fp);
        MESSAGE("wrote " << path);
    }
}

}  // namespace

TEST_CASE("ui canvas: rect coverage is exact area, including fractional edges") {
    Canvas c(8, 8);
    c.clear(rgb(0));
    c.fill_rect({1.5f, 2, 3, 2.25f}, rgb(0xFF0000));
    CHECK(painted(c) == doctest::Approx(3 * 2.25).epsilon(0.01));
    CHECK(red(c, 1, 2) == 128);  // half a pixel wide
    CHECK(red(c, 2, 2) == 255);
    CHECK(red(c, 2, 4) == 64);  // a quarter pixel tall
}

TEST_CASE("ui canvas: path fill covers the shape's area (circle, polygon, hole)") {
    Canvas c(64, 64);
    c.clear(rgb(0));
    Path circle;
    circle.circle(32, 32, 20);
    c.fill(circle, rgb(0xFF0000));
    CHECK(painted(c) == doctest::Approx(std::numbers::pi * 400).epsilon(0.01));
    CHECK(red(c, 32, 32) == 255);
    CHECK(red(c, 2, 2) == 0);

    c.clear(rgb(0));
    Path tri;
    tri.polygon({{0, 0}, {40, 0}, {0, 40}});
    c.fill(tri, rgb(0xFF0000));
    CHECK(painted(c) == doctest::Approx(800).epsilon(0.002));

    // Opposite windings cancel: a square with a reversed square inside.
    c.clear(rgb(0));
    Path ring;
    ring.rect({8, 8, 40, 40});
    ring.polygon({{18, 18}, {18, 38}, {38, 38}, {38, 18}});
    c.fill(ring, rgb(0xFF0000));
    CHECK(painted(c) == doctest::Approx(1600 - 400).epsilon(0.002));
    CHECK(red(c, 28, 28) == 0);
}

TEST_CASE("ui canvas: strokes have their width, closed strokes are rings, clips hold") {
    Canvas c(64, 64);
    c.clear(rgb(0));
    c.line(10, 20, 50, 20, 4, rgb(0xFF0000));
    CHECK(painted(c) == doctest::Approx(160).epsilon(0.01));
    c.clear(rgb(0));
    Path sq;
    sq.rect({10, 10, 40, 40});
    c.stroke(sq, 2, rgb(0xFF0000));
    // Outer 42x42 minus inner 38x38 (miter corners keep it rectangular).
    CHECK(painted(c) == doctest::Approx(42 * 42 - 38 * 38).epsilon(0.01));
    CHECK(red(c, 30, 30) == 0);
    c.clear(rgb(0));
    c.push_clip({0, 0, 32, 64});
    c.fill_rect({0, 0, 64, 64}, rgb(0xFF0000));
    c.pop_clip();
    CHECK(painted(c) == doctest::Approx(32 * 64));
    CHECK(red(c, 40, 10) == 0);
}

TEST_CASE("ui canvas: alpha blends, dim multiplies, images scale and average") {
    Canvas c(4, 4);
    c.clear(rgb(0x000000));
    c.fill_rect({0, 0, 4, 4}, with_alpha(rgb(0xFF0000), 0.5f));
    CHECK(red(c, 1, 1) == 128);
    c.clear(rgb(0xFFFFFF));
    c.dim({0, 0, 4, 4}, tok::picture::kDim);
    CHECK(red(c, 0, 0) == 112);  // 255 * 7/16 = 111.6

    Image img{2, 2, {0xFF0000FFu, 0xFF00FF00u, 0xFFFF0000u, 0xFFFFFFFFu}};
    Canvas d(4, 4);
    d.image(img, {0, 0, 4, 4}, {.smooth = false});
    CHECK(d.pixels()[0] == 0xFF0000FFu);
    CHECK(d.pixels()[3] == 0xFF00FF00u);
    CHECK(d.pixels()[15] == 0xFFFFFFFFu);
    const Image one = resize_area(img, 1, 1);
    REQUIRE(one.w == 1);
    CHECK((one.px[0] & 0xFF) == 128);          // R: (255 + 0 + 0 + 255) / 4
    CHECK(((one.px[0] >> 8) & 0xFF) == 128);   // G
    CHECK(((one.px[0] >> 16) & 0xFF) == 128);  // B
}

TEST_CASE("ui svg: path data with relative commands, arcs and implicit line-tos") {
    Path p;
    REQUIRE(svg_path("M101 89h18v15h15v18h-15v15h-18v-15h-15v-18h15z", 1, 0, 0, p));
    REQUIRE(p.contours().size() == 1);
    CHECK(p.contours()[0].closed);
    Canvas c(200, 200);
    c.clear(rgb(0));
    c.fill(p, rgb(0xFF0000));
    // The d-pad cross: 48x48 minus four 15x15 corners.
    CHECK(painted(c) == doctest::Approx(48 * 48 - 4 * 15 * 15).epsilon(0.002));

    Path a;
    REQUIRE(svg_path("M10 0a10 10 0 0 1 0 20a10 10 0 0 1 0 -20z", 1, 20, 20, a));
    c.clear(rgb(0));
    c.fill(a, rgb(0xFF0000));
    CHECK(painted(c) == doctest::Approx(std::numbers::pi * 100).epsilon(0.01));

    Path m;
    REQUIRE(svg_path("M0 0 10 0 10 10z", 1, 0, 0, m));  // implicit line-tos after M
    CHECK(m.contours()[0].pts.size() == 3);
    Path bad;
    CHECK_FALSE(svg_path("M0 0 X", 1, 0, 0, bad));
}

TEST_CASE("ui svg: the three drawings parse into the shapes they hold") {
    auto load = [](const char* name) {
        const Blob b = asset(name);
        REQUIRE(b.data != nullptr);
        return parse_svg(std::string_view(reinterpret_cast<const char*>(b.data), b.size));
    };
    const Svg pad = load("dualshock-controls.svg");
    CHECK(pad.width == 520);
    CHECK(pad.height == 262);
    CHECK(pad.shapes.size() == 20);
    CHECK(pad.shapes[0].has_stroke);  // root stroke inherited
    CHECK(pad.shapes[0].has_fill);                    // its own fill
    const Svg ring = load("pencil-ring.svg");
    REQUIRE(ring.shapes.size() == 1);
    CHECK(ring.shapes[0].cap == Cap::Round);
    CHECK(ring.shapes[0].stroke_width == 3.5f);
    CHECK(ring.shapes[0].stroke == rgb(0xC8322A));
    CHECK_FALSE(ring.shapes[0].has_fill);
    const Svg card = load("memory-card.svg");
    CHECK(card.shapes.size() == 4);
    CHECK(card.width == 104);
}

TEST_CASE("ui font: widths, UTF-8, elision, fitting and wrapping") {
    const TextStyle s{Face::Ui, 13, 0, false};
    const float w1 = text_width(s, "Load");
    CHECK(w1 > 10);
    CHECK(text_width(s, "Load state") > w1);
    TextStyle big = s;
    big.size = 26;
    CHECK(text_width(big, "Load") == doctest::Approx(2 * w1).epsilon(0.05));
    TextStyle tr = s;
    tr.tracking = 2;
    CHECK(text_width(tr, "Load") == doctest::Approx(w1 + 6).epsilon(0.01));  // 3 gaps, none trailing
    const TextStyle up{Face::Display, 20, 0, true};
    CHECK(text_width(up, "kh") == doctest::Approx(text_width(up, "KH")));

    size_t i = 0;
    CHECK(next_codepoint("\xC2\xB7", i) == 0xB7);
    i = 0;
    CHECK(next_codepoint("\xE2\x86\x92", i) == 0x2192);
    CHECK(i == 3);

    const std::string end = elide(s, "Midnight Club 3 - DUB Edition Remix", 80);
    CHECK(text_width(s, end) <= 80);
    CHECK(end.substr(end.size() - 3) == "\xE2\x80\xA6");
    const std::string mid = elide(s, "BASLUS-21005KH2-01-very-long-folder", 90, Elide::Middle);
    CHECK(mid.substr(0, 3) == "BAS");
    CHECK(mid.substr(mid.size() - 3) == "der");
    CHECK(elide(s, "Short", 200) == "Short");

    const TextStyle d{Face::Display, 38, 0.3f, true};
    const float z = fit_size(d, "KINGDOM HEARTS RE CHAIN OF MEMORIES", 400, {38, 32, 28});
    CHECK(z == 28);
    CHECK(fit_size(d, "BULLY", 400, {38, 32, 28}) == 38);

    std::vector<std::string> lines;
    CHECK(wrap(s, "one two three four five six seven", 60, 9, lines));
    CHECK(lines.size() > 2);
    for (const auto& l : lines) CHECK(text_width(s, l) <= 60);
    CHECK_FALSE(wrap(s, "one two three four five six seven", 60, 2, lines));
}

TEST_CASE("ui layout: picture rects for every size and shape") {
    const Rect area{0, 0, 1280, 800};
    // Fill, 4:3: 800 tall, 1066.67 wide, centred.
    Rect r = picture_rect(area, PicSize::Fill, PicShape::R4x3, 640, 448);
    CHECK(r.h == 800);
    CHECK(r.w == 1067);
    CHECK(r.x == 107);
    // 16:9 fills the width.
    r = picture_rect(area, PicSize::Fill, PicShape::R16x9, 512, 448);
    CHECK(r.w == 1280);
    CHECK(r.h == 720);
    CHECK(r.y == 40);
    // Stretch is the area.
    r = picture_rect(area, PicSize::Fill, PicShape::Stretch, 640, 448);
    CHECK(r.w == 1280);
    CHECK(r.h == 800);
    // Whole multiples: 448 * 1 fits 800 once (k = 1), shaped 4:3 -> 597x448.
    r = picture_rect(area, PicSize::Whole, PicShape::R4x3, 640, 448);
    CHECK(r.h == 448);
    CHECK(r.w == 597);
    // A 224-line field frame fits three times.
    r = picture_rect(area, PicSize::Whole, PicShape::R4x3, 640, 224);
    CHECK(r.h == 672);
    // Too small for 1x: falls back to Fill.
    r = picture_rect({0, 0, 400, 300}, PicSize::Whole, PicShape::R4x3, 640, 448);
    CHECK(r.w == 400);
    CHECK(r.h == 300);
    // Whole + Stretch: whole multiples of the raw frame.
    r = picture_rect({0, 0, 1400, 1000}, PicSize::Whole, PicShape::Stretch, 640, 448);
    CHECK(r.w == 1280);
    CHECK(r.h == 896);
    // No frame yet: treated as 640x448.
    CHECK(picture_rect(area, PicSize::Fill, PicShape::R4x3, 0, 0).w == 1067);

    const PictureUnits u = picture_units({100, 50, 1067, 800});
    CHECK(u.unit == doctest::Approx(800.0 / 480));
    const Rect m = u.map({24, 24, 216, 288});
    CHECK(m.x == doctest::Approx(100 + (1067 - 640 * 800.0 / 480) / 2 + 24 * 800.0 / 480).epsilon(0.0001));

    const ScreenFrame f = screen_frame(1280, 800, 1);
    CHECK(f.head.h == 56);
    CHECK(f.foot.y == 756);
    CHECK(f.body.w == 1200);
    const ScreenFrame hi = screen_frame(2560, 1600, 2);
    CHECK(hi.w == 1280);
    const ScreenFrame small = screen_frame(800, 500, 1);
    CHECK(small.w == 960);
    CHECK(small.h == 640);
}

TEST_CASE("ui widgets: frame numbers, play times, spine colours") {
    CHECK(frame_number(27400) == "027 400");
    CHECK(frame_number(1800) == "001 800");
    CHECK(frame_number(1234567) == "1 234 567");
    CHECK(play_time(763) == "12:43");
    CHECK(play_time(30) == "0:30");
    CHECK(play_time(3600 + 61) == "1:01:01");
    CHECK(contrast(rgb(0xFFFFFF), rgb(0x000000)) == doctest::Approx(21));
    const Color light = spine_color_from(rgb(0xE0D0A0));
    CHECK(contrast(tok::obj::kSpineText, light) >= 4.5f);
    const Color dark = spine_color_from(rgb(0x202040));
    CHECK(dark == rgb(0x202040));  // already dark enough: unchanged
    CHECK(spine_fallback("SLUS-21005") == spine_fallback("SLUS-21005"));
}

TEST_CASE("ui tokens: tokens.h matches docs/gui/tokens.json") {
    std::string text;
    REQUIRE(read_file_text(find_repo_file("docs/gui/tokens.json"), text));
    JParser jp{text};
    const auto root = jp.value();
    REQUIRE(jp.ok);
    const J& col = (*root)["color"];
    check_theme(col["paper"], tok::kPaper);
    check_theme(col["night"], tok::kNight);
    const J& pc = col["panel"];
    CHECK(hex(pc["cream"]) == tok::panel::kCream);
    CHECK(hex(pc["shade"]) == tok::panel::kShade);
    CHECK(hex(pc["ink"]) == tok::panel::kInk);
    CHECK(hex(pc["red"]) == tok::panel::kRed);
    CHECK(hex(pc["dim"]) == tok::panel::kDim);
    CHECK(hex(pc["empty"]) == tok::panel::kEmpty);
    const J& ob = col["object"];
    using namespace tok::obj;
    const std::pair<const char*, Color> objs[] = {
        {"spineEdge", kSpineEdge},       {"spineBand", kSpineBand},       {"spineBandText", kSpineBandText},
        {"spineText", kSpineText},       {"caseShell", kCaseShell},       {"caseShellEdge", kCaseShellEdge},
        {"discSilver", kDiscSilver},     {"discRim", kDiscRim},           {"discHubOuter", kDiscHubOuter},
        {"discHubInner", kDiscHubInner}, {"discHole", kDiscHole},         {"film", kFilm},
        {"filmEmpty", kFilmEmpty},       {"filmEmptyText", kFilmEmptyText}, {"filmEdgeText", kFilmEdgeText},
        {"loupeRing", kLoupeRing},       {"benchEmu", kBenchEmu},         {"benchGsWait", kBenchGsWait},
        {"benchPresent", kBenchPresent},
    };
    for (const auto& [k, c] : objs) {
        INFO(k);
        CHECK(hex(ob[k]) == c);
    }
    REQUIRE(col["spineFallback"].arr.size() == 16);
    for (size_t i = 0; i < 16; ++i) CHECK(hex(col["spineFallback"][i]) == rgb(tok::kSpineFallback[i]));

    const J& f = (*root)["font"];
    using namespace tok::font;
    CHECK(n(f["display"]["lineHeight"]) == kDisplayLineHeight);
    CHECK(n(f["display"]["tracking"]) == kDisplayTracking);
    const J& ds = f["display"]["sizes"];
    CHECK(n(ds["hero"]) == kHero);
    CHECK(n(ds["title"]) == kTitle);
    CHECK(n(ds["slot"]) == kSlot);
    CHECK(n(ds["section"]) == kSection);
    CHECK(n(ds["headNumber"]) == kHeadNumber);
    CHECK(n(ds["headTitle"]) == kHeadTitle);
    CHECK(n(ds["spineTitle"]) == kSpineTitle);
    CHECK(n(ds["coverTitle"]) == kCoverTitle);
    CHECK(n(ds["panelItem"]) == kPanelItem);
    CHECK(n(ds["panelTitle"]) == kPanelTitle);
    CHECK(n(ds["panelBar"]) == kPanelBar);
    CHECK(n(f["interface"]["sizes"]["body"]) == kUiBody);
    CHECK(n(f["interface"]["sizes"]["button"]) == kUiButton);
    CHECK(n(f["interface"]["sizes"]["emphasis"]) == kUiEmphasis);
    CHECK(n(f["label"]["size"]) == kLabel);
    CHECK(n(f["label"]["tracking"]) == kLabelTracking);
    CHECK(n(f["reading"]["sizes"]["body"]) == kReadingBody);
    CHECK(n(f["reading"]["sizes"]["intro"]) == kReadingIntro);
    CHECK(n(f["reading"]["lineHeight"]) == kReadingLineHeight);
    CHECK(n(f["data"]["sizes"]["small"]) == kDataSmall);
    CHECK(n(f["data"]["sizes"]["body"]) == kDataBody);
    CHECK(n(f["data"]["sizes"]["key"]) == kDataKey);
    CHECK(n(f["data"]["sizes"]["spineSerial"]) == kDataSpineSerial);
    CHECK(n(f["data"]["sizes"]["spineBand"]) == kDataSpineBand);

    const J& l = (*root)["layout"];
    using namespace tok::layout;
    CHECK(n(l["designSize"][0]) == kDesignW);
    CHECK(n(l["designSize"][1]) == kDesignH);
    CHECK(n(l["minSize"][0]) == kMinW);
    CHECK(n(l["minSize"][1]) == kMinH);
    CHECK(n(l["margin"]) == kMargin);
    CHECK(n(l["head"]["height"]) == kHeadH);
    CHECK(n(l["head"]["rule"]) == kHeadRule);
    CHECK(n(l["head"]["gap"]) == kHeadGap);
    CHECK(n(l["foot"]["height"]) == kFootH);
    CHECK(n(l["foot"]["rule"]) == kFootRule);
    CHECK(n(l["foot"]["gap"]) == kFootGap);
    CHECK(n(l["gutter"]) == kGutter);
    CHECK(n(l["sectionGap"]) == kSectionGap);
    CHECK(n(l["settingsRow"]) == kSettingsRow);
    CHECK(n(l["listRow"]) == kListRow);

    const J& pic = (*root)["picture"];
    CHECK(n(pic["units"][0]) == tok::picture::kUnitsW);
    CHECK(n(pic["units"][1]) == tok::picture::kUnitsH);
    CHECK(n(pic["dim"]["factor"]) == tok::picture::kDim);

    const J& c = (*root)["component"];
    using namespace tok::comp;
    CHECK(n(c["key"]["height"]) == kKeyH);
    CHECK(n(c["key"]["minWidth"]) == kKeyMinW);
    CHECK(n(c["key"]["padX"]) == kKeyPadX);
    CHECK(n(c["key"]["border"]) == kKeyBorder);
    CHECK(n(c["key"]["borderBottom"]) == kKeyBorderBottom);
    CHECK(n(c["key"]["radius"]) == kKeyRadius);
    CHECK(n(c["pad"]["size"]) == kPadSize);
    CHECK(n(c["pad"]["border"]) == kPadBorder);
    CHECK(n(c["pad"]["glyph"]) == kPadGlyph);
    CHECK(n(c["pad"]["glyphStroke"]) == kPadGlyphStroke);
    CHECK(n(c["shoulder"]["height"]) == kShoulderH);
    CHECK(n(c["shoulder"]["minWidth"]) == kShoulderMinW);
    CHECK(n(c["shoulder"]["padX"]) == kShoulderPadX);
    CHECK(n(c["shoulder"]["border"]) == kShoulderBorder);
    for (size_t i = 0; i < 4; ++i) CHECK(n(c["shoulder"]["radius"][i]) == kShoulderRadius[i]);
    CHECK(n(c["tick"]["size"]) == kTickSize);
    CHECK(n(c["tick"]["border"]) == kTickBorder);
    CHECK(n(c["tick"]["inset"]) == kTickInset);
    CHECK(n(c["button"]["height"]) == kButtonH);
    CHECK(n(c["button"]["padX"]) == kButtonPadX);
    CHECK(n(c["button"]["outline"]) == kButtonOutline);
    CHECK(n(c["spine"]["size"][0]) == kSpineW);
    CHECK(n(c["spine"]["size"][1]) == kSpineH);
    CHECK(n(c["spine"]["gap"]) == kSpineGap);
    CHECK(n(c["spine"]["edge"]) == tok::comp::kSpineEdge);
    CHECK(n(c["spine"]["band"]) == tok::comp::kSpineBand);
    CHECK(n(c["spine"]["perRow"]) == float(kSpinePerRow));
    CHECK(n(c["spine"]["selectedLift"]) == kSpineSelectedLift);
    CHECK(n(c["spine"]["hoverLift"]) == kSpineHoverLift);
    CHECK(n(c["spine"]["hoverMs"]) == kSpineHoverMs);
    CHECK(n(c["spine"]["plank"]) == kSpinePlank);
    CHECK(n(c["openCase"]["height"]) == kCaseH);
    CHECK(n(c["openCase"]["radius"]) == kCaseRadius);
    CHECK(n(c["openCase"]["disc"]["diameter"]) == kDisc);
    CHECK(n(c["openCase"]["disc"]["label"]) == kDiscLabel);
    for (size_t i = 0; i < 3; ++i) CHECK(n(c["openCase"]["disc"]["hub"][i]) == kDiscHub[i]);
    CHECK(n(c["openCase"]["cover"]["size"][0]) == kCoverW);
    CHECK(n(c["openCase"]["cover"]["size"][1]) == kCoverH);
    CHECK(n(c["openCase"]["cover"]["band"]) == kCoverBand);
    CHECK(n(c["openCase"]["cover"]["art"][0]) == kCoverArtW);
    CHECK(n(c["openCase"]["cover"]["art"][1]) == kCoverArtH);
    CHECK(n(c["film"]["frame"][0]) == kFilmFrameW);
    CHECK(n(c["film"]["frame"][1]) == kFilmFrameH);
    CHECK(n(c["film"]["frameGap"]) == kFilmFrameGap);
    CHECK(n(c["film"]["stripPadX"]) == kFilmPadX);
    CHECK(n(c["film"]["sprocketBand"]) == kFilmSprocket);
    CHECK(n(c["film"]["hole"][0]) == kFilmHoleW);
    CHECK(n(c["film"]["hole"][1]) == kFilmHoleH);
    CHECK(n(c["film"]["holePitch"]) == kFilmHolePitch);
    CHECK(n(c["film"]["perStrip"]) == float(kFilmPerStrip));
    CHECK(n(c["film"]["tilt"][0]) == kFilmTilt[0]);
    CHECK(n(c["film"]["tilt"][1]) == kFilmTilt[1]);
    CHECK(n(c["loupe"]["diameter"]) == kLoupe);
    CHECK(n(c["loupe"]["ring"]) == tok::comp::kLoupeRing);
    CHECK(n(c["pencilRing"]["stroke"]) == kPencilStroke);
    CHECK(n(c["memoryCard"]["size"][0]) == kCardW);
    CHECK(n(c["memoryCard"]["size"][1]) == kCardH);
    CHECK(n(c["memoryCard"]["freeBar"]) == kCardFreeBar);
    CHECK(n(c["controller"]["size"][0]) == kControllerW);
    CHECK(n(c["controller"]["size"][1]) == kControllerH);
    const J& pn = c["panel"];
    using namespace tok::panelc;
    CHECK(n(pn["border"][0]["width"]) == kBorderInk);
    CHECK(n(pn["border"][1]["width"]) == kBorderCream);
    CHECK(n(pn["border"][2]["width"]) == kBorderShade);
    auto rect = [&](const J& j, Rect r) {
        CHECK(n(j[0]) == r.x);
        CHECK(n(j[1]) == r.y);
        CHECK(n(j[2]) == r.w);
        CHECK(n(j[3]) == r.h);
    };
    rect(pn["menu"]["rect"], kMenu);
    CHECK(n(pn["menu"]["itemPitch"]) == kItemPitch);
    rect(pn["slots"]["rect"], kSlotsRect);
    CHECK(n(pn["slots"]["columns"]) == float(kSlotCols));
    CHECK(n(pn["slots"]["rows"]) == float(kSlotRows));
    CHECK(n(pn["slots"]["thumb"][0]) == kThumbW);
    CHECK(n(pn["slots"]["thumb"][1]) == kThumbH);
    CHECK(n(pn["slots"]["selectedOutline"][1]) == kSelectedOutline);
    rect(pn["bar"]["rect"], kBar);
    CHECK(n((*root)["thumbnail"]["size"][0]) == float(tok::kThumbW));
    CHECK(n((*root)["thumbnail"]["size"][1]) == float(tok::kThumbH));
}

TEST_CASE("ui screens: every sample screen matches its golden") {
    struct Size {
        int w, h;
        float s;
        const char* tag;
    };
    const Size sizes[] = {{1280, 800, 1, ""}, {960, 640, 1, "_960"}};
    for (std::string_view name : sample_screens()) {
        for (const Size& sz : sizes) {
            // 960x640 for each screen's main sample only; 00 System is a fixed-size sheet.
            if (sz.w != 1280 && (name == "system" || name.find('_') != std::string_view::npos)) continue;
            const std::string stem = std::string(name) + sz.tag;
            INFO(stem);
            Canvas c;
            REQUIRE(render_sample(name, sz.w, sz.h, sz.s, c));
            std::vector<u8> png;
            Image want;
            const std::filesystem::path gp = find_repo_file("tests/golden/ui/" + stem + ".png");
            if (gp.empty() || !read_file_bytes(gp, png) || !decode_png(png, want)) {
                dump(stem, c);
                FAIL_CHECK("no golden tests/golden/ui/" << stem << ".png");
                continue;
            }
            REQUIRE(want.w == c.width());
            REQUIRE(want.h == c.height());
            size_t off = 0;
            int worst = 0;
            for (size_t i = 0; i < want.px.size(); ++i) {
                int d = 0;
                for (int k = 0; k < 32; k += 8)
                    d = std::max(d, std::abs(int((want.px[i] >> k) & 0xFF) - int((c.pixels()[i] >> k) & 0xFF)));
                worst = std::max(worst, d);
                if (d > 2) ++off;
            }
            // Edge rounding may differ by a unit or two; anything more than a
            // thousandth of the pixels is a change in the drawing.
            if (off * 1000 > want.px.size()) dump(stem, c);
            CHECK_MESSAGE(off * 1000 <= want.px.size(), off << " pixels differ, worst " << worst);
        }
    }
}
