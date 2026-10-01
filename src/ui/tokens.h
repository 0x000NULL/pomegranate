// docs/gui/tokens.json as constants. The unit test tests/unit/ui_tokens_test
// reads the JSON and checks every value here against it, so change both
// together. Lengths are CSS px at the 1280x800 design size (multiply by the
// window scale); panel lengths are picture units (the picture rect is
// 640x480 units).
#pragma once
#include "ui/canvas.h"

namespace ps2::ui::tok {

/// One palette (tokens color.paper / color.night).
struct Theme {
    Color bg, bg2, fg, fg2, line, spot;
};
inline constexpr Theme kPaper{rgb(0xF4EFE3), rgb(0xE7E0CF), rgb(0x1A1A1A), rgb(0x5A5448), rgb(0xD6CDB9), rgb(0xC8322A)};
inline constexpr Theme kNight{rgb(0x141414), rgb(0x1D1C1A), rgb(0xEDE6D6), rgb(0x9C958A), rgb(0x2F2C27), rgb(0xE5483C)};

namespace panel {
inline constexpr Color kCream = rgb(0xF0E8D8), kShade = rgb(0xB8B0A0), kInk = rgb(0x181818), kRed = rgb(0xD03828),
                       kDim = rgb(0x686058), kEmpty = rgb(0xD8D0C0);
}

namespace obj {
inline constexpr Color kSpineEdge = rgb(0x0E0E0E), kSpineBand = rgb(0x101010), kSpineBandText = rgb(0xD8D2C4),
                       kSpineText = rgb(0xF6F1E6), kCaseShell = rgb(0x19191B), kCaseShellEdge = rgb(0x2C2C30),
                       kDiscSilver = rgb(0xC9CCD2), kDiscRim = rgb(0x8D9099), kDiscHubOuter = rgb(0xDFE2E8),
                       kDiscHubInner = rgb(0xF4F5F7), kDiscHole = rgb(0x19191B), kFilm = rgb(0x161616),
                       kFilmEmpty = rgb(0x1D1C1A), kFilmEmptyText = rgb(0x5C574E), kFilmEdgeText = rgb(0xCFC6B4),
                       kLoupeRing = rgb(0x1C1B19), kBenchEmu = rgb(0xEDE6D6), kBenchGsWait = rgb(0x9C958A),
                       kBenchPresent = rgb(0x4A463E);
}

inline constexpr u32 kSpineFallback[16] = {0x2D4F45, 0x5A2A6A, 0x1D2A6E, 0x24497A, 0x7A2A44, 0x6E1616,
                                           0x4A3420, 0x4D4220, 0x1D3D6E, 0x2C3156, 0x4D1D5E, 0x2F3D18,
                                           0x6B5A12, 0x6E3D12, 0x1D4D5E, 0x5E1D2E};

namespace font {
// Display
inline constexpr float kDisplayLineHeight = 0.9f, kDisplayTracking = 0.3f;
inline constexpr float kHero = 60, kTitle = 38, kSlot = 32, kSection = 22, kHeadNumber = 30, kHeadTitle = 22,
                       kSpineTitle = 12.5f, kCoverTitle = 24, kPanelItem = 20, kPanelTitle = 18, kPanelBar = 18;
// Interface
inline constexpr float kUiBody = 13, kUiButton = 14, kUiEmphasis = 15;
// Label
inline constexpr float kLabel = 10.5f, kLabelTracking = 1.8f;
// Reading
inline constexpr float kReadingBody = 13.5f, kReadingIntro = 15.5f, kReadingLineHeight = 1.45f;
// Data
inline constexpr float kDataSmall = 10.5f, kDataBody = 12.5f, kDataKey = 11, kDataSpineSerial = 8,
                       kDataSpineBand = 7.5f;
}  // namespace font

namespace layout {
inline constexpr float kDesignW = 1280, kDesignH = 800, kMinW = 960, kMinH = 640;
inline constexpr float kMargin = 40;
inline constexpr float kHeadH = 56, kHeadRule = 1.5f, kHeadGap = 14;
inline constexpr float kFootH = 44, kFootRule = 1, kFootGap = 22;
inline constexpr float kGutter = 44, kSectionGap = 22, kSettingsRow = 40, kListRow = 56;
}  // namespace layout

namespace picture {
inline constexpr float kUnitsW = 640, kUnitsH = 480;
inline constexpr float kDim = 0.4375f;  // 7/16
}  // namespace picture

namespace comp {
// key
inline constexpr float kKeyH = 22, kKeyMinW = 22, kKeyPadX = 6, kKeyBorder = 1.5f, kKeyBorderBottom = 3, kKeyRadius = 3;
// pad
inline constexpr float kPadSize = 22, kPadBorder = 1.5f, kPadGlyph = 10, kPadGlyphStroke = 1.7f;
// shoulder
inline constexpr float kShoulderH = 20, kShoulderMinW = 30, kShoulderPadX = 7, kShoulderBorder = 1.5f;
inline constexpr float kShoulderRadius[4] = {10, 10, 4, 4};
// tick
inline constexpr float kTickSize = 14, kTickBorder = 1.5f, kTickInset = 2;
// button
inline constexpr float kButtonH = 44, kButtonPadX = 22, kButtonOutline = 1.5f;
// spine
inline constexpr float kSpineW = 30, kSpineH = 276, kSpineGap = 2, kSpineEdge = 2, kSpineBand = 26;
inline constexpr int kSpinePerRow = 15;
inline constexpr float kSpineSelectedLift = 14, kSpineHoverLift = 6, kSpineHoverMs = 120, kSpinePlank = 7;
// open case
inline constexpr float kCaseH = 300, kCaseRadius = 10, kDisc = 250, kDiscLabel = 236;
inline constexpr float kDiscHub[3] = {84, 52, 30};
inline constexpr float kCoverW = 200, kCoverH = 272, kCoverBand = 20, kCoverArtW = 200, kCoverArtH = 160;
// film
inline constexpr float kFilmFrameW = 152, kFilmFrameH = 114, kFilmFrameGap = 12, kFilmPadX = 14,
                       kFilmSprocket = 18, kFilmHoleW = 12, kFilmHoleH = 8, kFilmHolePitch = 30;
inline constexpr int kFilmPerStrip = 5;
inline constexpr float kFilmTilt[2] = {-0.4f, 0.3f};
// loupe, pencil ring
inline constexpr float kLoupe = 250, kLoupeRing = 11, kPencilStroke = 3.5f;
// memory card, controller drawing
inline constexpr float kCardW = 104, kCardH = 130, kCardFreeBar = 6, kControllerW = 520, kControllerH = 262;
}  // namespace comp

namespace panelc {
inline constexpr float kBorderInk = 2, kBorderCream = 3, kBorderShade = 2;
inline constexpr Rect kMenu{24, 24, 216, 288};
inline constexpr float kItemPitch = 34.5f;
inline constexpr Rect kSlotsRect{256, 24, 360, 260};
inline constexpr int kSlotCols = 5, kSlotRows = 2;
inline constexpr float kThumbW = 63, kThumbH = 47, kSelectedOutline = 2.25f;
inline constexpr Rect kBar{24, 408, 592, 48};
}  // namespace panelc

inline constexpr int kThumbW = 160, kThumbH = 120;

}  // namespace ps2::ui::tok
