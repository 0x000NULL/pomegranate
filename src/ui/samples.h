// Every screen drawn with built-in sample models (no games, no files, a
// fixed "now"): what `ps2emu ui-render` writes and what the screen goldens
// in tests/golden/ui/ check. The sample values stand in for the mockups'
// filler (docs/gui/SCREENS.md "sample"); the pictures are generated
// gradients, never game frames.
#pragma once
#include <string_view>
#include <vector>

#include "ui/canvas.h"

namespace ps2::ui {

/// Names accepted by render_sample, in screen order.
const std::vector<std::string_view>& sample_screens();

/// Renders screen `name` at w x h pixels and `scale` pixels per design px.
/// False for an unknown name.
bool render_sample(std::string_view name, int w, int h, float scale, Canvas& out);

}  // namespace ps2::ui
