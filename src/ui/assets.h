// Files embedded in the binary at build time (cmake/embed.cmake): the
// GUI's fonts (assets/fonts, OFL) and drawings (docs/gui/drawings), so the
// exe needs no loose files beside it.
#pragma once
#include <cstddef>
#include <string_view>

#include "common/types.h"

namespace ps2::ui {

struct Blob {
    const u8* data = nullptr;
    size_t size = 0;
};

/// By file name, e.g. "IBMPlexMono-Regular.ttf" or "pencil-ring.svg";
/// an empty blob when there is no such file.
Blob asset(std::string_view name);

}  // namespace ps2::ui
