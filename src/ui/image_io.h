// PNG in and out for GUI images (slot pictures, covers, goldens): stb_image
// (PNG only) to decode, gs::encode_png to encode. Memory only; the caller
// does the file I/O.
#pragma once
#include <span>
#include <vector>

#include "ui/canvas.h"

namespace ps2::ui {

bool decode_png(std::span<const u8> png, Image& out);
bool encode_png(const Image& img, std::vector<u8>& out);

}  // namespace ps2::ui
