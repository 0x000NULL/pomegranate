#include "disc/image_iso.h"

#include <cerrno>
#include <cstring>

namespace ps2::disc {

namespace {

void set_err(std::string* err, const std::string& msg) {
    if (err) *err = msg;
}

// Above this many 2048-byte logical sectors (~800 MB), treat the image as a
// DVD rather than a CD; matches the CHD media() heuristic in image_chd.cpp
// so the two formats agree on the same physical image.
constexpr u32 kDvdSectorThreshold = 400000;

}  // namespace

IsoImage::~IsoImage() {
    if (file_) std::fclose(file_);
}

bool IsoImage::read_sector(u32 lba, u8* out2048) {
    if (lba >= sector_count_) return false;
    const long offset = static_cast<long>(static_cast<u64>(lba) * 2048u);
    if (std::fseek(file_, offset, SEEK_SET) != 0) return false;
    return std::fread(out2048, 1, 2048, file_) == 2048;
}

std::unique_ptr<BlockDevice> open_iso(const std::string& path, std::string* err) {
    std::FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) {
        set_err(err, "open_iso: cannot open '" + path + "': " + std::strerror(errno));
        return nullptr;
    }
    if (std::fseek(f, 0, SEEK_END) != 0) {
        set_err(err, "open_iso: seek failed on '" + path + "'");
        std::fclose(f);
        return nullptr;
    }
    const long size = std::ftell(f);
    if (size < 0) {
        set_err(err, "open_iso: tell failed on '" + path + "'");
        std::fclose(f);
        return nullptr;
    }
    std::rewind(f);

    auto img = std::make_unique<IsoImage>();
    img->file_ = f;
    img->path_ = path;
    img->raw_size_ = static_cast<u64>(size);
    img->sector_count_ = static_cast<u32>(img->raw_size_ / 2048u);
    img->media_ = (img->sector_count_ > kDvdSectorThreshold) ? Media::DVD : Media::CD;
    return img;
}

}  // namespace ps2::disc
