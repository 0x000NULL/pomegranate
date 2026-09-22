// Plain 2048-byte-sector .iso container: the logical image with no CD
// framing at all, so read_sector() is a direct file seek+read.
#pragma once
#include <cstdio>
#include <memory>
#include <string>

#include "common/types.h"
#include "disc/block_device.h"

namespace ps2::disc {

class IsoImage final : public BlockDevice {
public:
    IsoImage() = default;
    IsoImage(const IsoImage&) = delete;
    IsoImage& operator=(const IsoImage&) = delete;
    ~IsoImage() override;

    u32 sector_count() const override { return sector_count_; }
    bool read_sector(u32 lba, u8* out2048) override;
    Media media() const override { return media_; }
    const char* format_name() const override { return "iso"; }
    u64 raw_size() const override { return raw_size_; }
    const std::string& path() const override { return path_; }

private:
    friend std::unique_ptr<BlockDevice> open_iso(const std::string& path, std::string* err);

    std::FILE* file_ = nullptr;
    std::string path_;
    u32 sector_count_ = 0;
    u64 raw_size_ = 0;
    Media media_ = Media::CD;
};

/// Opens `path` as a plain .iso. Fails (returns null, fills `err`) if the
/// file cannot be opened; a file whose size is not a multiple of 2048 is
/// still accepted, with the trailing partial sector simply unreachable.
std::unique_ptr<BlockDevice> open_iso(const std::string& path, std::string* err);

}  // namespace ps2::disc
