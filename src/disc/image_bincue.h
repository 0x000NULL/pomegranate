// 2352-byte-sector .bin image, located either via a .cue sheet (minimal
// parser: `FILE "x" BINARY`, `TRACK nn MODE1/2352|MODE2/2352|MODE1/2048`,
// `INDEX 01 mm:ss:ff`) or, for a bare .bin with no cue, by sniffing the
// first frame. Only the first data track is used -- this layer only serves
// the filesystem, not audio playback.
#pragma once
#include <cstdio>
#include <memory>
#include <string>

#include "common/types.h"
#include "disc/block_device.h"
#include "disc/frame.h"

namespace ps2::disc {

class BinCueImage final : public BlockDevice {
public:
    BinCueImage() = default;
    BinCueImage(const BinCueImage&) = delete;
    BinCueImage& operator=(const BinCueImage&) = delete;
    ~BinCueImage() override;

    u32 sector_count() const override { return sector_count_; }
    bool read_sector(u32 lba, u8* out2048) override;
    Media media() const override { return Media::CD; }
    const char* format_name() const override { return "bin/cue"; }
    u64 raw_size() const override { return raw_size_; }
    const std::string& path() const override { return path_; }
    bool read_raw_frame(u32 lba, u8* out2352) override;

private:
    friend std::unique_ptr<BlockDevice> open_bincue(const std::string& path, std::string* err);

    std::FILE* file_ = nullptr;
    std::string path_;    // path passed to open_bincue (.cue or .bin)
    u64 raw_size_ = 0;    // size in bytes of the .bin file actually read
    TrackType track_type_ = TrackType::Unknown;
    u32 frame_size_ = 2352;  // bytes per physical frame of the used track
    u64 data_offset_ = 0;    // byte offset of the track's INDEX 01 in the .bin
    u32 sector_count_ = 0;
};

/// Opens `path` as a .cue (parsed for its first data track and referenced
/// .bin) or, if it names a .bin directly, as a bare bin whose size must be
/// a multiple of 2352 (the first frame is sniffed to find the track mode).
std::unique_ptr<BlockDevice> open_bincue(const std::string& path, std::string* err);

}  // namespace ps2::disc
