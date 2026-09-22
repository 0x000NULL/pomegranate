// MAME/chdman .chd container, via the vendored libchdr. Only built when
// PS2EMU_HAVE_CHD is set (third_party/libchdr present and PS2EMU_CHD=ON).
//
// A CD .chd stores hunks of `hunkbytes`, each `hunkbytes/unitbytes` physical
// CD units of `unitbytes` (2352 CD bytes + 96 subcode = 2448) back to back;
// tracks are padded to a multiple of CD_TRACK_PADDING (4) frames so track
// k's first physical frame is the sum of the padded frame counts of every
// earlier track. A DVD .chd (chdman createdvd) instead stores `unitbytes`
// == 2048 straight logical sectors, one per unit, with no track metadata at
// all. Only track 1 is used here -- that is where the PS2's ISO9660
// filesystem lives.
#pragma once
#if PS2EMU_HAVE_CHD

#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "common/types.h"
#include "disc/block_device.h"
#include "disc/frame.h"

#include <libchdr/chd.h>

namespace ps2::disc {

/// Header/track facts exposed for the `ps2emu info` recon tool.
struct ChdInfo {
    u32 version = 0;
    u32 hunkbytes = 0;
    u32 unitbytes = 0;
    u64 logicalbytes = 0;
    std::vector<std::string> track_lines;  // raw CHT2/CHTR metadata text, one per track
};

class ChdImage final : public BlockDevice {
public:
    ChdImage() = default;
    ChdImage(const ChdImage&) = delete;
    ChdImage& operator=(const ChdImage&) = delete;
    ~ChdImage() override;

    u32 sector_count() const override { return sector_count_; }
    bool read_sector(u32 lba, u8* out2048) override;
    Media media() const override { return media_; }
    const char* format_name() const override { return "chd"; }
    u64 raw_size() const override;
    const std::string& path() const override { return path_; }
    bool read_raw_frame(u32 lba, u8* out2352) override;

    const ChdInfo& info() const { return info_; }

private:
    friend std::unique_ptr<BlockDevice> open_chd(const std::string& path, std::string* err);

    // Decodes hunk `hunk_index` (via a small LRU cache) and returns a
    // pointer to its `hunkbytes_`-byte buffer, or null on a decode error.
    const u8* get_hunk(u32 hunk_index);

    bool init_tracks(std::string* err);

    struct HunkCacheEntry {
        u32 hunk = 0xFFFFFFFFu;
        bool valid = false;
        std::vector<u8> data;
    };

    chd_file* chd_ = nullptr;
    std::string path_;
    u64 raw_file_size_ = 0;  // container file size on disk; 0 if stat failed
    ChdInfo info_;

    Media media_ = Media::Unknown;
    bool dvd_unit_ = false;     // true if hdr.unitbytes == 2048 (chdman createdvd)
    u32 sector_count_ = 0;      // logical (2048-byte) sectors available, track 1 / whole DVD
    u32 frames_per_hunk_ = 0;   // hunkbytes_ / unitbytes_
    u32 track1_start_frame_ = 0;
    TrackType track1_type_ = TrackType::Unknown;

    static constexpr size_t kCacheSize = 8;
    std::vector<HunkCacheEntry> cache_;
    std::vector<u32> lru_order_;  // indices into cache_, most-recently-used first
};

/// Opens `path` as a CHD image (CD or DVD).
std::unique_ptr<BlockDevice> open_chd(const std::string& path, std::string* err);

}  // namespace ps2::disc

#endif  // PS2EMU_HAVE_CHD
