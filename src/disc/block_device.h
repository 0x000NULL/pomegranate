// Abstract sector source for disc images. Every image format (plain .iso,
// .bin/.cue, .chd) is adapted to a BlockDevice: a flat array of 2048-byte
// logical sectors, which is what ISO9660 and the IOP's CDVD/cdvdfsv HLE
// actually consume. Raw 2352-byte CD framing (sync/header/subheader/ECC) is
// a format-specific implementation detail hidden behind read_sector(); it is
// only re-exposed through read_raw_frame() for callers that need it later
// (CDVD sector-timing/mode emulation).
#pragma once
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "common/types.h"

namespace ps2::disc {

/// Coarse media kind. Distinguishes CD (max ~700 MB, 2352-byte physical
/// frames) from DVD (up to ~8.5 GB, native 2048-byte sectors) for CDVD
/// command selection later; not otherwise interpreted by this layer.
enum class Media : u8 { Unknown, CD, DVD };

/// A random-access source of 2048-byte logical sectors. This is the only
/// interface the rest of the emulator (ISO9660, cdvdfsv HLE) depends on;
/// everything about the underlying container (raw CD framing, CHD hunk
/// compression, cue sheet track layout) stays behind it.
class BlockDevice {
public:
    virtual ~BlockDevice() = default;

    /// Number of 2048-byte logical sectors available.
    virtual u32 sector_count() const = 0;

    /// Reads logical sector `lba` (2048 bytes) into `out2048`. Returns false
    /// if `lba` is out of range or the underlying read/decode failed; the
    /// contents of `out2048` are then unspecified.
    virtual bool read_sector(u32 lba, u8* out2048) = 0;

    /// Coarse media kind, best-effort from the container (size heuristic for
    /// plain images, explicit for CHD).
    virtual Media media() const = 0;

    /// Short, stable format tag: "iso", "bin/cue", "chd".
    virtual const char* format_name() const = 0;

    /// Size in bytes of the container file backing this device (the whole
    /// .iso/.bin/.chd on disk, not the logical image size).
    virtual u64 raw_size() const = 0;

    /// Path this device was opened from.
    virtual const std::string& path() const = 0;

    /// Optional: raw 2352-byte physical frame at `lba` (sync + header +
    /// user data + ECC/EDC, as it would come off the disc), for CDVD sector
    /// timing/mode emulation later. Default: unsupported.
    virtual bool read_raw_frame(u32 lba, u8* out2352) {
        (void)lba;
        (void)out2352;
        return false;
    }
};

/// Opens `path` as a disc image, dispatching on file extension (and, for
/// bare .bin files, content sniffing). Returns null and fills `err` (if
/// non-null) on failure.
std::unique_ptr<BlockDevice> open_image(const std::string& path, std::string* err);

/// Sector source backed by an in-memory buffer of 2048-byte sectors, for
/// tests that build a synthetic ISO9660 image (see tests/unit/support/iso_builder.h)
/// without touching the filesystem.
class MemoryBlockDevice final : public BlockDevice {
public:
    explicit MemoryBlockDevice(std::vector<u8> data, Media m = Media::CD)
        : data_(std::move(data)), media_(m) {}

    u32 sector_count() const override { return static_cast<u32>(data_.size() / 2048); }

    bool read_sector(u32 lba, u8* out2048) override {
        if (lba >= sector_count()) return false;
        const u8* src = data_.data() + static_cast<size_t>(lba) * 2048;
        for (size_t i = 0; i < 2048; ++i) out2048[i] = src[i];
        return true;
    }

    Media media() const override { return media_; }
    const char* format_name() const override { return "memory"; }
    u64 raw_size() const override { return static_cast<u64>(data_.size()); }
    const std::string& path() const override { return path_; }

private:
    std::vector<u8> data_;
    Media media_;
    std::string path_;  // synthetic device: never backed by a real file
};

}  // namespace ps2::disc
