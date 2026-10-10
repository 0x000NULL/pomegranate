#include "disc/image_chd.h"
#if PS2EMU_HAVE_CHD

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <system_error>

namespace ps2::disc {

namespace {

void set_err(std::string* err, const std::string& msg) {
    if (err) *err = msg;
}

// Tracks are padded to a multiple of this many frames (MAME convention);
// see cdrom.h's CD_TRACK_PADDING.
constexpr u32 kTrackPadding = 4;
constexpr u32 kPadded(u32 frames) { return (frames + kTrackPadding - 1u) & ~(kTrackPadding - 1u); }

// Above this many logical sectors, report DVD media even if the container
// still uses CD framing internally (matches the ISO/CHD heuristic used
// elsewhere in this layer).
constexpr u32 kDvdSectorThreshold = 400000;

// A CD has at most 99 tracks; a metadata chain that repeats would otherwise
// be walked from the start again for every index.
constexpr u32 kMaxTracks = 99;
// chdman writes 19584-byte (CD) or 4096-byte (DVD) hunks; libchdr accepts up
// to 128 MB, and the hunk cache keeps eight of them.
constexpr u32 kMaxHunkBytes = 1u << 20;

/// The codecs a CD or DVD CHD is made with. libchdr's audio/video codec
/// (AVHuff, v5 'avhu' or v3/v4 CHDCOMPRESSION_AV) sizes its output from the
/// hunk itself, so a crafted file can make it write past the hunk buffer.
bool codec_ok(u32 version, u32 c) {
    if (version < 5) return c <= CHDCOMPRESSION_ZLIB_PLUS;
    switch (c) {
    case CHD_CODEC_NONE: case CHD_CODEC_ZLIB: case CHD_CODEC_LZMA: case CHD_CODEC_HUFFMAN:
    case CHD_CODEC_FLAC: case CHD_CODEC_ZSTD: case CHD_CODEC_CD_ZLIB: case CHD_CODEC_CD_LZMA:
    case CHD_CODEC_CD_FLAC: case CHD_CODEC_CD_ZSTD:
        return true;
    default:
        return false;
    }
}

struct TrackMeta {
    u32 track_num = 0;
    std::string type;
    u32 frames = 0;
};

TrackType chd_type_string_to_track_type(const std::string& s) {
    if (s == "MODE1") return TrackType::Mode1_2048;
    if (s == "MODE1_RAW") return TrackType::Mode1Raw_2352;
    if (s == "MODE2_RAW") return TrackType::Mode2Raw_2352;
    if (s == "MODE2_FORM1") return TrackType::Mode2Form1_2048;
    if (s == "AUDIO") return TrackType::Audio;
    return TrackType::Unknown;
}

}  // namespace

ChdImage::~ChdImage() {
    if (chd_) chd_close(chd_);
}

u64 ChdImage::raw_size() const { return raw_file_size_ != 0 ? raw_file_size_ : info_.logicalbytes; }

bool ChdImage::init_tracks(std::string* err) {
    const chd_header* hdr = chd_get_header(chd_);
    if (!hdr) {
        set_err(err, "chd: chd_get_header failed");
        return false;
    }
    info_.version = hdr->version;
    info_.hunkbytes = hdr->hunkbytes;
    info_.unitbytes = hdr->unitbytes;
    info_.logicalbytes = hdr->logicalbytes;

    if (hdr->unitbytes == 0 || hdr->hunkbytes == 0 || hdr->hunkbytes % hdr->unitbytes != 0) {
        set_err(err, "chd: hunkbytes is not a multiple of unitbytes");
        return false;
    }
    if (hdr->hunkbytes > kMaxHunkBytes) {
        set_err(err, "chd: hunks larger than 1 MB");
        return false;
    }
    for (u32 i = 0; i < (hdr->version < 5 ? 1u : 4u); ++i)
        if (!codec_ok(hdr->version, hdr->compression[i])) {
            set_err(err, "chd: compressed with a codec no disc image uses");
            return false;
        }
    frames_per_hunk_ = hdr->hunkbytes / hdr->unitbytes;

    if (hdr->unitbytes == 2048) {
        // DVD chd (chdman createdvd): no CD track metadata, unit == the
        // logical sector itself.
        dvd_unit_ = true;
        media_ = Media::DVD;
        sector_count_ = static_cast<u32>(hdr->logicalbytes / 2048u);
        track1_start_frame_ = 0;
        track1_type_ = TrackType::Mode1_2048;
        return true;
    }

    std::vector<TrackMeta> tracks;
    char buf[256];
    for (u32 idx = 0;; ++idx) {
        if (idx == kMaxTracks + 1) {
            set_err(err, "chd: more than 99 tracks");
            return false;
        }
        u32 resultlen = 0, resulttag = 0;
        u8 resultflags = 0;
        chd_error e = chd_get_metadata(chd_, CDROM_TRACK_METADATA2_TAG, idx, buf, sizeof(buf) - 1, &resultlen,
                                        &resulttag, &resultflags);
        bool used_v2 = true;
        if (e == CHDERR_METADATA_NOT_FOUND) {
            e = chd_get_metadata(chd_, CDROM_TRACK_METADATA_TAG, idx, buf, sizeof(buf) - 1, &resultlen, &resulttag,
                                  &resultflags);
            used_v2 = false;
        }
        if (e == CHDERR_METADATA_NOT_FOUND) break;
        if (e != CHDERR_NONE) {
            set_err(err, std::string("chd: metadata read failed: ") + chd_error_string(e));
            return false;
        }
        size_t len = std::min<size_t>(resultlen, sizeof(buf) - 1);
        buf[len] = '\0';
        info_.track_lines.emplace_back(buf, len);

        TrackMeta tm;
        char type_str[32] = {};
        char subtype_str[32] = {};
        int scanned;
        if (used_v2) {
            char pgtype[32] = {};
            char pgsub[32] = {};
            u32 pregap = 0, postgap = 0;
            scanned = std::sscanf(buf, "TRACK:%u TYPE:%31s SUBTYPE:%31s FRAMES:%u PREGAP:%u PGTYPE:%31s PGSUB:%31s POSTGAP:%u",
                                   &tm.track_num, type_str, subtype_str, &tm.frames, &pregap, pgtype, pgsub, &postgap);
            if (scanned < 4) {
                set_err(err, "chd: malformed CHT2 track metadata");
                return false;
            }
        } else {
            scanned = std::sscanf(buf, "TRACK:%u TYPE:%31s SUBTYPE:%31s FRAMES:%u", &tm.track_num, type_str,
                                   subtype_str, &tm.frames);
            if (scanned != 4) {
                set_err(err, "chd: malformed CHTR track metadata");
                return false;
            }
        }
        tm.type = type_str;
        tracks.push_back(std::move(tm));
    }

    if (tracks.empty()) {
        set_err(err, "chd: no CD track metadata found");
        return false;
    }

    u32 running = 0;
    size_t track1_index = tracks.size();
    for (size_t i = 0; i < tracks.size(); ++i) {
        if (tracks[i].track_num == 1) {
            track1_index = i;
            track1_start_frame_ = running;
        }
        running += kPadded(tracks[i].frames);
    }
    if (track1_index == tracks.size()) {
        set_err(err, "chd: no TRACK:1 entry in metadata");
        return false;
    }

    track1_type_ = chd_type_string_to_track_type(tracks[track1_index].type);
    sector_count_ = tracks[track1_index].frames;
    media_ = (sector_count_ > kDvdSectorThreshold) ? Media::DVD : Media::CD;
    return true;
}

const u8* ChdImage::get_hunk(u32 hunk_index) {
    for (size_t i = 0; i < cache_.size(); ++i) {
        if (cache_[i].valid && cache_[i].hunk == hunk_index) {
            auto it = std::find(lru_order_.begin(), lru_order_.end(), static_cast<u32>(i));
            if (it != lru_order_.end()) lru_order_.erase(it);
            lru_order_.insert(lru_order_.begin(), static_cast<u32>(i));
            return cache_[i].data.data();
        }
    }

    size_t slot;
    if (cache_.size() < kCacheSize) {
        cache_.emplace_back();
        slot = cache_.size() - 1;
        cache_[slot].data.resize(info_.hunkbytes);
    } else {
        slot = lru_order_.back();
        lru_order_.pop_back();
    }

    chd_error e = chd_read(chd_, hunk_index, cache_[slot].data.data());
    if (e != CHDERR_NONE) {
        cache_[slot].valid = false;
        lru_order_.push_back(static_cast<u32>(slot));  // the slot stays usable
        return nullptr;
    }
    cache_[slot].hunk = hunk_index;
    cache_[slot].valid = true;
    lru_order_.insert(lru_order_.begin(), static_cast<u32>(slot));
    return cache_[slot].data.data();
}

bool ChdImage::read_sector(u32 lba, u8* out2048) {
    if (lba >= sector_count_) return false;

    if (dvd_unit_) {
        const u32 hunk_index = lba / frames_per_hunk_;
        const u32 in_hunk = lba % frames_per_hunk_;
        const u8* hunk = get_hunk(hunk_index);
        if (!hunk) return false;
        std::memcpy(out2048, hunk + static_cast<size_t>(in_hunk) * info_.unitbytes, 2048);
        return true;
    }

    const u32 physical_frame = track1_start_frame_ + lba;
    const u32 hunk_index = physical_frame / frames_per_hunk_;
    const u32 in_hunk = physical_frame % frames_per_hunk_;
    const u8* hunk = get_hunk(hunk_index);
    if (!hunk) return false;
    const u8* frame = hunk + static_cast<size_t>(in_hunk) * info_.unitbytes;
    const u32 frame_bytes = std::min<u32>(info_.unitbytes, 2352);
    return frame_to_user(track1_type_, frame, frame_bytes, out2048);
}

bool ChdImage::read_raw_frame(u32 lba, u8* out2352) {
    if (dvd_unit_) return false;
    if (track1_type_ != TrackType::Mode1Raw_2352 && track1_type_ != TrackType::Mode2Raw_2352) return false;
    if (lba >= sector_count_) return false;
    if (info_.unitbytes < 2352) return false;

    const u32 physical_frame = track1_start_frame_ + lba;
    const u32 hunk_index = physical_frame / frames_per_hunk_;
    const u32 in_hunk = physical_frame % frames_per_hunk_;
    const u8* hunk = get_hunk(hunk_index);
    if (!hunk) return false;
    const u8* frame = hunk + static_cast<size_t>(in_hunk) * info_.unitbytes;
    std::memcpy(out2352, frame, 2352);
    return true;
}

std::unique_ptr<BlockDevice> open_chd(const std::string& path, std::string* err) {
    chd_file* chd = nullptr;
    chd_error e = chd_open(path.c_str(), CHD_OPEN_READ, nullptr, &chd);
    if (e != CHDERR_NONE) {
        set_err(err, std::string("open_chd: ") + chd_error_string(e) + ": '" + path + "'");
        return nullptr;
    }

    auto img = std::make_unique<ChdImage>();
    img->chd_ = chd;
    img->path_ = path;

    std::error_code ec;
    const auto sz = std::filesystem::file_size(path, ec);
    img->raw_file_size_ = ec ? 0 : static_cast<u64>(sz);

    if (!img->init_tracks(err)) return nullptr;  // ~ChdImage() closes chd_
    return img;
}

}  // namespace ps2::disc

#endif  // PS2EMU_HAVE_CHD
