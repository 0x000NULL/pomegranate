#include "disc/image_bincue.h"

#include <cctype>
#include <cerrno>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <optional>
#include <sstream>

namespace ps2::disc {

namespace {

void set_err(std::string* err, const std::string& msg) {
    if (err) *err = msg;
}

constexpr u32 kFrameBytes = 2352;

std::string_view trim(std::string_view s) {
    size_t b = 0, e = s.size();
    while (b < e && std::isspace(static_cast<unsigned char>(s[b]))) ++b;
    while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) --e;
    return s.substr(b, e - b);
}

std::string to_upper(std::string_view s) {
    std::string out(s);
    for (auto& c : out) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return out;
}

/// Extracts the double-quoted substring of `line`, e.g. `FILE "game.bin" BINARY`
/// -> "game.bin". Returns empty on no match.
std::string extract_quoted(std::string_view line) {
    auto first = line.find('"');
    if (first == std::string_view::npos) return {};
    auto second = line.find('"', first + 1);
    if (second == std::string_view::npos) return {};
    return std::string(line.substr(first + 1, second - first - 1));
}

/// Maps a cue TRACK mode token ("MODE1/2352", "MODE2/2352", "MODE1/2048",
/// "AUDIO", ...) to a TrackType + physical frame size. Returns false for
/// modes we don't treat as usable filesystem data tracks.
bool track_mode_to_type(const std::string& mode_upper, TrackType* type, u32* frame_bytes) {
    if (mode_upper == "MODE1/2352") {
        *type = TrackType::Mode1Raw_2352;
        *frame_bytes = 2352;
        return true;
    }
    if (mode_upper == "MODE2/2352") {
        *type = TrackType::Mode2Raw_2352;
        *frame_bytes = 2352;
        return true;
    }
    if (mode_upper == "MODE1/2048") {
        *type = TrackType::Mode1_2048;
        *frame_bytes = 2048;
        return true;
    }
    return false;  // AUDIO or an unrecognised mode: not a data track we use
}

/// Parses "mm:ss:ff" into a frame count (75 frames/sec, per redbook).
std::optional<u32> parse_msf(std::string_view tok) {
    unsigned m, s, f;
    // tok is small and NUL-terminated by virtue of coming from a std::string line.
    if (std::sscanf(std::string(tok).c_str(), "%u:%u:%u", &m, &s, &f) != 3) return std::nullopt;
    return m * 60u * 75u + s * 75u + f;
}

struct CueResult {
    std::string bin_filename;
    bool have_bin = false;
    bool have_track = false;
    TrackType type = TrackType::Unknown;
    u32 frame_bytes = 0;
    u32 index01_frames = 0;
};

/// Minimal cue sheet parser: first FILE ... BINARY line gives the bin name;
/// the first data TRACK's INDEX 01 gives the byte offset of that track
/// within the bin. Everything else (multi-file cues, pregap INDEX 00,
/// later tracks) is ignored -- we only need the filesystem's home track.
bool parse_cue(const std::string& cue_path, CueResult* out, std::string* err) {
    std::ifstream in(cue_path);
    if (!in) {
        set_err(err, "open_bincue: cannot open cue '" + cue_path + "'");
        return false;
    }

    bool cur_track_is_candidate = false;  // the current TRACK is an unclaimed data track
    std::string line;
    while (std::getline(in, line)) {
        std::string_view sv = trim(line);
        if (sv.empty()) continue;
        std::string upper = to_upper(sv);

        if (!out->have_bin && upper.rfind("FILE", 0) == 0) {
            out->bin_filename = extract_quoted(sv);
            if (!out->bin_filename.empty()) out->have_bin = true;
            continue;
        }

        if (upper.rfind("TRACK", 0) == 0) {
            // Only the first data-mode track we see is ever a candidate;
            // once we've already captured one (have_track), stop looking.
            cur_track_is_candidate = false;
            if (!out->have_track) {
                std::istringstream iss{std::string(sv)};
                std::string kw, num, mode;
                iss >> kw >> num >> mode;
                TrackType t;
                u32 fb;
                if (track_mode_to_type(to_upper(mode), &t, &fb)) {
                    cur_track_is_candidate = true;
                    out->type = t;
                    out->frame_bytes = fb;
                }
            }
            continue;
        }

        if (cur_track_is_candidate && upper.rfind("INDEX", 0) == 0) {
            std::istringstream iss{std::string(sv)};
            std::string kw, num, msf;
            iss >> kw >> num >> msf;
            if (num == "01") {
                auto frames = parse_msf(msf);
                if (!frames) {
                    set_err(err, "open_bincue: malformed INDEX 01 in '" + cue_path + "'");
                    return false;
                }
                out->index01_frames = *frames;
                out->have_track = true;
                cur_track_is_candidate = false;
                // We have everything we need (first FILE + first data
                // track's INDEX 01); no need to read the rest of the sheet.
                if (out->have_bin) break;
            }
            continue;
        }
    }

    if (!out->have_bin) {
        set_err(err, "open_bincue: no FILE line in '" + cue_path + "'");
        return false;
    }
    if (!out->have_track) {
        set_err(err, "open_bincue: no usable data TRACK in '" + cue_path + "'");
        return false;
    }
    return true;
}

}  // namespace

BinCueImage::~BinCueImage() {
    if (file_) std::fclose(file_);
}

bool BinCueImage::read_sector(u32 lba, u8* out2048) {
    if (lba >= sector_count_) return false;
    u8 frame[kFrameBytes];
    const u64 offset = data_offset_ + static_cast<u64>(lba) * frame_size_;
    if (std::fseek(file_, static_cast<long>(offset), SEEK_SET) != 0) return false;
    if (std::fread(frame, 1, frame_size_, file_) != frame_size_) return false;
    return frame_to_user(track_type_, frame, frame_size_, out2048);
}

bool BinCueImage::read_raw_frame(u32 lba, u8* out2352) {
    if (frame_size_ != kFrameBytes) return false;  // MODE1/2048 track: no raw framing to give
    if (lba >= sector_count_) return false;
    const u64 offset = data_offset_ + static_cast<u64>(lba) * frame_size_;
    if (std::fseek(file_, static_cast<long>(offset), SEEK_SET) != 0) return false;
    return std::fread(out2352, 1, kFrameBytes, file_) == kFrameBytes;
}

std::unique_ptr<BlockDevice> open_bincue(const std::string& path, std::string* err) {
    namespace fs = std::filesystem;

    std::string bin_path;
    TrackType type = TrackType::Unknown;
    u32 frame_bytes = kFrameBytes;
    u64 data_offset = 0;

    std::string ext = to_upper(fs::path(path).extension().string());
    if (ext == ".CUE") {
        CueResult cue;
        if (!parse_cue(path, &cue, err)) return nullptr;
        fs::path resolved = fs::path(path).parent_path() / cue.bin_filename;
        bin_path = resolved.string();
        type = cue.type;
        frame_bytes = cue.frame_bytes;
        data_offset = static_cast<u64>(cue.index01_frames) * frame_bytes;
    } else {
        // Bare .bin (or any other extension): no cue, sniff the first frame.
        bin_path = path;
    }

    std::FILE* f = std::fopen(bin_path.c_str(), "rb");
    if (!f) {
        set_err(err, "open_bincue: cannot open bin '" + bin_path + "': " + std::strerror(errno));
        return nullptr;
    }
    if (std::fseek(f, 0, SEEK_END) != 0) {
        set_err(err, "open_bincue: seek failed on '" + bin_path + "'");
        std::fclose(f);
        return nullptr;
    }
    const long size = std::ftell(f);
    if (size < 0) {
        set_err(err, "open_bincue: tell failed on '" + bin_path + "'");
        std::fclose(f);
        return nullptr;
    }
    const u64 raw_size = static_cast<u64>(size);

    if (ext != ".CUE") {
        if (raw_size == 0 || raw_size % kFrameBytes != 0) {
            set_err(err, "open_bincue: bare .bin size is not a multiple of 2352: '" + bin_path + "'");
            std::fclose(f);
            return nullptr;
        }
        u8 first[kFrameBytes];
        std::rewind(f);
        if (std::fread(first, 1, kFrameBytes, f) != kFrameBytes) {
            set_err(err, "open_bincue: failed to read first frame of '" + bin_path + "'");
            std::fclose(f);
            return nullptr;
        }
        type = sniff_frame(first);
        if (type == TrackType::Unknown) {
            set_err(err, "open_bincue: could not sniff track type of '" + bin_path + "'");
            std::fclose(f);
            return nullptr;
        }
        frame_bytes = kFrameBytes;
        data_offset = 0;
    }

    if (data_offset > raw_size || (raw_size - data_offset) < frame_bytes) {
        set_err(err, "open_bincue: data track offset runs past end of '" + bin_path + "'");
        std::fclose(f);
        return nullptr;
    }

    auto img = std::make_unique<BinCueImage>();
    img->file_ = f;
    img->path_ = path;
    img->raw_size_ = raw_size;
    img->track_type_ = type;
    img->frame_size_ = frame_bytes;
    img->data_offset_ = data_offset;
    img->sector_count_ = static_cast<u32>((raw_size - data_offset) / frame_bytes);
    return img;
}

}  // namespace ps2::disc
