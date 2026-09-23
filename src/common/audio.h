// Audio output (M6): the SPU2 pushes interleaved stereo s16 frames at 48 kHz
// into an AudioSink. Sinks never feed back into emulation (determinism), so
// the headless WAV writer and the SDL queue see identical samples.
#pragma once
#include <cstdio>
#include <string>

#include "common/types.h"

namespace ps2 {

inline constexpr u32 kAudioRate = 48000;

class AudioSink {
public:
    virtual ~AudioSink() = default;
    /// `frames` stereo frames: L, R, L, R, ...
    virtual void push(const s16* lr, u32 frames) = 0;
};

/// 16-bit stereo PCM WAV at kAudioRate; the header's sizes are patched on
/// close() (or destruction). Also tracks a running FNV-1a hash and the sum
/// of squares per second for the run summary.
class WavWriter final : public AudioSink {
public:
    WavWriter() = default;
    ~WavWriter() override;
    WavWriter(const WavWriter&) = delete;
    WavWriter& operator=(const WavWriter&) = delete;

    bool open(const std::string& path);
    void close();
    void push(const s16* lr, u32 frames) override;

    u64 frames() const { return frames_; }
    u64 hash() const { return hash_; }
    /// Frames with |sample| > 0 on either channel.
    u64 nonsilent_frames() const { return nonsilent_; }
    /// Peak absolute sample seen.
    u32 peak() const { return peak_; }

private:
    std::FILE* f_ = nullptr;
    u64 frames_ = 0;
    u64 hash_ = 0xCBF29CE484222325ull;
    u64 nonsilent_ = 0;
    u32 peak_ = 0;
};

}  // namespace ps2
