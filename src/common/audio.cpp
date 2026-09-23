#include "common/audio.h"

#include <cstring>

namespace ps2 {

namespace {

void put_u32(u8* p, u32 v) {
    p[0] = static_cast<u8>(v);
    p[1] = static_cast<u8>(v >> 8);
    p[2] = static_cast<u8>(v >> 16);
    p[3] = static_cast<u8>(v >> 24);
}
void put_u16(u8* p, u16 v) {
    p[0] = static_cast<u8>(v);
    p[1] = static_cast<u8>(v >> 8);
}

void header(u8 (&h)[44], u32 data_bytes) {
    std::memcpy(h, "RIFF", 4);
    put_u32(h + 4, 36 + data_bytes);
    std::memcpy(h + 8, "WAVEfmt ", 8);
    put_u32(h + 16, 16);
    put_u16(h + 20, 1);  // PCM
    put_u16(h + 22, 2);  // stereo
    put_u32(h + 24, kAudioRate);
    put_u32(h + 28, kAudioRate * 4);
    put_u16(h + 32, 4);
    put_u16(h + 34, 16);
    std::memcpy(h + 36, "data", 4);
    put_u32(h + 40, data_bytes);
}

}  // namespace

WavWriter::~WavWriter() { close(); }

bool WavWriter::open(const std::string& path) {
    close();
    f_ = std::fopen(path.c_str(), "wb");
    if (!f_) return false;
    u8 h[44];
    header(h, 0);
    return std::fwrite(h, 1, sizeof h, f_) == sizeof h;
}

void WavWriter::close() {
    if (!f_) return;
    u8 h[44];
    const u64 bytes = frames_ * 4;
    header(h, bytes > 0xFFFFFFD0ull ? 0xFFFFFFD0u : static_cast<u32>(bytes));
    std::fseek(f_, 0, SEEK_SET);
    std::fwrite(h, 1, sizeof h, f_);
    std::fclose(f_);
    f_ = nullptr;
}

void WavWriter::push(const s16* lr, u32 frames) {
    for (u32 i = 0; i < frames; ++i) {
        const s16 l = lr[2 * i], r = lr[2 * i + 1];
        if (l != 0 || r != 0) ++nonsilent_;
        const u32 al = static_cast<u32>(l < 0 ? -static_cast<s32>(l) : l);
        const u32 ar = static_cast<u32>(r < 0 ? -static_cast<s32>(r) : r);
        if (al > peak_) peak_ = al;
        if (ar > peak_) peak_ = ar;
        u8 b[4];
        put_u16(b, static_cast<u16>(l));
        put_u16(b + 2, static_cast<u16>(r));
        for (u8 x : b) {
            hash_ ^= x;
            hash_ *= 0x100000001B3ull;
        }
        if (f_) std::fwrite(b, 1, 4, f_);
    }
    frames_ += frames;
}

}  // namespace ps2
