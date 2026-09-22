#include "common/savestate.h"

namespace ps2 {

bool Stream::section_begin(const char tag[4], u32 version) {
    if (section_len_pos_ != static_cast<size_t>(-1)) {
        fail("nested save-state section");
        return false;
    }
    if (saving_) {
        write_bytes(tag, 4);
        value(version);
        section_len_pos_ = tell();
        u32 zero = 0;
        value(zero);
        section_start_ = tell();
        return true;
    }
    char got[4];
    read_bytes(got, 4);
    u32 got_version = 0;
    value(got_version);
    value(section_expected_len_);
    section_start_ = tell();
    // Only mark "inside a section" once the header is accepted, so a caller
    // that bails out on a mismatch without section_end() does not poison
    // later sections with a spurious "nested" error.
    if (!ok()) return false;
    if (std::memcmp(got, tag, 4) != 0) {
        fail("save-state section tag mismatch");
        return false;
    }
    if (got_version != version) {
        fail("save-state section version mismatch");
        return false;
    }
    section_len_pos_ = tell();
    return true;
}

void Stream::section_end() {
    if (section_len_pos_ == static_cast<size_t>(-1)) {
        fail("section_end without section_begin");
        return;
    }
    const size_t len = tell() - section_start_;
    if (saving_) {
        patch_u32(section_len_pos_, static_cast<u32>(len));
    } else if (ok() && len != section_expected_len_) {
        fail("save-state section length mismatch");
    }
    section_len_pos_ = static_cast<size_t>(-1);
}

void MemoryStream::write_bytes(const void* p, size_t n) {
    const u8* b = static_cast<const u8*>(p);
    buf_.insert(buf_.end(), b, b + n);
}

void MemoryStream::read_bytes(void* p, size_t n) {
    if (pos_ + n > buf_.size()) {
        fail("save-state truncated");
        std::memset(p, 0, n);
        pos_ = buf_.size();
        return;
    }
    std::memcpy(p, buf_.data() + pos_, n);
    pos_ += n;
}

void MemoryStream::patch_u32(size_t pos, u32 v) {
    u8 le[4] = {static_cast<u8>(v), static_cast<u8>(v >> 8), static_cast<u8>(v >> 16), static_cast<u8>(v >> 24)};
    if (pos + 4 <= buf_.size()) std::memcpy(buf_.data() + pos, le, 4);
}

void HashStream::write_bytes(const void* p, size_t n) {
    const u8* b = static_cast<const u8*>(p);
    for (size_t i = 0; i < n; ++i) {
        h_ ^= b[i];
        h_ *= 0x100000001B3ull;
    }
    count_ += n;
}

bool StateHeader::serialize(Stream& s) {
    u32 magic = kMagic, version = kFormatVersion;
    s.value(magic);
    s.value(version);
    s.value(config_hash);
    if (s.loading()) {
        if (magic != kMagic) {
            s.fail("not a ps2emu save state");
            return false;
        }
        if (version != kFormatVersion) {
            s.fail("save-state format version mismatch");
            return false;
        }
    }
    return s.ok();
}

}  // namespace ps2
