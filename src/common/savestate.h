// Save-state stream. One symmetric `serialize(Stream&)` per device serves
// both save and load: `value()` writes when saving and reads when loading.
//
// Wire format (little-endian, fixed):
//   "PS2S" magic, u32 format version, u64 config hash,
//   then sections: tag[4], u32 version, u32 byte length, payload.
// Host pointers, MMIO handler tables and page tables are never serialized;
// Machine rebuilds them after load. A version mismatch in any section fails
// the whole load (no migration code, states are a debugging tool).
//
// HashStream is a Stream that discards the bytes and folds them into FNV-1a:
// `state_hash()` over a deterministic emulator is the regression oracle.
#pragma once
#include <bit>
#include <cstring>
#include <string>
#include <type_traits>
#include <vector>

#include "common/types.h"

namespace ps2 {

class Stream {
public:
    virtual ~Stream() = default;

    bool saving() const { return saving_; }
    bool loading() const { return !saving_; }
    bool ok() const { return error_.empty(); }
    const std::string& error() const { return error_; }
    void fail(const char* msg) {
        if (error_.empty()) error_ = msg;
    }

    /// Raw bytes in both directions.
    void bytes(void* p, size_t n) {
        if (saving_)
            write_bytes(p, n);
        else
            read_bytes(p, n);
    }

    /// Integral / enum / trivially-copyable scalar, little-endian on the wire.
    template <class T>
    void value(T& v) {
        static_assert(std::is_trivially_copyable_v<T>);
        static_assert(sizeof(T) <= 16);
        if constexpr (std::endian::native == std::endian::little) {
            bytes(&v, sizeof(T));
        } else {
            u8 tmp[sizeof(T)];
            std::memcpy(tmp, &v, sizeof(T));
            if (saving_) {
                for (size_t i = 0; i < sizeof(T) / 2; ++i) std::swap(tmp[i], tmp[sizeof(T) - 1 - i]);
                write_bytes(tmp, sizeof(T));
            } else {
                read_bytes(tmp, sizeof(T));
                for (size_t i = 0; i < sizeof(T) / 2; ++i) std::swap(tmp[i], tmp[sizeof(T) - 1 - i]);
                std::memcpy(&v, tmp, sizeof(T));
            }
        }
    }

    /// One byte; any non-zero byte loads as true.
    void value(bool& b) {
        u8 v = b ? 1 : 0;
        bytes(&v, 1);
        b = v != 0;
    }

    void quad(u128& q) {
        value(q.d[0]);
        value(q.d[1]);
    }

    template <class T, size_t N>
    void array(T (&a)[N]) {
        for (size_t i = 0; i < N; ++i) value(a[i]);
    }

    /// Fixed-size raw block (RAM, VRAM...). Not byte-swapped: guest memory is
    /// little-endian byte-addressed by definition.
    void blob(void* p, size_t n) { bytes(p, n); }

    /// Begin a tagged, versioned section. On load returns false (and records
    /// an error) if tag or version differ. Sections must not nest.
    bool section_begin(const char tag[4], u32 version);
    void section_end();

protected:
    explicit Stream(bool saving) : saving_(saving) {}
    virtual void write_bytes(const void* p, size_t n) = 0;
    virtual void read_bytes(void* p, size_t n) = 0;
    /// Current absolute position, used to back-patch section lengths.
    virtual size_t tell() = 0;
    virtual void patch_u32(size_t pos, u32 v) = 0;

private:
    bool saving_;
    std::string error_;
    size_t section_len_pos_ = static_cast<size_t>(-1);
    size_t section_start_ = 0;
    u32 section_expected_len_ = 0;
};

/// In-memory save (grows a vector) or load (reads from a buffer).
class MemoryStream final : public Stream {
public:
    /// Saving constructor.
    MemoryStream() : Stream(true) {}
    /// Loading constructor.
    explicit MemoryStream(std::vector<u8> data) : Stream(false), buf_(std::move(data)) {}

    const std::vector<u8>& data() const { return buf_; }
    std::vector<u8>& data() { return buf_; }
    size_t position() const { return pos_; }

protected:
    void write_bytes(const void* p, size_t n) override;
    void read_bytes(void* p, size_t n) override;
    size_t tell() override { return saving() ? buf_.size() : pos_; }
    void patch_u32(size_t pos, u32 v) override;

private:
    std::vector<u8> buf_;
    size_t pos_ = 0;
};

/// A saving stream that hashes instead of storing. Section headers are
/// hashed too, so layout changes change the hash.
class HashStream final : public Stream {
public:
    HashStream() : Stream(true) {}
    u64 hash() const { return h_; }

protected:
    void write_bytes(const void* p, size_t n) override;
    void read_bytes(void*, size_t) override {}
    size_t tell() override { return count_; }
    void patch_u32(size_t, u32) override {}

private:
    u64 h_ = 0xCBF29CE484222325ull;
    size_t count_ = 0;
};

/// File header helpers used by Machine::save_state / load_state.
struct StateHeader {
    static constexpr u32 kMagic = 0x53325350u;  // "PS2S" little-endian
    static constexpr u32 kFormatVersion = 1;
    u64 config_hash = 0;
    /// Writes or validates the header; returns false on mismatch when loading.
    bool serialize(Stream& s);
};

}  // namespace ps2
