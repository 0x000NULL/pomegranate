// FIPS 180-4 SHA-256. Own implementation (clean room: no vendored/copied
// reference code). Used to fingerprint ROM images and other large,
// streamed inputs, so `update()` accepts any number of calls of any chunk
// size (including zero) and the length counter is 64-bit to cover
// multi-gigabyte inputs.
#pragma once
#include <cstddef>
#include <string>

#include "common/types.h"

namespace ps2 {

class Sha256 {
public:
    Sha256() { reset(); }

    /// Returns to the initial state, as if freshly constructed.
    void reset();
    /// Feeds `len` bytes at `data`. May be called any number of times with
    /// any chunk sizes; the digest does not depend on how it was chunked.
    void update(const void* data, size_t len);
    /// Writes the 32-byte digest to `out`. Does not reset internal state;
    /// call reset() (or construct a new Sha256) before hashing anything
    /// else with the same object.
    void finish(u8 out[32]);

    /// One-shot convenience: `hash(data, len, out)` is
    /// `{ Sha256 s; s.update(data, len); s.finish(out); }`.
    static void hash(const void* data, size_t len, u8 out[32]);

private:
    void process_block(const u8 block[64]);

    u32 h_[8];
    u8 buf_[64];
    size_t buf_len_;
    u64 total_bytes_;
};

/// Lowercase hex encoding of a 32-byte digest (64 characters).
std::string sha256_hex(const u8 digest[32]);

}  // namespace ps2
