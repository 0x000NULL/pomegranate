#include "common/sha256.h"

#include <algorithm>
#include <cstring>

namespace ps2 {

namespace {

constexpr u32 kK[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u,
};

constexpr u32 rotr(u32 x, u32 n) {
    return (x >> n) | (x << (32u - n));
}

}  // namespace

void Sha256::reset() {
    h_[0] = 0x6a09e667u;
    h_[1] = 0xbb67ae85u;
    h_[2] = 0x3c6ef372u;
    h_[3] = 0xa54ff53au;
    h_[4] = 0x510e527fu;
    h_[5] = 0x9b05688cu;
    h_[6] = 0x1f83d9abu;
    h_[7] = 0x5be0cd19u;
    buf_len_ = 0;
    total_bytes_ = 0;
}

void Sha256::process_block(const u8 block[64]) {
    u32 w[64];
    for (int i = 0; i < 16; ++i) {
        w[i] = (static_cast<u32>(block[i * 4]) << 24) | (static_cast<u32>(block[i * 4 + 1]) << 16) |
               (static_cast<u32>(block[i * 4 + 2]) << 8) | static_cast<u32>(block[i * 4 + 3]);
    }
    for (int i = 16; i < 64; ++i) {
        const u32 s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
        const u32 s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }

    u32 a = h_[0], b = h_[1], c = h_[2], d = h_[3];
    u32 e = h_[4], f = h_[5], g = h_[6], hh = h_[7];
    for (int i = 0; i < 64; ++i) {
        const u32 big_s1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
        const u32 ch = (e & f) ^ (~e & g);
        const u32 temp1 = hh + big_s1 + ch + kK[i] + w[i];
        const u32 big_s0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
        const u32 maj = (a & b) ^ (a & c) ^ (b & c);
        const u32 temp2 = big_s0 + maj;
        hh = g;
        g = f;
        f = e;
        e = d + temp1;
        d = c;
        c = b;
        b = a;
        a = temp1 + temp2;
    }
    h_[0] += a;
    h_[1] += b;
    h_[2] += c;
    h_[3] += d;
    h_[4] += e;
    h_[5] += f;
    h_[6] += g;
    h_[7] += hh;
}

void Sha256::update(const void* data, size_t len) {
    const u8* p = static_cast<const u8*>(data);
    total_bytes_ += len;
    while (len > 0) {
        const size_t take = std::min(len, size_t{64} - buf_len_);
        std::memcpy(buf_ + buf_len_, p, take);
        buf_len_ += take;
        p += take;
        len -= take;
        if (buf_len_ == 64) {
            process_block(buf_);
            buf_len_ = 0;
        }
    }
}

void Sha256::finish(u8 out[32]) {
    const u64 bit_len = total_bytes_ * 8u;

    buf_[buf_len_++] = 0x80u;
    if (buf_len_ > 56) {
        while (buf_len_ < 64) buf_[buf_len_++] = 0u;
        process_block(buf_);
        buf_len_ = 0;
    }
    while (buf_len_ < 56) buf_[buf_len_++] = 0u;
    for (int i = 7; i >= 0; --i) buf_[buf_len_++] = static_cast<u8>(bit_len >> (i * 8));
    process_block(buf_);

    for (int i = 0; i < 8; ++i) {
        out[i * 4 + 0] = static_cast<u8>(h_[i] >> 24);
        out[i * 4 + 1] = static_cast<u8>(h_[i] >> 16);
        out[i * 4 + 2] = static_cast<u8>(h_[i] >> 8);
        out[i * 4 + 3] = static_cast<u8>(h_[i]);
    }
}

void Sha256::hash(const void* data, size_t len, u8 out[32]) {
    Sha256 s;
    s.update(data, len);
    s.finish(out);
}

std::string sha256_hex(const u8 digest[32]) {
    static constexpr char kHexDigits[] = "0123456789abcdef";
    std::string s(64, '0');
    for (int i = 0; i < 32; ++i) {
        s[static_cast<size_t>(i) * 2] = kHexDigits[digest[i] >> 4];
        s[static_cast<size_t>(i) * 2 + 1] = kHexDigits[digest[i] & 0xFu];
    }
    return s;
}

}  // namespace ps2
