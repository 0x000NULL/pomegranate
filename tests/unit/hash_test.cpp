#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <string>

#include "common/crc32.h"
#include "common/sha256.h"

using namespace ps2;

TEST_CASE("sha256 of the empty string") {
    u8 out[32];
    Sha256::hash("", 0, out);
    CHECK(sha256_hex(out) == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
}

TEST_CASE("sha256 of \"abc\"") {
    u8 out[32];
    Sha256::hash("abc", 3, out);
    CHECK(sha256_hex(out) == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
}

TEST_CASE("sha256 of one million 'a' characters") {
    const std::string data(1000000, 'a');
    u8 out[32];
    Sha256::hash(data.data(), data.size(), out);
    CHECK(sha256_hex(out) == "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
}

TEST_CASE("sha256 split update equals one-shot") {
    const std::string data = "the quick brown fox jumps over the lazy dog, and then some more text "
                              "to push this past a single 64-byte block boundary or two.";
    u8 one_shot[32];
    Sha256::hash(data.data(), data.size(), one_shot);

    // Feed it back in awkward, uneven chunk sizes (including a couple of
    // zero-length updates) and check the digest is unaffected by chunking.
    Sha256 s;
    size_t pos = 0;
    const size_t chunk_sizes[] = {1, 0, 7, 13, 64, 0, 3};
    size_t ci = 0;
    while (pos < data.size()) {
        size_t take = chunk_sizes[ci % (sizeof(chunk_sizes) / sizeof(chunk_sizes[0]))];
        ++ci;
        take = take < data.size() - pos ? take : data.size() - pos;
        s.update(data.data() + pos, take);
        pos += take;
    }
    u8 split[32];
    s.finish(split);

    CHECK(std::memcmp(one_shot, split, 32) == 0);
}

TEST_CASE("sha256 handles an update spanning exactly one 64-byte block") {
    const std::string data(64, 'x');
    u8 one_shot[32];
    Sha256::hash(data.data(), data.size(), one_shot);

    Sha256 s;
    s.update(data.data(), 64);
    u8 split[32];
    s.finish(split);
    CHECK(std::memcmp(one_shot, split, 32) == 0);
}

TEST_CASE("crc32 of the empty buffer is zero") {
    CHECK(crc32(nullptr, 0) == 0u);
}

TEST_CASE("crc32 of \"123456789\" is the standard check value") {
    CHECK(crc32("123456789", 9) == 0xCBF43926u);
}

TEST_CASE("crc32 streaming form matches the one-shot form") {
    const std::string data = "123456789";
    const u32 one_shot = crc32(data.data(), data.size());

    u32 state = crc32_init();
    state = crc32_update(state, data.data(), 4);
    state = crc32_update(state, data.data() + 4, data.size() - 4);
    const u32 streamed = crc32_final(state);

    CHECK(streamed == one_shot);
    CHECK(streamed == 0xCBF43926u);
}

TEST_CASE("crc32 seed chains across buffers") {
    const std::string a = "1234";
    const std::string b = "56789";
    const u32 chained = crc32(b.data(), b.size(), crc32(a.data(), a.size()));
    CHECK(chained == crc32("123456789", 9));
}
