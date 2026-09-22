#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <string>
#include <vector>

#include "common/savestate.h"

using namespace ps2;

TEST_CASE("round trip of scalars, u128, an array, and a blob") {
    MemoryStream save;
    u32 a = 0x12345678u;
    s64 b = -123456789012345LL;
    u128 q{};
    q.w[0] = 1;
    q.w[1] = 2;
    q.w[2] = 3;
    q.w[3] = 4;
    u16 arr[4] = {10, 20, 30, 40};
    u8 blob_data[8] = {1, 2, 3, 4, 5, 6, 7, 8};

    REQUIRE(save.section_begin("TEST", 1));
    save.value(a);
    save.value(b);
    save.quad(q);
    save.array(arr);
    save.blob(blob_data, sizeof(blob_data));
    save.section_end();
    REQUIRE(save.ok());

    MemoryStream load(save.data());
    u32 a2 = 0;
    s64 b2 = 0;
    u128 q2{};
    u16 arr2[4] = {};
    u8 blob2[8] = {};
    REQUIRE(load.section_begin("TEST", 1));
    load.value(a2);
    load.value(b2);
    load.quad(q2);
    load.array(arr2);
    load.blob(blob2, sizeof(blob2));
    load.section_end();
    REQUIRE(load.ok());

    CHECK(a2 == a);
    CHECK(b2 == b);
    CHECK(q2.d[0] == q.d[0]);
    CHECK(q2.d[1] == q.d[1]);
    for (int i = 0; i < 4; ++i) CHECK(arr2[i] == arr[i]);
    CHECK(std::memcmp(blob2, blob_data, sizeof(blob_data)) == 0);
}

TEST_CASE("section tag mismatch fails cleanly") {
    MemoryStream save;
    REQUIRE(save.section_begin("AAAA", 1));
    u32 x = 42;
    save.value(x);
    save.section_end();
    REQUIRE(save.ok());

    MemoryStream load(save.data());
    CHECK_FALSE(load.section_begin("BBBB", 1));
    CHECK_FALSE(load.ok());
    CHECK(load.error() == "save-state section tag mismatch");
}

TEST_CASE("section version mismatch fails cleanly") {
    MemoryStream save;
    REQUIRE(save.section_begin("VERS", 2));
    u32 x = 7;
    save.value(x);
    save.section_end();
    REQUIRE(save.ok());

    MemoryStream load(save.data());
    CHECK_FALSE(load.section_begin("VERS", 1));
    CHECK_FALSE(load.ok());
    CHECK(load.error() == "save-state section version mismatch");
}

TEST_CASE("truncated buffer (mid-payload) fails cleanly, no crash") {
    MemoryStream save;
    REQUIRE(save.section_begin("TRNC", 1));
    u64 big = 0x1122334455667788ull;
    save.value(big);
    save.section_end();
    REQUIRE(save.ok());

    std::vector<u8> data = save.data();
    REQUIRE(data.size() > 4);
    data.resize(data.size() - 4);  // chop off the tail of the payload

    MemoryStream load(std::move(data));
    const bool began = load.section_begin("TRNC", 1);
    u64 big2 = 0;
    if (began) {
        load.value(big2);
        load.section_end();
    }
    CHECK_FALSE(load.ok());
    CHECK(load.error() == "save-state truncated");
}

TEST_CASE("severely truncated buffer (mid-header) fails cleanly, no crash") {
    MemoryStream save;
    REQUIRE(save.section_begin("SHRT", 1));
    u32 x = 1;
    save.value(x);
    save.section_end();
    REQUIRE(save.ok());

    std::vector<u8> data = save.data();
    data.resize(2);  // chop deep into the section header itself

    MemoryStream load(std::move(data));
    CHECK_FALSE(load.section_begin("SHRT", 1));
    CHECK_FALSE(load.ok());
    CHECK(load.error() == "save-state truncated");
}

TEST_CASE("truncated buffer with zero bytes fails cleanly, no crash") {
    MemoryStream load(std::vector<u8>{});
    CHECK_FALSE(load.section_begin("ANYX", 1));
    CHECK_FALSE(load.ok());
    CHECK(load.error() == "save-state truncated");
}

TEST_CASE("HashStream is stable across identical serializations and reacts to a one-byte change") {
    auto serialize_state = [](Stream& s, u32 a, u32 b) {
        s.section_begin("HASH", 1);
        u32 aa = a, bb = b;
        s.value(aa);
        s.value(bb);
        s.section_end();
    };

    HashStream h1;
    serialize_state(h1, 0x11111111u, 0x22222222u);

    HashStream h2;
    serialize_state(h2, 0x11111111u, 0x22222222u);
    CHECK(h1.hash() == h2.hash());

    HashStream h3;
    serialize_state(h3, 0x11111111u, 0x22222223u);  // one byte different
    CHECK(h1.hash() != h3.hash());

    HashStream h4;
    serialize_state(h4, 0x11111111u, 0x22222222u);
    CHECK(h1.hash() == h4.hash());  // stable, not just a coincidence of h1==h2
}

TEST_CASE("StateHeader round trips and rejects a corrupted magic") {
    MemoryStream save;
    StateHeader hdr;
    hdr.config_hash = 0xDEADBEEFCAFEBABEull;
    CHECK(hdr.serialize(save));
    REQUIRE(save.ok());

    MemoryStream load(save.data());
    StateHeader hdr2;
    CHECK(hdr2.serialize(load));
    REQUIRE(load.ok());
    CHECK(hdr2.config_hash == hdr.config_hash);

    std::vector<u8> bad = save.data();
    bad[0] ^= 0xFFu;  // corrupt the magic
    MemoryStream load_bad(std::move(bad));
    StateHeader hdr3;
    CHECK_FALSE(hdr3.serialize(load_bad));
    CHECK_FALSE(load_bad.ok());
    CHECK(load_bad.error() == "not a ps2emu save state");
}

TEST_CASE("StateHeader rejects a wrong format version") {
    MemoryStream save;
    u32 magic = StateHeader::kMagic;
    u32 version = StateHeader::kFormatVersion + 1;
    u64 config_hash = 0;
    save.value(magic);
    save.value(version);
    save.value(config_hash);
    REQUIRE(save.ok());

    MemoryStream load(save.data());
    StateHeader hdr;
    CHECK_FALSE(hdr.serialize(load));
    CHECK_FALSE(load.ok());
    CHECK(load.error() == "save-state format version mismatch");
}

TEST_CASE("a failed section_begin() does not poison later sections") {
    // section_begin() only marks the stream as "inside a section" once the
    // tag/version are accepted, so the natural
    // `if (!s.section_begin(tag, ver)) return false;` idiom is safe: a later
    // section_begin() on the same stream is evaluated on its own terms and
    // the first recorded error is the real cause.
    MemoryStream save;
    REQUIRE(save.section_begin("AAAA", 1));
    u32 x = 1;
    save.value(x);
    save.section_end();
    REQUIRE(save.section_begin("BBBB", 1));
    save.value(x);
    save.section_end();
    REQUIRE(save.ok());

    MemoryStream load(save.data());
    CHECK_FALSE(load.section_begin("ZZZZ", 1));  // wrong tag -> fails, section_end() not called
    REQUIRE_FALSE(load.ok());
    CHECK(load.error() == "save-state section tag mismatch");

    // A fresh stream at the second section header parses it normally.
    MemoryStream load2(save.data());
    REQUIRE(load2.section_begin("AAAA", 1));
    u32 y = 0;
    load2.value(y);
    load2.section_end();
    CHECK(y == 1);
    REQUIRE(load2.section_begin("BBBB", 1));
    load2.value(y);
    load2.section_end();
    CHECK(load2.ok());
}
