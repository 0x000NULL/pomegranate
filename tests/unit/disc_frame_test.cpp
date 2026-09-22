#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <array>
#include <cstring>

#include "disc/frame.h"

using namespace ps2;
using namespace ps2::disc;

namespace {

constexpr u8 kSync[12] = {0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};

std::array<u8, 2352> make_mode1_frame(const u8 (&user)[2048]) {
    std::array<u8, 2352> f{};
    std::memcpy(f.data(), kSync, 12);
    f[12] = 0;
    f[13] = 2;
    f[14] = 0;
    f[15] = 1;  // mode 1
    std::memcpy(f.data() + 16, user, 2048);
    return f;
}

std::array<u8, 2352> make_mode2_frame(const u8 (&user)[2048], bool form2) {
    std::array<u8, 2352> f{};
    std::memcpy(f.data(), kSync, 12);
    f[12] = 0;
    f[13] = 2;
    f[14] = 0;
    f[15] = 2;  // mode 2
    const u8 submode = form2 ? 0x20 : 0x00;
    f[16] = 0;       // file number
    f[17] = 0;       // channel number
    f[18] = submode;  // submode (bit 5 = form 2)
    f[19] = 0;       // coding info
    f[20] = 0;       // subheader copy
    f[21] = 0;
    f[22] = submode;
    f[23] = 0;
    if (!form2) std::memcpy(f.data() + 24, user, 2048);
    return f;
}

}  // namespace

TEST_CASE("frame_to_user: MODE1 raw -> 2048 user bytes") {
    u8 user[2048];
    for (int i = 0; i < 2048; ++i) user[i] = static_cast<u8>(i * 3 + 7);
    auto frame = make_mode1_frame(user);

    u8 out[2048] = {};
    REQUIRE(frame_to_user(TrackType::Mode1Raw_2352, frame.data(), static_cast<u32>(frame.size()), out));
    CHECK(std::memcmp(out, user, 2048) == 0);
}

TEST_CASE("frame_to_user: MODE1 raw fails when frame is too short") {
    u8 out[2048];
    u8 short_frame[16] = {};
    CHECK_FALSE(frame_to_user(TrackType::Mode1Raw_2352, short_frame, sizeof short_frame, out));
}

TEST_CASE("frame_to_user: MODE1_2048 / MODE2_FORM1_2048 passthrough") {
    u8 user[2048];
    for (int i = 0; i < 2048; ++i) user[i] = static_cast<u8>(255 - i);
    u8 out[2048] = {};

    REQUIRE(frame_to_user(TrackType::Mode1_2048, user, sizeof user, out));
    CHECK(std::memcmp(out, user, 2048) == 0);

    std::memset(out, 0, sizeof out);
    REQUIRE(frame_to_user(TrackType::Mode2Form1_2048, user, sizeof user, out));
    CHECK(std::memcmp(out, user, 2048) == 0);
}

TEST_CASE("frame_to_user: MODE2 form 1 raw -> 2048 user bytes") {
    u8 user[2048];
    for (int i = 0; i < 2048; ++i) user[i] = static_cast<u8>(i ^ 0x5A);
    auto frame = make_mode2_frame(user, /*form2=*/false);

    u8 out[2048] = {};
    REQUIRE(frame_to_user(TrackType::Mode2Raw_2352, frame.data(), static_cast<u32>(frame.size()), out));
    CHECK(std::memcmp(out, user, 2048) == 0);
}

TEST_CASE("frame_to_user: MODE2 form 2 is not filesystem data") {
    u8 user[2048] = {};
    auto frame = make_mode2_frame(user, /*form2=*/true);
    u8 out[2048];
    CHECK_FALSE(frame_to_user(TrackType::Mode2Raw_2352, frame.data(), static_cast<u32>(frame.size()), out));
}

TEST_CASE("frame_to_user: headerless MODE2 (2336) form 1 vs form 2") {
    u8 user[2048];
    for (int i = 0; i < 2048; ++i) user[i] = static_cast<u8>(i + 1);

    u8 form1[2336] = {};
    form1[2] = 0x00;
    std::memcpy(form1 + 8, user, 2048);
    u8 out[2048] = {};
    REQUIRE(frame_to_user(TrackType::Mode2Form1_2336, form1, sizeof form1, out));
    CHECK(std::memcmp(out, user, 2048) == 0);

    u8 form2[2336] = {};
    form2[2] = 0x20;
    CHECK_FALSE(frame_to_user(TrackType::Mode2Form1_2336, form2, sizeof form2, out));
}

TEST_CASE("frame_to_user: Audio and Unknown never produce filesystem data") {
    u8 buf[2352] = {};
    u8 out[2048];
    CHECK_FALSE(frame_to_user(TrackType::Audio, buf, sizeof buf, out));
    CHECK_FALSE(frame_to_user(TrackType::Unknown, buf, sizeof buf, out));
}

TEST_CASE("sniff_frame identifies MODE1 and MODE2 raw frames") {
    u8 user[2048] = {};
    auto m1 = make_mode1_frame(user);
    auto m2 = make_mode2_frame(user, /*form2=*/false);
    CHECK(sniff_frame(m1.data()) == TrackType::Mode1Raw_2352);
    CHECK(sniff_frame(m2.data()) == TrackType::Mode2Raw_2352);
}

TEST_CASE("sniff_frame returns Unknown without a sync pattern") {
    u8 garbage[2352];
    for (int i = 0; i < 2352; ++i) garbage[i] = static_cast<u8>(i);
    CHECK(sniff_frame(garbage) == TrackType::Unknown);
}
