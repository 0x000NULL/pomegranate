#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstdio>
#include <cstring>
#include <string>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_regs.h"
#include "ee/ee_sio.h"

using namespace ps2;
using namespace ps2::ee;

namespace {

/// Routes the log to a temp file for the test's lifetime and hands back
/// everything written so far.
struct LogCapture {
    FILE* f;
    FILE* old_sink;
    u64 old_mask;
    LogCapture() : f(std::tmpfile()), old_sink(g_log.sink()), old_mask(g_log.mask()) {
        g_log.set_sink(f);
        g_log.enable(LogCh::ee_stdout);
    }
    ~LogCapture() {
        g_log.set_sink(old_sink);
        if (!(old_mask & (1ull << static_cast<unsigned>(LogCh::ee_stdout)))) g_log.disable(LogCh::ee_stdout);
        if (f) std::fclose(f);
    }
    std::string text() {
        std::string out;
        if (!f) return out;
        std::fflush(f);
        std::rewind(f);
        char buf[512];
        size_t n;
        while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) out.append(buf, n);
        std::fseek(f, 0, SEEK_END);
        return out;
    }
    int lines() {
        const std::string t = text();
        int count = 0;
        for (char c : t) count += (c == '\n');
        return count;
    }
};

void send(Sio& sio, const char* s) {
    for (const char* p = s; *p; ++p) sio.write_narrow(sio::TXFIFO, 1, static_cast<u8>(*p));
}

}  // namespace

TEST_CASE("EE sio: bytes stored to TXFIFO are captured and logged per line") {
    LogCapture cap;
    Sio sio;
    sio.reset();
    send(sio, "hello\nwor");
    CHECK(sio.captured() == "hello\nwor");
    std::string t = cap.text();
    CHECK(t.find("hello") != std::string::npos);
    CHECK(t.find("wor") == std::string::npos);  // partial line still buffered
    CHECK(cap.lines() == 1);
    send(sio, "ld\n");
    CHECK(sio.captured() == "hello\nworld\n");
    t = cap.text();
    CHECK(t.find("world") != std::string::npos);
    CHECK(cap.lines() == 2);
    CHECK(t.find("ee.stdout") != std::string::npos);
}

TEST_CASE("EE sio: flush emits a pending partial line") {
    LogCapture cap;
    Sio sio;
    send(sio, "partial");
    CHECK(cap.lines() == 0);
    sio.flush();
    CHECK(cap.lines() == 1);
    CHECK(cap.text().find("partial") != std::string::npos);
    sio.flush();  // nothing pending: nothing emitted
    CHECK(cap.lines() == 1);
    CHECK(sio.captured() == "partial");
}

TEST_CASE("EE sio: a partial line of 512 bytes is force-flushed") {
    LogCapture cap;
    Sio sio;
    for (size_t i = 0; i < Sio::kMaxLine - 1; ++i) sio.write_narrow(sio::TXFIFO, 1, 'x');
    CHECK(cap.lines() == 0);
    sio.write_narrow(sio::TXFIFO, 1, 'y');
    CHECK(cap.lines() == 1);
    CHECK(sio.captured().size() == Sio::kMaxLine);
    CHECK(sio.captured().back() == 'y');
}

TEST_CASE("EE sio: a 32-bit store sends the low byte; 16-bit likewise") {
    LogCapture cap;
    Sio sio;
    sio.write32(sio::TXFIFO, 0x12345641u);
    sio.write_narrow(sio::TXFIFO, 2, 0x4342u);
    sio.write_narrow(sio::TXFIFO + 1, 1, 0x44u);  // `sb` at an odd byte of the port
    CHECK(sio.captured() == "ABD");
}

TEST_CASE("EE sio: idle status values and latched control registers") {
    Sio sio;
    sio.reset();
    CHECK(sio.read32(sio::ISR) == sio::isr::TX_EMPTY);
    CHECK(sio.read32(sio::LSR) == 0);
    CHECK(sio.read32(sio::RXFIFO) == 0);
    CHECK(sio.read32(sio::TXFIFO) == 0);
    sio.write32(sio::LCR, 0x33);
    sio.write32(sio::IER, 0x05);
    sio.write32(sio::FCR, 0x07);
    sio.write32(sio::BGR, 0x1234);
    CHECK(sio.read32(sio::LCR) == 0x33);
    CHECK(sio.read32(sio::IER) == 0x05);
    CHECK(sio.read32(sio::FCR) == 0x07);
    CHECK(sio.read32(sio::BGR) == 0x1234);
    // Read-only and reserved offsets ignore writes; the +4 words read 0.
    sio.write32(sio::LSR, 0xFF);
    sio.write32(sio::ISR, 0xFF);
    CHECK(sio.read32(sio::LSR) == 0);
    CHECK(sio.read32(sio::ISR) == sio::isr::TX_EMPTY);
    CHECK(sio.read32(sio::LCR + 4) == 0);
    CHECK(sio.read32(0x1000F1F0u) == 0);
    sio.write32(0x1000F1F0u, 1);
    CHECK(sio.captured().empty());
    // A narrow write to a latch takes the IoDevice default (lane shift).
    sio.write_narrow(sio::BGR + 1, 1, 0x56);
    CHECK(sio.read32(sio::BGR) == 0x5600);
}

TEST_CASE("EE sio: no access is ever counted as unimplemented") {
    Sio sio;
    g_counters.clear();
    for (u32 off = 0; off < 0x100; off += 4) {
        (void)sio.read32(sio::BASE + off);
        if (off != (sio::TXFIFO - sio::BASE)) sio.write32(sio::BASE + off, 0);
    }
    CHECK(g_counters.total(Cat::unmapped) == 0);
    CHECK(g_counters.total(Cat::stub) == 0);
    CHECK(sio.captured().empty());
}

TEST_CASE("EE sio: serialize round trip keeps the capture and the partial line") {
    LogCapture cap;
    Sio a;
    a.write32(sio::BGR, 0x77);
    send(a, "line one\nhalf");
    MemoryStream save;
    a.serialize(save);
    REQUIRE(save.ok());

    Sio b;
    MemoryStream load(save.data());
    b.serialize(load);
    REQUIRE(load.ok());
    CHECK(b.captured() == "line one\nhalf");
    CHECK(b.read32(sio::BGR) == 0x77);
    const int before = cap.lines();
    send(b, " done\n");
    CHECK(b.captured() == "line one\nhalf done\n");
    CHECK(cap.lines() == before + 1);
    CHECK(cap.text().find("half done") != std::string::npos);

    // reset drops the capture.
    b.reset();
    CHECK(b.captured().empty());
    CHECK(b.read32(sio::BGR) == 0);
}
