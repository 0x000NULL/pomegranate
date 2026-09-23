#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <string>
#include <vector>

#include "common/bus.h"
#include "common/counters.h"
#include "common/log.h"
#include "common/memory.h"
#include "ee/ee_debug_exit.h"
#include "ee/ee_intc.h"
#include "ee/ee_io_hub.h"
#include "ee/ee_regs.h"
#include "ee/ee_sif_boundary.h"
#include "ee/ee_sio.h"
#include "ee/io_device.h"

using namespace ps2;
using namespace ps2::ee;

namespace {

/// Records every 32-bit access; reads return a value derived from the
/// address so a test can tell which word a lane came from.
struct RecDevice final : public IoDevice {
    struct Access {
        u32 addr;
        unsigned bytes;
        u32 value;
    };
    std::vector<Access> reads;
    std::vector<Access> writes;
    std::vector<Access> narrow_writes;
    u32 read_return = 0;
    bool addr_based = false;

    u32 read32(u32 addr) override {
        reads.push_back({addr, 4, 0});
        return addr_based ? (addr & 0xFFFFu) | 0xAA000000u : read_return;
    }
    void write32(u32 addr, u32 v) override { writes.push_back({addr, 4, v}); }
    void write_narrow(u32 addr, unsigned bytes, u32 v) override {
        narrow_writes.push_back({addr, bytes, v});
        IoDevice::write_narrow(addr, bytes, v);
    }
    const char* name() const override { return "test.dev"; }
};

struct DummyHandler final : public MmioHandler {
    u64 read(u32, unsigned) override { return 0; }
    void write(u32, unsigned, u64) override {}
    const char* name() const override { return "dummy"; }
};

struct Fix {
    EeMemory ee;
    IopMemory iop;
    EeBus bus;
    RecDevice timers, intc, sio, sif, exit;
    EeIoHub hub;
    Fix() : hub(timers, intc, sio, sif, exit) {
        bus.install_fixed_map(ee, iop);
        hub.attach(bus);
    }
};

}  // namespace

TEST_CASE("EE io hub: routes blocks to the right device") {
    Fix f;
    CHECK(f.hub.route(0x10000000u) == &f.timers);
    CHECK(f.hub.route(0x10001FFCu) == &f.timers);
    CHECK(f.hub.route(0x10002000u) == nullptr);  // IPU
    CHECK(f.hub.route(0x1000F000u) == &f.intc);
    CHECK(f.hub.route(0x1000F0FCu) == &f.intc);
    CHECK(f.hub.route(0x1000F100u) == &f.sio);
    CHECK(f.hub.route(0x1000F1C0u) == &f.sio);
    CHECK(f.hub.route(0x1000F200u) == &f.sif);  // SIF boundary device
    CHECK(f.hub.route(0x1000F2FCu) == &f.sif);
    CHECK(f.hub.route(0x1000F300u) == nullptr);  // MCH etc.
    CHECK(f.hub.route(0x1000FF00u) == &f.exit);
    CHECK(f.hub.route(0x1000FFF0u) == &f.exit);
    CHECK(f.hub.route(0xB000FFF0u) == &f.exit);  // alias bits ignored
    CHECK(f.hub.name() == std::string("ee.io"));
}

TEST_CASE("EE io hub: the three aliases reach one device with the physical address") {
    Fix f;
    f.bus.write<u32>(0x1000F010u, 0x111);
    f.bus.write<u32>(0x9000F010u, 0x222);
    f.bus.write<u32>(0xB000F010u, 0x333);
    REQUIRE(f.intc.writes.size() == 3);
    for (const auto& w : f.intc.writes) CHECK(w.addr == 0x1000F010u);
    CHECK(f.intc.writes[0].value == 0x111);
    CHECK(f.intc.writes[1].value == 0x222);
    CHECK(f.intc.writes[2].value == 0x333);

    f.intc.read_return = 0xCAFE;
    CHECK(f.bus.read<u32>(0x1000F000u) == 0xCAFE);
    CHECK(f.bus.read<u32>(0x9000F000u) == 0xCAFE);
    CHECK(f.bus.read<u32>(0xB000F000u) == 0xCAFE);
    REQUIRE(f.intc.reads.size() == 3);
    for (const auto& r : f.intc.reads) CHECK(r.addr == 0x1000F000u);
}

TEST_CASE("EE io hub: 8/16-bit reads extract the lane from the containing word") {
    Fix f;
    f.timers.read_return = 0x11223344u;
    CHECK(f.bus.read<u8>(0x10000010u) == 0x44);
    CHECK(f.bus.read<u8>(0x10000011u) == 0x33);
    CHECK(f.bus.read<u8>(0x10000012u) == 0x22);
    CHECK(f.bus.read<u8>(0x10000013u) == 0x11);
    CHECK(f.bus.read<u16>(0x10000010u) == 0x3344);
    CHECK(f.bus.read<u16>(0x10000012u) == 0x1122);
    CHECK(f.bus.read<u16>(0xB0000012u) == 0x1122);
    REQUIRE(f.timers.reads.size() == 7);
    for (const auto& r : f.timers.reads) CHECK(r.addr == 0x10000010u);
}

TEST_CASE("EE io hub: 8/16-bit writes go through write_narrow with the masked value") {
    Fix f;
    f.bus.write<u8>(0x1000F181u, 0x41);
    f.bus.write<u16>(0xB000F182u, 0xBEEF);
    REQUIRE(f.sio.narrow_writes.size() == 2);
    CHECK(f.sio.narrow_writes[0].addr == 0x1000F181u);
    CHECK(f.sio.narrow_writes[0].bytes == 1);
    CHECK(f.sio.narrow_writes[0].value == 0x41);
    CHECK(f.sio.narrow_writes[1].addr == 0x1000F182u);
    CHECK(f.sio.narrow_writes[1].bytes == 2);
    CHECK(f.sio.narrow_writes[1].value == 0xBEEF);
    // The IoDevice default lane-shifts into write32.
    REQUIRE(f.sio.writes.size() == 2);
    CHECK(f.sio.writes[0].addr == 0x1000F180u);
    CHECK(f.sio.writes[0].value == 0x4100u);
    CHECK(f.sio.writes[1].value == 0xBEEF0000u);
}

TEST_CASE("EE io hub: a 64-bit access spans two registers") {
    Fix f;
    f.timers.addr_based = true;
    CHECK(f.bus.read<u64>(0x10000800u) == ((u64(0xAA000804u) << 32) | 0xAA000800u));
    REQUIRE(f.timers.reads.size() == 2);
    CHECK(f.timers.reads[0].addr == 0x10000800u);
    CHECK(f.timers.reads[1].addr == 0x10000804u);

    f.bus.write<u64>(0x9000F000u, 0x1122334455667788ull);
    REQUIRE(f.intc.writes.size() == 2);
    CHECK(f.intc.writes[0].addr == 0x1000F000u);
    CHECK(f.intc.writes[0].value == 0x55667788u);
    CHECK(f.intc.writes[1].addr == 0x1000F004u);
    CHECK(f.intc.writes[1].value == 0x11223344u);
}

TEST_CASE("EE io hub: 128-bit access uses the inherited two-halves default") {
    Fix f;
    f.timers.addr_based = true;
    u128 q{};
    f.bus.read128(0x10001000u, q);
    CHECK(q.w[0] == 0xAA001000u);
    CHECK(q.w[1] == 0xAA001004u);
    CHECK(q.w[2] == 0xAA001008u);
    CHECK(q.w[3] == 0xAA00100Cu);
    u128 v{};
    v.w[0] = 1;
    v.w[1] = 2;
    v.w[2] = 3;
    v.w[3] = 4;
    f.bus.write128(0x1000F100u, v);
    REQUIRE(f.sio.writes.size() == 4);
    CHECK(f.sio.writes[3].addr == 0x1000F10Cu);
    CHECK(f.sio.writes[3].value == 4);
}

TEST_CASE("EE io hub: unrouted registers count under Cat::unmapped keyed by the register address") {
    Fix f;
    g_counters.clear();
    FILE* old = g_log.sink();
    g_log.set_sink(nullptr);
    CHECK(f.bus.read<u32>(0x10003020u) == 0);  // GIF_STAT
    CHECK(f.bus.read<u32>(0xB0003020u) == 0);  // same register via kseg1
    f.bus.write<u32>(0x1000E000u, 1);          // D_CTRL
    f.bus.write<u8>(0x1000F591u, 1);           // D_ENABLEW, narrow: keyed by the word
    CHECK(f.bus.read<u64>(0x1000F520u) == 0);  // D_ENABLER, wide: counted once
    CHECK(f.bus.read<u16>(0x1000F432u) == 0);  // MCH_DRD, narrow
    g_log.set_sink(old);
    CHECK(g_counters.get(Cat::unmapped, 0x10003020u) == 2);
    CHECK(g_counters.get(Cat::unmapped, 0x1000E000u) == 1);
    CHECK(g_counters.get(Cat::unmapped, 0x1000F590u) == 1);
    CHECK(g_counters.get(Cat::unmapped, 0x1000F520u) == 1);
    CHECK(g_counters.get(Cat::unmapped, 0x1000F430u) == 1);
    CHECK(g_counters.any_unimpl());
    CHECK(f.timers.reads.empty());
    CHECK(f.intc.reads.empty());
    g_counters.clear();
}

TEST_CASE("EE io hub: block 0xF2 reaches the SIF device at all three aliases") {
    Fix f;
    f.bus.write<u32>(0x1000F200u, 0x11);  // SIF_MSCOM, kuseg
    f.bus.write<u32>(0x9000F220u, 0x22);  // SIF_MSFLG, kseg0
    f.bus.write<u32>(0xB000F240u, 0x33);  // SIF_CTRL, kseg1
    REQUIRE(f.sif.writes.size() == 3);
    CHECK(f.sif.writes[0].addr == 0x1000F200u);
    CHECK(f.sif.writes[0].value == 0x11);
    CHECK(f.sif.writes[1].addr == 0x1000F220u);
    CHECK(f.sif.writes[1].value == 0x22);
    CHECK(f.sif.writes[2].addr == 0x1000F240u);
    CHECK(f.sif.writes[2].value == 0x33);
    f.sif.read_return = 0x40000;
    CHECK(f.bus.read<u32>(0x1000F230u) == 0x40000);  // SIF_SMFLG
    CHECK(f.bus.read<u32>(0x9000F230u) == 0x40000);
    CHECK(f.bus.read<u32>(0xB000F230u) == 0x40000);
    REQUIRE(f.sif.reads.size() == 3);
    for (const auto& r : f.sif.reads) CHECK(r.addr == 0x1000F230u);
    // Narrow and wide accesses go through the same device.
    f.bus.write<u16>(0x1000F242u, 0xBEEF);
    REQUIRE(f.sif.narrow_writes.size() == 1);
    CHECK(f.sif.narrow_writes[0].addr == 0x1000F242u);
    f.sif.addr_based = true;
    CHECK(f.bus.read<u64>(0xB000F260u) == ((u64(0xAA00F264u) << 32) | 0xAA00F260u));  // SIF_BD6
    CHECK(f.timers.reads.empty());
    CHECK(f.intc.reads.empty());
}

TEST_CASE("EE io hub: the real SifBoundary device counts like an unrouted block and reports the first access") {
    EeMemory ee;
    IopMemory iop;
    EeBus bus;
    bus.install_fixed_map(ee, iop);
    RecDevice timers, intc, sio, exit;
    struct Seen {
        int calls = 0;
        u32 addr = 0;
        bool write = false;
    } seen;
    SifBoundary sif(SifSink{&seen, [](void* self, u32 addr, bool write) {
                                auto* s = static_cast<Seen*>(self);
                                ++s->calls;
                                s->addr = addr;
                                s->write = write;
                            }});
    EeIoHub hub(timers, intc, sio, sif, exit);
    hub.attach(bus);
    g_counters.clear();
    FILE* old = g_log.sink();
    g_log.set_sink(nullptr);
    CHECK(bus.read<u32>(0xB000F230u) == 0);  // SIF_SMFLG reads 0 (no IOP yet)
    bus.write<u32>(0x1000F200u, 0x00080000u);
    bus.write<u8>(0x1000F241u, 1);
    CHECK(bus.read<u64>(0x1000F260u) == 0);
    g_log.set_sink(old);
    CHECK(sif.hit());
    CHECK(sif.first_addr() == 0x1000F230u);
    CHECK(!sif.first_was_write());
    CHECK(seen.calls == 1);  // the sink fires once, on the first access
    CHECK(seen.addr == 0x1000F230u);
    CHECK(!seen.write);
    CHECK(g_counters.get(Cat::unmapped, 0x1000F230u) == 1);
    CHECK(g_counters.get(Cat::unmapped, 0x1000F200u) == 1);
    CHECK(g_counters.get(Cat::unmapped, 0x1000F240u) == 1);  // narrow write keyed by the word
    CHECK(g_counters.get(Cat::unmapped, 0x1000F260u) == 1);  // 64-bit read: two words (0x260, 0x264)
    CHECK(g_counters.get(Cat::unmapped, 0x1000F264u) == 1);
    CHECK(g_counters.any_unimpl());
    CHECK(std::string(SifBoundary::register_name(0x1000F200u)) == "SIF_MSCOM");
    CHECK(std::string(SifBoundary::register_name(0x1000F244u)) == "SIF_CTRL");
    CHECK(std::string(SifBoundary::register_name(0x1000F2F0u)) == "SIF+");
    sif.reset();
    CHECK(!sif.hit());
    g_counters.clear();
}

TEST_CASE("EE io hub: page 0x1000F000 holds exactly 3 ranges after attach") {
    Fix f;
    // 3 hub ranges + 5 dummies = 8 = kMaxMmioRangesPerPage: a 9th would trip
    // PS2_ASSERT in the check build, so surviving five more proves three.
    DummyHandler d;
    for (unsigned i = 0; i < 5; ++i) f.bus.map_mmio(0x1000F800u + i * 0x10u, 0x10u, &d);
    // The hub still answers first for its own range.
    f.intc.read_return = 0x77;
    CHECK(f.bus.read<u32>(0x1000F000u) == 0x77);
    // And the same on the other two aliases' pages.
    for (unsigned i = 0; i < 5; ++i) f.bus.map_mmio(0x9000F800u + i * 0x10u, 0x10u, &d);
    for (unsigned i = 0; i < 5; ++i) f.bus.map_mmio(0xB000F800u + i * 0x10u, 0x10u, &d);
    CHECK(f.bus.read<u32>(0xB000F000u) == 0x77);
}

TEST_CASE("EE io hub: real devices behind the hub") {
    EeMemory ee;
    IopMemory iop;
    EeBus bus;
    bus.install_fixed_map(ee, iop);
    RecDevice timers;
    Intc intc(IrqLine{});
    Sio sio;
    int sink_code = -1;
    StopSink sink{&sink_code, [](void* self, int code) { *static_cast<int*>(self) = code; }};
    DebugExit exit(sink);
    SifBoundary sif(SifSink{});
    EeIoHub hub(timers, intc, sio, sif, exit);
    hub.attach(bus);

    bus.write<u32>(0xB000F010u, 0x201);  // toggle GS and TIMER0
    CHECK(bus.read<u32>(0x1000F010u) == 0x201);
    bus.write<u8>(0x1000F180u, 'o');
    bus.write<u8>(0x1000F180u, 'k');
    bus.write<u8>(0x1000F180u, '\n');
    CHECK(sio.captured() == "ok\n");
    bus.write<u32>(0x1000FFF0u, 42);
    CHECK(sink_code == 42);
    CHECK(exit.exited());
    CHECK(bus.read<u32>(0x9000FFF0u) == 42);
}
