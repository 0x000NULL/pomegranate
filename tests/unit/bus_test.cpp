#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <vector>

#include "common/bus.h"
#include "common/counters.h"
#include "common/memory.h"

using namespace ps2;

namespace {

struct TestMmioHandler final : public MmioHandler {
    explicit TestMmioHandler(const char* n) : n_(n) {}

    u64 read(u32 phys, unsigned bytes) override {
        last_phys = phys;
        last_bytes = bytes;
        ++read_count;
        return read_return;
    }
    void write(u32 phys, unsigned bytes, u64 value) override {
        last_phys = phys;
        last_bytes = bytes;
        last_value = value;
        ++write_count;
    }
    const char* name() const override { return n_; }

    const char* n_;
    u32 last_phys = 0;
    unsigned last_bytes = 0;
    u64 last_value = 0;
    u64 read_return = 0;
    int read_count = 0;
    int write_count = 0;
};

}  // namespace

TEST_CASE("EE bus: RAM aliases share one byte") {
    EeMemory ee;
    IopMemory iop;
    EeBus bus;
    bus.install_fixed_map(ee, iop);

    bus.write<u8>(0x00100000u, 0x42);
    CHECK(bus.read<u8>(0x00100000u) == 0x42);
    CHECK(bus.read<u8>(0x20100000u) == 0x42);
    CHECK(bus.read<u8>(0x30100000u) == 0x42);
    CHECK(bus.read<u8>(0x80100000u) == 0x42);
    CHECK(bus.read<u8>(0xA0100000u) == 0x42);

    bus.write<u8>(0xA0100001u, 0x99);
    CHECK(bus.read<u8>(0x00100001u) == 0x99);
}

TEST_CASE("EE bus: scratchpad is isolated from RAM") {
    EeMemory ee;
    IopMemory iop;
    EeBus bus;
    bus.install_fixed_map(ee, iop);

    bus.write<u32>(0x00100000u, 0xAAAAAAAAu);
    bus.write<u32>(0x70000000u, 0x55555555u);
    CHECK(bus.read<u32>(0x00100000u) == 0xAAAAAAAAu);
    CHECK(bus.read<u32>(0x70000000u) == 0x55555555u);
}

TEST_CASE("EE bus: read128/write128 ignore the low 4 address bits") {
    EeMemory ee;
    IopMemory iop;
    EeBus bus;
    bus.install_fixed_map(ee, iop);

    u128 v{};
    v.w[0] = 0x11111111u;
    v.w[1] = 0x22222222u;
    v.w[2] = 0x33333333u;
    v.w[3] = 0x44444444u;
    bus.write128(0x00200000u + 3u, v);  // misaligned by 3, must snap to +0

    u128 out{};
    bus.read128(0x00200000u + 9u, out);  // misaligned by 9, must also snap to +0
    CHECK(out.w[0] == 0x11111111u);
    CHECK(out.w[1] == 0x22222222u);
    CHECK(out.w[2] == 0x33333333u);
    CHECK(out.w[3] == 0x44444444u);
    CHECK(out.d[0] == v.d[0]);
    CHECK(out.d[1] == v.d[1]);
}

TEST_CASE("EE bus: two MMIO handlers on one page dispatch independently") {
    EeMemory ee;
    IopMemory iop;
    EeBus bus;
    bus.install_fixed_map(ee, iop);

    TestMmioHandler a("a"), b("b");
    bus.map_mmio(0x10000000u, 0x10u, &a);
    bus.map_mmio(0x10000800u, 0x10u, &b);

    a.read_return = 0x1234;
    CHECK(bus.read<u32>(0x10000004u) == 0x1234u);
    CHECK(a.last_phys == 0x10000004u);
    CHECK(a.last_bytes == 4u);
    CHECK(a.read_count == 1);
    CHECK(b.read_count == 0);

    bus.write<u16>(0x10000804u, 0xBEEFu);
    CHECK(b.last_phys == 0x10000804u);
    CHECK(b.last_bytes == 2u);
    CHECK(b.last_value == 0xBEEFu);
    CHECK(b.write_count == 1);
    CHECK(a.write_count == 0);

    // An address inside the page but outside both registered sub-ranges
    // behaves as unmapped, not as a hit on either handler.
    CHECK(bus.read<u32>(0x10000400u) == 0);
    CHECK(a.read_count == 1);
    CHECK(b.read_count == 0);
}

TEST_CASE("EE bus: a page holds up to 8 simultaneous MMIO ranges") {
    EeMemory ee;
    IopMemory iop;
    EeBus bus;
    bus.install_fixed_map(ee, iop);

    std::vector<TestMmioHandler> handlers;
    handlers.reserve(8);
    for (unsigned i = 0; i < 8; ++i) handlers.emplace_back("h");
    for (unsigned i = 0; i < 8; ++i) {
        bus.map_mmio(0x10001000u + i * 0x10u, 0x10u, &handlers[i]);
    }
    for (unsigned i = 0; i < 8; ++i) {
        handlers[i].read_return = 100 + i;
        CHECK(bus.read<u32>(0x10001000u + i * 0x10u) == 100 + i);
        CHECK(handlers[i].last_phys == 0x10001000u + i * 0x10u);
    }
}

TEST_CASE("EE bus: unmapped read returns 0 and counts once per access") {
    EeMemory ee;
    IopMemory iop;
    EeBus bus;
    bus.install_fixed_map(ee, iop);

    constexpr u32 addr = 0x05000000u;  // in kuseg, well past RAM and before any MMIO window
    const u32 id = addr >> 12;
    const u64 before = g_counters.get(Cat::unmapped, id);

    CHECK(bus.read<u32>(addr) == 0);
    CHECK(g_counters.get(Cat::unmapped, id) == before + 1);

    CHECK(bus.read<u32>(addr) == 0);
    CHECK(g_counters.get(Cat::unmapped, id) == before + 2);
}

TEST_CASE("EE bus: write to the BIOS page is dropped and RAM is untouched") {
    EeMemory ee;
    IopMemory iop;
    EeBus bus;
    bus.install_fixed_map(ee, iop);

    bus.write<u32>(0x00100000u, 0xCAFEBABEu);
    const u64 before = g_counters.get(Cat::unmapped, fnv1a32("readonly write"));

    bus.write<u32>(0x9FC00010u, 0xDEADBEEFu);  // kseg0 BIOS window
    CHECK(bus.read<u32>(0x9FC00010u) == 0);    // still zero: BIOS was never loaded and the write was dropped
    CHECK(g_counters.get(Cat::unmapped, fnv1a32("readonly write")) == before + 1);

    CHECK(bus.read<u32>(0x00100000u) == 0xCAFEBABEu);  // unrelated RAM word is unaffected
}

TEST_CASE("EE bus: HLE trampoline table") {
    EeMemory ee;
    IopMemory iop;
    EeBus bus;
    bus.install_fixed_map(ee, iop);

    CHECK(EeBus::trampoline_addr(3) == 0x9FC10030u);

    const u32 slot0 = bus.read<u32>(EeBus::trampoline_addr(0));
    const u32 slot255 = bus.read<u32>(EeBus::trampoline_addr(255));
    CHECK(slot0 == ((0x1000u << 6) | 0x0Du));
    CHECK(slot255 == ((0x10FFu << 6) | 0x0Du));

    // The three words following a slot's BREAK are NOPs.
    CHECK(bus.read<u32>(EeBus::trampoline_addr(0) + 4) == 0u);
    CHECK(bus.read<u32>(EeBus::trampoline_addr(0) + 8) == 0u);
    CHECK(bus.read<u32>(EeBus::trampoline_addr(0) + 12) == 0u);
}

TEST_CASE("EE bus: host_span respects region boundaries") {
    EeMemory ee;
    IopMemory iop;
    EeBus bus;
    bus.install_fixed_map(ee, iop);

    std::span<u8> ok = bus.host_span(0x00100000u, 16);
    REQUIRE(ok.size() == 16);
    CHECK(ok.data() == ee.ram + 0x100000);

    // The last 8 bytes of RAM, asking for 16 bytes runs off the end of the
    // buffer into unmapped territory.
    std::span<u8> crossed = bus.host_span(EeMemory::kRamSize - 8, 16);
    CHECK(crossed.empty());

    CHECK(bus.host_ptr(0x00100004u) == ee.ram + 0x100004);
    CHECK(bus.host_ptr(0x05000000u) == nullptr);  // unmapped
}

TEST_CASE("IOP bus: RAM mirrors and kseg0/kseg1 aliases") {
    IopMemory iop;
    std::vector<u8> bios(EeMemory::kBiosSize, 0);
    IopBus bus;
    bus.install_fixed_map(iop, bios.data());

    bus.write<u32>(0x00000010u, 0x12345678u);
    CHECK(bus.read<u32>(0x00000010u) == 0x12345678u);
    CHECK(bus.read<u32>(0x00200010u) == 0x12345678u);  // 2 MB mirror
    CHECK(bus.read<u32>(0x80000010u) == 0x12345678u);  // kseg0 alias
    CHECK(bus.read<u32>(0xA0000010u) == 0x12345678u);  // kseg1 alias
}

TEST_CASE("IOP bus: scratchpad handler enforces the 1 KB boundary") {
    IopMemory iop;
    std::vector<u8> bios(EeMemory::kBiosSize, 0);
    IopBus bus;
    bus.install_fixed_map(iop, bios.data());

    bus.write<u8>(0x1F800010u, 0xABu);
    CHECK(bus.read<u8>(0x1F800010u) == 0xABu);

    const u32 id = 0x1F800400u >> 12;
    const u64 before = g_counters.get(Cat::unmapped, id);
    bus.write<u8>(0x1F800400u, 0xCDu);  // past the 1 KB boundary: unmapped
    CHECK(bus.read<u8>(0x1F800400u) == 0);
    CHECK(g_counters.get(Cat::unmapped, id) > before);
}

TEST_CASE("IOP bus: an MMIO range registered at its physical address answers kseg0/kseg1 accesses") {
    IopMemory iop;
    std::vector<u8> bios(EeMemory::kBiosSize, 0);
    IopBus bus;
    bus.install_fixed_map(iop, bios.data());
    TestMmioHandler dev("iop.test");
    dev.read_return = 0x5A5A5A5Au;
    bus.map_mmio(0x1F801070u, 0x10u, &dev);

    CHECK(bus.read<u32>(0x1F801070u) == 0x5A5A5A5Au);  // physical
    CHECK(bus.read<u32>(0xBF801074u) == 0x5A5A5A5Au);  // kseg1 (what LLE drivers use)
    CHECK(dev.read_count == 2);
    bus.write<u32>(0x9F801078u, 7u);                    // kseg0
    CHECK(dev.write_count == 1);
    CHECK(dev.last_value == 7u);
}

TEST_CASE("EE bus: a store to VU1 micro memory lands, reaches the write hook and is refused by host_span_w (M12 S6)") {
    EeMemory ee;
    IopMemory iop;
    EeBus bus;
    bus.install_fixed_map(ee, iop);
    struct Seen {
        u32 vaddr = 0, bytes = 0;
        int n = 0;
    } seen;
    bus.set_vumem_write_hook(
        [](void* self, u32 vaddr, u32 bytes) {
            Seen* x = static_cast<Seen*>(self);
            x->vaddr = vaddr;
            x->bytes = bytes;
            ++x->n;
        },
        &seen);

    bus.write<u32>(0x11008010u, 0x12345678u);
    u32 v = 0;
    std::memcpy(&v, ee.vu1_micro + 0x10, 4);
    CHECK(v == 0x12345678u);
    CHECK(seen.n == 1);
    CHECK(seen.vaddr == 0x11008010u);
    CHECK(seen.bytes == 4);
    CHECK(bus.read<u32>(0x11008010u) == 0x12345678u);  // reads stay host-mapped (and alias)
    CHECK(bus.read<u32>(0xB1008010u) == 0x12345678u);

    u128 q{};
    q.d[0] = 1;
    q.d[1] = 2;
    bus.write128(0xB1008020u, q);  // the kseg1 alias, 128 bits
    CHECK(seen.n == 2);
    CHECK(seen.bytes == 16);
    u128 back{};
    bus.read128(0x11008020u, back);
    CHECK(back.d[0] == 1);
    CHECK(back.d[1] == 2);

    // A host-pointer writer must not bypass the hook: host_span_w refuses
    // the range; plain host_span (reads) and VU1 data memory are as before.
    CHECK(bus.host_span_w(0x11008000u, 16).empty());
    CHECK(!bus.host_span(0x11008000u, 16).empty());
    CHECK(!bus.host_span_w(0x1100C000u, 16).empty());
    bus.write<u32>(0x1100C000u, 1u);
    CHECK(seen.n == 2);  // data memory stays a plain host page
    CHECK(bus.read<u32>(0x1100C000u) == 1u);
}
