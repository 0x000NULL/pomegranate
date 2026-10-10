// H1 (DECISIONS #143): a save state is untrusted input. Values that later
// index a host array, size a buffer or divide are checked when the state
// loads, and a bad one fails the load instead of reaching the device.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <vector>

#include "common/savestate.h"
#include "gs/gs_mem.h"
#include "gs/gs_state.h"
#include "machine/machine.h"

using namespace ps2;

namespace {

MachineConfig quiet_cfg() {
    MachineConfig c;
    c.libc_fio_hook = false;
    return c;
}

template <class Dev>
std::vector<u8> saved(Dev& d) {
    MemoryStream ms;
    d.serialize(ms);
    REQUIRE(ms.ok());
    return ms.data();
}

template <class Dev>
bool loads(Dev& d, std::vector<u8> bytes) {
    MemoryStream ms(std::move(bytes));
    d.serialize(ms);
    return ms.ok();
}

void poke32(std::vector<u8>& b, size_t at, u32 v) {
    REQUIRE(at + 4 <= b.size());
    std::memcpy(&b[at], &v, 4);
}

u32 peek32(const std::vector<u8>& b, size_t at) {
    u32 v = 0;
    std::memcpy(&v, &b[at], 4);
    return v;
}

constexpr size_t kHdr = 12;  // tag, version, byte length

}  // namespace

TEST_CASE("state load: a bool byte other than 0/1 loads as true") {
    MemoryStream ld(std::vector<u8>{2});
    bool b = false;
    ld.value(b);
    CHECK(ld.ok());
    CHECK(b);
    MemoryStream sv;
    sv.value(b);
    CHECK(sv.data() == std::vector<u8>{1});
}

TEST_CASE("state load: IOP load-delay register past r31 is refused") {
    Machine m(quiet_cfg());
    m.iop_core().s.load_reg = 40;
    CHECK_FALSE(loads(m.iop_core(), saved(m.iop_core())));
    m.iop_core().s.load_reg = 31;
    CHECK(loads(m.iop_core(), saved(m.iop_core())));
}

TEST_CASE("state load: an IOP DMA transfer larger than IOP RAM is refused") {
    Machine m(quiet_cfg());
    std::vector<u8> b = saved(m.iop_dmac());
    const size_t pending = kHdr + 4 * sizeof(u32) * iop::IopDmac::kChannels;  // after madr, bcr, chcr, tadr
    CHECK(peek32(b, pending) == 0);
    poke32(b, pending, 0x40000001u);  // * 4 wraps to 4 bytes
    CHECK_FALSE(loads(m.iop_dmac(), b));
}

TEST_CASE("state load: SIO2 output DMA lengths that overrun the buffer are refused") {
    Machine m(quiet_cfg());
    std::vector<u8> b = saved(m.sio2());
    // send3/1/2, ctrl..istat, phase, in_fifo + len, in_dma + len + seen,
    // out_fifo + len + pos, out_dma: then out_dma_len_[16].
    const size_t lens = kHdr + 96 + 20 + 1 + 2052 + 2053 + 2056 + 2048;
    CHECK(peek32(b, 8) == lens - kHdr + 16 * 4 + 16);  // the layout this test assumes
    poke32(b, lens, 2048);
    poke32(b, lens + 4, 2048);  // each is in range; together twice the buffer
    CHECK_FALSE(loads(m.sio2(), b));
}

TEST_CASE("state load: an SPU2 voice counter past its block is refused") {
    Machine m(quiet_cfg());
    std::vector<u8> b = saved(m.spu2());
    const size_t counter = kHdr + 0x800 + iop::Spu2::kRamBytes + 8 + 8;  // regs, ram, tsa, cur, lsa
    CHECK(peek32(b, counter) == 0);
    poke32(b, counter, 0xFFFFF000u);
    CHECK_FALSE(loads(m.spu2(), b));
}

TEST_CASE("state load: an active GS transfer with no width is refused") {
    gs::GsMemory::Trx t;
    t.active = true;
    t.psm = gs::psm::CT32;
    t.w = 0;
    t.h = 4;
    gs::GsMemory::Trx u;
    CHECK_FALSE(loads(u, saved(t)));
    t.w = 8;
    CHECK(loads(u, saved(t)));
}
