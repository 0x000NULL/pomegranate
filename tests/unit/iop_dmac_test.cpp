// IOP DMAC M8 progress model (lane T): slice blocks advance MADR / BCR.count
// as they go (nocash psx-spx "DMA Channels", PS1-lineage), per-slice DICR
// interrupts, chain-mode tags from TADR (ps2tek "IOP DMA"), step timing that
// never drifts with the caller's slice length, and save/load mid-transfer.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <vector>

#include "common/counters.h"
#include "common/memory.h"
#include "common/savestate.h"
#include "common/scheduler.h"
#include "iop/iop_dmac.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"

using namespace ps2;
using namespace ps2::iop;

namespace {

/// Records every data call (bytes per call) and their contents.
struct CallPort final : IopDmaPort {
    std::vector<u32> calls;
    std::vector<u8> data;
    u32 dones = 0;
    u32 dma_to_device(const u8* src, u32 bytes) override {
        calls.push_back(bytes);
        data.insert(data.end(), src, src + bytes);
        return bytes;
    }
    u32 dma_from_device(u8* dst, u32 bytes) override {
        calls.push_back(bytes);
        std::memset(dst, 0x5A, bytes);
        return bytes;
    }
    void dma_done() override { ++dones; }
};

struct DFix {
    Scheduler sched;
    IopIntc intc{CoreLine{}};
    IopMemory mem;
    IopDmac dmac{sched, intc, mem};
    DFix() {
        intc.reset();
        intc.set_mask(0xFFFFFFFFu);
        dmac.bind(sched);
        dmac.reset();
        g_counters.clear();
        dmac.write(dma::DMACEN, 4, dma::dmacen::ENABLE);
        dmac.write(dma::DMACINTEN, 4, dma::dmacinten::CHANNEL_IRQ_ENABLE);
        dmac.write(dma::DPCR, 4, 0x08888888u);
        dmac.write(dma::DPCR2, 4, 0x00888888u);
    }
    /// Advances in coarse slices (like the Machine at its worst).
    void run_to(Cycles t, Cycles slice = 2048) {
        while (sched.now() < t) sched.advance_to(std::min(sched.now() + slice, t));
    }
    u32 reg(unsigned ch, u32 off) { return dmac.read(dma::channel_base(ch) + off, 4); }
    void wreg(unsigned ch, u32 off, u32 v) { dmac.write(dma::channel_base(ch) + off, 4, v); }
};

constexpr unsigned kCh = dma::CH_SPU2_CORE0;  // channel 4 (DICR side)

}  // namespace

TEST_CASE("IOP DMAC: a slice transfer steps block by block - MADR and BCR.count progress, one data call at the end") {
    DFix f;
    CallPort port;
    f.dmac.attach_port(kCh, &port);
    for (u32 i = 0; i < 64; ++i) std::memcpy(f.mem.ram + 0x1000 + i * 4, &i, 4);
    f.dmac.write(dma::DICR, 4, dma::dicr::mask_bit(kCh) | dma::dicr::MASTER_ENABLE);
    f.wreg(kCh, dma::MADR, 0x1000);
    f.wreg(kCh, dma::BCR, (4u << 16) | 16u);  // 4 blocks of 16 words
    f.wreg(kCh, dma::CHCR, dma::chcr::START | dma::chcr::MODE_SLICE | dma::chcr::DIR);
    // Each block takes 16 * 8 = 128 cycles; nothing moves before a block ends.
    f.run_to(127, 1);
    CHECK(f.reg(kCh, dma::MADR) == 0x1000u);
    CHECK(f.reg(kCh, dma::BCR) == ((4u << 16) | 16u));
    f.run_to(128, 1);
    CHECK(f.reg(kCh, dma::MADR) == 0x1040u);
    CHECK(f.reg(kCh, dma::BCR) == ((3u << 16) | 16u));
    CHECK(port.calls.empty());
    f.run_to(3 * 128, 1);
    CHECK(f.reg(kCh, dma::MADR) == 0x10C0u);
    CHECK(f.reg(kCh, dma::BCR) == ((1u << 16) | 16u));
    CHECK(f.dmac.busy(kCh));
    // No per-slice interrupt without DICR bit 4.
    CHECK((f.dmac.read(dma::DICR, 4) & dma::dicr::flag_bit(kCh)) == 0u);
    f.run_to(4 * 128 - 1, 1);
    CHECK(f.dmac.busy(kCh));
    f.run_to(4 * 128, 1);
    CHECK_FALSE(f.dmac.busy(kCh));
    REQUIRE(port.calls.size() == 1u);
    CHECK(port.calls[0] == 256u);
    u32 v = 0;
    std::memcpy(&v, port.data.data() + 63 * 4, 4);
    CHECK(v == 63u);
    CHECK(f.reg(kCh, dma::MADR) == 0x1100u);  // psx-spx: the end address
    CHECK(f.reg(kCh, dma::BCR) == 16u);        // BA decremented to zero
    CHECK(port.dones == 1u);
    CHECK((f.dmac.read(dma::DICR, 4) & dma::dicr::flag_bit(kCh)) != 0u);
}

TEST_CASE("IOP DMAC: slice steps are timed from their own due time, not from a coarse caller slice") {
    DFix f;
    CallPort port;
    f.dmac.attach_port(kCh, &port);
    f.wreg(kCh, dma::BCR, (64u << 16) | 16u);  // 64 blocks x 128 cycles = 8192
    f.wreg(kCh, dma::CHCR, dma::chcr::START | dma::chcr::MODE_SLICE | dma::chcr::DIR);
    f.run_to(8191, 2048);
    CHECK(f.dmac.busy(kCh));
    f.run_to(8192, 2048);
    CHECK_FALSE(f.dmac.busy(kCh));
    CHECK(port.calls.size() == 1u);
}

TEST_CASE("IOP DMAC: DICR bit ch raises the channel flag after every slice block (ps2tek DICR 0-6)") {
    DFix f;
    CallPort port;
    f.dmac.attach_port(kCh, &port);
    f.dmac.write(dma::DICR, 4, (1u << kCh) | dma::dicr::mask_bit(kCh) | dma::dicr::MASTER_ENABLE);
    f.wreg(kCh, dma::BCR, (3u << 16) | 4u);
    f.wreg(kCh, dma::CHCR, dma::chcr::START | dma::chcr::MODE_SLICE | dma::chcr::DIR);
    f.run_to(4 * 8, 1);
    CHECK((f.dmac.read(dma::DICR, 4) & dma::dicr::flag_bit(kCh)) != 0u);
    CHECK((f.intc.stat() & (1u << intc::DMA)) != 0u);
    CHECK(f.dmac.busy(kCh));
    // Acknowledge; the next block raises it again.
    f.dmac.write(dma::DICR, 4, (1u << kCh) | dma::dicr::mask_bit(kCh) | dma::dicr::MASTER_ENABLE | dma::dicr::flag_bit(kCh));
    CHECK((f.dmac.read(dma::DICR, 4) & dma::dicr::flag_bit(kCh)) == 0u);
    f.run_to(2 * 4 * 8, 1);
    CHECK((f.dmac.read(dma::DICR, 4) & dma::dicr::flag_bit(kCh)) != 0u);
}

TEST_CASE("IOP DMAC: chain mode walks TADR tags, one data call per tag, IRQ tags and END (ps2tek)") {
    DFix f;
    CallPort port;
    f.dmac.attach_port(kCh, &port);
    auto put = [&](u32 a, u32 v) { std::memcpy(f.mem.ram + a, &v, 4); };
    // Tag 0: 2 words at 0x3000, IRQ. Tag 1: 3 words at 0x4000, END.
    put(0x2000, 0x3000u | dma::tag::IRQ);
    put(0x2004, 2);
    put(0x2008, 0x4000u | dma::tag::END);
    put(0x200C, 3);
    for (u32 i = 0; i < 2; ++i) put(0x3000 + i * 4, 0x100 + i);
    for (u32 i = 0; i < 3; ++i) put(0x4000 + i * 4, 0x200 + i);
    f.dmac.write(dma::DICR, 4, dma::dicr::mask_bit(kCh) | dma::dicr::MASTER_ENABLE);
    f.dmac.write(dma::DICR2, 4, dma::dicr2::tag_irq_bit(kCh));
    f.wreg(kCh, dma::TADR, 0x2000);
    f.wreg(kCh, dma::CHCR, dma::chcr::START | dma::chcr::MODE_CHAIN | dma::chcr::DIR);
    CHECK(f.reg(kCh, dma::TADR) == 0x2008u);  // the first tag is read at the start
    CHECK(f.reg(kCh, dma::MADR) == 0x3000u);
    f.run_to(2 * 8, 1);
    REQUIRE(port.calls.size() == 1u);
    CHECK(port.calls[0] == 8u);
    CHECK((f.dmac.read(dma::DICR, 4) & dma::dicr::flag_bit(kCh)) != 0u);  // the IRQ tag
    CHECK(f.dmac.busy(kCh));
    CHECK(f.reg(kCh, dma::TADR) == 0x2010u);
    CHECK(f.reg(kCh, dma::MADR) == 0x4000u);
    f.run_to(2 * 8 + 3 * 8, 1);
    CHECK_FALSE(f.dmac.busy(kCh));
    REQUIRE(port.calls.size() == 2u);
    CHECK(port.calls[1] == 12u);
    u32 v = 0;
    std::memcpy(&v, port.data.data() + 8 + 8, 4);
    CHECK(v == 0x202u);
    CHECK(f.reg(kCh, dma::MADR) == 0x400Cu);
}

TEST_CASE("IOP DMAC: a device-to-RAM slice transfer writes RAM at the end; save/load mid-transfer resumes identically") {
    DFix f;
    CallPort port;
    f.dmac.attach_port(dma::CH_SIO2_OUT, &port);
    f.wreg(dma::CH_SIO2_OUT, dma::MADR, 0x5000);
    f.wreg(dma::CH_SIO2_OUT, dma::BCR, (2u << 16) | 8u);
    f.wreg(dma::CH_SIO2_OUT, dma::CHCR, dma::chcr::START | dma::chcr::MODE_SLICE);
    f.run_to(8 * 8, 1);
    CHECK(f.reg(dma::CH_SIO2_OUT, dma::MADR) == 0x5020u);
    CHECK(f.mem.ram[0x5000] == 0u);

    MemoryStream save;
    f.sched.serialize(save);
    f.dmac.serialize(save);
    REQUIRE(save.ok());
    DFix g;
    CallPort port2;
    g.dmac.attach_port(dma::CH_SIO2_OUT, &port2);
    MemoryStream load(save.data());
    g.sched.serialize(load);
    g.dmac.serialize(load);
    REQUIRE(load.ok());
    for (DFix* x : {&f, &g}) x->run_to(16 * 8 - 1, 1);
    CHECK(g.dmac.busy(dma::CH_SIO2_OUT));
    for (DFix* x : {&f, &g}) x->run_to(16 * 8, 1);
    CHECK_FALSE(f.dmac.busy(dma::CH_SIO2_OUT));
    CHECK_FALSE(g.dmac.busy(dma::CH_SIO2_OUT));
    CHECK(f.mem.ram[0x5000] == 0x5Au);
    CHECK(g.mem.ram[0x503C] == 0x5Au);
    CHECK(g.reg(dma::CH_SIO2_OUT, dma::MADR) == 0x5040u);
    CHECK(g.reg(dma::CH_SIO2_OUT, dma::BCR) == 8u);
}
