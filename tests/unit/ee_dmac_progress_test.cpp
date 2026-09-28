// EE DMAC M8 transfer-progress model (lane T): MFIFO (ps2tek "DMAC MFIFO":
// the fromSPR ring at D_RBOR/D_RBSR, the drain channel following it, the
// empty stall and D_STAT.MEIS), a channel with no device running at bus pace
// with its data discarded, and a GIF DMA filling the 16-quadword PATH3 FIFO
// while PATH3 is masked (GIF_STAT.FQC), stalling with STR set until the mask
// lifts (Persona 3/4, Max Payne 2, Tales of the Abyss).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <algorithm>
#include <cstring>
#include <span>
#include <vector>

#include "common/counters.h"
#include "common/log.h"
#include "common/memory.h"
#include "common/savestate.h"
#include "common/scheduler.h"
#include "ee/ee_dmac.h"
#include "ee/ee_intc.h"
#include "ee/ee_regs.h"
#include "gs/gif.h"
#include "gs/gs.h"
#include "gs/gs_mem.h"
#include "gs/gs_raster.h"
#include "sif/sif.h"

using namespace ps2;
using namespace ps2::ee;

namespace {

struct RecSink final : DmaSink {
    std::vector<u128> got;
    size_t push(std::span<const u128> qw) override {
        got.insert(got.end(), qw.begin(), qw.end());
        return qw.size();
    }
    const char* name() const override { return "rec"; }
};

u128 qw4(u32 a, u32 b, u32 c, u32 d) {
    u128 q{};
    q.w[0] = a;
    q.w[1] = b;
    q.w[2] = c;
    q.w[3] = d;
    return q;
}
u128 tag(u32 id, u32 qwc, u32 addr = 0) { return qw4((qwc & 0xFFFFu) | (id << 28), addr, 0, 0); }
u128 dq(u32 n) { return qw4(0xD0000000u | n, n, n, n); }
bool same(const u128& a, const u128& b) { return std::memcmp(&a, &b, 16) == 0; }
void put(u8* base, u32 off, const u128& q) { std::memcpy(base + off, &q, 16); }

void run_to(Scheduler& s, Cycles t) {
    while (s.now() < t) s.advance_to(std::min(s.next_deadline(), t));
}

struct Fix {
    Scheduler sched;
    EeMemory ee;
    IopMemory iop;
    ::ps2::sif::Sif sif;
    EeDmac dmac;
    RecSink sink;
    Fix() : sif(sched, ee, iop), dmac(sched, IrqLine{}, ee, iop, sif) {
        sif.bind(sched);
        sif.reset();
        dmac.bind(sched);
        dmac.reset();
        sif.set_ee_dmac(&dmac);
        dmac.attach_sink(dmac::CH_GIF, &sink);
        dmac.attach_sink(dmac::CH_VIF1, &sink);
        g_counters.clear();
    }
    u32 reg(unsigned ch, u32 r) { return dmac.read32(dmac::channel_base(ch) + r); }
    void set(unsigned ch, u32 r, u32 v) { dmac.write32(dmac::channel_base(ch) + r, v); }
    bool running(unsigned ch) { return (dmac.chcr(ch) & dmac::chcr::STR) != 0; }
    void mfifo(u32 rbor, u32 rbsr, u32 mfd) {
        dmac.write32(dmac::D_RBOR, rbor);
        dmac.write32(dmac::D_RBSR, rbsr);
        dmac.write32(dmac::D_CTRL, dmac::ctrl::DMAE | (mfd << dmac::ctrl::MFD_SHIFT));
    }
    /// fromSPR normal transfer of `n` quadwords from SADR `sadr` to MADR `madr`.
    void from_spr(u32 sadr, u32 madr, u32 n) {
        set(dmac::CH_FROM_SPR, dmac::SADR, sadr);
        set(dmac::CH_FROM_SPR, dmac::MADR, madr);
        set(dmac::CH_FROM_SPR, dmac::QWC, n);
        set(dmac::CH_FROM_SPR, dmac::CHCR, dmac::chcr::STR);
    }
};

constexpr u32 kRing = 0x00100000u;
constexpr u32 kRbsr = 0x3F0u;  // 64 quadwords
constexpr u32 kChainGo = dmac::chcr::STR | dmac::chcr::DIR | dmac::chcr::MOD_CHAIN;

}  // namespace

TEST_CASE("EE DMAC MFIFO: an empty ring stalls the drain (STR set, MEIS); fromSPR fills it and the drain follows") {
    Fix f;
    f.mfifo(kRing, kRbsr, dmac::ctrl::MFD_GIF);
    f.set(dmac::CH_GIF, dmac::TADR, kRing);
    f.set(dmac::CH_GIF, dmac::QWC, 0);
    f.set(dmac::CH_GIF, dmac::CHCR, kChainGo);
    run_to(f.sched, 1000);
    CHECK(f.running(dmac::CH_GIF));
    CHECK(f.sink.got.empty());
    CHECK((f.dmac.stat() & dmac::stat::MEIS) != 0);
    f.dmac.write32(dmac::D_STAT, dmac::stat::MEIS);  // write 1 clears
    CHECK((f.dmac.stat() & dmac::stat::MEIS) == 0);

    put(f.ee.spr, 0x000, tag(dmatag::id::CNT, 2));
    put(f.ee.spr, 0x010, dq(1));
    put(f.ee.spr, 0x020, dq(2));
    put(f.ee.spr, 0x030, tag(dmatag::id::END, 1));
    put(f.ee.spr, 0x040, dq(3));
    f.from_spr(0, kRing, 5);
    run_to(f.sched, 2000);
    CHECK(!f.running(dmac::CH_FROM_SPR));
    CHECK(f.reg(dmac::CH_FROM_SPR, dmac::MADR) == kRing + 0x50u);
    CHECK(!f.running(dmac::CH_GIF));
    REQUIRE(f.sink.got.size() == 3u);
    CHECK(same(f.sink.got[0], dq(1)));
    CHECK(same(f.sink.got[2], dq(3)));
    CHECK(f.reg(dmac::CH_GIF, dmac::TADR) == kRing + 0x30u);
    CHECK(f.reg(dmac::CH_GIF, dmac::MADR) == kRing + 0x50u);
    CHECK((f.dmac.stat() & dmac::stat::MEIS) == 0);  // the drain never found it empty again
}

TEST_CASE("EE DMAC MFIFO: fromSPR writes and the drain's tags and data wrap inside D_RBOR | (addr & D_RBSR)") {
    Fix f;
    f.mfifo(kRing, kRbsr, dmac::ctrl::MFD_VIF1);
    put(f.ee.spr, 0x000, tag(dmatag::id::CNT, 3));
    put(f.ee.spr, 0x010, dq(1));
    put(f.ee.spr, 0x020, dq(2));
    put(f.ee.spr, 0x030, dq(3));
    put(f.ee.spr, 0x040, tag(dmatag::id::END, 0));
    f.from_spr(0, kRing + 0x3E0u, 5);  // two quadwords before the ring's end
    run_to(f.sched, 500);
    CHECK(f.reg(dmac::CH_FROM_SPR, dmac::MADR) == kRing + 0x30u);
    CHECK(same(*reinterpret_cast<const u128*>(f.ee.ram + kRing + 0x3F0u), dq(1)));
    CHECK(same(*reinterpret_cast<const u128*>(f.ee.ram + kRing + 0x000u), dq(2)));
    f.set(dmac::CH_VIF1, dmac::TADR, kRing + 0x3E0u);
    f.set(dmac::CH_VIF1, dmac::CHCR, kChainGo);
    run_to(f.sched, 1000);
    CHECK(!f.running(dmac::CH_VIF1));
    REQUIRE(f.sink.got.size() == 3u);
    CHECK(same(f.sink.got[1], dq(2)));
    CHECK(same(f.sink.got[2], dq(3)));
    CHECK(f.reg(dmac::CH_VIF1, dmac::TADR) == kRing + 0x20u);
}

TEST_CASE("EE DMAC MFIFO: the drain never reads data past fromSPR's MADR; a REF tag's data outside the ring goes on") {
    Fix f;
    f.mfifo(kRing, kRbsr, dmac::ctrl::MFD_GIF);
    // Only the tag arrives first: the drain reads it, then waits for its data.
    put(f.ee.spr, 0x000, tag(dmatag::id::CNT, 2));
    put(f.ee.spr, 0x010, dq(1));
    put(f.ee.spr, 0x020, dq(2));
    put(f.ee.spr, 0x030, tag(dmatag::id::REFE, 1, 0x8000));
    put(f.ee.ram, 0x8000, dq(9));
    f.set(dmac::CH_GIF, dmac::TADR, kRing);
    f.set(dmac::CH_GIF, dmac::CHCR, kChainGo);
    f.from_spr(0, kRing, 1);
    run_to(f.sched, 1000);
    CHECK(f.running(dmac::CH_GIF));
    CHECK(f.sink.got.empty());
    CHECK(f.reg(dmac::CH_GIF, dmac::QWC) == 2u);
    f.from_spr(0x10, kRing + 0x10u, 3);
    run_to(f.sched, 2000);
    CHECK(!f.running(dmac::CH_GIF));
    REQUIRE(f.sink.got.size() == 3u);
    CHECK(same(f.sink.got[2], dq(9)));
    // The REFE tag left TADR == fromSPR's MADR: MEIS is raised, the data still went.
    CHECK((f.dmac.stat() & dmac::stat::MEIS) != 0);
}

TEST_CASE("EE DMAC MFIFO: save/load with the drain stalled on an empty ring resumes when fromSPR writes") {
    Fix f;
    f.mfifo(kRing, kRbsr, dmac::ctrl::MFD_GIF);
    f.set(dmac::CH_GIF, dmac::TADR, kRing);
    f.set(dmac::CH_GIF, dmac::CHCR, kChainGo);
    run_to(f.sched, 300);
    MemoryStream save;
    f.sched.serialize(save);
    f.dmac.serialize(save);
    REQUIRE(save.ok());
    Fix g;
    MemoryStream load(save.data());
    g.sched.serialize(load);
    g.dmac.serialize(load);
    REQUIRE(load.ok());
    g.dmac.sync();
    put(g.ee.spr, 0x000, tag(dmatag::id::END, 1));
    put(g.ee.spr, 0x010, dq(7));
    g.from_spr(0, kRing, 2);
    run_to(g.sched, 600);
    CHECK(!g.running(dmac::CH_GIF));
    REQUIRE(g.sink.got.size() == 1u);
    CHECK(same(g.sink.got[0], dq(7)));
}

TEST_CASE("EE DMAC: a channel with no device runs at bus pace with its data discarded (counted), STR set until done") {
    Fix f;
    f.set(dmac::CH_SIF2, dmac::MADR, 0x1000);
    f.set(dmac::CH_SIF2, dmac::QWC, 4);
    f.set(dmac::CH_SIF2, dmac::CHCR, dmac::chcr::STR | dmac::chcr::DIR);
    CHECK(g_counters.get(Cat::stub, fnv1a32("ee.dmac: channel transfer with no device attached: paced, data discarded")) == 1);
    const Cycles q = EeDmac::kEeCyclesPerQw;
    run_to(f.sched, 4 * q - 1);  // M8: the first step ran at the STR write
    CHECK(f.running(dmac::CH_SIF2));
    CHECK(f.reg(dmac::CH_SIF2, dmac::QWC) == 0u);
    CHECK(f.reg(dmac::CH_SIF2, dmac::MADR) == 0x1040u);
    run_to(f.sched, 4 * q);
    CHECK(!f.running(dmac::CH_SIF2));
    CHECK((f.dmac.stat() & dmac::stat::cis(dmac::CH_SIF2)) != 0);
}

// --- GIF ch2 into the PATH3 FIFO --------------------------------------------------

namespace {

namespace GI = ::ps2::ee::gif;
namespace GT = ::ps2::ee::giftag;
namespace GR = ::ps2::ee::gs::reg;

struct GifFix {
    Scheduler sched;
    EeMemory ee;
    IopMemory iop;
    ::ps2::sif::Sif sif{sched, ee, iop};
    EeDmac dmac{sched, IrqLine{}, ee, iop, sif};
    Intc intc{IrqLine{}};
    ::ps2::gs::GsMemory gsm;
    ::ps2::gs::Rasterizer raster;
    ::ps2::gs::Gs gs{gsm, raster, intc};
    ::ps2::gs::Gif gif{gs};
    GifFix() {
        sif.bind(sched);
        sif.reset();
        dmac.bind(sched);
        dmac.reset();
        gs.reset();
        gif.reset();
        dmac.attach_sink(dmac::CH_GIF, &gif.path3_sink());
        gif.set_path_free_hook(this, &GifFix::on_free);  // what the Machine does for PATH3
    }
    static void on_free(void* self, unsigned path) {
        if (path == 3) static_cast<GifFix*>(self)->dmac.kick(dmac::CH_GIF);
    }
};

}  // namespace

TEST_CASE("EE DMAC + GIF: with PATH3 masked a GIF DMA fills the 16-quadword FIFO (FQC 16), stalls with STR set, drains on the unmask") {
    GifFix f;
    // One PACKED A+D packet of 19 TEXA writes (20 quadwords) at 0x1000.
    u128 t{};
    t.d[0] = 19u | GT::EOP | (u64{GT::FLG_PACKED} << GT::FLG_SHIFT) | (u64{1} << GT::NREG_SHIFT);
    t.d[1] = 0xE;
    put(f.ee.ram, 0x1000, t);
    for (u32 i = 0; i < 19; ++i) {
        u128 ad{};
        ad.d[0] = i + 1;
        ad.d[1] = GR::TEXA;
        put(f.ee.ram, 0x1010 + i * 16, ad);
    }
    f.gif.set_path3_vif_mask(true);
    f.dmac.write32(dmac::GIF_BASE + dmac::MADR, 0x1000);
    f.dmac.write32(dmac::GIF_BASE + dmac::QWC, 20);
    f.dmac.write32(dmac::GIF_BASE + dmac::CHCR, dmac::chcr::STR | dmac::chcr::DIR);
    // M8 (lane X): the first step runs at the STR write: the FIFO is full at once.
    CHECK(((f.gif.read32(GI::STAT) & GI::stat::FQC_MASK) >> GI::stat::FQC_SHIFT) == 16u);
    run_to(f.sched, 5000);
    const u32 st = f.gif.read32(GI::STAT);
    CHECK(((st & GI::stat::FQC_MASK) >> GI::stat::FQC_SHIFT) == 16u);
    CHECK((st & GI::stat::P3Q) != 0);
    CHECK((st & GI::stat::M3P) != 0);
    CHECK((f.dmac.chcr(dmac::CH_GIF) & dmac::chcr::STR) != 0);
    CHECK(f.dmac.qwc(dmac::CH_GIF) == 4u);
    CHECK(f.dmac.madr(dmac::CH_GIF) == 0x1100u);
    CHECK(f.gs.regs().r[GR::TEXA] == 0u);
    CHECK(f.gif.idle());  // a masked PATH3 between packets is no pending request (FLUSHA)

    f.gif.set_path3_vif_mask(false);  // drains the FIFO, then kicks the DMAC
    CHECK((f.gif.read32(GI::STAT) & GI::stat::FQC_MASK) == 0u);
    CHECK(f.gs.regs().r[GR::TEXA] == 15u);
    run_to(f.sched, 5000 + 16);
    CHECK((f.dmac.chcr(dmac::CH_GIF) & dmac::chcr::STR) == 0);
    CHECK(f.gs.regs().r[GR::TEXA] == 19u);
    CHECK(f.gif.read32(GI::STAT) == 0u);
}
