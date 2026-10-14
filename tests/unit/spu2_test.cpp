// SPU2 (lane S, M6): registers, SPU RAM transfers, voices (KON -> output,
// loop flags/ENDX/NAX), the IRQA check, AutoDMA pacing through the IOP DMAC,
// reverb and save state. Expected values are hand-computed from the rules in
// src/iop/spu2/*.cpp (the arithmetic is spelled out next to each CHECK).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <algorithm>
#include <cstring>
#include <vector>

#include "common/audio.h"
#include "common/counters.h"
#include "common/memory.h"
#include "common/savestate.h"
#include "common/scheduler.h"
#include "iop/iop_dmac.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"
#include "iop/spu2/spu2.h"

using namespace ps2;
using namespace ps2::iop;

namespace {

struct IrqRec {
    bool level = false;
    int rises = 0;
};
void irq_fn(void* self, bool level) {
    auto* r = static_cast<IrqRec*>(self);
    if (level && !r->level) ++r->rises;
    r->level = level;
}

struct CaptureSink final : AudioSink {
    std::vector<s16> lr;
    void push(const s16* p, u32 frames) override { lr.insert(lr.end(), p, p + frames * 2); }
};

constexpr Cycles kS = Spu2::kCyclesPerSample;

struct Fix {
    Scheduler sched;
    Cycles clock = 0;
    IrqRec rec;
    IopIntc intc;
    Spu2 spu2;
    CaptureSink sink;

    Fix() : intc(CoreLine{&rec, &irq_fn}), spu2(intc, &clock) {
        intc.reset();
        intc.set_mask(0xFFFFFFFFu);
        spu2.bind(sched);
        spu2.reset();
        spu2.set_sink(&sink);
        g_counters.clear();
    }
    void w(u32 a, u32 v) { spu2.write(a, 2, v); }
    u32 r(u32 a) { return spu2.read(a, 2); }
    void wc(unsigned c, u32 off, u32 v) { w(spu2::core::reg(c, off), v); }
    u32 rc(unsigned c, u32 off) { return r(spu2::core::reg(c, off)); }
    void wv(unsigned c, unsigned v, u32 off, u32 val) { w(spu2::voice::reg(c, v, off), val); }
    void wva(unsigned c, unsigned v, u32 off, u32 val) { w(spu2::voice::addr_reg(c, v, off), val); }
    u32 rva(unsigned c, unsigned v, u32 off) { return r(spu2::voice::addr_reg(c, v, off)); }
    void wvol(unsigned c, u32 off, u32 v) { w(spu2::vol::base(c) + off, v); }
    /// PIO-write halfwords at SPU RAM halfword address `hw`.
    void poke(unsigned c, u32 hw, const u16* data, unsigned n) {
        wc(c, spu2::core::TSA_HI, hw >> 16);
        wc(c, spu2::core::TSA_LO, hw & 0xFFFF);
        for (unsigned i = 0; i < n; ++i) wc(c, spu2::core::DATA, data[i]);
    }
    /// One ADPCM block: header, flags, 14 data bytes.
    void block(unsigned c, u32 hw, u8 header, u8 flags, const u8* data14) {
        u16 h[8];
        h[0] = static_cast<u16>(header | (flags << 8));
        for (unsigned i = 0; i < 7; ++i) h[1 + i] = static_cast<u16>(data14[2 * i] | (data14[2 * i + 1] << 8));
        poke(c, hw, h, 8);
    }
    /// Advance the IOP clock by n samples and catch the SPU2 up.
    void run(u64 n) {
        clock += static_cast<Cycles>(n) * kS;
        spu2.run_to(clock);
    }
};

}  // namespace

// --- registers and transfers -----------------------------------------------------

TEST_CASE("SPU2: generic register store/readback (per core)") {
    Fix f;
    f.wc(0, spu2::core::MMIX, 0x1234u);
    f.wc(1, spu2::core::MMIX, 0x5678u);
    CHECK(f.rc(0, spu2::core::MMIX) == 0x1234u);
    CHECK(f.rc(1, spu2::core::MMIX) == 0x5678u);
}

TEST_CASE("SPU2: TSA/DATA are halfword addressed and auto-increment") {
    Fix f;
    f.wc(0, spu2::core::TSA_HI, 0);
    f.wc(0, spu2::core::TSA_LO, 0x2800);  // freesd: TSA_LO = 0x5000 >> 1 for byte 0x5000
    f.wc(0, spu2::core::DATA, 0x1234u);
    f.wc(0, spu2::core::DATA, 0x5678u);
    CHECK(f.rc(0, spu2::core::TSA_LO) == 0x2802u);
    CHECK(f.spu2.ram()[0x5000] == 0x34);
    CHECK(f.spu2.ram()[0x5003] == 0x56);
    f.wc(0, spu2::core::TSA_LO, 0x2800);
    CHECK(f.rc(0, spu2::core::DATA) == 0x1234u);
    CHECK(f.rc(0, spu2::core::DATA) == 0x5678u);
}

TEST_CASE("SPU2: DMA port (ch4/ch7) stores into SPU RAM at TSA (halfwords)") {
    Fix f;
    f.wc(1, spu2::core::TSA_HI, 1);
    f.wc(1, spu2::core::TSA_LO, 0x0200);
    IopDmaPort& p = f.spu2.port(1);
    const u8 src[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
    CHECK(p.dma_to_device(src, 8) == 8u);
    CHECK(f.spu2.ram()[0x20400] == 0x11);  // halfword 0x10200 = byte 0x20400
    CHECK(f.rc(1, spu2::core::TSA_LO) == 0x0204u);
    f.wc(1, spu2::core::TSA_LO, 0x0200);
    CHECK(f.rc(1, spu2::core::DATA) == 0x2211u);
    CHECK(f.rc(1, spu2::core::DATA) == 0x4433u);
}

TEST_CASE("SPU2: IRQA hit raises INTC SPU (9) only with ATTR IRQ enable; latched until bit 6 clears") {
    Fix f;
    f.wc(0, spu2::core::IRQA_HI, 0);
    f.wc(0, spu2::core::IRQA_LO, 0x300);
    const u16 d = 0x1111;
    f.poke(0, 0x300, &d, 1);  // ATTR bit 6 clear: ignored
    CHECK((f.intc.stat() & (1u << intc::SPU)) == 0);
    f.wc(0, spu2::core::ATTR, 0x40);
    f.poke(0, 0x2FF, &d, 1);  // one below: no hit
    CHECK(f.rec.rises == 0);
    f.poke(0, 0x300, &d, 1);
    CHECK((f.intc.stat() & (1u << intc::SPU)) != 0);
    CHECK(f.rec.rises == 1);
    CHECK((f.r(spu2::spdif::IRQINFO) & 0xCu) == 0x4u);  // core 0
    CHECK((f.rc(0, spu2::core::STATX) & 0x40u) != 0);
    // A second hit while latched does not pulse again.
    f.intc.ack(intc::SPU);
    f.poke(0, 0x300, &d, 1);
    CHECK((f.intc.stat() & (1u << intc::SPU)) == 0);
    // Clearing bit 6 (libsd's handler) acknowledges; re-enabling re-arms.
    f.wc(0, spu2::core::ATTR, 0);
    CHECK((f.r(spu2::spdif::IRQINFO) & 0xCu) == 0u);
    f.wc(0, spu2::core::ATTR, 0x40);
    f.poke(0, 0x300, &d, 1);
    CHECK((f.intc.stat() & (1u << intc::SPU)) != 0);
    CHECK(f.spu2.irqs() == 2u);
}

TEST_CASE("SPU2: STATX bit 7 follows the ATTR transfer mode, bit 10 always clear") {
    Fix f;
    CHECK((f.rc(0, spu2::core::STATX) & 0x7FFu) == 0u);  // reset-wait loops pass
    f.wc(0, spu2::core::ATTR, 0x8020);                    // DMA write mode
    CHECK((f.rc(0, spu2::core::STATX) & 0x480u) == 0x80u);
    f.wc(0, spu2::core::ATTR, 0x8000);
    CHECK((f.rc(0, spu2::core::STATX) & 0x7FFu) == 0u);
}

// --- voices -----------------------------------------------------------------------

namespace {
/// Core 1, voice 0 routed to the dry output at volume/master 0x3FFF (=
/// 32766), attack rate 0 linear, SL 15, sustain rate 0x7F (hold).
void setup_voice(Fix& f, unsigned c, unsigned v, u32 ssa) {
    f.wc(c, spu2::core::MMIX, spu2::mmix::VOICE_DRY_L | spu2::mmix::VOICE_DRY_R);
    f.wc(c, spu2::core::VMIXL_HI, 1u << v);
    f.wc(c, spu2::core::VMIXR_HI, 1u << v);
    f.wv(c, v, spu2::voice::VOLL, 0x3FFF);
    f.wv(c, v, spu2::voice::VOLR, 0x3FFF);
    f.wv(c, v, spu2::voice::PITCH, 0x1000);
    f.wv(c, v, spu2::voice::ADSR1, 0x000F);
    f.wv(c, v, spu2::voice::ADSR2, 0x1FC0);
    f.wvol(c, spu2::vol::MVOLL, 0x3FFF);
    f.wvol(c, spu2::vol::MVOLR, 0x3FFF);
    f.wva(c, v, spu2::voice::SSA_HI, ssa >> 16);
    f.wva(c, v, spu2::voice::SSA_LO, ssa & 0xFFFF);
}
}  // namespace

TEST_CASE("SPU2: KON -> output of a known block at pitch 0x1000") {
    Fix f;
    // Filter 0, shift 0: samples 4096 * {1, 2, 3, 4}, then 24 zeros; flags
    // START|REPEAT|END (loops on itself).
    const u8 data[14] = {0x21, 0x43};
    f.block(1, 0x2800, 0x00, 7, data);
    setup_voice(f, 1, 0, 0x2800);
    f.wc(1, spu2::core::KON_HI, 1);
    CHECK(f.spu2.keyons() == 1u);
    f.run(6);
    REQUIRE(f.sink.lr.size() == 12u);
    // Sample k plays the decoded sample k-1 (linear interpolation at
    // fraction 0 = the previous sample): envelope after this sample's tick
    // is 14336, 28672, 32767, 32767...; voice = s * env >> 15, then the
    // voice volume and the master volume (32766 each):
    //   k=1: 4096*28672>>15 = 3584 -> 3583 -> 3582
    //   k=2: 8192*32767>>15 = 8191 -> 8190 -> 8189
    //   k=3: 12288*32767>>15 = 12287 -> 12286 -> 12285
    //   k=4: 16384*32767>>15 = 16383 -> 16382 -> 16381
    const s16 want[6] = {0, 3582, 8189, 12285, 16381, 0};
    // REQUIRE does not abort under DOCTEST_CONFIG_NO_EXCEPTIONS: never index
    // past what the sink received.
    for (unsigned k = 0; k < 6 && 2 * k + 1 < f.sink.lr.size(); ++k) {
        CHECK(f.sink.lr[2 * k] == want[k]);
        CHECK(f.sink.lr[2 * k + 1] == want[k]);
    }
    CHECK(f.r(spu2::voice::reg(1, 0, spu2::voice::ENVX)) == 0x7FFFu);
    CHECK(f.r(spu2::voice::reg(1, 0, spu2::voice::VOLXL)) == 0x7FFEu);
    CHECK(f.spu2.samples() == 6u);
}

TEST_CASE("SPU2: core output is captured into its SPU RAM ring two samples at a time") {
    Fix f;
    // The KON test's voice on core 1: before the master volume, the n-th
    // tick (counted from 1) outputs 0, 3583, 8190, 12286, 16382 for n = 1..5
    // and lands at ring index n & 1FFh; an even tick is held and written
    // together with the odd one after it.
    const u8 data[14] = {0x21, 0x43};
    f.block(1, 0x2800, 0x00, 7, data);
    setup_voice(f, 1, 0, 0x2800);
    f.wc(1, spu2::core::KON_HI, 1);
    const u8* ram = f.spu2.ram();
    auto cap = [&](u32 hw) { return static_cast<s16>(ram[2 * hw] | (ram[2 * hw + 1] << 8)); };
    const u32 l = spu2::capture::CORE_STRIDE + spu2::capture::OUT_L;
    const u32 r = spu2::capture::CORE_STRIDE + spu2::capture::OUT_R;
    f.run(4);
    CHECK(cap(l + 2) == 3583);
    CHECK(cap(l + 3) == 8190);
    CHECK(cap(r + 3) == 8190);
    CHECK(cap(l + 4) == 0);  // tick 4 is held until tick 5
    f.run(1);
    CHECK(cap(l + 4) == 12286);
    CHECK(cap(l + 5) == 16382);
    CHECK(cap(spu2::capture::OUT_L + 3) == 0);  // core 0 plays nothing
}

TEST_CASE("SPU2: loop flags - NAX walks blocks, END without REPEAT sets ENDX and silences") {
    Fix f;
    const u8 d[14] = {0x11};  // non-zero first samples
    f.block(0, 0x3000, 0x00, 4, d);  // START
    f.block(0, 0x3008, 0x00, 0, d);
    f.block(0, 0x3010, 0x00, 1, d);  // END, no REPEAT
    setup_voice(f, 0, 5, 0x3000);
    f.wc(0, spu2::core::KON_HI, 1u << 5);
    CHECK(f.rva(0, 5, spu2::voice::NAX_LO) == 0x3000u);
    f.run(27);
    CHECK(f.rva(0, 5, spu2::voice::NAX_LO) == 0x3000u);
    f.run(1);  // 28 samples at pitch 0x1000 = one block
    CHECK(f.rva(0, 5, spu2::voice::NAX_LO) == 0x3008u);
    f.run(28);
    CHECK(f.rva(0, 5, spu2::voice::NAX_LO) == 0x3010u);
    CHECK(f.rc(0, spu2::core::ENDX_HI) == 0u);
    f.run(28);
    CHECK(f.rc(0, spu2::core::ENDX_HI) == (1u << 5));
    CHECK(f.rva(0, 5, spu2::voice::NAX_LO) == 0x3000u);   // back to LSA (the START block)
    CHECK(f.rva(0, 5, spu2::voice::LSAX_LO) == 0x3000u);
    CHECK(f.r(spu2::voice::reg(0, 5, spu2::voice::ENVX)) == 0u);
    // ENDX write clears; KON clears the voice's bit too.
    f.wc(0, spu2::core::ENDX_HI, 0);
    CHECK(f.rc(0, spu2::core::ENDX_HI) == 0u);
    // Voice 20 lives in the _LO halves (bit 4).
    f.block(0, 0x3100, 0x00, 3, d);  // END|REPEAT
    setup_voice(f, 0, 20, 0x3100);
    f.wc(0, spu2::core::KON_LO, 1u << 4);
    f.run(28);
    CHECK(f.rc(0, spu2::core::ENDX_LO) == (1u << 4));
    CHECK(f.r(spu2::voice::reg(0, 20, spu2::voice::ENVX)) == 0x7FFFu);  // repeat keeps playing
}

TEST_CASE("SPU2: software LSAX overrides the loop-start flag after KON") {
    Fix f;
    const u8 d[14] = {};
    f.block(0, 0x3000, 0x00, 4 | 3, d);  // START|REPEAT|END: would loop on itself
    f.block(0, 0x3200, 0x00, 4 | 3, d);
    setup_voice(f, 0, 0, 0x3000);
    f.wc(0, spu2::core::KON_HI, 1);
    f.wva(0, 0, spu2::voice::LSAX_HI, 0);
    f.wva(0, 0, spu2::voice::LSAX_LO, 0x3200);
    f.run(28);
    CHECK(f.rva(0, 0, spu2::voice::NAX_LO) == 0x3200u);
}

TEST_CASE("SPU2: IRQA hit while a voice reads its next block") {
    Fix f;
    const u8 d[14] = {};
    f.block(0, 0x3000, 0x00, 0, d);
    f.block(0, 0x3008, 0x00, 3, d);
    setup_voice(f, 0, 0, 0x3000);
    f.wc(0, spu2::core::IRQA_HI, 0);
    f.wc(0, spu2::core::IRQA_LO, 0x300B);  // inside the second block
    f.wc(0, spu2::core::ATTR, 0x40);
    f.wc(0, spu2::core::KON_HI, 1);
    f.run(27);
    CHECK(f.rec.rises == 0);
    f.run(1);  // the voice fetches 0x3008..0x300F
    CHECK(f.rec.rises == 1);
    CHECK((f.r(spu2::spdif::IRQINFO) & 0xCu) == 0x4u);
}

TEST_CASE("SPU2: KOFF releases (exponential release rate 0 halves per sample)") {
    Fix f;
    const u8 d[14] = {};
    f.block(0, 0x3000, 0x00, 7, d);
    setup_voice(f, 0, 0, 0x3000);
    f.wv(0, 0, spu2::voice::ADSR2, 0x1FC0 | 0x20);  // release exponential, rate 0
    f.wc(0, spu2::core::KON_HI, 1);
    f.run(4);
    CHECK(f.r(spu2::voice::reg(0, 0, spu2::voice::ENVX)) == 0x7FFFu);
    f.wc(0, spu2::core::KOFF_HI, 1);
    f.run(1);
    CHECK(f.r(spu2::voice::reg(0, 0, spu2::voice::ENVX)) == 16383u);
    f.run(1);
    CHECK(f.r(spu2::voice::reg(0, 0, spu2::voice::ENVX)) == 8191u);
    f.run(40);
    CHECK(f.r(spu2::voice::reg(0, 0, spu2::voice::ENVX)) == 0u);
}

// --- AutoDMA --------------------------------------------------------------------------

namespace {
struct DmaFix : Fix {
    IopMemory mem;
    IopDmac dmac;
    DmaFix() : dmac(sched, intc, mem) {
        dmac.bind(sched);
        dmac.reset();
        dmac.attach_port(dma::CH_SPU2_CORE0, &spu2.port(0));
        spu2.set_dmac(&dmac);
        dmac.write(dma::DMACEN, 4, dma::dmacen::ENABLE);
        dmac.write(dma::DMACINTEN, 4, dma::dmacinten::CHANNEL_IRQ_ENABLE);
        dmac.write(dma::DPCR, 4, dma::dpcr_enable_bit(dma::CH_SPU2_CORE0));
        dmac.write(dma::DICR, 4, dma::dicr::mask_bit(dma::CH_SPU2_CORE0) | dma::dicr::MASTER_ENABLE);
    }
    /// libspu2 _spu_FwAutoDMA's channel programming: MADR, BCR = 16-word
    /// blocks (halfword write at +4) and the count (halfword write at +6),
    /// CHCR 0x01000201.
    void start(u32 madr, u32 bytes) {
        const u32 base = dma::channel_base(dma::CH_SPU2_CORE0);
        dmac.write(base + dma::MADR, 4, madr);
        dmac.write(base + dma::BCR, 2, 16);
        dmac.write(base + dma::BCR + 2, 2, bytes / 64u);
        dmac.write(base + dma::CHCR, 4, 0x01000201u);
    }
    /// The Machine's slice loop: 2048-cycle slices, SPU2 then events.
    void run_cycles(Cycles n) {
        const Cycles end = clock + n;
        while (clock < end) {
            clock = std::min<Cycles>(clock + 2048, end);
            spu2.run_to(clock);
            sched.advance_to(clock);
        }
    }
};
}  // namespace

TEST_CASE("SPU2: AutoDMA takes one 1024-byte block per 256 samples and paces the IOP DMA") {
    DmaFix f;
    // IOP RAM: 4096 bytes = 4 blocks, left = 1000, right = -1000.
    for (u32 blk = 0; blk < 4; ++blk)
        for (u32 i = 0; i < 512; ++i) {
            const s16 v = i < 256 ? 1000 : -1000;
            std::memcpy(f.mem.ram + blk * 1024 + i * 2, &v, 2);
        }
    // Core 0: MEMIN -> dry at BVOL 0x7FFF; core 1 passes core 0 through.
    f.wc(0, spu2::core::MMIX, spu2::mmix::IN_DRY_L | spu2::mmix::IN_DRY_R);
    f.wvol(0, spu2::vol::BVOLL, 0x7FFF);
    f.wvol(0, spu2::vol::BVOLR, 0x7FFF);
    f.wvol(0, spu2::vol::MVOLL, 0x3FFF);
    f.wvol(0, spu2::vol::MVOLR, 0x3FFF);
    f.wc(1, spu2::core::MMIX, spu2::mmix::EXT_DRY_L | spu2::mmix::EXT_DRY_R);
    f.wvol(1, spu2::vol::AVOLL, 0x7FFF);
    f.wvol(1, spu2::vol::AVOLR, 0x7FFF);
    f.wvol(1, spu2::vol::MVOLL, 0x3FFF);
    f.wvol(1, spu2::vol::MVOLR, 0x3FFF);

    f.wc(0, spu2::core::ADMAS, 1);
    f.start(0, 4096);
    REQUIRE(f.dmac.busy(dma::CH_SPU2_CORE0));
    // First step (1024 words * 8 cycles) takes two blocks, then stalls.
    f.run_cycles(8192 + 2048);
    CHECK(f.spu2.adma_blocks(0) == 2u);
    CHECK(f.dmac.busy(dma::CH_SPU2_CORE0));
    CHECK(f.dmac.pending_words(dma::CH_SPU2_CORE0) == 512u);
    // Third block after the first half is played (256 samples), fourth after
    // 512; the transfer completes with the fourth (DICR flag, INTC DMA).
    f.run_cycles(250 * kS - (8192 + 2048));
    CHECK(f.spu2.adma_blocks(0) == 2u);
    // Output: L = 1000*32767>>15 = 999 -> *32766>>15 = 998 -> core 1 AVOL 997
    // -> master 996; R = -1000 (floor) at every stage. Sample 0 is an
    // underrun (the first block arrives at cycle 8192).
    REQUIRE(f.sink.lr.size() == 500u);
    if (f.sink.lr.size() == 500u) {
        CHECK(f.sink.lr[0] == 0);
        CHECK(f.sink.lr[2 * 10] == 996);
        CHECK(f.sink.lr[2 * 10 + 1] == -1000);
    }
    f.run_cycles(10 * kS);
    CHECK(f.spu2.adma_blocks(0) == 3u);
    CHECK(f.dmac.busy(dma::CH_SPU2_CORE0));
    f.run_cycles(256 * kS);
    CHECK(f.spu2.adma_blocks(0) == 4u);
    CHECK_FALSE(f.dmac.busy(dma::CH_SPU2_CORE0));
    CHECK((f.dmac.read(dma::DICR, 4) & dma::dicr::flag_bit(dma::CH_SPU2_CORE0)) != 0u);

    // A driver that restarts at every completion (libsd's loop mode): with
    // both halves full, each 4096-byte transfer (4 blocks = 1024 samples)
    // completes 1024 samples after the previous one - the playback rate.
    std::vector<u64> done_at;
    for (int i = 0; i < 20000 && done_at.size() < 3; ++i) {
        if (!f.dmac.busy(dma::CH_SPU2_CORE0)) {
            done_at.push_back(f.spu2.samples());
            f.start(0, 4096);
        }
        f.run_cycles(2048);
    }
    REQUIRE(done_at.size() == 3u);
    CHECK(done_at[2] - done_at[1] >= 1023u);
    CHECK(done_at[2] - done_at[1] <= 1025u);
    CHECK(f.spu2.adma_blocks(0) == 12u);

    // ADMAS 0 + CHCR stop (libsd DmaStop) ends the stream: no more blocks.
    const u32 base = dma::channel_base(dma::CH_SPU2_CORE0);
    f.dmac.write(base + dma::CHCR, 4, 0);
    f.wc(0, spu2::core::ADMAS, 0);
    const u64 blocks = f.spu2.adma_blocks(0);
    f.run_cycles(1024 * kS);
    CHECK(f.spu2.adma_blocks(0) == blocks);
}

// --- reverb ---------------------------------------------------------------------------

namespace {
/// freesd effect.c: SD_EFFECT_MODE_ROOM parameters (EffectParams[16..31])
/// programmed the way SetEffectData/SetESA do it, on core 1 (EEA_HI 0xF).
void program_room(Fix& f) {
    static const u32 room[16] = {0x005B007D, 0x54B86D80, 0x0000BED0, 0xBA800000, 0x53005800, 0x033304D6,
                                 0x022703F0, 0x01EF0374, 0x01B70336, 0x01B60335, 0x01B50334, 0x01B50334,
                                 0x01B50334, 0x013601B4, 0x005C00B8, 0x80008000};
    u16 md[32];
    for (unsigned i = 0; i < 16; ++i) {
        md[2 * i] = static_cast<u16>(room[i]);
        md[2 * i + 1] = static_cast<u16>(room[i] >> 16);
    }
    auto eff = [&](u32 off, u16 val) {
        f.wc(1, off, static_cast<u16>(val >> 14));
        f.wc(1, off + 2, static_cast<u16>(val << 2));
    };
    eff(spu2::reverb::FB_SRC_A, md[0]);
    eff(spu2::reverb::FB_SRC_B, md[1]);
    for (unsigned i = 0; i < 8; ++i) f.wvol(1, spu2::vol::IIR_ALPHA + 2 * i, md[2 + i]);
    for (unsigned i = 0; i < 20; ++i) eff(spu2::reverb::IIR_DEST_A0 + 4 * i, md[10 + i]);
    f.wvol(1, spu2::vol::IN_COEF_L, md[30]);
    f.wvol(1, spu2::vol::IN_COEF_R, md[31]);
    f.wc(1, spu2::core::EEA, 0xF);
    const u32 eea_bytes = (0xFu << 17) | 0x1FFFFu;
    const u32 esa_bytes = eea_bytes - ((0x26Cu << 4) - 2u);  // EffectSizes[ROOM]
    f.wc(1, spu2::core::ESA_HI, esa_bytes >> 17);
    f.wc(1, spu2::core::ESA_LO, (esa_bytes >> 1) & 0xFFFF);
}

std::vector<s16> reverb_impulse_run() {
    Fix f;
    program_room(f);
    // One impulse block: first sample 0x7000 (nibble 7, shift 0), then END.
    const u8 d[14] = {0x07};
    f.block(1, 0x2800, 0x00, 1, d);
    setup_voice(f, 1, 0, 0x2800);
    // Wet only: voice -> effect bus, effect -> output at EVOL 0x7FFF.
    f.wc(1, spu2::core::VMIXL_HI, 0);
    f.wc(1, spu2::core::VMIXR_HI, 0);
    f.wc(1, spu2::core::VMIXEL_HI, 1);
    f.wc(1, spu2::core::VMIXER_HI, 1);
    f.wc(1, spu2::core::MMIX, spu2::mmix::VOICE_WET_L | spu2::mmix::VOICE_WET_R);
    f.wvol(1, spu2::vol::EVOLL, 0x7FFF);
    f.wvol(1, spu2::vol::EVOLR, 0x7FFF);
    f.wc(1, spu2::core::ATTR, 0x8080);  // SPU2_ON | effects
    f.wv(1, 0, spu2::voice::ADSR1, 0x000F);
    f.wc(1, spu2::core::KON_HI, 1);
    f.run(24000);
    return f.sink.lr;
}
}  // namespace

TEST_CASE("SPU2: reverb impulse response is non-zero after the dry signal ends, and deterministic") {
    const std::vector<s16> a = reverb_impulse_run();
    const std::vector<s16> b = reverb_impulse_run();
    REQUIRE(a.size() == 48000u);
    CHECK(a == b);
    u64 energy_late = 0;
    for (size_t i = 2 * 1000; i < a.size(); ++i) energy_late += static_cast<u64>(a[i] < 0 ? -a[i] : a[i]);
    CHECK(energy_late > 0u);  // the voice ended after 28 samples: this is the tail
    // Effects disabled (ATTR bit 7 clear): silence.
    Fix g;
    program_room(g);
    const u8 d[14] = {0x07};
    g.block(1, 0x2800, 0x00, 1, d);
    setup_voice(g, 1, 0, 0x2800);
    g.wc(1, spu2::core::VMIXEL_HI, 1);
    g.wc(1, spu2::core::MMIX, spu2::mmix::VOICE_WET_L | spu2::mmix::VOICE_WET_R);
    g.wvol(1, spu2::vol::EVOLL, 0x7FFF);
    g.wc(1, spu2::core::KON_HI, 1);
    g.run(2000);
    u64 e = 0;
    for (s16 s : g.sink.lr) e += static_cast<u64>(s < 0 ? -s : s);
    CHECK(e == 0u);
}

// --- save state ---------------------------------------------------------------------------

TEST_CASE("SPU2: serialize round trip mid-voice continues bit-identically") {
    auto setup = [](Fix& f) {
        const u8 d1[14] = {0x21, 0x43, 0x65, 0x07, 0xF1, 0x9A};
        f.block(1, 0x2800, 0x13, 4, d1);
        f.block(1, 0x2808, 0x24, 3, d1);
        setup_voice(f, 1, 0, 0x2800);
        f.wv(1, 0, spu2::voice::PITCH, 0x0D00);
        f.wv(1, 0, spu2::voice::ADSR1, 0x3A47);
        f.wc(1, spu2::core::KON_HI, 1);
    };
    Fix a;
    setup(a);
    a.run(70);
    MemoryStream save;
    a.spu2.serialize(save);
    REQUIRE(save.ok());
    Fix b;
    MemoryStream load(save.data());
    b.spu2.serialize(load);
    REQUIRE(load.ok());
    b.clock = a.clock;
    a.sink.lr.clear();
    a.run(200);
    b.run(200);
    CHECK(a.sink.lr.size() == 400u);
    CHECK(a.sink.lr == b.sink.lr);
    CHECK(b.spu2.keyons() == 1u);
    CHECK(b.rva(1, 0, spu2::voice::NAX_LO) == a.rva(1, 0, spu2::voice::NAX_LO));
}
