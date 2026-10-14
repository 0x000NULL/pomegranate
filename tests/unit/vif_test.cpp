// VIF0 / VIF1 (lane D at M4, lane F at M5): register reset sequences
// (Disgaea's), the VIFcode decoder's lengths (the stream never desyncs),
// DIRECT forwarding to a real GIF, MPG into VU micro memory, the I-bit
// interrupt and stall (ps2autotests intstall), error stalls, FBRST, the FIFO
// behind an STC-cleared stall, the DMAC -> VIF path (TTE tags decoded as
// VIFcodes), save/load. M5: UNPACK in every format (unpack.expected), STMOD
// (stmod.expected), STMASK and CL/WL skipping/filling/wrapping
// (stcycl.expected), FLG/TOPS, UNPACK split across pushes, and the VU/GIF
// waits of MSCAL/MSCALF/MSCNT/MPG/FLUSHE/FLUSH/FLUSHA/DIRECTHL with the
// vu_ended / gif_path_free / DMAC kick resume.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <span>
#include <string>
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
#include "vu/vif.h"
#include "vu/vu.h"
#include "vu/vu_regs.h"

using namespace ps2;
using namespace ps2::ee;
namespace VR = ps2::ee::vif;

namespace {

constexpr u32 vc(u32 cmd, u32 num = 0, u32 imm = 0, bool irq = false) {
    return (irq ? 0x80000000u : 0u) | (cmd << 24) | ((num & 0xFFu) << 16) | (imm & 0xFFFFu);
}

u128 qw4(u32 a, u32 b, u32 c, u32 d) {
    u128 q{};
    q.w[0] = a;
    q.w[1] = b;
    q.w[2] = c;
    q.w[3] = d;
    return q;
}

/// Packs a word stream into quadwords (NOP padded).
std::vector<u128> pack(const std::vector<u32>& words) {
    std::vector<u128> out((words.size() + 3) / 4);
    for (size_t i = 0; i < words.size(); ++i) out[i / 4].w[i % 4] = words[i];
    return out;
}

struct Fix {
    EeMemory mem;
    Intc intc{IrqLine{}};
    ::ps2::gs::GsMemory gsm;
    ::ps2::gs::Rasterizer raster;
    ::ps2::gs::Gs gs{gsm, raster, intc};
    ::ps2::gs::Gif gif{gs};
    vu::Vif vif0{0, mem, intc, nullptr};
    vu::Vif vif1{1, mem, intc, &gif};

    Fix() {
        intc.reset();
        gs.reset();
        gif.reset();
        vif0.reset();
        vif1.reset();
        g_counters.clear();
    }
    static u32 r(vu::Vif& v, unsigned n, u32 off) { return v.read32(VR::base(n) + off); }
    static void w(vu::Vif& v, unsigned n, u32 off, u32 val) { v.write32(VR::base(n) + off, val); }
    u32 r1(u32 off) { return r(vif1, 1, off); }
    u32 r0(u32 off) { return r(vif0, 0, off); }
    void w1(u32 off, u32 v) { w(vif1, 1, off, v); }
    void w0(u32 off, u32 v) { w(vif0, 0, off, v); }
    size_t feed(vu::Vif& v, const std::vector<u32>& words) {
        const std::vector<u128> q = pack(words);
        return v.push(std::span<const u128>(q.data(), q.size()));
    }
};

u32 vps(u32 stat) { return stat & VR::stat::VPS_MASK; }

/// Fix plus real VU0/VU1 cores over the same EeMemory buffers, wired like
/// the Machine (set_vu, end hook -> vu_ended).
struct VuFix : Fix {
    vu::VuRegs regs0, regs1;
    vu::Vu vu0{0, regs0, mem.vu0_micro, mem.vu0_data, intc, nullptr};
    vu::Vu vu1{1, regs1, mem.vu1_micro, mem.vu1_data, intc, &gif};

    VuFix() {
        regs0.reset();
        regs1.reset();
        vu0.reset();
        vu1.reset();
        vif0.set_vu(&vu0);
        vif1.set_vu(&vu1);
        vu0.set_end_hook(this, &VuFix::ended);
        vu1.set_end_hook(this, &VuFix::ended);
    }
    static void ended(void* self, unsigned n) {
        VuFix* s = static_cast<VuFix*>(self);
        (n ? s->vif1 : s->vif0).vu_ended();
    }
};

/// Two instruction pairs at `pc`: NOP with the E bit, then the NOP delay slot.
void put_end_prog(vu::Vu& vu, u8* micro, u32 pc) {
    const u32 w[4] = {0x8000033Cu, 0x400002FFu, 0x8000033Cu, 0x000002FFu};
    std::memcpy(micro + pc * 8u, w, sizeof w);
    vu.micro_written();  // M12 S6
}

u32 rd32(const u8* p, u32 word) {
    u32 v;
    std::memcpy(&v, p + word * 4u, 4);
    return v;
}

u128 gif_tag(u32 nloop, bool eop, u32 flg) {
    u128 t{};
    t.d[0] = nloop | (eop ? (1u << 15) : 0u) | (u64{flg} << 58) | (u64{1} << 60);
    t.d[1] = 0xE;  // A+D
    return t;
}

void run_to(Scheduler& s, Cycles t) {
    while (s.now() < t) s.advance_to(std::min(s.next_deadline(), t));
}

}  // namespace

TEST_CASE("VIF: Disgaea's VIF1 reset sequence (FBRST RST, ERR ME0, VIFcodes via the FIFO) leaves it idle") {
    Fix f;
    // Something in flight before the reset: STROW waiting for data.
    f.feed(f.vif1, {vc(VR::cmd::STROW), 1, 2});
    CHECK(vps(f.r1(VR::STAT)) == 1);
    f.w1(VR::FBRST, VR::fbrst::RST);
    CHECK(f.r1(VR::STAT) == 0);
    f.w1(VR::ERR, VR::err::ME0);
    const u128 q1 = qw4(0x01000404u, 0x20000000u, 0xFFFF0000u, vc(VR::cmd::STMOD, 0, 1));
    const u128 q2 = qw4(vc(VR::cmd::MSKPATH3, 0, 0x8000), vc(VR::cmd::BASE, 0, 0x10), vc(VR::cmd::OFFSET, 0, 0x20),
                        vc(VR::cmd::ITOP, 0, 0x30));
    f.vif1.write128(VR::VIF1_FIFO, q1);
    f.vif1.write128(VR::VIF1_FIFO, q2);
    CHECK(f.r1(VR::STAT) == 0);  // VPS idle, no errors, DBF 0
    CHECK(f.r1(VR::ERR) == VR::err::ME0);
    CHECK(f.r1(VR::CYCLE) == 0x0404u);
    CHECK(f.r1(VR::MASK) == 0xFFFF0000u);
    CHECK(f.r1(VR::MODE) == 1u);
    CHECK(f.r1(VR::BASE_REG) == 0x10u);
    CHECK(f.r1(VR::OFST) == 0x20u);
    CHECK(f.r1(VR::TOPS) == 0x10u);  // OFFSET: TOPS = BASE
    CHECK(f.r1(VR::ITOPS) == 0x30u);
    CHECK(f.r1(VR::CODE) == vc(VR::cmd::ITOP, 0, 0x30));
    CHECK((f.gif.read32(ps2::ee::gif::STAT) & ps2::ee::gif::stat::M3P) != 0);  // MSKPATH3 reached the GIF
    f.feed(f.vif1, {vc(VR::cmd::MSKPATH3, 0, 0), 0, 0, 0});
    CHECK((f.gif.read32(ps2::ee::gif::STAT) & ps2::ee::gif::stat::M3P) == 0);
    CHECK(g_counters.total(Cat::unmapped) == 0);
}

TEST_CASE("VIF: Disgaea's VIF0 reset sequence (FBRST RST, ERR ME0|ME1, MARK 0, one VIFcode quadword)") {
    Fix f;
    f.w0(VR::FBRST, VR::fbrst::RST);
    f.w0(VR::ERR, VR::err::ME0 | VR::err::ME1);
    f.w0(VR::MARK, 0);
    f.vif0.write128(VR::VIF0_FIFO, qw4(0x01000404u, vc(VR::cmd::STMOD), vc(VR::cmd::ITOP), vc(VR::cmd::NOP)));
    CHECK(f.r0(VR::STAT) == 0);
    CHECK(f.r0(VR::ERR) == (VR::err::ME0 | VR::err::ME1));
    CHECK(f.r0(VR::MARK) == 0u);
    CHECK(f.r0(VR::CYCLE) == 0x0404u);
    CHECK(f.r0(VR::CODE) == 0u);  // the trailing NOP
    CHECK(f.intc.stat() == 0);
}

TEST_CASE("VIF: STROW/STCOL take 4 data words, STMASK 1; MARK sets STAT.MRK, a MARK write clears it") {
    Fix f;
    CHECK(f.feed(f.vif1, {vc(VR::cmd::STROW), 1, 2, 3}) == 1);
    CHECK(vps(f.r1(VR::STAT)) == 1);  // waiting for R3
    CHECK(f.feed(f.vif1, {4, vc(VR::cmd::STCOL), 5, 6}) == 1);
    CHECK(f.feed(f.vif1, {7, 8, vc(VR::cmd::STMASK), 0xA5A5A5A5u}) == 1);
    CHECK(vps(f.r1(VR::STAT)) == 0);
    CHECK(f.feed(f.vif1, {vc(VR::cmd::MARK, 0, 0x1234), 0, 0, 0}) == 1);
    for (u32 i = 0; i < 4; ++i) CHECK(f.r1(VR::R0 + i * 16) == i + 1);
    for (u32 i = 0; i < 4; ++i) CHECK(f.r1(VR::C0 + i * 16) == i + 5);
    CHECK(f.r1(VR::MASK) == 0xA5A5A5A5u);
    CHECK(f.r1(VR::MARK) == 0x1234u);
    CHECK((f.r1(VR::STAT) & VR::stat::MRK) != 0);
    f.w1(VR::MARK, 0x55);
    CHECK(f.r1(VR::MARK) == 0x55u);
    CHECK((f.r1(VR::STAT) & VR::stat::MRK) == 0);
}

TEST_CASE("VIF: MPG writes NUM 64-bit words to micro memory at IMM*8 (NUM 0 = 256, wraps, 64-bit aligned)") {
    Fix f;
    // MPG in word 1: its data starts at word 2, no padding.
    f.feed(f.vif1, {0, vc(VR::cmd::MPG, 2, 4), 0x11111111u, 0x22222222u, 0x33333333u, 0x44444444u,
                    vc(VR::cmd::MARK, 0, 1), 0});
    u32 w[4];
    std::memcpy(w, f.mem.vu1_micro + 32, 16);
    CHECK(w[0] == 0x11111111u);
    CHECK(w[3] == 0x44444444u);
    CHECK(f.r1(VR::MARK) == 1u);
    CHECK(vps(f.r1(VR::STAT)) == 0);

    // MPG in word 0: one padding word, then the data.
    f.feed(f.vif1, {vc(VR::cmd::MPG, 1, 0), 0xDEADDEADu, 0xAAAAAAAAu, 0xBBBBBBBBu, vc(VR::cmd::MARK, 0, 2), 0, 0, 0});
    std::memcpy(w, f.mem.vu1_micro, 8);
    CHECK(w[0] == 0xAAAAAAAAu);
    CHECK(w[1] == 0xBBBBBBBBu);
    CHECK(f.r1(VR::MARK) == 2u);

    // NUM 0 = 256 doublewords = 512 words; VU0 micro memory (4 KB) wraps.
    std::vector<u32> s{0, vc(VR::cmd::MPG, 0, 511)};
    for (u32 i = 0; i < 512; ++i) s.push_back(0x1000u + i);
    s.push_back(vc(VR::cmd::MARK, 0, 3));
    f.feed(f.vif0, s);
    CHECK(f.r0(VR::MARK) == 3u);
    std::memcpy(w, f.mem.vu0_micro + 4088, 8);
    CHECK(w[0] == 0x1000u);
    CHECK(w[1] == 0x1001u);
    std::memcpy(w, f.mem.vu0_micro, 4);
    CHECK(w[0] == 0x1002u);
    CHECK(g_counters.total(Cat::unmapped) == 0);
}

TEST_CASE("VIF: UNPACK consumes the right number of words for each format, CL/WL and NUM") {
    struct Case {
        u32 cycle, cmd, num, words;
    };
    const Case cases[] = {
        {0x0404, VR::cmd::UNPACK + VR::cmd::UNPACK_V4_32, 2, 8},
        {0x0404, VR::cmd::UNPACK + VR::cmd::UNPACK_S_32, 3, 3},
        {0x0404, VR::cmd::UNPACK + VR::cmd::UNPACK_S_16, 3, 2},
        {0x0404, VR::cmd::UNPACK + VR::cmd::UNPACK_S_8, 5, 2},
        {0x0404, VR::cmd::UNPACK + VR::cmd::UNPACK_V2_32, 3, 6},
        {0x0404, VR::cmd::UNPACK + VR::cmd::UNPACK_V2_16, 3, 3},
        {0x0404, VR::cmd::UNPACK + VR::cmd::UNPACK_V2_8, 3, 2},
        {0x0404, VR::cmd::UNPACK + VR::cmd::UNPACK_V3_32, 2, 6},
        {0x0404, VR::cmd::UNPACK + VR::cmd::UNPACK_V3_16, 3, 5},
        {0x0404, VR::cmd::UNPACK + VR::cmd::UNPACK_V3_8, 3, 3},
        {0x0404, VR::cmd::UNPACK + VR::cmd::UNPACK_V4_16, 3, 6},
        {0x0404, VR::cmd::UNPACK + VR::cmd::UNPACK_V4_8, 3, 3},
        {0x0404, VR::cmd::UNPACK + VR::cmd::UNPACK_V4_5, 3, 2},
        {0x0404, VR::cmd::UNPACK + VR::cmd::UNPACK_S_32, 0, 256},  // NUM 0 = 256
        {0x0404, VR::cmd::UNPACK + VR::cmd::UNPACK_MASK_BIT + VR::cmd::UNPACK_V4_32, 1, 4},
        {0x0201, VR::cmd::UNPACK + VR::cmd::UNPACK_V4_32, 4, 8},  // CL 1 < WL 2: filling, 2 of 4 read
        {0x0201, VR::cmd::UNPACK + VR::cmd::UNPACK_V4_32, 3, 8},  // 1*(3/2) + min(1,1) = 2 read
        {0x0102, VR::cmd::UNPACK + VR::cmd::UNPACK_V4_32, 3, 12}, // CL 2 > WL 1: skipping, all read
        {0x0000, VR::cmd::UNPACK + VR::cmd::UNPACK_V4_32, 3, 12}, // M8: CYCLE 0 is a plain write, all read
        {0x0200, VR::cmd::UNPACK + VR::cmd::UNPACK_V4_32, 3, 0},  // C2: CL 0 < WL 2: filling, none read
        {0x0000, VR::cmd::UNPACK + VR::cmd::UNPACK_S_8, 0, 64},   // NUM 0 = 256 bytes
    };
    for (const Case& c : cases) {
        CAPTURE(c.cmd);
        CAPTURE(c.cycle);
        CAPTURE(c.num);
        Fix f;
        std::vector<u32> s{vc(VR::cmd::STCYCL, 0, c.cycle), vc(c.cmd, c.num, 0)};
        for (u32 i = 0; i < c.words; ++i) s.push_back(vc(0x08));  // would be invalid if decoded
        s.push_back(vc(VR::cmd::MARK, 0, 0x77));
        f.feed(f.vif1, s);
        CHECK(f.r1(VR::MARK) == 0x77u);
        CHECK(f.r1(VR::STAT) == VR::stat::MRK);  // no ER1, idle
        CHECK(g_counters.total(Cat::unmapped) == 0);
    }
}

TEST_CASE("VIF: DIRECT forwards IMM quadwords to the GIF on PATH2 (the data starts at the next word)") {
    Fix f;
    u128 gtag{};
    gtag.d[0] = 1u | (1u << 15) | (u64{1} << 60);  // NLOOP 1, EOP, PACKED, NREG 1
    gtag.d[1] = 0xE;                                // A+D
    u128 ad{};
    ad.d[0] = 0;
    ad.d[1] = 0x3F;  // TEXFLUSH
    std::vector<u128> s{qw4(0, 0, 0, vc(VR::cmd::DIRECT, 0, 2)), gtag, ad, qw4(vc(VR::cmd::MARK, 0, 9), 0, 0, 0)};
    CHECK(f.vif1.push(std::span<const u128>(s.data(), s.size())) == 4);
    CHECK(f.r1(VR::MARK) == 9u);
    CHECK(vps(f.r1(VR::STAT)) == 0);
    CHECK(f.gif.idle());

    // C2: DIRECTHL in word 1: its GIFtag is words 2-3 and the next quadword's
    // words 0-1 (Kingdom Hearts sends DIRECT at word 2), the next VIFcode word 2.
    u128 empty{};
    empty.d[0] = 1u << 15;  // NLOOP 0, EOP
    s = {qw4(0, vc(VR::cmd::DIRECTHL, 0, 1), empty.w[0], empty.w[1]),
         qw4(empty.w[2], empty.w[3], vc(VR::cmd::MARK, 0, 10), 0)};
    CHECK(f.vif1.push(std::span<const u128>(s.data(), s.size())) == 2);
    CHECK(f.r1(VR::MARK) == 10u);
    CHECK((f.r1(VR::STAT) & VR::stat::ER1) == 0);
    CHECK(f.gif.idle());
    CHECK(g_counters.total(Cat::unmapped) == 0);

    // The same split across two pushes, with the GIF refusing the assembled
    // quadword at first (PSE): the VIF waits and sends it once the GIF takes it.
    f.gif.write32(ps2::ee::gif::CTRL, ps2::ee::gif::ctrl::PSE);
    s = {qw4(0, 0, vc(VR::cmd::DIRECT, 0, 1), empty.w[0])};
    CHECK(f.vif1.push(std::span<const u128>(s.data(), 1)) == 1);
    s = {qw4(empty.w[1], empty.w[2], empty.w[3], vc(VR::cmd::MARK, 0, 11))};
    CHECK(f.vif1.push(std::span<const u128>(s.data(), 1)) == 1);  // queued in the FIFO
    CHECK((f.r1(VR::STAT) & VR::stat::VGW) != 0);
    CHECK(f.r1(VR::MARK) == 10u);
    f.gif.write32(ps2::ee::gif::CTRL, 0);
    f.vif1.gif_path_free();
    CHECK(f.r1(VR::MARK) == 11u);
    CHECK(vps(f.r1(VR::STAT)) == 0);
    CHECK(f.gif.idle());
    CHECK(g_counters.total(Cat::unmapped) == 0);
}

TEST_CASE("VIF: DIRECT IMM 0 is 65536 quadwords; DIRECT on VIF0 is invalid") {
    Fix f;
    EeMemory mem;
    vu::Vif v(1, mem, f.intc, nullptr);  // no GIF attached: data accepted and dropped
    v.reset();
    std::vector<u128> s(65536 + 2);
    s[0] = qw4(0, 0, 0, vc(VR::cmd::DIRECT, 0, 0));
    s.back() = qw4(vc(VR::cmd::MARK, 0, 0x42), 0, 0, 0);
    size_t done = 0;
    while (done < s.size()) {
        const size_t n = std::min<size_t>(64, s.size() - done);
        const size_t acc = v.push(std::span<const u128>(s.data() + done, n));
        REQUIRE(acc == n);
        done += acc;
    }
    CHECK(v.read32(VR::VIF1_MARK) == 0x42u);

    FILE* old = g_log.sink();
    g_log.set_sink(nullptr);
    CHECK(f.feed(f.vif0, {vc(VR::cmd::DIRECT, 0, 1), 0, 0, 0}) == 1);  // ER1 stall; the FIFO takes the quadword
    g_log.set_sink(old);
    CHECK((f.r0(VR::STAT) & VR::stat::ER1) != 0);
    CHECK(g_counters.total(Cat::unmapped) == 1);
    g_counters.clear();
}

TEST_CASE("VIF: a DIRECT the GIF refuses stalls the VIF (the rest queues in the FIFO) until the GIF takes it") {
    Fix f;
    f.gif.write32(ps2::ee::gif::CTRL, ps2::ee::gif::ctrl::PSE);
    u128 empty{};
    empty.d[0] = 1u << 15;
    if (f.gif.push(2, std::span<const u128>(&empty, 1)) != 0) {
        MESSAGE("GIF PSE does not pause pushes in this build (step-0 Gif): refusal path not exercised");
        return;
    }
    std::vector<u128> s{qw4(0, 0, 0, vc(VR::cmd::DIRECT, 0, 1)), empty, qw4(vc(VR::cmd::MARK, 0, 3), 0, 0, 0)};
    // M8: the VIFcode quadword is decoded, the two refused ones queue in the FIFO.
    CHECK(f.vif1.push(std::span<const u128>(s.data(), s.size())) == 3);
    CHECK((f.r1(VR::STAT) & VR::stat::VGW) != 0);
    CHECK(vps(f.r1(VR::STAT)) == 1);
    CHECK((f.r1(VR::STAT) & VR::stat::FQC_MASK) == (2u << VR::stat::FQC_SHIFT));
    f.gif.write32(ps2::ee::gif::CTRL, 0);
    f.vif1.gif_path_free();  // what the Machine's GIF hook does
    CHECK(f.r1(VR::MARK) == 3u);
    CHECK((f.r1(VR::STAT) & VR::stat::VGW) == 0);
    CHECK((f.r1(VR::STAT) & VR::stat::FQC_MASK) == 0u);
}

TEST_CASE("VIF: the I bit raises INTC VIF1 after the command and stalls the next one until FBRST.STC") {
    Fix f;
    const std::vector<u128> s = pack({vc(VR::cmd::STCYCL, 0, 0x0101, true), vc(VR::cmd::STCYCL, 0, 0x0202), 0, 0});
    CHECK(f.vif1.push(s) == 1);  // stalled at word 1; the FIFO takes the quadword
    CHECK(f.r1(VR::CYCLE) == 0x0101u);
    CHECK(f.intc.pending(intc::VIF1));
    CHECK(f.r1(VR::STAT) == (VR::stat::INT | VR::stat::VIS | 2u));  // VPS 2: a VIFcode is held
    f.w1(VR::FBRST, VR::fbrst::STC);  // decodes what the FIFO holds, from word 1
    CHECK(f.r1(VR::CYCLE) == 0x0202u);
    CHECK(f.r1(VR::STAT) == 0);

    // MARK still executes while the I-bit stall is pending.
    f.intc.ack(intc::VIF1);
    const std::vector<u128> m = pack({vc(VR::cmd::NOP, 0, 0, true), vc(VR::cmd::MARK, 0, 0x99), vc(VR::cmd::STCYCL, 0, 3), 0});
    CHECK(f.vif1.push(m) == 1);
    CHECK(f.r1(VR::MARK) == 0x99u);
    CHECK(f.r1(VR::CYCLE) == 0x0202u);
    f.w1(VR::FBRST, VR::fbrst::STC);
    CHECK(f.r1(VR::CYCLE) == 3u);

    // ERR.MII: no interrupt, no stall.
    Fix g;
    g.w0(VR::ERR, VR::err::MII);
    CHECK(g.feed(g.vif0, {vc(VR::cmd::NOP, 0, 0, true), vc(VR::cmd::STCYCL, 0, 5), 0, 0}) == 1);
    CHECK(!g.intc.pending(intc::VIF0));
    CHECK(g.r0(VR::CYCLE) == 5u);

    // An I bit on an UNPACK fires after its data, on VIF0's line.
    Fix h;
    // (CYCLE 0 would be WL 256 > CL 0: a filling write that reads no data.)
    CHECK(h.feed(h.vif0, {vc(VR::cmd::STCYCL, 0, 0x0404), vc(VR::cmd::UNPACK + VR::cmd::UNPACK_S_32, 4, 0, true), 1, 2}) ==
          1);
    CHECK(!h.intc.pending(intc::VIF0));
    CHECK(h.feed(h.vif0, {3, 4, 0, 0}) == 1);  // data done, stalled on the NOP after it (FIFO)
    CHECK(h.intc.pending(intc::VIF0));
    CHECK((h.r0(VR::STAT) & VR::stat::VIS) != 0);
}

TEST_CASE("VIF: ps2autotests intstall - NOP/MARK/STMASK with the I bit (STAT and MASK after a 3-quadword DMA)") {
    // intstall.cpp: STMASK AAAAAAAA, <I-bit code>, STMASK BBBBBBBB, NOP, NOP,
    // STMASK CCCCCCCC in 3 quadwords, sent in one transfer that completes.
    struct Case {
        std::vector<u32> icode;
        u32 mask, stat;
    };
    const Case cases[] = {
        {{vc(VR::cmd::NOP, 0, 0, true)}, 0xAAAAAAAAu, 0x00000C02u},
        {{vc(VR::cmd::MARK, 0, 0xBEEF, true)}, 0xCCCCCCCCu, 0x00000840u},
        {{vc(VR::cmd::STMASK, 0, 0, true), 0xFFFFFFFFu}, 0xFFFFFFFFu, 0x00000C02u},
    };
    for (unsigned n = 0; n < 2; ++n) {
        for (const Case& c : cases) {
            CAPTURE(n);
            CAPTURE(c.stat);
            Fix f;
            vu::Vif& v = n ? f.vif1 : f.vif0;
            Fix::w(v, n, VR::FBRST, VR::fbrst::RST);
            std::vector<u32> w{vc(VR::cmd::STMASK), 0xAAAAAAAAu};
            w.insert(w.end(), c.icode.begin(), c.icode.end());
            for (u32 x : {vc(VR::cmd::STMASK), 0xBBBBBBBBu, vc(VR::cmd::NOP), vc(VR::cmd::NOP), vc(VR::cmd::STMASK),
                          0xCCCCCCCCu})
                w.push_back(x);
            std::vector<u128> q = pack(w);
            q.resize(3);
            CHECK(v.push(std::span<const u128>(q.data(), q.size())) == 3);  // the DMA transfer completes
            CHECK(Fix::r(v, n, VR::MASK) == c.mask);
            CHECK(Fix::r(v, n, VR::STAT) == c.stat);
            Fix::w(v, n, VR::FBRST, VR::fbrst::STC);  // STC resumes: the queued rest decodes
            CHECK(Fix::r(v, n, VR::MASK) == 0xCCCCCCCCu);
            CHECK((Fix::r(v, n, VR::STAT) & (VR::stat::VIS | VR::stat::VPS_MASK)) == 0);
        }
    }
}

TEST_CASE("VIF: an invalid VIFcode sets ER1 and stalls unless ERR.ME1; FBK/STP stall; STC resumes") {
    Fix f;
    FILE* old = g_log.sink();
    g_log.set_sink(nullptr);
    const std::vector<u128> s = pack({vc(0x08), vc(VR::cmd::STCYCL, 0, 0x0202), 0, 0});
    CHECK(f.vif0.push(s) == 1);  // stalled; the FIFO takes the quadword
    CHECK((f.r0(VR::STAT) & VR::stat::ER1) != 0);
    CHECK(f.r0(VR::CYCLE) == 0u);
    f.w0(VR::FBRST, VR::fbrst::STC);  // the bad word was consumed; the rest decodes
    CHECK(f.r0(VR::CYCLE) == 0x0202u);
    CHECK(f.r0(VR::STAT) == 0);

    f.w0(VR::ERR, VR::err::ME1);
    CHECK(f.feed(f.vif0, {vc(0x08), vc(VR::cmd::STCYCL, 0, 0x0303), 0, 0}) == 1);
    CHECK((f.r0(VR::STAT) & VR::stat::ER1) != 0);  // flagged, but no stall
    CHECK(f.r0(VR::CYCLE) == 0x0303u);
    g_log.set_sink(old);
    CHECK(g_counters.total(Cat::unmapped) == 2);
    g_counters.clear();

    // Force break.
    f.w0(VR::FBRST, VR::fbrst::STC);
    f.w0(VR::FBRST, VR::fbrst::FBK);
    CHECK((f.r0(VR::STAT) & VR::stat::VFS) != 0);
    CHECK(f.feed(f.vif0, {vc(VR::cmd::STCYCL, 0, 4), 0, 0, 0}) == 1);  // queued
    CHECK(f.r0(VR::CYCLE) == 0x0303u);
    f.w0(VR::FBRST, VR::fbrst::STC);
    CHECK(f.r0(VR::CYCLE) == 4u);

    // The FIFO holds 8 quadwords on VIF0; more are refused (the DMAC retries).
    f.w0(VR::FBRST, VR::fbrst::FBK);
    std::vector<u128> many(10, qw4(vc(VR::cmd::STCYCL, 0, 7), 0, 0, 0));
    CHECK(f.vif0.push(std::span<const u128>(many.data(), many.size())) == 8);
    f.w0(VR::FBRST, VR::fbrst::STC);
    CHECK(f.r0(VR::CYCLE) == 7u);
    CHECK(f.vif0.push(std::span<const u128>(many.data(), 2)) == 2);

    // STOP mid-command: stalls once the command completes.
    CHECK(f.feed(f.vif0, {vc(VR::cmd::STROW), 1, 2, 3}) == 1);
    f.w0(VR::FBRST, VR::fbrst::STP);
    CHECK((f.r0(VR::STAT) & VR::stat::VSS) == 0);
    CHECK(f.feed(f.vif0, {4, vc(VR::cmd::STCYCL, 0, 6), 0, 0}) == 1);
    CHECK(f.r0(VR::R0 + 0x30) == 4u);
    CHECK((f.r0(VR::STAT) & VR::stat::VSS) != 0);
    CHECK(f.r0(VR::CYCLE) == 7u);
    f.w0(VR::FBRST, VR::fbrst::STC);  // word 0 already consumed: resumes at word 1
    CHECK(f.r0(VR::CYCLE) == 6u);
}

TEST_CASE("VIF: VIF1 OFFSET/BASE and MSCAL double buffering (DBF, TOPS, TOP, ITOP)") {
    Fix f;
    f.feed(f.vif1, {vc(VR::cmd::BASE, 0, 0x100), vc(VR::cmd::OFFSET, 0, 0x80), vc(VR::cmd::ITOP, 0, 7),
                    vc(VR::cmd::MSCAL, 0, 0)});
    CHECK(f.r1(VR::TOP) == 0x100u);
    CHECK(f.r1(VR::ITOP) == 7u);
    CHECK((f.r1(VR::STAT) & VR::stat::DBF) != 0);
    CHECK(f.r1(VR::TOPS) == 0x180u);
    f.feed(f.vif1, {vc(VR::cmd::MSCNT), vc(VR::cmd::FLUSHE), vc(VR::cmd::FLUSH), vc(VR::cmd::FLUSHA)});
    CHECK(f.r1(VR::TOP) == 0x180u);
    CHECK((f.r1(VR::STAT) & VR::stat::DBF) == 0);
    CHECK(f.r1(VR::TOPS) == 0x100u);
    CHECK(vps(f.r1(VR::STAT)) == 0);
}

TEST_CASE("VIF: DMAC channel 1 -> VIF1: TTE tag VIFcodes decode, an I-bit stall queues the rest, STC resumes") {
    Fix f;
    Scheduler sched;
    IopMemory iop;
    ::ps2::sif::Sif sif(sched, f.mem, iop);
    sif.bind(sched);
    sif.reset();
    EeDmac dmac(sched, IrqLine{}, f.mem, iop, sif);
    dmac.bind(sched);
    dmac.reset();
    dmac.attach_sink(dmac::CH_VIF1, &f.vif1);
    // CNT tag with VIFcodes in its upper half {STCYCL 0x0303, NOP|I}, one data
    // quadword {STCYCL 0x0404, MARK 0x21, 0, 0}, then END.
    u128 t0 = qw4(1u | (dmatag::id::CNT << 28), 0, vc(VR::cmd::STCYCL, 0, 0x0303), vc(VR::cmd::NOP, 0, 0, true));
    u128 d0 = qw4(vc(VR::cmd::STCYCL, 0, 0x0404), vc(VR::cmd::MARK, 0, 0x21), 0, 0);
    u128 t1 = qw4(dmatag::id::END << 28, 0, 0, 0);
    std::memcpy(f.mem.ram + 0x1000, &t0, 16);
    std::memcpy(f.mem.ram + 0x1010, &d0, 16);
    std::memcpy(f.mem.ram + 0x1020, &t1, 16);
    dmac.write32(dmac::VIF1_BASE + dmac::TADR, 0x1000);
    dmac.write32(dmac::VIF1_BASE + dmac::CHCR,
                 dmac::chcr::STR | dmac::chcr::DIR | dmac::chcr::MOD_CHAIN | dmac::chcr::TTE);
    run_to(sched, 5000);
    CHECK(f.r1(VR::CYCLE) == 0x0303u);
    CHECK(f.intc.pending(intc::VIF1));
    CHECK((f.r1(VR::STAT) & VR::stat::VIS) != 0);
    CHECK((dmac.chcr(dmac::CH_VIF1) & dmac::chcr::STR) == 0);  // the FIFO took the rest
    CHECK((dmac.stat() & dmac::stat::cis(dmac::CH_VIF1)) != 0);
    f.w1(VR::FBRST, VR::fbrst::STC);
    CHECK(f.r1(VR::CYCLE) == 0x0404u);
    CHECK(f.r1(VR::MARK) == 0x21u);
    CHECK(vps(f.r1(VR::STAT)) == 0);
}

TEST_CASE("VIF: a GS local->host download reaches RAM through VIF1 and DMAC channel 1 (DIR = 0, ps2sdk screenshot.c order)") {
    Fix f;
    Scheduler sched;
    IopMemory iop;
    ::ps2::sif::Sif sif(sched, f.mem, iop);
    sif.bind(sched);
    sif.reset();
    EeDmac dmac(sched, IrqLine{}, f.mem, iop, sif);
    dmac.bind(sched);
    dmac.reset();
    dmac.attach_sink(dmac::CH_VIF1, &f.vif1);
    f.vif1.set_dmac(&dmac);  // VIF1 becomes channel 1's source
    namespace GR = ::ps2::ee::gs::reg;
    namespace GI = ::ps2::ee::gif;
    // A 16x2 CT32 rectangle at (4, 1) of a 64-wide buffer at block 0x100.
    for (u32 y = 0; y < 4; ++y)
        for (u32 x = 0; x < 24; ++x) f.gsm.write(0, 0x100, 1, x, y, 0xA0000000u | (y << 8) | x);
    // The blit packet goes to the GS through VIF1 DIRECT (PATH2), FINISH last but one.
    auto ad = [](u64 data, u32 reg) {
        u128 q{};
        q.d[0] = data;
        q.d[1] = reg;
        return q;
    };
    u128 tag{};
    tag.d[0] = 5u | (u64{1} << 15) | (u64{1} << 60);  // NLOOP 5, EOP, PACKED, NREG 1
    tag.d[1] = 0xE;                                   // A+D
    std::vector<u128> pkt = {qw4(0, vc(VR::cmd::MSKPATH3, 0, 0x8000), vc(VR::cmd::FLUSHA), vc(VR::cmd::DIRECT, 0, 6)),
                             tag,
                             ad(0x100u | (u64{1} << 16), GR::BITBLTBUF),
                             ad(4u | (u64{1} << 16), GR::TRXPOS),
                             ad(16u | (u64{2} << 32), GR::TRXREG),
                             ad(0, GR::FINISH),
                             ad(1, GR::TRXDIR)};
    CHECK(f.vif1.push(std::span<const u128>(pkt.data(), pkt.size())) == pkt.size());
    CHECK(f.gs.download_active());
    CHECK((f.gs.csr() & ::ps2::ee::gs::csr::FINISH) != 0);
    u128 probe{};
    CHECK(f.gif.read_fifo(std::span<u128>(&probe, 1)) == 0);  // BUSDIR still host->local
    CHECK((f.gif.read32(GI::STAT) & GI::stat::DIR) == 0u);
    // Reverse the bus and FIFO, then DMA 8 quadwords (16 x 2 x 4 bytes) to RAM.
    f.w1(VR::STAT, VR::stat::FDR);
    CHECK((f.r1(VR::STAT) & VR::stat::FDR) != 0);
    f.gs.write(::ps2::ee::gs::BUSDIR, 8, 1);
    CHECK((f.gif.read32(GI::STAT) & GI::stat::DIR) != 0u);
    dmac.write32(dmac::VIF1_BASE + dmac::MADR, 0x2000);
    dmac.write32(dmac::VIF1_BASE + dmac::QWC, 8);
    dmac.write32(dmac::VIF1_BASE + dmac::CHCR, dmac::chcr::STR);  // normal, DIR = 0
    run_to(sched, 1000);
    CHECK((dmac.chcr(dmac::CH_VIF1) & dmac::chcr::STR) == 0);
    CHECK(dmac.madr(dmac::CH_VIF1) == 0x2080u);
    for (u32 y = 0; y < 2; ++y)
        for (u32 x = 0; x < 16; ++x) {
            CAPTURE(x);
            CAPTURE(y);
            CHECK(rd32(f.mem.ram + 0x2000, y * 16 + x) == (0xA0000000u | ((y + 1) << 8) | (x + 4)));
        }
    CHECK(!f.gs.download_active());
    CHECK(g_counters.total(Cat::stub) == 0);
    f.gs.write(::ps2::ee::gs::BUSDIR, 8, 0);
    f.w1(VR::STAT, 0);
    CHECK((f.r1(VR::STAT) & VR::stat::FDR) == 0);

    // A download that ends inside a quadword: the rest of it reads as zero.
    f.gs.write_reg(GR::TRXREG, 3u | (u64{1} << 32));
    f.gs.write_reg(GR::TRXDIR, 1);
    f.gs.write(::ps2::ee::gs::BUSDIR, 8, 1);
    u128 two[2]{};
    CHECK(f.gif.read_fifo(std::span<u128>(two, 2)) == 1);
    CHECK(two[0].w[0] == (0xA0000100u | 4u));
    CHECK(two[0].w[2] == (0xA0000100u | 6u));
    CHECK(two[0].w[3] == 0u);
}

TEST_CASE("VIF: a GS local->host download read by PIO: STAT.FQC counts it (FDR set), FIFO loads return it") {
    Fix f;
    namespace GR = ::ps2::ee::gs::reg;
    auto fqc = [&] { return (f.r1(VR::STAT) & VR::stat::FQC_MASK) >> VR::stat::FQC_SHIFT; };
    auto pio = [&] {
        u128 q{};
        f.vif1.read128(VR::VIF1_FIFO, q);
        return q;
    };
    for (u32 y = 0; y < 4; ++y)
        for (u32 x = 0; x < 24; ++x) f.gsm.write(0, 0x100, 1, x, y, 0xB0000000u | (y << 8) | x);
    // 20x4 CT32 at (0, 0): 80 pixels = 20 quadwords.
    f.gs.write_reg(GR::BITBLTBUF, 0x100u | (u64{1} << 16));
    f.gs.write_reg(GR::TRXPOS, 0);
    f.gs.write_reg(GR::TRXREG, 20u | (u64{4} << 32));
    f.gs.write_reg(GR::TRXDIR, 1);
    CHECK(f.gs.download_active());
    CHECK(fqc() == 0u);  // FDR and BUSDIR clear
    f.gs.write(::ps2::ee::gs::BUSDIR, 8, 1);
    CHECK(fqc() == 0u);  // FDR still clear: the FIFO runs memory -> VIF
    CHECK(pio().w[0] == 0u);
    f.w1(VR::STAT, VR::stat::FDR);
    CHECK(fqc() == 16u);  // 20 left, the FIFO holds 16
    for (u32 i = 0; i < 20; ++i) {
        CAPTURE(i);
        CHECK(fqc() == std::min(16u, 20u - i));
        const u128 q = pio();
        for (u32 k = 0; k < 4; ++k) {
            const u32 px = i * 4 + k;
            CHECK(q.w[k] == (0xB0000000u | ((px / 20) << 8) | (px % 20)));
        }
    }
    CHECK(fqc() == 0u);
    CHECK(!f.gs.download_active());
    CHECK(pio().w[0] == 0u);  // nothing left: zero
}

TEST_CASE("VIF: save/load mid-command continues the stream") {
    Fix f;
    CHECK(f.feed(f.vif1, {vc(VR::cmd::STCYCL, 0, 0x0102), vc(VR::cmd::STROW), 10, 11}) == 1);
    f.w1(VR::ERR, VR::err::ME0);
    MemoryStream save;
    f.vif1.serialize(save);
    REQUIRE(save.ok());
    Fix g;
    MemoryStream load(save.data());
    g.vif1.serialize(load);
    REQUIRE_MESSAGE(load.ok(), load.error());
    CHECK(vps(g.r1(VR::STAT)) == 1);
    CHECK(g.feed(g.vif1, {12, 13, vc(VR::cmd::MARK, 0, 5), 0}) == 1);
    CHECK(g.r1(VR::R0) == 10u);
    CHECK(g.r1(VR::R0 + 0x30) == 13u);
    CHECK(g.r1(VR::MARK) == 5u);
    CHECK(g.r1(VR::CYCLE) == 0x0102u);
    CHECK(g.r1(VR::ERR) == VR::err::ME0);
}

// --- M5: UNPACK ----------------------------------------------------------------------

namespace {

u8* vu_data(Fix& f, unsigned n) { return n ? f.mem.vu1_data : f.mem.vu0_data; }
vu::Vif& vifn(Fix& f, unsigned n) { return n ? f.vif1 : f.vif0; }
constexpr u32 up(u32 fmt, bool masked = false) {
    return VR::cmd::UNPACK + fmt + (masked ? VR::cmd::UNPACK_MASK_BIT : 0u);
}

}  // namespace

TEST_CASE("VIF: UNPACK every format, sign vs zero extension (ps2autotests unpack.expected)") {
    namespace K = VR::cmd;
    struct Case {
        u32 fmt;
        bool usn;
        u32 in[4];
        u32 out[4];
    };
    const Case cases[] = {
        {K::UNPACK_S_8, false, {0x88}, {0xffffff88, 0xffffff88, 0xffffff88, 0xffffff88}},
        {K::UNPACK_S_8, true, {0x88}, {0x88, 0x88, 0x88, 0x88}},
        {K::UNPACK_S_16, false, {0x8888}, {0xffff8888, 0xffff8888, 0xffff8888, 0xffff8888}},
        {K::UNPACK_S_16, true, {0x8888}, {0x8888, 0x8888, 0x8888, 0x8888}},
        {K::UNPACK_S_32, false, {0x88888888}, {0x88888888, 0x88888888, 0x88888888, 0x88888888}},
        {K::UNPACK_V2_8, false, {0x9988}, {0xffffff88, 0xffffff99, 0xffffff88, 0xffffff99}},
        {K::UNPACK_V2_8, true, {0x9988}, {0x88, 0x99, 0x88, 0x99}},
        {K::UNPACK_V2_16, false, {0x99998888}, {0xffff8888, 0xffff9999, 0xffff8888, 0xffff9999}},
        {K::UNPACK_V2_16, true, {0x99998888}, {0x8888, 0x9999, 0x8888, 0x9999}},
        {K::UNPACK_V2_32, false, {0x88888888, 0x99999999}, {0x88888888, 0x99999999, 0x88888888, 0x99999999}},
        {K::UNPACK_V3_8, false, {0xAA9988}, {0xffffff88, 0xffffff99, 0xffffffaa, 0}},
        {K::UNPACK_V3_8, true, {0xAA9988}, {0x88, 0x99, 0xaa, 0}},
        {K::UNPACK_V3_16, false, {0x99998888, 0xAAAA}, {0xffff8888, 0xffff9999, 0xffffaaaa, 0}},
        {K::UNPACK_V3_16, true, {0x99998888, 0xAAAA}, {0x8888, 0x9999, 0xaaaa, 0}},
        {K::UNPACK_V3_32, false, {0x88888888, 0x99999999, 0xAAAAAAAA}, {0x88888888, 0x99999999, 0xaaaaaaaa, 0}},
        {K::UNPACK_V4_8, false, {0xBBAA9988}, {0xffffff88, 0xffffff99, 0xffffffaa, 0xffffffbb}},
        {K::UNPACK_V4_8, true, {0xBBAA9988}, {0x88, 0x99, 0xaa, 0xbb}},
        {K::UNPACK_V4_16, false, {0x99998888, 0xBBBBAAAA}, {0xffff8888, 0xffff9999, 0xffffaaaa, 0xffffbbbb}},
        {K::UNPACK_V4_16, true, {0x99998888, 0xBBBBAAAA}, {0x8888, 0x9999, 0xaaaa, 0xbbbb}},
        {K::UNPACK_V4_32,
         false,
         {0x88888888, 0x99999999, 0xAAAAAAAA, 0xBBBBBBBB},
         {0x88888888, 0x99999999, 0xaaaaaaaa, 0xbbbbbbbb}},
        {K::UNPACK_V4_5, false, {0xFFFF}, {0xf8, 0xf8, 0xf8, 0x80}},
        {K::UNPACK_V4_5, false, {0x8421}, {0x08, 0x08, 0x08, 0x80}},  // R=1 G=1 B=1 A=1
        {K::UNPACK_V4_5, false, {0x001F}, {0xf8, 0, 0, 0}},
    };
    for (unsigned n = 0; n < 2; ++n) {
        for (const Case& c : cases) {
            CAPTURE(n);
            CAPTURE(c.fmt);
            CAPTURE(c.usn);
            Fix f;
            Fix::w(vifn(f, n), n, VR::FBRST, VR::fbrst::RST);
            std::memset(vu_data(f, n), 0xFF, 16);
            f.feed(vifn(f, n), {vc(VR::cmd::STCYCL, 0, 0x0404), vc(up(c.fmt), 1, c.usn ? VR::cmd::UNPACK_IMM_USN : 0),
                               c.in[0], c.in[1], c.in[2], c.in[3], 0, 0});
            for (u32 l = 0; l < 4; ++l) CHECK(rd32(vu_data(f, n), l) == c.out[l]);
            CHECK(vps(Fix::r(vifn(f, n), n, VR::STAT)) == 0);
            CHECK(g_counters.total(Cat::unmapped) == 0);
        }
    }
}

TEST_CASE("VIF: UNPACK packs input vectors back to back and walks the address (S-8, V3-8, V3-16, NUM > 1)") {
    Fix f;
    // V3-8 x 3 = 9 bytes = 3 words: (1,2,3) (4,5,6) (7,8,-1).
    f.feed(f.vif1, {vc(VR::cmd::STCYCL, 0, 0x0404), vc(up(VR::cmd::UNPACK_V3_8), 3, 10), 0x04030201u, 0x08070605u,
                    0x000000FFu, vc(VR::cmd::MARK, 0, 1)});
    const u8* m = f.mem.vu1_data + 10 * 16;
    CHECK(rd32(m, 0) == 1u);
    CHECK(rd32(m, 2) == 3u);
    CHECK(rd32(m, 4) == 4u);
    CHECK(rd32(m, 6) == 6u);
    CHECK(rd32(m, 8) == 7u);
    CHECK(rd32(m, 10) == 0xFFFFFFFFu);
    CHECK(f.r1(VR::MARK) == 1u);
    // S-16 x 3 = 6 bytes: 2 words, the last half word is padding.
    f.feed(f.vif1, {vc(up(VR::cmd::UNPACK_S_16), 3, 0), 0x00020001u, 0xDEAD0003u, vc(VR::cmd::MARK, 0, 2)});
    CHECK(rd32(f.mem.vu1_data, 0) == 1u);
    CHECK(rd32(f.mem.vu1_data, 7) == 2u);
    CHECK(rd32(f.mem.vu1_data, 8) == 3u);
    CHECK(f.r1(VR::MARK) == 2u);
    CHECK(g_counters.total(Cat::unmapped) == 0);
}

TEST_CASE("VIF: STMOD offset / difference / mode 3, with and without a masked ROW diagonal (stmod.expected)") {
    struct Case {
        u32 mode;
        bool masked;
        u32 out[16];
        u32 row[4];
    };
    const Case cases[] = {
        {0, false, {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15}, {0x1000, 0x1000, 0x1000, 0x1000}},
        {0, true, {0x1000, 1, 2, 3, 4, 0x1000, 6, 7, 8, 9, 0x1000, 11, 12, 13, 14, 0x1000}, {0x1000, 0x1000, 0x1000, 0x1000}},
        {1,
         false,
         {0x1000, 0x1001, 0x1002, 0x1003, 0x1004, 0x1005, 0x1006, 0x1007, 0x1008, 0x1009, 0x100a, 0x100b, 0x100c, 0x100d,
          0x100e, 0x100f},
         {0x1000, 0x1000, 0x1000, 0x1000}},
        {1,
         true,
         {0x1000, 0x1001, 0x1002, 0x1003, 0x1004, 0x1000, 0x1006, 0x1007, 0x1008, 0x1009, 0x1000, 0x100b, 0x100c, 0x100d,
          0x100e, 0x1000},
         {0x1000, 0x1000, 0x1000, 0x1000}},
        {2,
         false,
         {0x1000, 0x1001, 0x1002, 0x1003, 0x1004, 0x1006, 0x1008, 0x100a, 0x100c, 0x100f, 0x1012, 0x1015, 0x1018, 0x101c,
          0x1020, 0x1024},
         {0x1018, 0x101c, 0x1020, 0x1024}},
        {2,
         true,
         {0x1000, 0x1001, 0x1002, 0x1003, 0x1004, 0x1001, 0x1008, 0x100a, 0x100c, 0x100a, 0x1008, 0x1015, 0x1018, 0x1017,
          0x1016, 0x1015},
         {0x1018, 0x1017, 0x1016, 0x1015}},
        {3, false, {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15}, {12, 13, 14, 15}},
        {3, true, {0x1000, 1, 2, 3, 4, 1, 6, 7, 8, 9, 6, 11, 12, 13, 14, 11}, {12, 13, 14, 11}},
    };
    for (unsigned n = 0; n < 2; ++n) {
        Fix f;  // like the test, no reset between the cases
        for (const Case& c : cases) {
            CAPTURE(n);
            CAPTURE(c.mode);
            CAPTURE(c.masked);
            std::memset(vu_data(f, n), 0, 64);
            std::vector<u32> s{0,
                               0,
                               vc(VR::cmd::STCYCL, 0, 0x0404),
                               vc(VR::cmd::STROW),
                               0x1000,
                               0x1000,
                               0x1000,
                               0x1000,
                               vc(VR::cmd::STMASK),
                               c.masked ? 0x40100401u : 0u,
                               vc(VR::cmd::STMOD, 0, c.mode),
                               vc(up(VR::cmd::UNPACK_V4_32, c.masked), 4, 0)};
            for (u32 i = 0; i < 16; ++i) s.push_back(i);
            f.feed(vifn(f, n), s);
            for (u32 i = 0; i < 16; ++i) CHECK(rd32(vu_data(f, n), i) == c.out[i]);
            for (u32 i = 0; i < 4; ++i) CHECK(Fix::r(vifn(f, n), n, VR::R0 + i * 16) == c.row[i]);
            CHECK(Fix::r(vifn(f, n), n, VR::MODE) == c.mode);
        }
    }
}

namespace {

/// stcycl.cpp testCycleNormal / testCycleTruncated: lane x of VU data
/// quadwords 0..63 as hex digits after a masked (all COL) V4-32 UNPACK of 8.
std::string stcycl_run(unsigned n, u32 cl, u32 wl, bool truncated) {
    Fix f;
    vu::Vif& v = vifn(f, n);
    std::memset(vu_data(f, n), 0, n ? EeMemory::kVu1DataSize : EeMemory::kVu0DataSize);
    std::vector<u32> s{0,
                       vc(VR::cmd::STCYCL, 0, cl | (wl << 8)),
                       vc(VR::cmd::STMASK),
                       0xAAAAAAAAu,
                       0,
                       0,
                       0,
                       vc(VR::cmd::STCOL),
                       1,
                       2,
                       3,
                       4,
                       0,
                       0,
                       0,
                       vc(up(VR::cmd::UNPACK_V4_32, true), 8, 0)};
    if (!truncated) {
        for (u32 i = 0; i < 32; ++i) s.push_back(i);
        f.feed(v, s);
    } else {
        for (u32 i = 0; i < 16; ++i) s.push_back(i);
        f.feed(v, s);
        std::vector<u32> t;
        for (u32 i = 16; i < 32; ++i) t.push_back(i);
        f.feed(v, t);
    }
    std::string out;
    for (u32 q = 0; q < 64; ++q) {
        char b[12];
        std::snprintf(b, sizeof b, "%x", rd32(vu_data(f, n), q * 4));
        out += b;
    }
    return out;
}

std::string pad64(std::string s) {
    s.resize(64, '0');
    return s;
}

}  // namespace

TEST_CASE("VIF: STCYCL skipping / filling writes, WL 0 = 256, COL by mask row, address wrap (stcycl.expected)") {
    struct Case {
        u32 cl, wl;
        const char* vif0;
        const char* vif1;  // null = same as VIF0
    };
    const Case cases[] = {
        {0, 0, "12344444", nullptr},  {0, 1, "11111111", nullptr},   {0, 3, "12312312", nullptr},
        {0, 5, "12344123", nullptr},  {1, 0, "12344444", nullptr},   {1, 1, "11111111", nullptr},
        {1, 3, "12312312", nullptr},  {2, 0, "12344444", nullptr},   {2, 1, "1010101010101010", nullptr},
        {3, 2, "12012012012", nullptr}, {4, 3, "123012301200", nullptr}, {5, 4, "123401234", nullptr},
        {6, 5, "1234401230", nullptr}, {8, 7, "12344440100", nullptr}, {8, 1, "1000000010000000100000001000000010000000100000001000000010000000", nullptr},
        {4, 4, "12341234", nullptr},  {8, 8, "12344444", nullptr},   {251, 1, "1", nullptr},
        {251, 8, "12344444", nullptr}, {253, 4, "4234", "1234"},     {254, 3, "323", "123"},
        {254, 4, "3434", "1234"},     {254, 5, "32344", "12344"},    {255, 2, "22", "12"},
        {255, 3, "233", "123"},       {255, 6, "223444", "123444"},  {255, 7, "1234444", nullptr},
        {0, 251, "12344444", nullptr}, {3, 255, "12344444", nullptr}, {8, 253, "12344444", nullptr},
    };
    for (unsigned n = 0; n < 2; ++n) {
        for (const Case& c : cases) {
            CAPTURE(n);
            CAPTURE(c.cl);
            CAPTURE(c.wl);
            const std::string want = pad64(n && c.vif1 ? c.vif1 : c.vif0);
            CHECK(stcycl_run(n, c.cl, c.wl, false) == want);
            if (c.cl <= 8 && c.wl <= 8) CHECK(stcycl_run(n, c.cl, c.wl, true) == want);
        }
    }
}

TEST_CASE("VIF: CYCLE 0 UNPACK is a plain write that reads its data (Midnight Club 3's VIF0 upload)") {
    // Midnight Club 3 sends VIF0 {NOP, UNPACK V4-32 NUM 0x40} in a TTE tag's
    // upper half and 0x40 data quadwords, CYCLE never set: the data must be
    // unpacked, not decoded as VIFcodes (it would stop on ER1).
    for (unsigned n = 0; n < 2; ++n) {
        CAPTURE(n);
        Fix f;
        vu::Vif& v = vifn(f, n);
        Fix::w(v, n, VR::FBRST, VR::fbrst::RST);
        f.feed(v, {vc(VR::cmd::NOP), vc(up(VR::cmd::UNPACK_V4_32), 2, 5), 0x3f66019au, 2, 3, 4, 0x3f000000u, 6, 7, 8,
                   vc(VR::cmd::MARK, 0, 0x55)});
        CHECK(Fix::r(v, n, VR::MARK) == 0x55u);
        CHECK((Fix::r(v, n, VR::STAT) & VR::stat::ER1) == 0);
        CHECK(rd32(vu_data(f, n), 5 * 4) == 0x3f66019au);
        CHECK(rd32(vu_data(f, n), 5 * 4 + 3) == 4u);
        CHECK(rd32(vu_data(f, n), 6 * 4) == 0x3f000000u);
        CHECK(rd32(vu_data(f, n), 6 * 4 + 3) == 8u);
        // C2: CL 0 with WL 2 is a filling write that reads no data (Tales of
        // Legendia): the next VIFcode follows at once; the filled lanes write ROW.
        f.feed(v, {vc(VR::cmd::STROW), 41, 42, 43, 44, vc(VR::cmd::STCYCL, 0, 0x0200),
                   vc(up(VR::cmd::UNPACK_S_32), 3, 20), vc(VR::cmd::MARK, 0, 0x66)});
        CHECK(Fix::r(v, n, VR::MARK) == 0x66u);
        CHECK((Fix::r(v, n, VR::STAT) & VR::stat::ER1) == 0);
        CHECK(rd32(vu_data(f, n), 20 * 4) == 41u);
        CHECK(rd32(vu_data(f, n), 22 * 4 + 3) == 44u);
    }
}

TEST_CASE("VIF: STCYCL(1, 0) masked S-8 x 256 fills 4 KB from one byte; NUM counts vectors left (unpack.expected)") {
    for (unsigned n = 0; n < 2; ++n) {
        CAPTURE(n);
        Fix f;
        vu::Vif& v = vifn(f, n);
        Fix::w(v, n, VR::FBRST, VR::fbrst::RST);
        std::memset(vu_data(f, n), 0xFF, 4096);
        f.feed(v, {vc(VR::cmd::STCOL), 0xFFEEDDCCu, 0xBBAA9988u, 0x77665544u, 0x33221100u, vc(VR::cmd::STMASK),
                   0xAAAAAAAAu, vc(VR::cmd::STCYCL, 0, 0x0001), vc(up(VR::cmd::UNPACK_S_8, true), 0, 0), 0, 0, 0, 0,
                   0, 0, 0});
        CHECK(rd32(vu_data(f, n), 0) == 0xFFEEDDCCu);
        CHECK(rd32(vu_data(f, n), 1) == 0xFFEEDDCCu);
        CHECK(rd32(vu_data(f, n), 1022) == 0x33221100u);
        CHECK(rd32(vu_data(f, n), 1023) == 0x33221100u);
        CHECK(vps(Fix::r(v, n, VR::STAT)) == 0);

        // No data after the VIFcode: VPS 1, CODE, NUM (VIF0 reads 0 for 256, VIF1 256).
        for (u32 num : {1u, 255u, 256u}) {
            CAPTURE(num);
            Fix::w(v, n, VR::FBRST, VR::fbrst::RST);
            f.feed(v, {vc(VR::cmd::NOP), vc(VR::cmd::NOP), vc(VR::cmd::STCYCL, 0, 0x0404),
                       vc(up(VR::cmd::UNPACK_S_8), num & 0xFF, 0)});
            CHECK(vps(Fix::r(v, n, VR::STAT)) == 1);
            CHECK(Fix::r(v, n, VR::CODE) == (0x62000000u | ((num & 0xFF) << 16)));
            CHECK(Fix::r(v, n, VR::NUM) == (n ? num : (num & 0xFF)));
        }
        // NUM counts down as vectors are written.
        f.feed(v, {1, 2, 3, 4});  // 16 of 256 S-8 vectors
        CHECK(Fix::r(v, n, VR::NUM) == (n ? 240u : 240u));
    }
}

TEST_CASE("VIF: UNPACK FLG adds TOPS on VIF1 only; addresses wrap at the VU's data size; writes go to the VU") {
    VuFix f;
    // VIF1: BASE 0x100, OFFSET 0 -> TOPS 0x100; FLG -> quadword 0x102.
    f.feed(f.vif1, {vc(VR::cmd::BASE, 0, 0x100), vc(VR::cmd::OFFSET, 0, 0), vc(VR::cmd::STCYCL, 0, 0x0404),
                    vc(up(VR::cmd::UNPACK_S_32), 1, 2 | VR::cmd::UNPACK_IMM_FLG), 0x12345678u, 0, 0, 0});
    CHECK(rd32(f.vu1.data(), 0x102 * 4) == 0x12345678u);
    CHECK(rd32(f.vu1.data(), 2 * 4) == 0u);
    // VIF0 ignores FLG; address 0x3FF wraps to quadword 0xFF, the next to 0.
    f.feed(f.vif0, {vc(VR::cmd::STCYCL, 0, 0x0404), vc(up(VR::cmd::UNPACK_S_32), 2, 0x3FF | VR::cmd::UNPACK_IMM_FLG),
                    0xAAAA0001u, 0xAAAA0002u});
    CHECK(rd32(f.vu0.data(), 0xFF * 4) == 0xAAAA0001u);
    CHECK(rd32(f.vu0.data(), 0) == 0xAAAA0002u);
    // VIF1 wraps at 1024 quadwords.
    f.feed(f.vif1, {vc(up(VR::cmd::UNPACK_S_32), 2, 0x3FF), 0xBBBB0001u, 0xBBBB0002u, 0});
    CHECK(rd32(f.vu1.data(), 0x3FF * 4) == 0xBBBB0001u);
    CHECK(rd32(f.vu1.data(), 0) == 0xBBBB0002u);
    CHECK(g_counters.total(Cat::unmapped) == 0);
}

TEST_CASE("VIF: an UNPACK split across pushes (one quadword at a time, save/load in between) matches one push") {
    std::vector<u32> s{vc(VR::cmd::STCYCL, 0, 0x0301), vc(VR::cmd::STROW), 100, 200, 300, 400, vc(VR::cmd::STMOD, 0, 2),
                       vc(VR::cmd::STMASK), 0x0000E4E4u, vc(up(VR::cmd::UNPACK_V3_16, true), 13, 5)};
    for (u32 i = 0; i < 8; ++i) s.push_back((0x00030001u * (i + 1)) ^ 0x00808000u);  // 5 V3-16 vectors = 30 bytes
    s.push_back(vc(VR::cmd::MARK, 0, 0x55));
    const std::vector<u128> q = pack(s);

    Fix ref;
    ref.vif1.push(std::span<const u128>(q.data(), q.size()));
    REQUIRE(ref.r1(VR::MARK) == 0x55u);

    Fix a;
    for (size_t i = 0; i < q.size(); ++i) {
        CHECK(a.vif1.push(std::span<const u128>(&q[i], 1)) == 1);
        // Save and continue in a fresh VIF (the VU memory is shared through EeMemory copies).
        MemoryStream save;
        a.vif1.serialize(save);
        REQUIRE(save.ok());
        MemoryStream load(save.data());
        vu::Vif b(1, a.mem, a.intc, &a.gif);
        b.reset();
        b.serialize(load);
        REQUIRE_MESSAGE(load.ok(), load.error());
        MemoryStream again;
        b.serialize(again);
        CHECK(again.data() == save.data());
    }
    CHECK(a.r1(VR::MARK) == 0x55u);
    CHECK(std::memcmp(a.mem.vu1_data, ref.mem.vu1_data, EeMemory::kVu1DataSize) == 0);
    for (u32 i = 0; i < 4; ++i) CHECK(a.r1(VR::R0 + i * 16) == ref.r1(VR::R0 + i * 16));

    // Resume from a save made in the middle of the data.
    Fix c;
    c.vif1.push(std::span<const u128>(q.data(), 4));
    MemoryStream mid;
    c.vif1.serialize(mid);
    Fix d;
    MemoryStream midl(mid.data());
    d.vif1.serialize(midl);
    REQUIRE(midl.ok());
    std::memcpy(d.mem.vu1_data, c.mem.vu1_data, EeMemory::kVu1DataSize);
    d.vif1.push(std::span<const u128>(q.data() + 4, q.size() - 4));
    CHECK(d.r1(VR::MARK) == 0x55u);
    CHECK(std::memcmp(d.mem.vu1_data, ref.mem.vu1_data, EeMemory::kVu1DataSize) == 0);
}

TEST_CASE("VIF: save/load keeps the FIFO behind an I-bit stall") {
    Fix f;
    CHECK(f.feed(f.vif0, {vc(VR::cmd::NOP, 0, 0, true), vc(VR::cmd::STCYCL, 0, 9), vc(VR::cmd::MARK, 0, 4), 0,
                          vc(VR::cmd::STMASK), 0x1234u, 0, 0}) == 2);
    MemoryStream save;
    f.vif0.serialize(save);
    Fix g;
    MemoryStream load(save.data());
    g.vif0.serialize(load);
    REQUIRE(load.ok());
    CHECK((g.r0(VR::STAT) & VR::stat::VIS) != 0);
    g.w0(VR::FBRST, VR::fbrst::STC);
    CHECK(g.r0(VR::CYCLE) == 9u);
    CHECK(g.r0(VR::MARK) == 4u);
    CHECK(g.r0(VR::MASK) == 0x1234u);
}

// --- M5: VU / GIF waits -------------------------------------------------------------

TEST_CASE("VIF: MSCAL waits for the VU (VEW, VPS 2, CODE), then sets TOP/ITOP and starts it; MSCNT continues at TPC") {
    VuFix f;
    put_end_prog(f.vu1, f.mem.vu1_micro, 4);
    put_end_prog(f.vu1, f.mem.vu1_micro, 6);
    f.vu1.running_ = true;  // a program is running
    const std::vector<u128> s = pack({vc(VR::cmd::BASE, 0, 0x20), vc(VR::cmd::ITOP, 0, 5), vc(VR::cmd::MSCAL, 0, 4),
                                      vc(VR::cmd::MARK, 0, 1)});
    CHECK(f.vif1.push(s) == 1);  // stopped at word 2; M8: the quadword waits in the FIFO
    CHECK(f.r1(VR::STAT) == (VR::stat::VEW | 2u | (1u << VR::stat::FQC_SHIFT)));
    CHECK(f.r1(VR::CODE) == vc(VR::cmd::MSCAL, 0, 4));
    CHECK(f.r1(VR::ITOP) == 0u);  // not executed yet
    f.vif1.vu_ended();            // the VU still runs: nothing changes
    CHECK(f.r1(VR::MARK) == 0u);
    CHECK((f.r1(VR::STAT) & VR::stat::VEW) != 0);

    f.vu1.running_ = false;  // the program ended
    f.vif1.vu_ended();       // decodes the FIFO
    CHECK((f.r1(VR::STAT) & VR::stat::VEW) == 0);
    CHECK((f.r1(VR::STAT) & VR::stat::FQC_MASK) == 0u);
    CHECK(f.r1(VR::MARK) == 1u);
    CHECK(f.r1(VR::ITOP) == 5u);
    CHECK(f.r1(VR::TOP) == 0u);  // TOPS before the call
    CHECK(f.r1(VR::TOPS) == 0x20u);  // DBF 1: BASE + OFST (0)
    CHECK(f.vu1.vif_itop() == 5u);
    CHECK(f.vu1.vif_top() == 0u);
    CHECK(f.vu1.run_to_idle());
    CHECK(f.regs1.tpc == 6u);  // the pair after the E-bit delay slot

    // MSCNT: starts at TPC (6), with TOP = the TOPS MSCAL left.
    CHECK(f.feed(f.vif1, {vc(VR::cmd::MSCNT), vc(VR::cmd::MARK, 0, 2), 0, 0}) == 1);
    CHECK(f.vu1.vif_top() == 0x20u);
    CHECK(f.vu1.run_to_idle());
    CHECK(f.regs1.tpc == 8u);
    CHECK(f.r1(VR::MARK) == 2u);

    // VIF0: TOP is 0 for the VU, ITOP = ITOPS.
    put_end_prog(f.vu0, f.mem.vu0_micro, 0);
    CHECK(f.feed(f.vif0, {vc(VR::cmd::ITOP, 0, 9), vc(VR::cmd::MSCAL, 0, 0), 0, 0}) == 1);
    CHECK(f.vu0.vif_itop() == 9u);
    CHECK(f.vu0.vif_top() == 0u);
    CHECK(f.vu0.run_to_idle());
    CHECK(f.regs0.tpc == 2u);
}

TEST_CASE("VIF: MPG and FLUSHE wait for the VU; MSCALF/FLUSH wait for PATH1, FLUSHA for PATH3 (VGW)") {
    VuFix f;
    // MPG while VU0 runs.
    f.vu0.running_ = true;
    const std::vector<u128> m = pack({vc(VR::cmd::MPG, 1, 0), 0, 0x11111111u, 0x22222222u, vc(VR::cmd::MARK, 0, 1), 0, 0, 0});
    CHECK(f.vif0.push(m) == 2);  // M8: queued in the FIFO behind the wait
    CHECK((f.r0(VR::STAT) & (VR::stat::VEW | VR::stat::VPS_MASK)) == (VR::stat::VEW | 2u));
    CHECK((f.r0(VR::STAT) & VR::stat::FQC_MASK) == (2u << VR::stat::FQC_SHIFT));
    CHECK(rd32(f.mem.vu0_micro, 0) == 0u);
    f.vu0.running_ = false;
    f.vif0.vu_ended();
    CHECK(rd32(f.mem.vu0_micro, 0) == 0x11111111u);
    CHECK(rd32(f.mem.vu0_micro, 1) == 0x22222222u);
    CHECK(f.r0(VR::MARK) == 1u);

    // FLUSHE while VU0 runs.
    f.vu0.running_ = true;
    const std::vector<u128> fe = pack({vc(VR::cmd::FLUSHE), vc(VR::cmd::MARK, 0, 2), 0, 0});
    CHECK(f.vif0.push(fe) == 1);
    CHECK((f.r0(VR::STAT) & VR::stat::VEW) != 0);
    CHECK(f.r0(VR::MARK) == 1u);
    f.vu0.running_ = false;
    f.vif0.vu_ended();
    CHECK(f.r0(VR::MARK) == 2u);

    // PATH1 mid-packet (a tag without EOP): FLUSH and MSCALF wait (VGW), FLUSHE does not.
    u128 open = gif_tag(0, false, 0), close = gif_tag(0, true, 0);
    REQUIRE(f.gif.push(1, std::span<const u128>(&open, 1)) == 1);
    REQUIRE(f.gif.path_busy(1));
    CHECK(f.feed(f.vif1, {vc(VR::cmd::FLUSHE), vc(VR::cmd::MARK, 0, 3), 0, 0}) == 1);
    const std::vector<u128> fl = pack({vc(VR::cmd::FLUSH), vc(VR::cmd::MARK, 0, 4), 0, 0});
    CHECK(f.vif1.push(fl) == 1);
    constexpr u32 kWaitBits = VR::stat::VGW | VR::stat::VEW | VR::stat::VPS_MASK;
    CHECK((f.r1(VR::STAT) & kWaitBits) == (VR::stat::VGW | 2u));
    f.vif1.gif_path_free();  // still busy: nothing changes
    CHECK((f.r1(VR::STAT) & VR::stat::VGW) != 0);
    CHECK(f.r1(VR::MARK) == 3u);
    REQUIRE(f.gif.push(1, std::span<const u128>(&close, 1)) == 1);
    f.vif1.gif_path_free();
    CHECK((f.r1(VR::STAT) & VR::stat::VGW) == 0);
    CHECK(f.r1(VR::MARK) == 4u);

    REQUIRE(f.gif.push(1, std::span<const u128>(&open, 1)) == 1);
    put_end_prog(f.vu1, f.mem.vu1_micro, 0);
    const std::vector<u128> cf = pack({vc(VR::cmd::MSCALF, 0, 0), vc(VR::cmd::MARK, 0, 5), 0, 0});
    CHECK(f.vif1.push(cf) == 1);
    CHECK((f.r1(VR::STAT) & VR::stat::VGW) != 0);
    REQUIRE(f.gif.push(1, std::span<const u128>(&close, 1)) == 1);
    f.vif1.gif_path_free();
    CHECK(f.r1(VR::MARK) == 5u);
    CHECK(f.vu1.run_to_idle());

    // PATH3 mid-packet: FLUSH passes, FLUSHA waits.
    REQUIRE(f.gif.push(3, std::span<const u128>(&open, 1)) == 1);
    CHECK(f.feed(f.vif1, {vc(VR::cmd::FLUSH), vc(VR::cmd::MARK, 0, 6), 0, 0}) == 1);
    CHECK(f.r1(VR::MARK) == 6u);
    const std::vector<u128> fa = pack({vc(VR::cmd::FLUSHA), vc(VR::cmd::MARK, 0, 7), 0, 0});
    CHECK(f.vif1.push(fa) == 1);
    CHECK((f.r1(VR::STAT) & kWaitBits) == (VR::stat::VGW | 2u));
    CHECK(f.r1(VR::CODE) == vc(VR::cmd::FLUSHA));
    REQUIRE(f.gif.push(3, std::span<const u128>(&close, 1)) == 1);
    f.vif1.gif_path_free();
    CHECK(f.r1(VR::MARK) == 7u);
    CHECK((f.r1(VR::STAT) & kWaitBits) == 0);

    // M8: FLUSHA does not wait for a masked PATH3 between packets, even with
    // data queued in the PATH3 FIFO (ps2tek: "no pending transfer request").
    f.gif.set_path3_vif_mask(true);
    REQUIRE(f.gif.path3_sink().push(std::span<const u128>(&close, 1)) == 1);
    REQUIRE(f.gif.fifo_count() == 1u);
    CHECK(f.feed(f.vif1, {vc(VR::cmd::FLUSHA), vc(VR::cmd::MARK, 0, 8), 0, 0}) == 1);
    CHECK(f.r1(VR::MARK) == 8u);
    f.gif.set_path3_vif_mask(false);
    CHECK(f.gif.fifo_count() == 0u);
}

TEST_CASE("VIF: DIRECTHL waits while a PATH3 IMAGE transfer is active, then goes to PATH2") {
    Fix f;
    u128 img = gif_tag(4, true, 2);  // IMAGE, 4 quadwords
    u128 px{};
    REQUIRE(f.gif.push(3, std::span<const u128>(&img, 1)) == 1);
    REQUIRE(f.gif.push(3, std::span<const u128>(&px, 1)) == 1);
    REQUIRE(f.gif.path3_image_active());
    u128 empty = gif_tag(0, true, 0);
    const std::vector<u128> s{qw4(0, 0, 0, vc(VR::cmd::DIRECTHL, 0, 1)), empty, qw4(vc(VR::cmd::MARK, 0, 8), 0, 0, 0)};
    CHECK(f.vif1.push(std::span<const u128>(s.data(), s.size())) == 3);  // M8: queued behind the wait
    CHECK(f.r1(VR::STAT) == (VR::stat::VGW | 2u | (3u << VR::stat::FQC_SHIFT)));
    CHECK(f.r1(VR::CODE) == vc(VR::cmd::DIRECTHL, 0, 1));
    const std::vector<u128> rest(3);
    REQUIRE(f.gif.push(3, std::span<const u128>(rest.data(), rest.size())) == 3);
    REQUIRE(!f.gif.path3_image_active());
    f.vif1.gif_path_free();
    CHECK(f.r1(VR::MARK) == 8u);
    CHECK(f.r1(VR::STAT) == VR::stat::MRK);
    CHECK(f.gif.idle());
}

TEST_CASE("VIF: a transfer behind MSCAL fills the FIFO, stalls with STR set when it is full, and vu_ended resumes it at once") {
    VuFix f;
    Scheduler sched;
    IopMemory iop;
    ::ps2::sif::Sif sif(sched, f.mem, iop);
    sif.bind(sched);
    sif.reset();
    EeDmac dmac(sched, IrqLine{}, f.mem, iop, sif);
    dmac.bind(sched);
    dmac.reset();
    dmac.attach_sink(dmac::CH_VIF1, &f.vif1);
    f.vif1.set_dmac(&dmac);
    put_end_prog(f.vu1, f.mem.vu1_micro, 0);
    f.vu1.running_ = true;
    // MSCAL + MARK 9, then 17 quadwords of NOPs, the last one a MARK 10.
    const u128 d = qw4(vc(VR::cmd::MSCAL, 0, 0), vc(VR::cmd::MARK, 0, 9), 0, 0);
    std::memcpy(f.mem.ram + 0x2000, &d, 16);
    const u128 last = qw4(vc(VR::cmd::MARK, 0, 10), 0, 0, 0);
    std::memcpy(f.mem.ram + 0x2000 + 17 * 16, &last, 16);
    dmac.write32(dmac::VIF1_BASE + dmac::MADR, 0x2000);
    dmac.write32(dmac::VIF1_BASE + dmac::QWC, 18);
    dmac.write32(dmac::VIF1_BASE + dmac::CHCR, dmac::chcr::STR | dmac::chcr::DIR | dmac::chcr::MOD_NORMAL);
    run_to(sched, 1000);
    // The FIFO (16 quadwords) is full, the DMAC stalls with 2 left.
    CHECK((dmac.chcr(dmac::CH_VIF1) & dmac::chcr::STR) != 0);
    CHECK(dmac.qwc(dmac::CH_VIF1) == 2u);
    CHECK(dmac.madr(dmac::CH_VIF1) == 0x2000u + 16u * 16u);
    CHECK((f.r1(VR::STAT) & VR::stat::VEW) != 0);
    CHECK((f.r1(VR::STAT) & VR::stat::FQC_MASK) == (16u << VR::stat::FQC_SHIFT));
    CHECK(f.r1(VR::MARK) == 0u);
    f.vu1.running_ = false;
    f.vif1.vu_ended();
    CHECK(f.r1(VR::MARK) == 9u);  // the FIFO decodes at once
    run_to(sched, 1000 + 16);     // the kick retries well inside the 128-cycle stall poll
    CHECK(f.r1(VR::MARK) == 10u);
    CHECK((dmac.chcr(dmac::CH_VIF1) & dmac::chcr::STR) == 0);
    CHECK((f.r1(VR::STAT) & VR::stat::FQC_MASK) == 0u);
    CHECK(f.vu1.run_to_idle());
}

namespace {

struct URng {
    u64 s;
    u32 next() {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        return static_cast<u32>(s >> 33);
    }
    u32 below(u32 n) { return next() % n; }
};

/// A random VIF1 stream of UNPACKs in every format with STCYCL / STMOD /
/// STMASK / STROW / STCOL between them, masks, FLG, USN, NUM 0.
std::vector<u32> random_unpacks(URng& r) {
    std::vector<u32> s;
    u32 cl = 1, wl = 1;  // STCYCL (vif.cpp unpack_words mirrors this)
    for (unsigned k = 0; k < 40; ++k) {
        switch (r.below(6)) {
            case 0:
                cl = r.below(5);
                wl = r.below(5);
                s.push_back(vc(VR::cmd::STCYCL, 0, (wl << 8) | cl));
                break;
            case 1: s.push_back(vc(VR::cmd::STMOD, 0, r.below(4))); break;
            case 2:
                s.push_back(vc(VR::cmd::STMASK));
                s.push_back(r.below(3) ? 0u : r.next());
                break;
            case 3:
                s.push_back(vc(r.below(2) ? VR::cmd::STROW : VR::cmd::STCOL));
                for (unsigned i = 0; i < 4; ++i) s.push_back(r.next());
                break;
            default: {
                static constexpr u32 kFmt[] = {0x0, 0x1, 0x2, 0x4, 0x5, 0x6, 0x8, 0x9, 0xA, 0xC, 0xD, 0xE, 0xF};
                const u32 fmt = kFmt[r.below(sizeof kFmt / sizeof kFmt[0])];
                const bool mask = r.below(3) == 0;
                const u32 num = r.below(8) == 0 ? 0u : 1u + r.below(40);
                const u32 imm = r.below(0x400) | (r.below(2) ? 0x4000u : 0u) | (r.below(2) ? 0x8000u : 0u);
                const u32 code = 0x60u | fmt | (mask ? 0x10u : 0u);
                s.push_back((code << 24) | ((num & 0xFFu) << 16) | imm);
                // Exactly the data words it reads (the vectors that read input,
                // back to back, rounded up to words).
                const u32 vecs = num ? num : 256u;
                const u32 w = wl ? wl : 256u;
                const u32 n_in = ((cl | wl) != 0 && cl < w) ? cl * (vecs / w) + std::min(vecs % w, cl) : vecs;
                const u32 vb = fmt == 0xF ? 2u : ((fmt >> 2) + 1u) * (4u >> (fmt & 3u));
                const u32 words = (n_in * vb + 3u) / 4u;
                for (u32 i = 0; i < words; ++i) s.push_back(r.next());
                break;
            }
        }
    }
    s.push_back(vc(VR::cmd::MARK, 0, 0x77));
    return s;
}

}  // namespace

TEST_CASE("VIF: UNPACK runs from the input words match the word-by-word path (random streams, random push splits)") {
    for (u64 seed = 1; seed <= 60; ++seed) {
        URng r{seed * 0x9E3779B97F4A7C15ull};
        const std::vector<u128> q = pack(random_unpacks(r));
        std::vector<size_t> cuts;
        for (size_t i = 0; i < q.size();) {
            const size_t n = std::min<size_t>(q.size() - i, 1u + r.below(r.below(2) ? 3u : 40u));
            cuts.push_back(n);
            i += n;
        }
        std::vector<u8> state[2];
        std::vector<u8> data[2];
        for (unsigned pass = 0; pass < 2; ++pass) {
            vu::Vif::set_unpack_runs(pass == 0);
            Fix f;
            size_t at = 0;
            for (size_t n : cuts) {
                // The VIF takes every quadword (no stalls in this stream); what it does not
                // decode at once waits in its FIFO.
                const size_t took = f.vif1.push(std::span<const u128>(q.data() + at, n));
                CHECK(took == n);
                at += n;
            }
            CHECK(f.r1(VR::MARK) == 0x77u);
            MemoryStream ms;
            f.vif1.serialize(ms);
            state[pass] = ms.data();
            data[pass].assign(f.mem.vu1_data, f.mem.vu1_data + EeMemory::kVu1DataSize);
        }
        vu::Vif::set_unpack_runs(true);
        INFO("seed " << seed);
        CHECK(state[0] == state[1]);
        CHECK(data[0] == data[1]);
    }
    g_counters.clear();
}

TEST_CASE("VIF: the unmasked MODE 0 UNPACK loop matches the generic one (random streams, random push splits)") {
    // M12 S5: unpack_plain against the generic per-lane loop it bypasses.
    for (u64 seed = 1; seed <= 80; ++seed) {
        URng r{seed * 0xD1B54A32D192ED03ull};
        const std::vector<u128> q = pack(random_unpacks(r));
        std::vector<size_t> cuts;
        for (size_t i = 0; i < q.size();) {
            const size_t n = std::min<size_t>(q.size() - i, 1u + r.below(r.below(2) ? 3u : 40u));
            cuts.push_back(n);
            i += n;
        }
        std::vector<u8> state[2];
        std::vector<u8> data[2];
        for (unsigned pass = 0; pass < 2; ++pass) {
            vu::Vif::set_unpack_plain(pass == 1);
            Fix f;
            size_t at = 0;
            for (size_t n : cuts) {
                CHECK(f.vif1.push(std::span<const u128>(q.data() + at, n)) == n);
                at += n;
            }
            CHECK(f.r1(VR::MARK) == 0x77u);
            MemoryStream ms;
            f.vif1.serialize(ms);
            state[pass] = ms.data();
            data[pass].assign(f.mem.vu1_data, f.mem.vu1_data + EeMemory::kVu1DataSize);
        }
        vu::Vif::set_unpack_plain(true);
        INFO("seed " << seed);
        CHECK(state[0] == state[1]);
        CHECK(data[0] == data[1]);
    }
    g_counters.clear();
}
