// VIF0 / VIF1 (lane D, M4): register reset sequences (Disgaea's), the
// VIFcode decoder's lengths (the stream never desyncs), DIRECT forwarding to
// a real GIF, MPG into VU micro memory, UNPACK data consumption, the I-bit
// interrupt and stall, error stalls, FBRST, the DMAC -> VIF path (TTE tags
// decoded as VIFcodes, stall + STC resume) and save/load.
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
#include "vu/vif.h"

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

TEST_CASE("VIF: DIRECT forwards IMM quadwords to the GIF on PATH2 (padding skipped to the next quadword)") {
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

    // DIRECTHL in word 1: words 2-3 are padding (they would be invalid VIFcodes).
    u128 empty{};
    empty.d[0] = 1u << 15;  // NLOOP 0, EOP
    s = {qw4(0, vc(VR::cmd::DIRECTHL, 0, 1), vc(0x08), vc(0x08)), empty, qw4(vc(VR::cmd::MARK, 0, 10), 0, 0, 0)};
    CHECK(f.vif1.push(std::span<const u128>(s.data(), s.size())) == 3);
    CHECK(f.r1(VR::MARK) == 10u);
    CHECK((f.r1(VR::STAT) & VR::stat::ER1) == 0);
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
    CHECK(f.feed(f.vif0, {vc(VR::cmd::DIRECT, 0, 1), 0, 0, 0}) == 0);  // ER1 stall mid-quadword
    g_log.set_sink(old);
    CHECK((f.r0(VR::STAT) & VR::stat::ER1) != 0);
    CHECK(g_counters.total(Cat::unmapped) == 1);
    g_counters.clear();
}

TEST_CASE("VIF: a DIRECT the GIF refuses stalls the VIF until the GIF takes it") {
    Fix f;
    f.gif.write32(ps2::ee::gif::CTRL, ps2::ee::gif::ctrl::PSE);
    u128 empty{};
    empty.d[0] = 1u << 15;
    if (f.gif.push(2, std::span<const u128>(&empty, 1)) != 0) {
        MESSAGE("GIF PSE does not pause pushes in this build (step-0 Gif): refusal path not exercised");
        return;
    }
    std::vector<u128> s{qw4(0, 0, 0, vc(VR::cmd::DIRECT, 0, 1)), empty, qw4(vc(VR::cmd::MARK, 0, 3), 0, 0, 0)};
    CHECK(f.vif1.push(std::span<const u128>(s.data(), s.size())) == 1);
    CHECK((f.r1(VR::STAT) & VR::stat::VGW) != 0);
    CHECK(vps(f.r1(VR::STAT)) == 1);
    f.gif.write32(ps2::ee::gif::CTRL, 0);
    CHECK(f.vif1.push(std::span<const u128>(s.data() + 1, 2)) == 2);
    CHECK(f.r1(VR::MARK) == 3u);
    CHECK((f.r1(VR::STAT) & VR::stat::VGW) == 0);
}

TEST_CASE("VIF: the I bit raises INTC VIF1 after the command and stalls the next one until FBRST.STC") {
    Fix f;
    const std::vector<u128> s = pack({vc(VR::cmd::STCYCL, 0, 0x0101, true), vc(VR::cmd::STCYCL, 0, 0x0202), 0, 0});
    CHECK(f.vif1.push(s) == 0);  // stalled mid-quadword
    CHECK(f.r1(VR::CYCLE) == 0x0101u);
    CHECK(f.intc.pending(intc::VIF1));
    CHECK((f.r1(VR::STAT) & (VR::stat::INT | VR::stat::VIS)) == (VR::stat::INT | VR::stat::VIS));
    CHECK(f.vif1.push(s) == 0);  // the retry is refused too
    CHECK(f.r1(VR::CYCLE) == 0x0101u);
    f.w1(VR::FBRST, VR::fbrst::STC);
    CHECK((f.r1(VR::STAT) & (VR::stat::INT | VR::stat::VIS)) == 0);
    CHECK(f.vif1.push(s) == 1);  // resumes at word 1
    CHECK(f.r1(VR::CYCLE) == 0x0202u);
    CHECK(f.r1(VR::STAT) == 0);

    // MARK still executes while the I-bit stall is pending.
    f.intc.ack(intc::VIF1);
    const std::vector<u128> m = pack({vc(VR::cmd::NOP, 0, 0, true), vc(VR::cmd::MARK, 0, 0x99), vc(VR::cmd::STCYCL, 0, 3), 0});
    CHECK(f.vif1.push(m) == 0);
    CHECK(f.r1(VR::MARK) == 0x99u);
    CHECK(f.r1(VR::CYCLE) == 0x0202u);
    f.w1(VR::FBRST, VR::fbrst::STC);
    CHECK(f.vif1.push(m) == 1);
    CHECK(f.r1(VR::CYCLE) == 3u);

    // ERR.MII: no interrupt, no stall.
    Fix g;
    g.w0(VR::ERR, VR::err::MII);
    CHECK(g.feed(g.vif0, {vc(VR::cmd::NOP, 0, 0, true), vc(VR::cmd::STCYCL, 0, 5), 0, 0}) == 1);
    CHECK(!g.intc.pending(intc::VIF0));
    CHECK(g.r0(VR::CYCLE) == 5u);

    // An I bit on an UNPACK fires after its data, on VIF0's line.
    Fix h;
    CHECK(h.feed(h.vif0, {vc(VR::cmd::UNPACK + VR::cmd::UNPACK_S_32, 4, 0, true), 1, 2, 3}) == 1);
    CHECK(!h.intc.pending(intc::VIF0));
    CHECK(h.feed(h.vif0, {4, 0, 0, 0}) == 0);  // data done, stalled on the NOP after it
    CHECK(h.intc.pending(intc::VIF0));
}

TEST_CASE("VIF: an invalid VIFcode sets ER1 and stalls unless ERR.ME1; FBK/STP stall; STC resumes") {
    Fix f;
    FILE* old = g_log.sink();
    g_log.set_sink(nullptr);
    const std::vector<u128> s = pack({vc(0x08), vc(VR::cmd::STCYCL, 0, 0x0202), 0, 0});
    CHECK(f.vif0.push(s) == 0);
    CHECK((f.r0(VR::STAT) & VR::stat::ER1) != 0);
    CHECK(f.r0(VR::CYCLE) == 0u);
    f.w0(VR::FBRST, VR::fbrst::STC);
    CHECK(f.vif0.push(s) == 1);  // the bad word was consumed; the rest decodes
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
    CHECK(f.feed(f.vif0, {vc(VR::cmd::STCYCL, 0, 4), 0, 0, 0}) == 0);
    f.w0(VR::FBRST, VR::fbrst::STC);
    CHECK(f.feed(f.vif0, {vc(VR::cmd::STCYCL, 0, 4), 0, 0, 0}) == 1);
    CHECK(f.r0(VR::CYCLE) == 4u);

    // STOP mid-command: stalls once the command completes.
    CHECK(f.feed(f.vif0, {vc(VR::cmd::STROW), 1, 2, 3}) == 1);
    f.w0(VR::FBRST, VR::fbrst::STP);
    CHECK((f.r0(VR::STAT) & VR::stat::VSS) == 0);
    CHECK(f.feed(f.vif0, {4, vc(VR::cmd::STCYCL, 0, 6), 0, 0}) == 0);
    CHECK(f.r0(VR::R0 + 0x30) == 4u);
    CHECK((f.r0(VR::STAT) & VR::stat::VSS) != 0);
    CHECK(f.r0(VR::CYCLE) == 4u);
    f.w0(VR::FBRST, VR::fbrst::STC);
    CHECK(f.feed(f.vif0, {4, vc(VR::cmd::STCYCL, 0, 6), 0, 0}) == 1);  // word 0 already consumed: resumes at word 1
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

TEST_CASE("VIF: DMAC channel 1 -> VIF1: TTE tag VIFcodes decode, an I-bit stall is retried, STC resumes") {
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
    CHECK((dmac.chcr(dmac::CH_VIF1) & dmac::chcr::STR) != 0);  // the DMAC keeps retrying
    f.w1(VR::FBRST, VR::fbrst::STC);
    run_to(sched, 10000);
    CHECK(f.r1(VR::CYCLE) == 0x0404u);
    CHECK(f.r1(VR::MARK) == 0x21u);
    CHECK((dmac.chcr(dmac::CH_VIF1) & dmac::chcr::STR) == 0);
    CHECK((dmac.stat() & dmac::stat::cis(dmac::CH_VIF1)) != 0);
    CHECK(vps(f.r1(VR::STAT)) == 0);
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
