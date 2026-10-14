// IPU (lane I, M5/M6): registers, the bit reader (FDEC/BP/TOP across FIFO
// refills), BCLR, VDEC per table, SETIQ, CSC/PACK/BDEC/IDEC output sizes,
// exact bit consumption and reconstructed output (RAW16 / RGB32 / RGB16 /
// INDX4, hand-computed) on hand-assembled MPEG-2 macroblocks, the VLC
// tables' prefix-code properties, DMA ch4 -> IPU -> ch3 through a real
// EeDmac, and a save/load round trip mid-command.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <span>
#include <string>
#include <vector>

#include "common/log.h"
#include "common/memory.h"
#include "common/savestate.h"
#include "common/scheduler.h"
#include "ee/ee_dmac.h"
#include "ee/ee_intc.h"
#include "ee/ee_regs.h"
#include "ipu/ipu.h"
#include "sif/sif.h"

using namespace ps2;
using ps2::ipu::Ipu;
namespace regs = ps2::ee::ipu;

namespace {

/// MSB-first bit writer (MPEG order) producing FIFO quadwords.
struct Bits {
    std::vector<u8> bytes;
    u32 n = 0;
    void put(u32 v, unsigned len) {
        for (unsigned i = len; i-- > 0;) bit(i < 32 ? (v >> i) & 1u : 0u);
    }
    void put(const char* s) {
        for (; *s; ++s)
            if (*s == '0' || *s == '1') bit(static_cast<u32>(*s - '0'));
    }
    void bit(u32 b) {
        if ((n & 7u) == 0) bytes.push_back(0);
        if (b) bytes.back() = static_cast<u8>(bytes.back() | (0x80u >> (n & 7u)));
        ++n;
    }
    /// Whole quadwords (zero padded), plus `extra` zero quadwords.
    std::vector<u128> qws(size_t extra = 0) const {
        std::vector<u128> q((bytes.size() + 15) / 16 + extra);
        if (!bytes.empty()) std::memcpy(q.data(), bytes.data(), bytes.size());
        return q;
    }
};

struct Fix {
    ee::Intc intc{ee::IrqLine{}};
    Ipu ipu{intc};
    Fix() {
        g_log.set_clock(nullptr);  // a Machine destroyed by an earlier test may have left its clock
        intc.reset();
        ipu.reset();
    }
    void cmd(u32 code, u32 opt) { ipu.write32(regs::CMD, (code << 28) | opt); }
    void feed(const std::vector<u128>& q) {
        for (const u128& v : q) ipu.write128(regs::IN_FIFO, v);
    }
    /// Drains the output FIFO through 0x10007000; returns quadwords read
    /// (appended to `got`).
    std::vector<u128> got;
    size_t drain() {
        size_t n = 0;
        while (ipu.out_count() > 0) {
            u128 v;
            ipu.read128(regs::OUT_FIFO, v);
            got.push_back(v);
            ++n;
        }
        return n;
    }
    s16 raw16(size_t i) const {
        s16 v;
        std::memcpy(&v, reinterpret_cast<const u8*>(got.data()) + i * 2, 2);
        return v;
    }
    u32 word(size_t i) const { return got[i / 4].w[i % 4]; }
    /// Feeds `q` through the DmaSink as space allows, draining output as it
    /// appears; returns the output quadwords.
    size_t pump(const std::vector<u128>& q) {
        size_t fed = 0, out = 0;
        for (int guard = 0; guard < 100000 && (fed < q.size() || ipu.out_count() > 0); ++guard) {
            if (fed < q.size()) fed += ipu.push(std::span<const u128>(q.data() + fed, q.size() - fed));
            out += drain();
        }
        return out;
    }
    u32 top() const { return static_cast<u32>(ipu.top_reg()); }
};

/// 4 luma blocks: DC size 2 ("01") + diff "11"; (0,+2) "0100"+"0";
/// (1,-1) "011"+"1"; EOB "10" = 15 bits. 2 chroma blocks: DC size 1 "01" +
/// "1"; (0,+1) "11"+"0"; EOB "10" = 8 bits. Total 76 bits (table B.14).
void intra_mb_b14(Bits& b) {
    for (int i = 0; i < 4; ++i) b.put("01 11  0100 0  011 1  10");
    for (int i = 0; i < 2; ++i) b.put("01 1  11 0  10");
}
constexpr u32 kIntraMbBits = 76;

}  // namespace

TEST_CASE("IPU: reset values and the IPU_CMD first-32-bits quirk") {
    Fix f;
    CHECK(f.ipu.read32(regs::CTRL) == 0);
    CHECK(f.ipu.read32(regs::BP) == 0);
    CHECK(f.ipu.read32(regs::CMD) == 0);
    CHECK(f.ipu.read32(regs::CMD + 4) == 0);                 // not busy
    CHECK((f.ipu.read32(regs::TOP + 4) & 0x80000000u) != 0);  // < 32 bits available
    Bits b;
    b.put(0x12345678u, 32);
    f.feed(b.qws());
    CHECK(f.ipu.read32(regs::CMD) == 0x12345678u);  // no command sent yet
    CHECK(f.ipu.read32(regs::TOP) == 0x12345678u);
    CHECK((f.ipu.read32(regs::TOP + 4) & 0x80000000u) == 0);
    CHECK(f.ipu.read32(regs::BP) == (1u << 16));  // FP 1, IFC 0, BP 0
    // CTRL: writable fields store, RST resets the FIFOs.
    f.ipu.write32(regs::CTRL, regs::ctrl::IVF | regs::ctrl::MP1 | (2u << regs::ctrl::PCT_SHIFT) | 0x3Fu);
    CHECK(f.ipu.read32(regs::CTRL) == (regs::ctrl::IVF | regs::ctrl::MP1 | (2u << regs::ctrl::PCT_SHIFT)));
    f.ipu.write32(regs::CTRL, regs::ctrl::RST);
    CHECK(f.ipu.read32(regs::CTRL) == 0);
    CHECK(f.ipu.avail_bits() == 0);
    CHECK(!f.intc.pending(ee::intc::IPU));  // RST while idle raises nothing
}

TEST_CASE("IPU: VLC tables are prefix codes with the expected Kraft sums") {
    using namespace ps2::ipu::vlc;
    for (unsigned t = 0; t < static_cast<unsigned>(Id::Count); ++t) {
        const auto tab = table(static_cast<Id>(t));
        REQUIRE(!tab.empty());
        std::vector<std::string> codes;
        u64 kraft = 0;  // units of 2^-16
        for (const Code& c : tab) {
            std::string s;
            for (const char* p = c.bits; *p; ++p)
                if (*p == '0' || *p == '1') s.push_back(*p);
            REQUIRE(!s.empty());
            REQUIRE(s.size() <= 16);
            kraft += 1ull << (16 - s.size());
            codes.push_back(s);
        }
        for (size_t i = 0; i < codes.size(); ++i)
            for (size_t j = 0; j < codes.size(); ++j)
                if (i != j) {
                    INFO("table " << t << ": " << codes[i] << " is a prefix of " << codes[j]);
                    CHECK(codes[j].compare(0, codes[i].size(), codes[i]) != 0);
                }
        INFO("table " << t);
        CHECK(kraft <= 65536u);
        switch (static_cast<Id>(t)) {
            case Id::DmVector:
            case Id::DcLum:
            case Id::DcChrom: CHECK(kraft == 65536u); break;
            case Id::Cbp: CHECK(kraft == 65536u - 128u); break;        // 0000 0000 0 unused
            case Id::Dct0: CHECK(kraft == 65536u - 16u); break;        // 0000 0000 0000 unused
            case Id::MbTypeP:
            case Id::MbTypeB: CHECK(kraft == 65536u - 1024u); break;   // 0000 00 unused
            default: break;
        }
    }
}

TEST_CASE("IPU: FDEC returns the next 32 bits without advancing; BP/FP/IFC across refills") {
    Fix f;
    std::vector<u128> q(3);
    for (unsigned i = 0; i < 48; ++i) q[i / 16].b[i % 16] = static_cast<u8>(i);
    f.feed(q);
    CHECK(f.ipu.read32(regs::BP) == ((2u << 16) | (1u << 8)));  // FP 2, IFC 1
    f.cmd(ps2::ipu::code::FDEC, 0);
    CHECK(!f.ipu.busy());
    CHECK(f.ipu.read32(regs::CMD) == 0x00010203u);
    CHECK(f.intc.pending(ee::intc::IPU));
    f.cmd(ps2::ipu::code::FDEC, 32);
    CHECK(f.ipu.read32(regs::CMD) == 0x04050607u);
    f.cmd(ps2::ipu::code::FDEC, 32);
    f.cmd(ps2::ipu::code::FDEC, 32);
    CHECK(f.ipu.read32(regs::CMD) == 0x0C0D0E0Fu);
    CHECK(f.ipu.read32(regs::BP) == ((2u << 16) | (1u << 8) | 96u));
    f.cmd(ps2::ipu::code::FDEC, 32);  // crosses into the second quadword
    CHECK(f.ipu.read32(regs::CMD) == 0x10111213u);
    CHECK(f.ipu.read32(regs::BP) == (2u << 16));  // BP 0, FP 2 (refilled), IFC 0
    f.cmd(ps2::ipu::code::FDEC, 4);
    CHECK(f.ipu.read32(regs::CMD) == 0x01112131u);
    CHECK(f.ipu.read32(regs::BP) == ((2u << 16) | 4u));
    CHECK(f.top() == 0x01112131u);
    // Not enough data: FDEC waits (BUSY) until more arrives. Bit 132 of 384.
    f.cmd(ps2::ipu::code::FDEC, 63);
    f.cmd(ps2::ipu::code::FDEC, 63);
    f.cmd(ps2::ipu::code::FDEC, 63);
    CHECK(!f.ipu.busy());
    f.cmd(ps2::ipu::code::FDEC, 40);  // bit 361: 23 bits left
    CHECK(f.ipu.busy());
    CHECK((f.ipu.read32(regs::CMD + 4) & 0x80000000u) != 0);
    CHECK((f.ipu.read32(regs::CTRL) & regs::ctrl::BUSY) != 0);
    std::vector<u128> more(1);
    more[0].b[0] = 0xAB;
    f.feed(more);
    CHECK(!f.ipu.busy());
    CHECK(f.ipu.read32(regs::CMD) == 0x5A5C5F56u);  // bytes 2D 2E 2F AB 00 from bit 1
}

TEST_CASE("IPU: BCLR empties the input FIFO and sets BP for the next data") {
    Fix f;
    f.feed(std::vector<u128>(4));
    CHECK(f.ipu.in_count() == 2);
    f.cmd(ps2::ipu::code::BCLR, 8);
    CHECK(f.ipu.read32(regs::BP) == 8u);
    CHECK(f.ipu.avail_bits() == 0);
    std::vector<u128> q(1);
    for (unsigned i = 0; i < 16; ++i) q[0].b[i] = static_cast<u8>(0xA0 + i);
    f.feed(q);
    CHECK(f.top() == 0xA1A2A3A4u);
    CHECK(f.ipu.avail_bits() == 120u);
}

TEST_CASE("IPU: VDEC decodes each table and returns (length << 16) | value") {
    Fix f;
    f.ipu.write32(regs::CTRL, 2u << regs::ctrl::PCT_SHIFT);  // P picture
    Bits b;
    b.put("0000 0011 000");  // MBAI 33
    b.put("0000 0001 000");  // macroblock_escape
    b.put("001");            // MBT (P): forward, not coded
    b.put("0000 0100 011");  // motion code -11
    b.put("0100 1");         // (not used)
    b.put("11");             // DMV -1
    b.put(0xCAFEF00Du, 32);
    f.feed(b.qws(1));
    auto vdec = [&](u32 tbl, u32 fb = 0) {
        f.cmd(ps2::ipu::code::VDEC, (tbl << 26) | fb);
        CHECK(!f.ipu.busy());
        return f.ipu.read32(regs::CMD);
    };
    CHECK(vdec(0) == ((11u << 16) | 33u));
    CHECK(vdec(0) == ((11u << 16) | 0x23u));  // escape (libmpeg: 0x23 adds 33)
    CHECK(vdec(1) == ((3u << 16) | 0x08u));
    CHECK(vdec(2) == ((11u << 16) | 0xFFF5u));  // -11
    CHECK(vdec(3, 5) == ((2u << 16) | 0xFFFFu));  // FB skips "01001"
    CHECK(f.top() == 0xCAFEF00Du);
    CHECK((f.ipu.read32(regs::CTRL) & (regs::ctrl::ECD | regs::ctrl::SCD)) == 0);
    // Past the marker: zero padding = a start code -> SCD, nothing consumed.
    const u32 avail = f.ipu.avail_bits();
    CHECK(vdec(0, 32) == 0);
    CHECK((f.ipu.read32(regs::CTRL) & regs::ctrl::SCD) != 0);
    CHECK(f.ipu.avail_bits() == avail - 32);
    // MBT with PCT 0: ECD.
    f.ipu.write32(regs::CTRL, 0);
    Bits c;
    c.put("1");
    c.put(0xFFFFFFFFu, 32);
    f.cmd(ps2::ipu::code::BCLR, 0);
    f.feed(c.qws());
    vdec(1);
    CHECK((f.ipu.read32(regs::CTRL) & regs::ctrl::ECD) != 0);
}

TEST_CASE("IPU: SETIQ consumes 64 bytes, SETVQ 32, SETTH stores thresholds") {
    Fix f;
    std::vector<u128> q(6);
    for (unsigned i = 0; i < 64; ++i) q[i / 16].b[i % 16] = static_cast<u8>(i + 1);
    for (unsigned i = 0; i < 32; ++i) q[4 + i / 16].b[i % 16] = static_cast<u8>(0x80 + i);
    f.feed(q);
    const u32 avail = f.ipu.avail_bits();
    f.cmd(ps2::ipu::code::SETIQ, 1u << 27);
    CHECK(!f.ipu.busy());
    CHECK(f.ipu.avail_bits() == avail - 512);
    CHECK(f.ipu.iq(1)[0] == 1);
    CHECK(f.ipu.iq(1)[63] == 64);
    CHECK(f.ipu.iq(0)[0] == 0);
    f.cmd(ps2::ipu::code::SETVQ, 0);
    CHECK(!f.ipu.busy());
    CHECK(f.ipu.avail_bits() == 0);
    f.cmd(ps2::ipu::code::SETTH, (0x123u << 16) | 0x045u);
    CHECK(f.ipu.th0() == 0x45);
    CHECK(f.ipu.th1() == 0x123);
}

TEST_CASE("IPU: CSC and PACK consume and emit whole macroblocks") {
    Fix f;
    f.cmd(ps2::ipu::code::CSC, 2);  // RGB32
    CHECK(f.ipu.busy());
    CHECK(f.pump(std::vector<u128>(48)) == 128u);
    CHECK(!f.ipu.busy());
    f.cmd(ps2::ipu::code::CSC, (1u << 27) | 1);  // RGB16
    CHECK(f.pump(std::vector<u128>(24)) == 32u);
    CHECK(!f.ipu.busy());
    f.cmd(ps2::ipu::code::PACK, 1);  // INDX4
    CHECK(f.pump(std::vector<u128>(64)) == 8u);
    CHECK(!f.ipu.busy());
    f.cmd(ps2::ipu::code::PACK, (1u << 27) | 1);  // RGB16
    CHECK(f.pump(std::vector<u128>(64)) == 32u);
    CHECK(!f.ipu.busy());
    CHECK(f.ipu.avail_bits() == 0);
}

TEST_CASE("IPU: BDEC intra consumes a hand-assembled macroblock exactly and emits its RAW16 samples") {
    Fix f;
    Bits b;
    b.put("101");  // skipped by FB = 3
    intra_mb_b14(b);
    b.put(0xDEADBEEFu, 32);
    f.feed(b.qws());
    f.cmd(ps2::ipu::code::BDEC, (1u << 27) | 3u);  // MBI, FB 3
    CHECK(f.ipu.busy());                             // output FIFO full: waits
    CHECK(((f.ipu.read32(regs::CTRL) & regs::ctrl::OFC_MASK) >> regs::ctrl::OFC_SHIFT) == 8u);
    CHECK(((f.ipu.read32(regs::CTRL) & regs::ctrl::CBP_MASK) >> regs::ctrl::CBP_SHIFT) == 0x3Fu);
    CHECK(f.top() == 0xDEADBEEFu);  // parse already done
    CHECK((f.ipu.read32(regs::BP) & 0x7Fu) == 3u + kIntraMbBits);
    CHECK(f.drain() == 48u);
    // Predictors start at 128 (IDP 0); luma diffs +3 accumulate across the
    // four Y blocks, chroma +1 each. The IQ matrices are still zero, so the
    // AC terms dequantise to 0: flat blocks of DC/8 (mismatch control's
    // F[7][7] = 1 moves no sample by 0.5).
    for (unsigned y = 0; y < 16; ++y)
        for (unsigned x = 0; x < 16; ++x) {
            const s16 want = static_cast<s16>(131 + 3 * ((y >= 8 ? 2 : 0) + (x >= 8 ? 1 : 0)));
            INFO("Y " << x << "," << y);
            CHECK(f.raw16(y * 16 + x) == want);
        }
    for (unsigned i = 256; i < 384; ++i) CHECK(f.raw16(i) == 129);
    CHECK(!f.ipu.busy());
    CHECK(f.intc.pending(ee::intc::IPU));
    CHECK((f.ipu.read32(regs::CTRL) & regs::ctrl::ECD) == 0);
    CHECK(f.ipu.macroblocks() == 1u);
}

TEST_CASE("IPU: BDEC intra with IVF uses table B.15") {
    Fix f;
    f.ipu.write32(regs::CTRL, regs::ctrl::IVF);
    Bits b;
    // Each block: DC size 0 (luma "100", chroma "00"), (0,1) "10"+"1", (0,2)
    // "110"+"0", EOB "0110".
    for (int i = 0; i < 4; ++i) b.put("100 10 1 110 0 0110");
    for (int i = 0; i < 2; ++i) b.put("00  10 1 110 0 0110");
    b.put(0x13579BDFu, 32);
    f.feed(b.qws());
    f.cmd(ps2::ipu::code::BDEC, 1u << 27);
    CHECK(f.top() == 0x13579BDFu);
    CHECK(f.drain() == 48u);
    CHECK(!f.ipu.busy());
}

TEST_CASE("IPU: BDEC non-intra decodes coded_block_pattern, the 1s first coefficient and an escape") {
    Fix f;
    Bits b;
    b.put("111");  // CBP 60: Y0-Y3
    b.put("000001 000101 011111111111  10");  // escape run 5 level 2047, EOB
    for (int i = 0; i < 3; ++i) b.put("1 1  011 0  10");  // first (0,-1), (1,1), EOB
    b.put(0x2468ACE0u, 32);
    f.feed(b.qws());
    f.cmd(ps2::ipu::code::BDEC, 0);
    CHECK(f.top() == 0x2468ACE0u);
    CHECK(((f.ipu.read32(regs::CTRL) & regs::ctrl::CBP_MASK) >> regs::ctrl::CBP_SHIFT) == 60u);
    CHECK(f.drain() == 48u);
    CHECK(!f.ipu.busy());
    CHECK((f.ipu.read32(regs::CTRL) & regs::ctrl::ECD) == 0);
}

TEST_CASE("IPU: BDEC waits for input mid-block and resumes at the same bit") {
    Fix f;
    Bits b;
    b.put(0u, 120);  // skipped by FB... in two parts
    intra_mb_b14(b);
    b.put(0x0F0F0F0Fu, 32);
    const auto q = b.qws();
    f.feed(std::vector<u128>(q.begin(), q.begin() + 1));
    f.cmd(ps2::ipu::code::FDEC, 60);  // skip 60 of the 120 zero bits
    f.cmd(ps2::ipu::code::BDEC, (1u << 27) | 60u);
    CHECK(f.ipu.busy());
    CHECK(f.ipu.out_count() == 0);
    f.feed(std::vector<u128>(q.begin() + 1, q.end()));
    CHECK(f.top() == 0x0F0F0F0Fu);
    CHECK(f.drain() == 48u);
    CHECK(!f.ipu.busy());
}

TEST_CASE("IPU: IDEC decodes a slice until the start code (SCD) and emits RGB16 per macroblock") {
    Fix f;
    Bits b;
    b.put("1");  // intra (C2: no address increment before the first macroblock)
    intra_mb_b14(b);
    b.put("1 01 00101");  // MBAI 1, intra + quant, qscale 5
    intra_mb_b14(b);
    const u32 mb_bits = b.n;
    while (b.n & 7u) b.put("0");
    b.put(0x000001B3u, 32);
    f.feed(b.qws());
    const u32 avail = f.ipu.avail_bits();
    f.cmd(ps2::ipu::code::IDEC, 1u << 27);  // OFM RGB16
    CHECK(f.drain() + f.drain() == 64u);
    CHECK(!f.ipu.busy());
    CHECK((f.ipu.read32(regs::CTRL) & regs::ctrl::SCD) != 0);
    CHECK(avail - f.ipu.avail_bits() == mb_bits);
    CHECK(f.ipu.macroblocks() == 2u);
}

TEST_CASE("IPU: a malformed block sets ECD and still emits the macroblock") {
    Fix f;
    Bits b;
    b.put("01 11");            // DC
    b.put("0000 0000 0000 1111 1111 1111 1111");  // no B.14 code starts with 12 zeros
    f.feed(b.qws(1));
    f.cmd(ps2::ipu::code::BDEC, 1u << 27);
    CHECK(f.drain() == 48u);
    CHECK(!f.ipu.busy());
    CHECK((f.ipu.read32(regs::CTRL) & regs::ctrl::ECD) != 0);
}

namespace {

struct DmaFix {
    Scheduler sched;
    EeMemory ee;
    IopMemory iop;
    ::ps2::sif::Sif sif;
    ee::EeDmac dmac;
    ee::Intc intc{ee::IrqLine{}};
    Ipu ipu{intc};
    DmaFix() : sif(sched, ee, iop), dmac(sched, ee::IrqLine{}, ee, iop, sif) {
        g_log.set_clock(nullptr);
        sif.bind(sched);
        sif.reset();
        dmac.bind(sched);
        dmac.reset();
        intc.reset();
        ipu.reset();
        dmac.attach_sink(ee::dmac::CH_TO_IPU, &ipu);
        dmac.attach_source(ee::dmac::CH_FROM_IPU, &ipu);
        ipu.set_dmac(&dmac);
    }
    void run_to(Cycles t) {
        while (sched.now() < t) sched.advance_to(std::min(sched.next_deadline(), t));
    }
    void start(unsigned ch, u32 madr, u32 qwc, bool from_mem) {
        const u32 base = ee::dmac::channel_base(ch);
        dmac.write32(base + ee::dmac::MADR, madr);
        dmac.write32(base + ee::dmac::QWC, qwc);
        dmac.write32(base + ee::dmac::CHCR, ee::dmac::chcr::STR | (from_mem ? 1u : 0u));
    }
    bool str(unsigned ch) const { return (dmac.chcr(ch) & ee::dmac::chcr::STR) != 0; }
};

}  // namespace

TEST_CASE("IPU: toIPU (ch4) feeds BDEC, fromIPU (ch3) drains its output to RAM") {
    DmaFix f;
    Bits b;
    intra_mb_b14(b);
    b.put(0x11223344u, 32);
    const auto q = b.qws();
    std::memcpy(f.ee.ram + 0x1000, q.data(), q.size() * 16);
    std::memset(f.ee.ram + 0x4000, 0xFF, 48 * 16 + 16);
    f.ipu.write32(regs::CMD, (ps2::ipu::code::BDEC << 28) | (1u << 27));
    f.start(ee::dmac::CH_FROM_IPU, 0x4000, 48, false);
    f.start(ee::dmac::CH_TO_IPU, 0x1000, static_cast<u32>(q.size()), true);
    f.run_to(20000);
    CHECK(!f.str(ee::dmac::CH_TO_IPU));
    CHECK(!f.str(ee::dmac::CH_FROM_IPU));
    CHECK((f.dmac.stat() & (ee::dmac::stat::CIS_TO_IPU | ee::dmac::stat::CIS_FROM_IPU)) ==
          (ee::dmac::stat::CIS_TO_IPU | ee::dmac::stat::CIS_FROM_IPU));
    s16 first, last;
    std::memcpy(&first, f.ee.ram + 0x4000, 2);
    std::memcpy(&last, f.ee.ram + 0x4000 + 48 * 16 - 2, 2);
    CHECK(first == 131);
    CHECK(last == 129);
    CHECK(f.ee.ram[0x4000 + 48 * 16] == 0xFF);  // nothing past QWC
    CHECK(f.dmac.read32(ee::dmac::FROM_IPU_BASE + ee::dmac::MADR) == 0x4000u + 48 * 16);
    CHECK(!f.ipu.busy());
    CHECK(static_cast<u32>(f.ipu.top_reg()) == 0x11223344u);
}

TEST_CASE("IPU: toIPU stalls on a full FIFO and resumes when a command consumes") {
    DmaFix f;
    for (u32 i = 0; i < 24 * 16; ++i) f.ee.ram[0x1000 + i] = static_cast<u8>(i);
    f.start(ee::dmac::CH_TO_IPU, 0x1000, 24, true);
    f.run_to(5000);
    CHECK(f.str(ee::dmac::CH_TO_IPU));  // stalled: 8 in the FIFO + 2 in the buffer
    CHECK(f.ipu.in_count() == 8u);
    CHECK(f.dmac.read32(ee::dmac::TO_IPU_BASE + ee::dmac::QWC) == 14u);
    f.ipu.write32(regs::CMD, (ps2::ipu::code::CSC << 28) | (1u << 27) | 1u);  // RGB16, 1 MB
    f.start(ee::dmac::CH_FROM_IPU, 0x8000, 32, false);
    f.run_to(10000);
    CHECK(!f.str(ee::dmac::CH_TO_IPU));
    CHECK(!f.str(ee::dmac::CH_FROM_IPU));
    CHECK(!f.ipu.busy());
    CHECK(f.ipu.avail_bits() == 0);
}

// M8 (lane I): Sony's IPU library stops toIPU by suspending the DMAC
// (D_ENABLEW.CPND), writing CHCR = 1 and reading CHCR back; it restarts
// with the saved CHCR | STR after a BCLR, MADR/QWC rewound by IPU_BP's
// FP + IFC. The bitstream buffer is a REF + NEXT ring, so the chain mode
// must survive the stop (We Love Katamari's intro movie starved otherwise).
TEST_CASE("IPU: toIPU chain ring survives the library's suspended stop and restart") {
    namespace d = ee::dmac;
    DmaFix f;
    for (u32 i = 0; i < 64 * 16; ++i) f.ee.ram[0x2000 + i] = static_cast<u8>(i);
    const u64 ref = (u64{0x2000} << 32) | (u64{3} << 28) | 64u;  // REF 64 qw at 0x2000
    const u64 next = (u64{0x3000} << 32) | (u64{2} << 28);       // NEXT -> 0x3000
    std::memcpy(f.ee.ram + 0x3000, &ref, 8);
    std::memcpy(f.ee.ram + 0x3010, &next, 8);
    const u32 base = d::TO_IPU_BASE;
    f.dmac.write32(base + d::QWC, 0);
    f.dmac.write32(base + d::TADR, 0x3000);
    f.dmac.write32(base + d::CHCR, d::chcr::STR | d::chcr::MOD_CHAIN | 1u);
    f.run_to(5000);
    REQUIRE(f.str(d::CH_TO_IPU));  // the FIFO is full; the ring never ends
    CHECK(f.ipu.in_count() == 8u);

    // Stop (the library's sequence).
    const u32 en = f.dmac.read32(d::D_ENABLER);
    f.dmac.write32(d::D_ENABLEW, en | d::D_ENABLE_CPND);
    f.dmac.write32(base + d::CHCR, 1u);
    const u32 madr = f.dmac.read32(base + d::MADR);
    const u32 tadr = f.dmac.read32(base + d::TADR);
    const u32 qwc = f.dmac.read32(base + d::QWC);
    const u32 chcr = f.dmac.read32(base + d::CHCR);
    f.dmac.write32(d::D_ENABLEW, en);
    CHECK((chcr & d::chcr::STR) == 0);
    CHECK((chcr & d::chcr::MOD_MASK) == d::chcr::MOD_CHAIN);
    CHECK(((chcr >> 28) & 7u) == 3u);  // TAG: the REF being transferred
    const u32 bp = f.ipu.read32(regs::BP);
    const u32 back = ((bp >> 8) & 0xFu) + ((bp >> 16) & 3u);
    CHECK(back == 10u);
    CHECK(madr - back * 16 == 0x2000u);

    // Restart after BCLR from the rewound position: with the chain mode
    // kept, the transfer goes on through the REF (normal mode would too) and
    // then follows NEXT around the ring; the stall shows it is still live.
    f.ipu.write32(regs::CMD, (ps2::ipu::code::BCLR << 28) | (bp & 0x7Fu));
    f.dmac.write32(base + d::MADR, madr - back * 16);
    f.dmac.write32(base + d::TADR, tadr);
    f.dmac.write32(base + d::QWC, qwc + back);
    f.dmac.write32(base + d::CHCR, chcr | d::chcr::STR);
    f.run_to(10000);
    CHECK(f.str(d::CH_TO_IPU));
    CHECK(f.ipu.in_count() == 8u);
    CHECK(f.ipu.avail_bits() == 10u * 128u);
    CHECK(static_cast<u32>(f.ipu.top_reg()) == 0x00010203u);  // resumes at the saved bit
}

TEST_CASE("IPU: save/load round trip mid-command") {
    Fix a;
    // One full macroblock after a 2-bit prefix consumed by FB.
    Bits mb;
    mb.put("11");
    intra_mb_b14(mb);
    mb.put(0x55AA55AAu, 32);
    const auto q = mb.qws();
    a.feed(std::vector<u128>(q.begin(), q.begin() + 1));
    a.cmd(ps2::ipu::code::BDEC, (1u << 27) | 2u);
    REQUIRE(a.ipu.busy());
    MemoryStream save;
    a.ipu.serialize(save);
    REQUIRE(save.ok());

    Fix b;
    MemoryStream load(save.data());
    b.ipu.serialize(load);
    REQUIRE(load.ok());
    CHECK(b.ipu.busy());
    CHECK(b.ipu.ctrl() == a.ipu.ctrl());
    CHECK(b.ipu.bp_reg() == a.ipu.bp_reg());
    CHECK(b.ipu.avail_bits() == a.ipu.avail_bits());
    const std::vector<u128> rest(q.begin() + 1, q.end());
    a.feed(rest);
    b.feed(rest);
    CHECK(a.drain() == 48u);
    CHECK(b.drain() == 48u);
    CHECK(a.top() == 0x55AA55AAu);
    CHECK(b.top() == 0x55AA55AAu);
    CHECK(!b.ipu.busy());
}

// --- M6: reconstructed output ----------------------------------------------------------

namespace {

/// One intra macroblock with DC only: Y 81, Cb 90, Cr 240 (BT.601 red) from
/// predictors at 128. Y0 size 6 "11110" + "010000" (16 -> -47), Y1-Y3 size 0,
/// Cb size 6 "111110" + "011001" (25 -> -38), Cr size 7 "1111110" +
/// "1110000" (+112); every block ends with EOB "10" (B.14).
void red_mb_blocks(Bits& b) {
    b.put("11110 010000 10");
    for (int i = 0; i < 3; ++i) b.put("100 10");
    b.put("111110 011001 10");
    b.put("1111110 1110000 10");
}

void start_code(Bits& b) {
    while (b.n & 7u) b.put("0");
    b.put(0x000001B3u, 32);
}

}  // namespace

TEST_CASE("IPU: IDEC of a flat-colour macroblock gives the expected RGB32 / RGB16 / SGN colour") {
    struct Case {
        u32 opt;
        u32 qw;
        u32 word;  // expected 32-bit output word
    };
    const Case cases[] = {
        {0u, 64u, 0x800000FEu},                           // RGB32: (254, 0, 0), alpha 0x80
        {1u << 27, 32u, 0x801F801Fu},                     // RGB16: 31 | A
        {(1u << 27) | (1u << 26), 32u, 0x801F801Fu},      // RGB16 dithered: 254-4 >> 3 = 31, 0+3 >> 3 = 0
        {1u << 25, 64u, 0x8080807Eu},                     // SGN: 254-128, 0-128 wrapping
    };
    for (const Case& k : cases) {
        Fix f;
        Bits b;
        b.put("1");  // intra (no address increment before the first macroblock)
        red_mb_blocks(b);
        start_code(b);
        f.feed(b.qws());
        f.cmd(ps2::ipu::code::IDEC, k.opt | (1u << 16));
        f.drain();
        INFO("opt " << k.opt);
        REQUIRE(f.got.size() == k.qw);
        bool all = true;
        for (size_t i = 0; i < k.qw * 4; ++i) all = all && f.word(i) == k.word;
        CHECK(all);
        CHECK(!f.ipu.busy());
        CHECK((f.ipu.read32(regs::CTRL) & regs::ctrl::SCD) != 0);
    }
}

TEST_CASE("IPU: BDEC field DCT (DT) interleaves luma rows; DC predictors carry until DCR") {
    Fix f;
    Bits b;
    intra_mb_b14(b);
    intra_mb_b14(b);
    intra_mb_b14(b);
    b.put(0x12345678u, 32);
    f.feed(b.qws());
    f.cmd(ps2::ipu::code::BDEC, (1u << 27) | (1u << 25) | (1u << 26));  // MBI, DT, DCR
    f.drain();
    REQUIRE(f.got.size() == 48u);
    // Even rows: blocks 0/1 (131 / 134); odd rows: blocks 2/3 (137 / 140).
    for (unsigned y = 0; y < 16; ++y)
        for (unsigned x = 0; x < 16; ++x) {
            const s16 want = static_cast<s16>(131 + 3 * ((y & 1u) ? 2 : 0) + 3 * (x >= 8 ? 1 : 0));
            INFO(x << "," << y);
            CHECK(f.raw16(y * 16 + x) == want);
        }
    // No DCR: the predictors continue (Y 140 + 3, Cb/Cr 129 + 1).
    f.got.clear();
    f.cmd(ps2::ipu::code::BDEC, 1u << 27);
    f.drain();
    REQUIRE(f.got.size() == 48u);
    CHECK(f.raw16(0) == 143);
    CHECK(f.raw16(255) == 152);
    CHECK(f.raw16(256) == 130);
    // DCR: back to 128 + 3.
    f.got.clear();
    f.cmd(ps2::ipu::code::BDEC, (1u << 27) | (1u << 26));
    f.drain();
    REQUIRE(f.got.size() == 48u);
    CHECK(f.raw16(0) == 131);
    CHECK(f.top() == 0x12345678u);
}

TEST_CASE("IPU: BDEC non-intra dequantises with the non-intra matrix and QSC") {
    Fix f;
    std::vector<u128> iq(4);
    for (auto& q : iq)
        for (u8& x : q.b) x = 16;
    f.feed(iq);
    f.cmd(ps2::ipu::code::SETIQ, 1u << 27);
    REQUIRE(!f.ipu.busy());
    Bits b;
    b.put("1010");  // CBP 32: block 0 only
    b.put("1 0");   // first coefficient: run 0, level +1
    b.put("10");    // EOB
    b.put(0xCAFEBABEu, 32);
    f.feed(b.qws());
    f.cmd(ps2::ipu::code::BDEC, 2u << 16);  // non-intra, QSC 2 (linear: 4)
    f.drain();
    REQUIRE(f.got.size() == 48u);
    // F[0][0] = ((2 + 1) * 16 * 4) / 32 = 6, mismatch control F[7][7] = 1:
    // 0.75 +- 0.24 everywhere in block 0 -> 1; every other sample 0.
    for (unsigned i = 0; i < 384; ++i) {
        const bool in_y0 = i < 256 && (i % 16) < 8 && (i / 16) < 8;
        INFO(i);
        CHECK(f.raw16(i) == (in_y0 ? 1 : 0));
    }
    CHECK(f.top() == 0xCAFEBABEu);
}

TEST_CASE("IPU: CSC converts RAW8 input; PACK converts RGB32 to INDX4 through the SETVQ CLUT") {
    Fix f;
    std::vector<u128> raw(24);
    u8* p = raw[0].b;
    std::memset(p, 81, 256);
    std::memset(p + 256, 90, 64);
    std::memset(p + 320, 240, 64);
    f.cmd(ps2::ipu::code::CSC, 1);
    f.pump(raw);
    REQUIRE(f.got.size() == 64u);
    bool all = true;
    for (size_t i = 0; i < 256; ++i) all = all && f.word(i) == 0x800000FEu;
    CHECK(all);

    // SETVQ: entry 1 = red (0x001F), the rest black.
    std::vector<u128> vq(2);
    vq[0].b[2] = 0x1F;
    f.feed(vq);
    f.cmd(ps2::ipu::code::SETVQ, 0);
    REQUIRE(!f.ipu.busy());
    std::vector<u128> px(64);
    for (u32 i = 0; i < 256; ++i) px[i / 4].w[i % 4] = (i & 1u) ? 0x80000000u : 0x800000FFu;
    f.got.clear();
    f.cmd(ps2::ipu::code::PACK, 1);  // INDX4
    f.pump(px);
    REQUIRE(f.got.size() == 8u);
    all = true;
    for (const u128& q : f.got)
        for (u8 x : q.b) all = all && x == 0x01;  // even pixel red -> 1 (low nibble), odd black -> 0
    CHECK(all);
}
