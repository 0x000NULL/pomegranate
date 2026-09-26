// IOP HLE lane R (M3): the SIF command layer, RPC and the HLE disc services
// through a whole Machine, with the EE side simulated by the test: packets
// are written into EE RAM and queued with Sif::ee_set_dma exactly as ps2sdk's
// EE sifcmd does (payload, then header with INT_O to the IOP's SMCOM
// buffer); the IOP's replies land in an EE command buffer through the real
// EE DMAC ch5 engine, which the test re-arms after every packet the way the
// EE's _SifCmdIntHandler does. The EE core itself stays parked.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <array>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "common/counters.h"
#include "common/log.h"
#include "common/triage.h"
#include "disc/block_device.h"
#include "machine/machine.h"
#include "sif/sif.h"
#include "support/iso_builder.h"
#include "support/mips_bin.h"

using namespace ps2;
namespace ts = ps2::disc::testsupport;

namespace {

constexpr u32 kCidChangeSaddr = 0x80000000u, kCidSetSreg = 0x80000001u, kCidInitCmd = 0x80000002u,
              kCidReset = 0x80000003u, kCidEnd = 0x80000008u, kCidBind = 0x80000009u, kCidCall = 0x8000000Au,
              kCidRdata = 0x8000000Cu;

constexpr u32 kEeCmdBuf = 0x00180000u;  // the EE's SIF command receive buffer
constexpr u32 kEePkt = 0x00190000u;     // EE-side packets (64 bytes each, a slot per send)
constexpr u32 kEeData = 0x001A0000u;    // EE-side send payloads
constexpr u32 kEeRecv = 0x001C0000u;    // EE-side receive buffers
constexpr u32 kEeCd = 0x001E0000u;      // client data structures

using Pkt = std::array<u8, 128>;

u32 rd32(const u8* p) { u32 v; std::memcpy(&v, p, 4); return v; }
u32 word(const Pkt& p, unsigned i) { return rd32(p.data() + 4 * i); }

struct EeSim {
    std::unique_ptr<Machine> m;
    std::vector<Pkt> got;  // IOP -> EE command packets, in arrival order
    u32 next_pkt = 0;

    explicit EeSim(bool with_disc = true) {
        MachineConfig cfg;
        cfg.libc_fio_hook = false;
        m = std::make_unique<Machine>(cfg);
        if (with_disc) {
            std::string err;
            auto dev = std::make_unique<disc::MemoryBlockDevice>(ts::build_test_iso(), disc::Media::DVD);
            REQUIRE(m->attach_disc(std::move(dev), &err));
        }
        g_counters.clear();
        m->reset();
        park_ee();
    }

    void park_ee() {
        m->core().s.idle = true;
        m->dmac().sif0_set_dchain();
    }

    u8* ee(u32 a) { return m->ee_mem().ram + (a & 0x01FFFFFFu); }
    u32 ee32(u32 a) { return rd32(ee(a)); }
    void ee_w32(u32 a, u32 v) { std::memcpy(ee(a), &v, 4); }
    u8* iop(u32 a) { return m->iop_mem().ram + (a & 0x1FFFFFu); }
    u32 iop32(u32 a) { return rd32(iop(a)); }

    /// ps2sdk _SifSendCmd: [payload EE src -> IOP dest] + header -> SMCOM (INT_O).
    /// `words` are the packet's words 3.. (opt first).
    u32 send(u32 cid, u32 psize, const std::vector<u32>& words, const std::vector<u8>& payload = {},
             u32 payload_dest = 0) {
        const u32 pkt = kEePkt + (next_pkt++ % 64) * 0x80;
        std::memset(ee(pkt), 0, 0x80);
        const u32 dsize = static_cast<u32>(payload.size());
        ee_w32(pkt, (psize & 0xFF) | (dsize << 8));
        ee_w32(pkt + 4, dsize ? payload_dest : 0);
        ee_w32(pkt + 8, cid);
        for (size_t i = 0; i < words.size(); ++i) ee_w32(pkt + 12 + 4 * static_cast<u32>(i), words[i]);
        sif::Transfer t[2]{};
        unsigned n = 0;
        if (dsize) {
            const u32 src = kEeData + (next_pkt % 16) * 0x1000;
            std::memcpy(ee(src), payload.data(), dsize);
            t[n].src = src;
            t[n].dest = payload_dest;
            t[n].bytes = dsize;
            ++n;
        }
        t[n].src = pkt;
        t[n].dest = m->sif_hw().smcom();
        t[n].bytes = psize;
        t[n].attr = sif::kAttrIntO | sif::kAttrErt;
        ++n;
        REQUIRE(m->sif_hw().ee_set_dma(t, n) > 0);
        return pkt;
    }

    /// Run in small slices; every IOP->EE header that lands in the command
    /// buffer is captured, cleared and ch5 re-armed (_SifCmdIntHandler).
    void pump(s64 cycles) {
        for (s64 done = 0; done < cycles; done += 2000) {
            RunBudget b;
            b.cycles = 2000;
            m->run(b);
            if (m->iop_core().s.halted) return;
            u8* buf = ee(kEeCmdBuf);
            if (buf[0] != 0) {
                Pkt p{};
                std::memcpy(p.data(), buf, 128);
                got.push_back(p);
                buf[0] = 0;
                m->dmac().ack(5);
                m->dmac().sif0_set_dchain();
            }
        }
    }

    /// Packets of `cid` received so far.
    std::vector<Pkt> of(u32 cid) const {
        std::vector<Pkt> v;
        for (const Pkt& p : got)
            if (word(p, 2) == cid) v.push_back(p);
        return v;
    }

    /// sceSifInitCmd + sceSifInitRpc as ps2sdk's EE libkernel does them.
    void init_rpc() {
        send(kCidInitCmd, 20, {0, kEeCmdBuf});
        pump(40000);
        send(kCidInitCmd, 16, {1});
        pump(20000);
    }

    /// sceSifBindRpc: returns the END packet.
    Pkt bind(u32 sid, u32 cd) {
        const size_t before = of(kCidEnd).size();
        const u32 pkt = kEePkt + (next_pkt % 64) * 0x80;
        send(kCidBind, 64, {0, 0x10005, pkt, 1, cd, sid});
        pump(40000);
        const auto ends = of(kCidEnd);
        REQUIRE(ends.size() == before + 1);
        return ends.back();
    }

    /// sceSifCallRpc (rmode as given): payload goes to the server's buffer.
    u32 call(u32 sd, u32 buf, u32 fno, const std::vector<u8>& send_data, u32 recvbuf, u32 rsize, u32 rmode,
             u32 cd = kEeCd) {
        const u32 pkt = kEePkt + (next_pkt % 64) * 0x80;
        return send(kCidCall, 64,
                    {0, 0x10005, pkt, 2, cd, fno, static_cast<u32>(send_data.size()), recvbuf, rsize, rmode, sd},
                    send_data, buf);
    }
};

std::vector<u8> words_le(const std::vector<u32>& w) {
    std::vector<u8> b(w.size() * 4);
    for (size_t i = 0; i < w.size(); ++i) std::memcpy(b.data() + 4 * i, &w[i], 4);
    return b;
}

std::vector<u8> padded(std::vector<u8> v, size_t n) {
    v.resize(n, 0);
    return v;
}

bool log_has(Machine& m, const std::string& s) {
    return m.iop_hle().event_log().find(s) != std::string::npos;
}

/// Silences log output for the duration (bad-input paths log once).
struct Muted {
    FILE* saved;
    FILE* sink;
    Muted() : saved(g_log.sink()), sink(std::tmpfile()) {
        if (sink) g_log.set_sink(sink);
    }
    ~Muted() {
        g_log.set_sink(saved);
        if (sink) std::fclose(sink);
    }
};

}  // namespace

TEST_CASE("IOP RPC: the HLE boot handshake sets SMCOM and SMFLG SIFINIT|CMDINIT|BOOTEND") {
    EeSim e;
    CHECK(e.m->sif_hw().smcom() == iop::hle::IopHle::kSifRecvBuf);
    const u32 f = e.m->sif_hw().smflg();
    CHECK((f & sif::kStatSifInit) != 0);
    CHECK((f & sif::kStatCmdInit) != 0);
    CHECK((f & sif::kStatBootEnd) != 0);
    // The HLE servers are registered in guest memory (the HLE queue).
    CHECK(e.m->iop_hle().r.active_queue == iop::hle::rlay::kHleQueue);
    CHECK(e.iop32(iop::hle::rlay::kSdBase) == 0x80000001u);
}

TEST_CASE("IOP RPC: INIT_CMD stores the EE buffer, clears MSFLG CMDINIT and answers SET_SREG {0, 1}") {
    EeSim e;
    e.m->sif_hw().ee_write_reg(sif::MSFLAG, sif::kStatCmdInit);
    e.send(kCidInitCmd, 20, {0, kEeCmdBuf});
    e.pump(40000);
    CHECK(e.m->iop_hle().r.ee_cmd_buf == kEeCmdBuf);
    CHECK((e.m->sif_hw().msflg() & sif::kStatCmdInit) == 0);
    const auto sregs = e.of(kCidSetSreg);
    REQUIRE(sregs.size() == 1);
    CHECK((sregs[0][0]) == 24);  // psize
    CHECK(word(sregs[0], 4) == 0);
    CHECK(word(sregs[0], 5) == 1);
    // opt 1: RPC init.
    e.send(kCidInitCmd, 16, {1});
    e.pump(20000);
    CHECK(e.m->iop_hle().r.rpc_init == 1);
    // CHANGE_SADDR moves the buffer; SET_SREG from the EE lands in the IOP sregs.
    e.send(kCidSetSreg, 24, {0, 5, 0x77});
    e.pump(20000);
    CHECK(e.m->iop_hle().r.sregs[5] == 0x77u);
}

TEST_CASE("IOP RPC: bind a known sid -> END {cd, BIND, sd, buf}; an unknown sid -> sd 0, logged once") {
    EeSim e;
    e.init_rpc();
    const Pkt end = e.bind(0x80000006u, kEeCd);
    CHECK(word(end, 7) == kEeCd);
    CHECK(word(end, 8) == kCidBind);
    CHECK(word(end, 9) == iop::hle::rlay::kSdBase + 2 * iop::hle::rlay::kSdStride);
    CHECK(word(end, 10) == iop::hle::rlay::kRecvLoadfile);
    CHECK(log_has(*e.m, "rpc bind 0x80000006 -> loadfile (HLE)"));
    const Pkt miss = e.bind(0x00001234u, kEeCd);
    CHECK(word(miss, 9) == 0);
    CHECK(word(miss, 10) == 0);
    e.bind(0x00001234u, kEeCd);
    const std::string& log = e.m->iop_hle().event_log();
    const size_t first = log.find("bind sid 0x00001234: not registered");
    REQUIRE(first != std::string::npos);
    CHECK(log.find("bind sid 0x00001234: not registered", first + 1) == std::string::npos);
}

TEST_CASE("IOP RPC: an HLE call with rmode 1 answers END + the reply data in recvbuf") {
    EeSim e;
    e.init_rpc();
    const Pkt b = e.bind(0x80000592u, kEeCd);
    const u32 sd = word(b, 9), buf = word(b, 10);
    std::memset(e.ee(kEeRecv), 0xEE, 16);
    e.call(sd, buf, 0, padded(words_le({0}), 16), kEeRecv, 16, 1);
    e.pump(40000);
    const auto ends = e.of(kCidEnd);
    REQUIRE(ends.size() == 2);
    CHECK(word(ends[1], 8) == kCidCall);
    CHECK(word(ends[1], 7) == kEeCd);
    // cdvdfsv init: {retres 1, cdvdfsv version, cdvdman version, debug 0}
    CHECK(e.ee32(kEeRecv) == 1);
    CHECK(e.ee32(kEeRecv + 4) == 0x0200);  // boot-ROM default (M6: Battlefront needs major >= 2)
    CHECK(e.ee32(kEeRecv + 12) == 0);
}

TEST_CASE("IOP RPC: rmode 0 sends no END - the reply is DMA'd and the client's packet freed") {
    EeSim e;
    e.init_rpc();
    const Pkt b = e.bind(0x80000593u, kEeCd);
    const u32 sd = word(b, 9), buf = word(b, 10);
    const size_t ends_before = e.of(kCidEnd).size();
    const u32 pkt = e.call(sd, buf, 3, padded({}, 16), kEeRecv, 16, 0);  // S-cmd 3: GetDiskType
    e.ee_w32(pkt + 16, 0x10005);                                        // rec_id with PACKET_F_ALLOC
    e.pump(40000);
    CHECK(e.of(kCidEnd).size() == ends_before);
    CHECK(e.ee32(kEeRecv) == 0x14);  // SCECdPS2DVD
    CHECK(e.ee32(pkt + 16) == 0);    // rec_id cleared: the packet slot is free
}

TEST_CASE("IOP RPC: RDATA answers END {cid RDATA} with the IOP data as payload") {
    EeSim e;
    e.init_rpc();
    // Some recognisable IOP bytes: the HLE queue structure.
    const u32 src = iop::hle::rlay::kSdBase;
    e.send(kCidRdata, 64, {0, 0x10005, kEePkt, 3, kEeCd, src, kEeRecv, 16});
    e.pump(40000);
    const auto ends = e.of(kCidEnd);
    REQUIRE(!ends.empty());
    CHECK(word(ends.back(), 8) == kCidRdata);
    CHECK(word(ends.back(), 7) == kEeCd);
    CHECK(e.ee32(kEeRecv) == 0x80000001u);  // the fileio sd's sid
}

TEST_CASE("IOP RPC: RESET reboots after a delay; the IOPRP image's modules are listed") {
    EeSim e;
    e.init_rpc();
    // SifIopReset: clear BOOTEND, send the packet, clear SIFINIT/CMDINIT.
    e.m->sif_hw().ee_write_reg(sif::SMFLAG, sif::kStatBootEnd);
    const std::string arg = "rom0:UDNL cdrom0:\\IOPRP123.IMG;1";
    std::vector<u32> w = {0, static_cast<u32>(arg.size()), 0};
    std::vector<u8> bytes(80, 0);
    std::memcpy(bytes.data(), arg.data(), arg.size());
    for (size_t i = 0; i < 80; i += 4) w.push_back(rd32(bytes.data() + i));
    e.send(kCidReset, 104, w);
    e.m->sif_hw().ee_write_reg(sif::SMFLAG, sif::kStatSifInit | sif::kStatCmdInit);
    e.pump(100000);
    CHECK((e.m->sif_hw().smflg() & sif::kStatBootEnd) == 0);  // not yet: the reboot is delayed
    CHECK(log_has(*e.m, "sif reset: \"rom0:UDNL cdrom0:\\IOPRP123.IMG;1\""));
    e.pump(12'000'000);
    const u32 f = e.m->sif_hw().smflg();
    CHECK((f & sif::kStatBootEnd) != 0);
    CHECK((f & sif::kStatCmdInit) != 0);
    CHECK(log_has(*e.m, "IOP reboot \"rom0:UDNL cdrom0:\\IOPRP123.IMG;1\""));
    CHECK(log_has(*e.m, "IOPRP123: CDVDMAN ? -> HLE"));
    // The IOP forgot the EE: RPC must be initialized again.
    CHECK(e.m->iop_hle().r.ee_cmd_buf == 0);
    CHECK(e.m->iop_hle().r.rpc_init == 0);
}

TEST_CASE("IOP RPC: Sony FILEIO - init, open/lseek/read/close on cdrom0: and rom0:ROMVER") {
    EeSim e;
    e.init_rpc();
    const Pkt b = e.bind(0x80000001u, kEeCd);
    const u32 sd = word(b, 9), buf = word(b, 10);
    constexpr u32 kSlot0 = 0x001D0000u, kSlot1 = 0x001D0440u, kRes = 0x001D1000u;
    // fno 0xFF: the EE's two result buffers -> {"2700", 2}
    e.call(sd, buf, 0xFF, words_le({kSlot0, kSlot1}), kEeRecv, 8, 1);
    e.pump(40000);
    CHECK(e.ee32(kEeRecv) == 0x30303732u);
    CHECK(e.ee32(kEeRecv + 4) == 2);

    // Each call: ack reply, then a result block + command 0x80000011 (opt = slot).
    auto fio = [&](u32 fno, std::vector<u8> args, u32 sema) -> s32 {
        std::vector<u8> pkt = words_le({sema, kRes, 4});
        pkt.insert(pkt.end(), args.begin(), args.end());
        const size_t cmds = e.of(0x80000011u).size();
        e.call(sd, buf, fno, padded(pkt, (pkt.size() + 15) & ~size_t(15)), kEeRecv, 4, 1);
        e.pump(400000);
        const auto res = e.of(0x80000011u);
        REQUIRE(res.size() == cmds + 1);
        const u32 slot = word(res.back(), 3);
        const u32 blk = slot ? kSlot1 : kSlot0;
        CHECK(e.ee32(blk) == sema);
        CHECK(e.ee32(blk + 4) == fno);
        CHECK(e.ee32(blk + 8) == kRes);
        return static_cast<s32>(e.ee32(blk + 16));
    };
    auto open_args = [&](const std::string& name) {
        std::vector<u8> a = words_le({1, 0});
        std::vector<u8> n(1024, 0);
        std::memcpy(n.data(), name.data(), name.size());
        a.insert(a.end(), n.begin(), n.end());
        a.resize(1028, 0);
        return a;
    };
    const s32 fd = fio(0, open_args("cdrom0:\\slus_123.45;1"), 7);
    CHECK(fd >= 3);
    CHECK(fio(4, words_le({static_cast<u32>(fd), 0, 2}), 8) == 100);  // SEEK_END: the file size
    CHECK(fio(4, words_le({static_cast<u32>(fd), 3, 0}), 9) == 3);
    // read 70 bytes at file offset 3 into an unaligned EE buffer (head/tail path)
    const u32 dst = 0x001C8010u;
    std::memset(e.ee(dst), 0, 128);
    const s32 n = fio(2, words_le({static_cast<u32>(fd), dst, 70, 0}), 10);
    CHECK(n == 70);
    // Emulate the EE's result handler for fno 2: copy the head/tail buffers.
    const auto res = e.of(0x80000011u);
    const u32 blk = word(res.back(), 3) ? kSlot1 : kSlot0;
    const u32 size1 = e.ee32(blk + 20), size2 = e.ee32(blk + 24), dest1 = e.ee32(blk + 28), dest2 = e.ee32(blk + 32);
    CHECK(size1 + size2 <= 70);
    std::memcpy(e.ee(dest1), e.ee(blk + 36), size1);
    std::memcpy(e.ee(dest2), e.ee(blk + 100), size2);
    CHECK(std::memcmp(e.ee(dst), ts::slus_contents().data() + 3, 70) == 0);
    CHECK(fio(1, words_le({static_cast<u32>(fd)}), 11) == 0);
    CHECK(fio(1, words_le({static_cast<u32>(fd)}), 12) == -9);  // EBADF
    CHECK(fio(0, open_args("cdrom0:\\NOSUCHFILE.BIN;1"), 13) == -2);

    const s32 rv = fio(0, open_args("rom0:ROMVER"), 14);
    REQUIRE(rv >= 3);
    const u32 dst2 = 0x001C9000u;
    CHECK(fio(2, words_le({static_cast<u32>(rv), dst2, 32, 0}), 15) == 15);
    const auto res2 = e.of(0x80000011u);
    const u32 blk2 = word(res2.back(), 3) ? kSlot1 : kSlot0;
    std::memcpy(e.ee(e.ee32(blk2 + 28)), e.ee(blk2 + 36), e.ee32(blk2 + 20));
    CHECK(std::string(reinterpret_cast<const char*>(e.ee(dst2)), 15) == "0170AC20030227\n");
    CHECK(log_has(*e.m, "fileio open \"cdrom0:\\slus_123.45;1\""));
    CHECK(e.m->iop_hle().r.fio_opens == 2);
}

TEST_CASE("IOP RPC: cdvdfsv N-command read delivers sectors, the unaligned head/tail via eereadx") {
    ts::TestIsoLayout lay;
    ts::build_test_iso(&lay);
    EeSim e;
    e.init_rpc();
    const Pkt b = e.bind(0x80000595u, kEeCd);
    const u32 sd = word(b, 9), buf = word(b, 10);
    const u32 paddr = 0x001C0010u, eeremain = 0x001D2000u, eedest = 0x001D2100u;
    // {lbn, sectors, paddr, rmode {trycount, spindl, datapattern 0, pad}, eeremaindest, eedest, decval}
    e.call(sd, buf, 1, padded(words_le({lay.slus_lba, 1, paddr, 0, eeremain, eedest, 0}), 32), kEeRecv, 4, 1);
    e.pump(200000);  // ~1 sector at 4x DVD pacing
    const auto ends = e.of(kCidEnd);
    REQUIRE(ends.size() == 2);
    CHECK(e.ee32(kEeRecv) == 2048);
    const u32 b1len = e.ee32(eeremain), b2len = e.ee32(eeremain + 4);
    CHECK(b1len == 0x30);  // 0x40 - (paddr & 0x3F)
    CHECK(b2len == 0x10);
    std::memcpy(e.ee(e.ee32(eeremain + 8)), e.ee(eeremain + 16), b1len);
    std::memcpy(e.ee(e.ee32(eeremain + 12)), e.ee(eeremain + 80), b2len);
    CHECK(std::memcmp(e.ee(paddr), ts::slus_contents().data(), ts::slus_contents().size()) == 0);
    CHECK(e.ee32(eedest) == 2048);
    CHECK(e.m->iop_hle().r.cd_sectors == 1);
}

TEST_CASE("IOP RPC: iopheap alloc/free and loadfile version") {
    EeSim e;
    e.init_rpc();
    const Pkt h = e.bind(0x80000003u, kEeCd);
    e.call(word(h, 9), word(h, 10), 1, padded(words_le({0x1000}), 16), kEeRecv, 4, 1);
    e.pump(40000);
    const u32 addr = e.ee32(kEeRecv);
    CHECK(addr >= iop::hle::IopHle::kHeapBase);
    e.call(word(h, 9), word(h, 10), 2, padded(words_le({addr}), 16), kEeRecv, 4, 1);
    e.pump(40000);
    CHECK(e.ee32(kEeRecv) == 0);
    // M6: fno 6 (no arguments) answers the largest free block (Tales of the
    // Abyss needs >= 0x7D010 bytes).
    e.call(word(h, 9), word(h, 10), 6, {}, kEeRecv, 4, 1);
    e.pump(40000);
    CHECK(e.ee32(kEeRecv) >= 0x100000u);
    CHECK(e.ee32(kEeRecv) < iop::hle::IopHle::kRamSize);
    const Pkt l = e.bind(0x80000006u, kEeCd + 0x40);
    e.call(word(l, 9), word(l, 10), 0xFF, {}, kEeRecv, 4, 1, kEeCd + 0x40);
    e.pump(40000);
    CHECK(e.ee32(kEeRecv) == 0x30303732u);
}

TEST_CASE("IOP RPC: loadfile buffer load of an own IRX, then an LLE server answers a call") {
    std::vector<u8> irx;
    if (!ps2::test::read_file_bytes(ps2::test::find_repo_file("tests/mips/bin/iop_rpc_server.irx"), irx)) {
        MESSAGE("tests/mips/bin/iop_rpc_server.irx not built; skipped");
        return;
    }
    EeSim e;
    e.init_rpc();
    // iopheap alloc + SIF1 DMA of the image (SifExecModuleBuffer).
    const Pkt h = e.bind(0x80000003u, kEeCd);
    const u32 size = (static_cast<u32>(irx.size()) + 15) & ~15u;
    e.call(word(h, 9), word(h, 10), 1, padded(words_le({size}), 16), kEeRecv, 4, 1);
    e.pump(40000);
    const u32 iop_addr = e.ee32(kEeRecv);
    REQUIRE(iop_addr != 0);
    std::memcpy(e.ee(0x00100000u), irx.data(), irx.size());
    sif::Transfer t{};
    t.src = 0x00100000u;
    t.dest = iop_addr;
    t.bytes = size;
    REQUIRE(e.m->sif_hw().ee_set_dma(&t, 1) > 0);
    e.pump(40000);
    // MOD_BUF_LOAD {ptr, arg_len, ...} -> {id, modres}
    const Pkt l = e.bind(0x80000006u, kEeCd + 0x40);
    e.call(word(l, 9), word(l, 10), 6, padded(words_le({iop_addr, 0}), 512), kEeRecv, 8, 1, kEeCd + 0x40);
    e.pump(2'000'000);
    CHECK(static_cast<s32>(e.ee32(kEeRecv)) > 0);
    CHECK(e.ee32(kEeRecv + 4) == 0);  // MODULE_RESIDENT_END
    // The server thread registers sid 0x1234 once RPC is up.
    Pkt srv{};
    for (int i = 0; i < 20 && word(srv, 9) == 0; ++i) srv = e.bind(0x1234u, kEeCd + 0x80);
    REQUIRE(word(srv, 9) != 0);
    CHECK(log_has(*e.m, "rpc bind 0x00001234 -> "));
    e.call(word(srv, 9), word(srv, 10), 1, words_le({1, 2, 3, 4}), kEeRecv, 16, 1, kEeCd + 0x80);
    e.pump(400000);
    CHECK(e.ee32(kEeRecv) == 3);
    CHECK(e.ee32(kEeRecv + 12) == 9);
    // A second call reaches the thread parked in sceSifRpcLoop again.
    e.call(word(srv, 9), word(srv, 10), 2, padded({}, 48), kEeRecv, 4, 1, kEeCd + 0x80);
    e.pump(400000);
    CHECK(e.ee32(kEeRecv) == 48);
    // M4: an RPC function that blocks mid-call (DelayThread) resumes and
    // replies; it must not be abandoned for a fresh sceSifRpcLoop pass.
    e.call(word(srv, 9), word(srv, 10), 3, padded({}, 16), kEeRecv, 4, 1, kEeCd + 0x80);
    e.pump(4'000'000);
    CHECK(e.ee32(kEeRecv) == 0x3333u);
    // ... and one preempted by a higher-priority thread it starts (Disgaea's
    // padman), after which the server still answers the next call.
    e.call(word(srv, 9), word(srv, 10), 4, padded({}, 16), kEeRecv, 4, 1, kEeCd + 0x80);
    e.pump(4'000'000);
    CHECK(e.ee32(kEeRecv) == 0x4444u);
    e.call(word(srv, 9), word(srv, 10), 2, padded({}, 32), kEeRecv, 4, 1, kEeCd + 0x80);
    e.pump(400000);
    CHECK(e.ee32(kEeRecv) == 32);
    CHECK(g_counters.total(Cat::iop_import) == 0);
}

TEST_CASE("IOP RPC: a state saved mid-read reproduces the run (state hash)") {
    ts::TestIsoLayout lay;
    ts::build_test_iso(&lay);
    EeSim a;
    a.init_rpc();
    const Pkt b = a.bind(0x80000595u, kEeCd);
    a.call(word(b, 9), word(b, 10), 1,
           padded(words_le({lay.slus_lba, 2, 0x001C0000u, 0, 0x001D2000u, 0x001D2100u, 0}), 32), kEeRecv, 4, 1);
    a.pump(20000);  // the read job is in flight (paced ~110k cycles per sector)
    REQUIRE(a.of(kCidEnd).size() == 1);
    std::vector<u8> st;
    std::string err;
    REQUIRE(a.m->save_state(st, &err));

    EeSim c;
    REQUIRE(c.m->load_state(st, &err));
    c.got = a.got;
    a.pump(400000);
    c.pump(400000);
    CHECK(a.of(kCidEnd).size() == 2);
    CHECK(c.of(kCidEnd).size() == 2);
    CHECK(a.m->state_hash() == c.m->state_hash());
    CHECK(std::memcmp(a.ee(0x001C0000u), c.ee(0x001C0000u), 4096) == 0);
}

TEST_CASE("IOP RPC: malformed SIF1 packets are counted and dropped") {
    Muted mute;
    EeSim e;
    e.init_rpc();
    // CALL for an sd that was never registered.
    e.call(0x00123450u, 0x00123000u, 0, {}, kEeRecv, 4, 1);
    e.pump(40000);
    CHECK(e.of(kCidEnd).empty());
    // A packet whose psize byte is smaller than a header (the transfer itself
    // is rounded up to 16 bytes).
    e.send(kCidChangeSaddr, 8, {0});
    e.pump(20000);
    CHECK(e.m->iop_hle().r.ee_cmd_buf == kEeCmdBuf);
    CHECK(g_counters.total(Cat::stub) >= 1);
    CHECK(g_counters.total(Cat::iop_import) == 0);
}

TEST_CASE("IOP RPC: a CALL wakes a server sleeping in its own GetNextRequest/SleepThread loop (iWakeupThread)") {
    // ps2sdk iop/system/sifcmd sif_cmd_handler_call: iWakeupThread(qd->thread_id)
    // when the queue is not active. FFX's IopSound runs such a loop instead
    // of sceSifRpcLoop. The test builds the queue, the server and a sleeping
    // thread by hand; the thread's code is a spin loop.
    EeSim e;
    e.init_rpc();
    iop::hle::IopHle& h = e.m->iop_hle();
    constexpr u32 kQd = 0x00180000u, kSd = 0x00180100u, kCode = 0x00180200u, kSid = 0x00004321u;
    constexpr u32 kSlot = 100;
    auto iw32 = [&](u32 a, u32 v) { std::memcpy(e.iop(a), &v, 4); };
    iw32(kCode, 0x1000FFFFu);  // beq $0, $0, -1
    iw32(kCode + 4, 0);
    iop::hle::Tcb& t = h.k.threads[kSlot];
    REQUIRE(!t.used);
    t = iop::hle::Tcb{};
    t.used = 1;
    t.gen = 1;
    t.status = iop::hle::ths::WAIT;
    t.wait_type = iop::hle::wait::Sleep;
    t.prio = t.init_prio = 64;
    t.ctx.pc = kCode;
    t.ctx.sr = 0x401u;  // IEc + IM2, as the kernel starts threads (kThreadSr)
    t.ctx.ictrl = 1;
    const u32 tid = (iop::hle::htype::Thread << 16) | (kSlot << 8) | 1u;
    // SifRpcDataQueue_t {thread_id, active, link, start, end, next} and one
    // SifRpcServerData_t {sid ... link 0x38, next 0x3C, base 0x40}.
    std::memset(e.iop(kQd), 0, 0x200);
    iw32(kQd + 0x00, tid);
    iw32(kQd + 0x08, kSd);
    iw32(kSd + 0x00, kSid);
    iw32(kSd + 0x40, kQd);
    iw32(iop::hle::rlay::kHleQueue + 0x14, kQd);  // chain it after the HLE queue
    const Pkt b = e.bind(kSid, kEeCd);
    REQUIRE(word(b, 9) == kSd);
    e.call(kSd, 0, 1, {}, kEeRecv, 4, 1);
    e.pump(40000);
    CHECK(e.iop32(kQd + 0x0C) == kSd);  // queued
    CHECK(!(h.k.threads[kSlot].status & iop::hle::ths::WAIT));
    CHECK(h.k.threads[kSlot].wakeup_count == 0);
    // Not asleep any more: the next CALL counts a wakeup for its next SleepThread.
    e.call(kSd, 0, 1, {}, kEeRecv, 4, 1);
    e.pump(40000);
    CHECK(h.k.threads[kSlot].wakeup_count == 1);
    // The hang-triage history holds both calls, unanswered.
    const triage::RpcRing& r = triage::g_rpc.ee_to_iop;
    REQUIRE(r.size() >= 2);
    CHECK(r.at(r.size() - 1).sid == kSid);
    CHECK(r.at(r.size() - 1).state == triage::rpc_state::Pending);
}
