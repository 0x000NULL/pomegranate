// IOP HLE, M6 lane H: interrupt-context library callbacks and the IOP-side
// SIF clients the ROM sweep found missing - sceCdCallback, sceSifSetDmaIntr,
// sceSifBindRpc / sceSifCallRpc / sceSifCheckStatRpc, sceSifSetCmdBuffer +
// sceSifAddCmdHandler, sceCdReadDvdDualInfo - driven by hand-assembled IOP
// guest code on a whole Machine (EE parked). The EE's side of the SIF is
// simulated like iop_rpc_test.cpp: packets queued with Sif::ee_set_dma the
// way ps2sdk's EE sifcmd sends them, IOP->EE headers captured from an EE
// command buffer with ch5 re-armed after each one.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <array>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "common/counters.h"
#include "disc/block_device.h"
#include "iop/hle/iop_hle.h"
#include "iop/hle/iop_hle_kpriv.h"
#include "iop/irx.h"
#include "machine/machine.h"
#include "sif/sif.h"
#include "support/iop_asm.h"
#include "support/iso_builder.h"

using namespace ps2;
using namespace ps2::iop;
using namespace ps2::iop::hle;
namespace A = ps2::test::iop_asm;
namespace ts = ps2::disc::testsupport;

namespace {

constexpr u32 kCode = 0x00080000u;
constexpr u32 kStubs = 0x0008F000u;
constexpr u32 kData = 0x00090000u;
constexpr u32 v0 = 2, a0 = 4, a1 = 5, a2 = 6, a3 = 7, t0 = 8, t1 = 9, s0 = 16, s1 = 17, sp = 29, ra = 31, zero = 0;
constexpr u32 TH_C = 0x02000000u;

constexpr u32 kCidInitCmd = 0x80000002u, kCidEnd = 0x80000008u, kCidBind = 0x80000009u, kCidCall = 0x8000000Au;
constexpr u32 kEeCmdBuf = 0x00180000u;
constexpr u32 kEePkt = 0x00190000u;

using Pkt = std::array<u8, 128>;
u32 rd32(const u8* p) {
    u32 v;
    std::memcpy(&v, p, 4);
    return v;
}
u32 word(const Pkt& p, unsigned i) { return rd32(p.data() + 4 * i); }

struct Fix {
    std::unique_ptr<Machine> m;
    IopHle* h = nullptr;
    std::vector<std::pair<u32, u32>> stubs;
    std::vector<Pkt> got;
    u32 next_pkt = 0;

    Fix() {
        MachineConfig cfg;
        cfg.libc_fio_hook = false;
        m = std::make_unique<Machine>(cfg);
        std::string err;
        auto dev = std::make_unique<disc::MemoryBlockDevice>(ts::build_test_iso(), disc::Media::DVD);
        REQUIRE(m->attach_disc(std::move(dev), &err));
        g_counters.clear();
        m->reset();
        h = &m->iop_hle();
        m->core().s.idle = true;  // no EE program: the IOP runs alone
        m->dmac().sif0_set_dchain();
        REQUIRE(h->mem_alloc(0x20000, 2, kCode) == kCode);
    }
    void wr(u32 a, u32 v) { std::memcpy(m->iop_mem().ram + a, &v, 4); }
    u32 rd(u32 a) {
        u32 v;
        std::memcpy(&v, m->iop_mem().ram + a, 4);
        return v;
    }
    u8* ee(u32 a) { return m->ee_mem().ram + (a & 0x01FFFFFFu); }
    u32 ee32(u32 a) { return rd32(ee(a)); }
    void ee_w32(u32 a, u32 v) { std::memcpy(ee(a), &v, 4); }
    u32 stub(Lib lib, u16 ord) {
        const u32 code = import_trap_code(static_cast<u32>(lib), ord);
        for (const auto& s : stubs)
            if (s.first == code) return s.second;
        const u32 addr = kStubs + 8u * static_cast<u32>(stubs.size());
        wr(addr, encode_break(code));
        wr(addr + 4, 0);
        stubs.emplace_back(code, addr);
        return addr;
    }
    s32 spawn(u32 entry, s32 prio) {
        const s32 id = h->thread_create(TH_C, entry, prio, 0x800, 0, 0);
        REQUIRE(id > 0);
        REQUIRE(h->thread_start(static_cast<u32>(id), 0, Site::BetweenInstructions) == 0);
        return id;
    }
    const Tcb& tcb(s32 id) { return h->k.threads[(static_cast<u32>(id) >> 8) & 0xFF]; }

    /// EE -> IOP command (ps2sdk EE _SifSendCmd); `words` = words 3.. of the packet.
    void send(u32 cid, u32 psize, const std::vector<u32>& words) {
        const u32 pkt = kEePkt + (next_pkt++ % 64) * 0x80;
        std::memset(ee(pkt), 0, 0x80);
        ee_w32(pkt, psize & 0xFF);
        ee_w32(pkt + 8, cid);
        for (size_t i = 0; i < words.size(); ++i) ee_w32(pkt + 12 + 4 * static_cast<u32>(i), words[i]);
        sif::Transfer t{};
        t.src = pkt;
        t.dest = m->sif_hw().smcom();
        t.bytes = psize;
        t.attr = sif::kAttrIntO | sif::kAttrErt;
        REQUIRE(m->sif_hw().ee_set_dma(&t, 1) > 0);
    }
    /// Run in slices; capture IOP -> EE headers (_SifCmdIntHandler).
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
    std::vector<Pkt> of(u32 cid) const {
        std::vector<Pkt> v;
        for (const Pkt& p : got)
            if (word(p, 2) == cid) v.push_back(p);
        return v;
    }
    void init_cmd() {
        send(kCidInitCmd, 20, {0, kEeCmdBuf});
        pump(40000);
        send(kCidInitCmd, 16, {1});
        pump(20000);
    }
};

struct Code {
    Fix& f;
    u32 base;
    std::vector<u32> w;
    /// A thread entry keeps its $ra (the thread-exit trampoline) in $s0.
    Code(Fix& fx, u32 at, bool entry = true) : f(fx), base(at) {
        if (entry) op(A::or_(s0, ra, zero));
    }
    void op(u32 x) { w.push_back(x); }
    void li(u32 r, u32 v) {
        op(A::lui(r, static_cast<s32>(v >> 16)));
        op(A::ori(r, r, static_cast<s32>(v & 0xFFFF)));
    }
    void call(Lib lib, u16 ord) {
        op(A::jal(f.stub(lib, ord)));
        op(A::nop());
    }
    void store(u32 reg, u32 addr) {
        li(t0, addr);
        op(A::sw(reg, t0, 0));
    }
    /// *addr = *addr + 1
    void bump(u32 addr) {
        li(t0, addr);
        op(A::lw(t1, t0, 0));
        op(A::nop());
        op(A::addiu(t1, t1, 1));
        op(A::sw(t1, t0, 0));
    }
    void ret() {
        op(A::jr(ra));
        op(A::nop());
    }
    void exit() {
        op(A::jr(s0));
        op(A::nop());
    }
    void emit() {
        for (size_t i = 0; i < w.size(); ++i) f.wr(base + 4u * static_cast<u32>(i), w[i]);
    }
};

/// A callback at `at`: stores $a0 at out, $a1 at out+4, QueryIntrContext()
/// at out+8, bumps out+12 (call count); returns 0.
void emit_recorder(Fix& f, u32 at, u32 out) {
    Code cb(f, at, false);
    cb.op(A::or_(s1, ra, zero));
    cb.store(a0, out);
    cb.store(a1, out + 4);
    cb.call(Lib::intrman, ord::intrman::QueryIntrContext);
    cb.store(v0, out + 8);
    cb.bump(out + 12);
    cb.op(A::ori(v0, zero, 0));
    cb.op(A::jr(s1));
    cb.op(A::nop());
    cb.emit();
}

}  // namespace

TEST_CASE("IOP callbacks: sceCdCallback returns the previous function; completions call it in interrupt context") {
    ts::TestIsoLayout lay;
    ts::build_test_iso(&lay);
    Fix f;
    constexpr u32 kCb = kCode + 0x800, kOut = kData + 0x100, kBuf = kData + 0x1000;
    emit_recorder(f, kCb, kOut);
    Code c(f, kCode);
    c.li(a0, kCb);
    c.call(Lib::cdvdman, ord::cdvdman::sceCdCallback);
    c.store(v0, kData);                // first: 0
    c.li(a0, kCb);
    c.call(Lib::cdvdman, ord::cdvdman::sceCdCallback);
    c.store(v0, kData + 4);            // second: the previous one
    c.li(a0, lay.slus_lba);
    c.li(a1, 1);
    c.li(a2, kBuf);
    c.li(a3, 0);
    c.call(Lib::cdvdman, ord::cdvdman::sceCdRead);
    c.store(v0, kData + 8);
    c.li(t0, kOut + 12);               // the callback has not run yet
    c.op(A::lw(t1, t0, 0));
    c.op(A::nop());
    c.store(t1, kData + 12);
    c.li(a0, 1000);                    // DelayThread(1 ms): the callback fires meanwhile
    c.call(Lib::thbase, ord::thbase::DelayThread);
    c.call(Lib::cdvdman, ord::cdvdman::sceCdSeek);
    c.li(a0, 1000);
    c.call(Lib::thbase, ord::thbase::DelayThread);
    c.exit();
    c.emit();
    const s32 id = f.spawn(kCode, 20);
    f.pump(2'000'000);
    CHECK(f.rd(kData) == 0u);
    CHECK(f.rd(kData + 4) == kCb);
    CHECK(f.rd(kData + 8) == 1u);
    CHECK(f.rd(kData + 12) == 0u);     // not from inside sceCdRead
    CHECK(std::memcmp(f.m->iop_mem().ram + kBuf, ts::slus_contents().data(), ts::slus_contents().size()) == 0);
    CHECK(f.rd(kOut + 12) == 2u);      // Read, then Seek
    CHECK(f.rd(kOut) == 4u);           // the last one: SCECdFuncSeek
    CHECK(f.rd(kOut + 8) == 1u);       // QueryIntrContext() inside the callback
    CHECK(f.tcb(id).status == ths::DORMANT);
    CHECK(f.h->k.frame_depth == 0u);
    CHECK(g_counters.total(Cat::iop_import) == 0);
}

TEST_CASE("IOP callbacks: sceSifSetDmaIntr calls its function once the SIF0 batch moved") {
    Fix f;
    constexpr u32 kCb = kCode + 0x800, kOut = kData + 0x100, kList = kData + 0x40, kSrc = kData + 0x200;
    constexpr u32 kEeDest = 0x001B0000u;
    emit_recorder(f, kCb, kOut);
    f.wr(kSrc, 0xCAFEF00Du);
    f.wr(kList, kSrc);      // SifDmaTransfer_t {src, dest, size, attr}
    f.wr(kList + 4, kEeDest);
    f.wr(kList + 8, 16);
    f.wr(kList + 12, 0);
    Code c(f, kCode);
    c.li(a0, kList);
    c.li(a1, 1);
    c.li(a2, kCb);
    c.li(a3, 0x1234);
    c.call(Lib::sifman, ord::sifman::sceSifSetDmaIntr);
    c.store(v0, kData);
    c.exit();
    c.emit();
    // ch5 stopped: the batch waits, so does the callback.
    f.m->dmac().sif0_stop();
    f.spawn(kCode, 20);
    RunBudget b;
    b.cycles = 200000;
    f.m->run(b);
    CHECK(static_cast<s32>(f.rd(kData)) > 0);
    CHECK(f.rd(kOut + 12) == 0u);
    f.m->dmac().sif0_set_dchain();
    f.m->run(b);
    CHECK(f.ee32(kEeDest) == 0xCAFEF00Du);
    CHECK(f.rd(kOut + 12) == 1u);
    CHECK(f.rd(kOut) == 0x1234u);
    CHECK(f.rd(kOut + 8) == 1u);
    CHECK(g_counters.total(Cat::iop_import) == 0);
}

TEST_CASE("IOP callbacks: the IOP RPC client binds and calls an EE server (BIND/CALL, END, end function, CheckStat)") {
    Fix f;
    f.init_cmd();
    constexpr u32 kCd = kData + 0x400, kEnd = kCode + 0x800, kOut = kData + 0x100, kSend = kData + 0x600,
                  kRecv = kData + 0x700;
    constexpr u32 kEeSd = 0x00123400u, kEeBuf = 0x00124000u;
    emit_recorder(f, kEnd, kOut);
    for (u32 i = 0; i < 16; i += 4) f.wr(kSend + i, 0x11110000u + i);
    Code c(f, kCode);
    // sceSifBindRpc(cd, 0x1234, 0): waits for the END
    c.li(a0, kCd);
    c.li(a1, 0x1234);
    c.li(a2, 0);
    c.call(Lib::sifcmd, ord::sifcmd::sceSifBindRpc);
    c.store(v0, kData);
    // sceSifCallRpc(cd, 7, NOWAIT, send, 16, recv, 16, end, 0x55)
    c.op(A::addiu(sp, sp, -48));
    c.li(t1, 16);
    c.op(A::sw(t1, sp, 16));
    c.li(t1, kRecv);
    c.op(A::sw(t1, sp, 20));
    c.li(t1, 16);
    c.op(A::sw(t1, sp, 24));
    c.li(t1, kEnd);
    c.op(A::sw(t1, sp, 28));
    c.li(t1, 0x55);
    c.op(A::sw(t1, sp, 32));
    c.li(a0, kCd);
    c.li(a1, 7);
    c.li(a2, 1);
    c.li(a3, kSend);
    c.call(Lib::sifcmd, ord::sifcmd::sceSifCallRpc);
    c.op(A::addiu(sp, sp, 48));
    c.store(v0, kData + 4);
    c.li(a0, kCd);
    c.call(Lib::sifcmd, ord::sifcmd::sceSifCheckStatRpc);
    c.store(v0, kData + 8);            // in flight: 1
    c.call(Lib::thbase, ord::thbase::SleepThread);
    c.li(a0, kCd);
    c.call(Lib::sifcmd, ord::sifcmd::sceSifCheckStatRpc);
    c.store(v0, kData + 12);           // answered: 0
    c.exit();
    c.emit();
    const s32 id = f.spawn(kCode, 20);
    f.pump(40000);
    const auto binds = f.of(kCidBind);
    REQUIRE(binds.size() == 1);
    const Pkt& bp = binds[0];
    const u32 bpkt = word(bp, 5);
    CHECK(word(bp, 7) == kCd);
    CHECK(word(bp, 8) == 0x1234u);
    CHECK(bpkt >= rlay::kClientPkt);
    CHECK(f.tcb(id).status == ths::WAIT);  // sceSifBindRpc waits for the END
    // EE: END {rec_id, pkt_addr, rpc_id, cd, cid BIND, sd, buf, cbuf}
    f.send(kCidEnd, 64, {0, 0, bpkt, word(bp, 6), kCd, kCidBind, kEeSd, kEeBuf, 0});
    f.pump(60000);
    CHECK(f.rd(kData) == 0u);
    CHECK(f.rd(kCd + 0x24) == kEeSd);  // cd->server
    CHECK(f.rd(kCd + 0x14) == kEeBuf);  // cd->buf
    const auto calls = f.of(kCidCall);
    REQUIRE(calls.size() == 1);
    const Pkt& cp = calls[0];
    CHECK(word(cp, 5) == bpkt);        // the BIND freed its packet slot: reused
    CHECK(word(cp, 6) != word(bp, 6));  // with a new rpc_id
    CHECK(word(cp, 7) == kCd);
    CHECK(word(cp, 8) == 7u);          // rpc_number
    CHECK(word(cp, 9) == 16u);         // send_size
    CHECK(word(cp, 10) == kRecv);
    CHECK(word(cp, 12) == 1u);         // NOWAIT with an end function: rmode 1
    CHECK(word(cp, 13) == kEeSd);
    CHECK((word(cp, 0) >> 8) == 16u);  // payload size in the header
    CHECK(f.ee32(kEeBuf) == 0x11110000u);  // the send buffer landed in cd->buf
    CHECK(f.rd(kData + 4) == 0u);
    CHECK(f.rd(kData + 8) == 1u);
    CHECK(f.rd(kOut + 12) == 0u);
    // EE: END for the CALL -> the end function runs (interrupt context).
    f.send(kCidEnd, 64, {0, 0, word(cp, 5), word(cp, 6), kCd, kCidCall, 0, 0, 0});
    f.pump(60000);
    CHECK(f.rd(kOut + 12) == 1u);
    CHECK(f.rd(kOut) == 0x55u);
    CHECK(f.rd(kOut + 8) == 1u);
    f.h->thread_release(static_cast<u32>(id), 0, false);
    f.h->reschedule(Site::BetweenInstructions);
    f.pump(40000);
    CHECK(f.rd(kData + 12) == 0u);
    CHECK(f.tcb(id).status == ths::DORMANT);
    CHECK(g_counters.total(Cat::iop_import) == 0);
}

TEST_CASE("IOP callbacks: a guest SIF command handler gets a copy of the packet and its harg") {
    Fix f;
    f.init_cmd();
    constexpr u32 kTable = kData + 0x800, kHandler = kCode + 0x800, kOut = kData + 0x100;
    // handler(pkt, harg): out = cid (pkt+8), out+4 = harg, out+8 = opt (pkt+12), ++out+12
    Code hd(f, kHandler, false);
    hd.op(A::lw(t1, a0, 8));
    hd.op(A::nop());
    hd.store(t1, kOut);
    hd.store(a1, kOut + 4);
    hd.op(A::lw(t1, a0, 12));
    hd.op(A::nop());
    hd.store(t1, kOut + 8);
    hd.bump(kOut + 12);
    hd.ret();
    hd.emit();
    Code c(f, kCode);
    c.li(a0, kTable);
    c.li(a1, 4);
    c.call(Lib::sifcmd, ord::sifcmd::sceSifSetCmdBuffer);
    c.li(a0, 2);
    c.li(a1, kHandler);
    c.li(a2, 0x77);
    c.call(Lib::sifcmd, ord::sifcmd::sceSifAddCmdHandler);
    c.exit();
    c.emit();
    f.spawn(kCode, 20);
    f.pump(20000);
    CHECK(f.rd(kTable + 16) == kHandler);
    CHECK(f.rd(kTable + 20) == 0x77u);
    f.send(2, 16, {0xABCD});
    f.send(3, 16, {0});  // no handler for 3: ignored
    f.pump(40000);
    CHECK(f.rd(kOut + 12) == 1u);
    CHECK(f.rd(kOut) == 2u);
    CHECK(f.rd(kOut + 4) == 0x77u);
    CHECK(f.rd(kOut + 8) == 0xABCDu);
    CHECK(f.h->k.frame_depth == 0u);
}

TEST_CASE("IOP callbacks: sceCdReadDvdDualInfo answers single-layer") {
    Fix f;
    f.wr(kData, 0xFFFFFFFFu);
    f.wr(kData + 4, 0xFFFFFFFFu);
    Code c(f, kCode);
    c.li(a0, kData);
    c.li(a1, kData + 4);
    c.call(Lib::cdvdman, ord::cdvdman::sceCdReadDvdDualInfo);
    c.store(v0, kData + 8);
    c.exit();
    c.emit();
    f.spawn(kCode, 20);
    f.pump(20000);
    CHECK(f.rd(kData) == 0u);
    CHECK(f.rd(kData + 4) == 0u);
    CHECK(f.rd(kData + 8) == 1u);
    CHECK(g_counters.total(Cat::iop_import) == 0);
}

TEST_CASE("IOP callbacks: a state saved with a callback queued replays identically") {
    ts::TestIsoLayout lay;
    ts::build_test_iso(&lay);
    Fix a;
    constexpr u32 kCb = kCode + 0x800, kOut = kData + 0x100;
    emit_recorder(a, kCb, kOut);
    Code c(a, kCode);
    c.li(a0, kCb);
    c.call(Lib::cdvdman, ord::cdvdman::sceCdCallback);
    c.call(Lib::cdvdman, ord::cdvdman::sceCdStop);
    c.call(Lib::thbase, ord::thbase::SleepThread);
    c.exit();
    c.emit();
    a.spawn(kCode, 20);
    // Run until the callback is queued but not delivered yet.
    bool queued = false;
    for (int i = 0; i < 400 && !queued; ++i) {
        RunBudget b;
        b.cycles = 50;
        a.m->run(b);
        for (const RCallback& cb : a.h->r.cbs) queued |= cb.kind == cbkind::CdUser;
    }
    REQUIRE(queued);
    std::vector<u8> st;
    std::string err;
    REQUIRE_MESSAGE(a.m->save_state(st, &err), err);
    Fix b;
    REQUIRE_MESSAGE(b.m->load_state(st, &err), err);
    RunBudget bud;
    bud.cycles = 100000;
    a.m->run(bud);
    b.m->run(bud);
    CHECK(a.rd(kOut + 12) == 1u);
    CHECK(b.rd(kOut + 12) == 1u);
    CHECK(a.rd(kOut) == 6u);  // SCECdFuncStop
    CHECK(a.m->state_hash() == b.m->state_hash());
}
