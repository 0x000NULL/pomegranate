// M8 (lane G): modload StopModule / UnloadModule (ps2sdk iop/system/modload
// stop_module / unload_module): the stop call convention (argc negated,
// argv[0] = "other"), the entry's verdict (1 stopped, 0/2 refused ->
// KE_CAN_NOT_STOP), unload of a stopped module, KE_NOT_STOPPED, stopping
// the calling module itself, both the caller-thread path and the nested
// path (a module _start stopping another module waits in its own thread).
// Then the loadfile RPC server (ps2sdk iop/system/loadfile) through SIF with
// the EE side simulated as in iop_rpc_test.cpp: MOD_LOAD / MOD_STOP /
// MOD_UNLOAD from a disc, and ELF_LOAD ("all" and one section) of an EE ELF.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <string>
#include <vector>

#include <array>
#include <memory>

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
using ps2::disc::testsupport::iso_of;

namespace {

constexpr u32 kCode = 0x00080000u;  // reserved: stubs + data
constexpr u32 kStubs = 0x0008F000u;
constexpr u32 kData = 0x00090000u;
constexpr u32 v0 = 2, a0 = 4, a1 = 5, a2 = 6, a3 = 7, t0 = 8, t1 = 9, s0 = 16, ra = 31, zero = 0;
constexpr u32 TH_C = 0x02000000u;
constexpr s32 kKeCanNotStop = -209, kKeNotStopped = -210, kKeNotRemovable = -211, kKeUnknownModule = -202;

struct Fix {
    MachineConfig cfg;
    Machine m{cfg};
    IopHle& h;
    std::vector<std::pair<u32, u32>> stubs;

    Fix() : h(m.iop_hle()) {
        g_counters.clear();
        m.core().s.idle = true;  // no EE program: the IOP runs alone
        REQUIRE(h.mem_alloc(0x20000, 2, kCode) == kCode);
    }
    void wr(u32 a, u32 v) { std::memcpy(m.iop_mem().ram + a, &v, 4); }
    u32 rd(u32 a) {
        u32 v;
        std::memcpy(&v, m.iop_mem().ram + a, 4);
        return v;
    }
    u32 stub(u16 ord) {
        const u32 code = import_trap_code(static_cast<u32>(Lib::modload), ord);
        for (const auto& s : stubs)
            if (s.first == code) return s.second;
        const u32 addr = kStubs + 8u * static_cast<u32>(stubs.size());
        wr(addr, encode_break(code));
        wr(addr + 4, 0);
        stubs.emplace_back(code, addr);
        return addr;
    }
    void run(s64 cycles = 2'000'000) {
        RunBudget b;
        b.cycles = cycles;
        m.run(b);
    }
    const Module* mod(s32 id) {
        for (const Module& x : h.k.modules)
            if (x.used && x.id == static_cast<u32>(id)) return &x;
        return nullptr;
    }
};

struct Code {
    std::vector<u32> w;
    void op(u32 x) { w.push_back(x); }
    void li(u32 r, u32 v) {
        op(A::lui(r, static_cast<s32>(v >> 16)));
        op(A::ori(r, r, static_cast<s32>(v & 0xFFFF)));
    }
    void call(Fix& f, u16 ord) {
        op(A::jal(f.stub(ord)));
        op(A::nop());
    }
    /// *(kData + off) = $v0
    void store_v0(u32 off) {
        li(t0, kData);
        op(A::sw(v0, t0, static_cast<s32>(off)));
    }
    /// $a0 = *(kData + off)
    void load_a0(u32 off) {
        li(t0, kData);
        op(A::lw(a0, t0, static_cast<s32>(off)));
        op(A::nop());
    }
};

/// A minimal IRX (iopmod + one text segment, no relocations).
std::vector<u8> irx(const std::string& name, const std::vector<u32>& code) {
    std::vector<u8> image;
    for (u32 w : code)
        for (int i = 0; i < 4; ++i) image.push_back(static_cast<u8>(w >> (8 * i)));
    std::vector<u8> iopmod;
    auto put = [&](u32 v) {
        for (int i = 0; i < 4; ++i) iopmod.push_back(static_cast<u8>(v >> (8 * i)));
    };
    put(0xFFFFFFFFu);
    put(0);  // entry = text + 0
    put(0);
    put(static_cast<u32>(image.size()));
    put(0);
    put(0);
    iopmod.push_back(0x00);
    iopmod.push_back(0x01);
    for (char ch : name) iopmod.push_back(static_cast<u8>(ch));
    iopmod.push_back(0);
    std::vector<u8> elf(0x34 + 2 * 0x20, 0);
    auto w16 = [&](size_t o, u16 v) {
        elf[o] = static_cast<u8>(v);
        elf[o + 1] = static_cast<u8>(v >> 8);
    };
    auto w32 = [&](size_t o, u32 v) {
        for (int i = 0; i < 4; ++i) elf[o + i] = static_cast<u8>(v >> (8 * i));
    };
    elf[0] = 0x7F;
    elf[1] = 'E';
    elf[2] = 'L';
    elf[3] = 'F';
    elf[4] = 1;
    elf[5] = 1;
    elf[6] = 1;
    w16(16, kEtIrx);
    w16(18, 8);
    w32(20, 1);
    w32(28, 0x34);
    w16(40, 0x34);
    w16(42, 0x20);
    w16(44, 2);
    w16(46, 0x28);
    const u32 mod_off = static_cast<u32>(elf.size());
    const u32 img_off = mod_off + static_cast<u32>(iopmod.size());
    w32(0x34 + 0, kPtIopMod);
    w32(0x34 + 4, mod_off);
    w32(0x34 + 16, static_cast<u32>(iopmod.size()));
    w32(0x34 + 20, static_cast<u32>(iopmod.size()));
    w32(0x54 + 0, 1);
    w32(0x54 + 4, img_off);
    w32(0x54 + 16, static_cast<u32>(image.size()));
    w32(0x54 + 20, static_cast<u32>(image.size()));
    w32(0x54 + 28, 16);
    elf.insert(elf.end(), iopmod.begin(), iopmod.end());
    elf.insert(elf.end(), image.begin(), image.end());
    return elf;
}

/// Target module: start returns *(kData+0x1C) (2 = REMOVABLE_END by
/// default); stop (argc < 0) records argc at kData+0x10 and argv[0][0] at
/// kData+0x14 and returns *(kData+0x18).
std::vector<u32> target_code() {
    Code c;
    c.op(A::bltz(a0, 6));  // -> stop
    c.op(A::nop());
    c.li(t0, kData);
    c.op(A::lw(v0, t0, 0x1C));
    c.op(A::jr(ra));
    c.op(A::nop());
    // stop:
    c.li(t0, kData);
    c.op(A::sw(a0, t0, 0x10));
    c.op(A::lw(t1, a1, 0));
    c.op(A::nop());
    c.op(A::lbu(t1, t1, 0));
    c.op(A::nop());
    c.op(A::sw(t1, t0, 0x14));
    c.op(A::lw(v0, t0, 0x18));
    c.op(A::jr(ra));
    c.op(A::nop());
    return c.w;
}

}  // namespace

TEST_CASE("IOP modload: StopModule / UnloadModule protocol (nested and caller-thread paths)") {
    namespace o = ord::modload;
    Fix f;
    f.wr(kData + 0x1C, 2);  // targets start REMOVABLE_END
    std::string err;
    const s32 t1_id = f.h.module_load_start(irx("tgt1", target_code()), "host0:tgt1.irx", "", 0,
                                            Site::BetweenInstructions, &err);
    REQUIRE_MESSAGE(t1_id > 0, err);
    f.run();
    const s32 t2_id = f.h.module_load_start(irx("tgt2", target_code()), "host0:tgt2.irx", "", 0,
                                            Site::BetweenInstructions, &err);
    REQUIRE_MESSAGE(t2_id > 0, err);
    f.run();
    f.wr(kData + 0x1C, 0);  // the next target starts RESIDENT_END (not removable)
    const s32 t3_id = f.h.module_load_start(irx("tgt3", target_code()), "host0:tgt3.irx", "", 0,
                                            Site::BetweenInstructions, &err);
    REQUIRE_MESSAGE(t3_id > 0, err);
    f.run();
    f.wr(kData + 0x00, static_cast<u32>(t1_id));
    f.wr(kData + 0x04, static_cast<u32>(t2_id));
    f.wr(kData + 0x08, static_cast<u32>(t3_id));
    f.wr(kData + 0x18, 1);  // stop verdict: NO_RESIDENT_END (stopped)

    // Controller module. Its _start (a nested caller: the entry itself runs
    // as a kernel guest call) stops and unloads tgt1. Its second function
    // (a plain thread) stops tgt2 (refused), unloads it (not stopped),
    // stops tgt3 (not removable) and stops itself (KE_CAN_NOT_STOP).
    Code c;
    c.op(A::or_(s0, ra, zero));
    c.load_a0(0x00);
    c.op(A::or_(a1, zero, zero));
    c.op(A::or_(a2, zero, zero));
    c.li(a3, kData + 0x20);
    c.call(f, o::StopModule);
    c.store_v0(0x24);
    c.load_a0(0x00);
    c.call(f, o::UnloadModule);
    c.store_v0(0x28);
    c.op(A::or_(ra, s0, zero));
    c.op(A::jr(ra));
    c.op(A::addiu(v0, zero, 2));  // REMOVABLE_END
    const u32 thread_fn = static_cast<u32>(c.w.size()) * 4;
    c.op(A::or_(s0, ra, zero));
    c.load_a0(0x04);
    c.op(A::or_(a1, zero, zero));
    c.op(A::or_(a2, zero, zero));
    c.li(a3, kData + 0x34);
    c.call(f, o::StopModule);
    c.store_v0(0x30);
    c.load_a0(0x04);
    c.call(f, o::UnloadModule);
    c.store_v0(0x38);
    c.load_a0(0x08);
    c.op(A::or_(a1, zero, zero));
    c.op(A::or_(a2, zero, zero));
    c.op(A::or_(a3, zero, zero));
    c.call(f, o::StopModule);
    c.store_v0(0x40);
    c.load_a0(0x0C);
    c.op(A::or_(a1, zero, zero));
    c.op(A::or_(a2, zero, zero));
    c.op(A::or_(a3, zero, zero));
    c.call(f, o::StopModule);
    c.store_v0(0x3C);
    c.op(A::jr(s0));
    c.op(A::nop());

    const s32 ctl_id =
        f.h.module_load_start(irx("ctl", c.w), "host0:ctl.irx", "", 0, Site::BetweenInstructions, &err);
    REQUIRE_MESSAGE(ctl_id > 0, err);
    f.wr(kData + 0x0C, static_cast<u32>(ctl_id));
    f.run();

    // tgt1: stopped through the "other" convention, then unloaded.
    CHECK(static_cast<s32>(f.rd(kData + 0x10)) == -1);  // argc = -1 (argv = {"other"})
    CHECK(f.rd(kData + 0x14) == 'o');
    CHECK(static_cast<s32>(f.rd(kData + 0x24)) == t1_id);
    CHECK(f.rd(kData + 0x20) == 1);  // *result = the stop entry's result
    CHECK(static_cast<s32>(f.rd(kData + 0x28)) == t1_id);
    REQUIRE(f.mod(t1_id) != nullptr);
    CHECK(f.mod(t1_id)->state == mstate::Unloaded);
    const Module* ctl = f.mod(ctl_id);
    REQUIRE(ctl != nullptr);
    CHECK(ctl->state == mstate::Resident);
    CHECK(f.h.event_log().find("module: stop tgt1") != std::string::npos);

    // The plain-thread caller: tgt2 refuses (verdict 2 = REMOVABLE_END).
    f.wr(kData + 0x18, 2);
    const s32 th = f.h.thread_create(TH_C, ctl->base + thread_fn, 20, 0x800, 0, 0);
    REQUIRE(th > 0);
    REQUIRE(f.h.thread_start(static_cast<u32>(th), 0, Site::BetweenInstructions) == 0);
    f.run();
    CHECK(static_cast<s32>(f.rd(kData + 0x30)) == kKeCanNotStop);
    CHECK(f.rd(kData + 0x34) == 2);
    CHECK(static_cast<s32>(f.rd(kData + 0x38)) == kKeNotStopped);
    CHECK(static_cast<s32>(f.rd(kData + 0x40)) == kKeNotRemovable);
    CHECK(static_cast<s32>(f.rd(kData + 0x3C)) == kKeCanNotStop);
    REQUIRE(f.mod(t2_id) != nullptr);
    CHECK(f.mod(t2_id)->state == mstate::Resident);
    CHECK(g_counters.total(Cat::iop_import) == 0);
    (void)kKeUnknownModule;
}

// --- loadfile RPC (fno 0/1/7/8) ------------------------------------------------------------------

namespace {

constexpr u32 kCidInitCmd = 0x80000002u, kCidEnd = 0x80000008u, kCidBind = 0x80000009u, kCidCall = 0x8000000Au;
constexpr u32 kEeCmdBuf = 0x00180000u, kEePkt = 0x00190000u, kEeData = 0x001A0000u, kEeRecv = 0x001C0000u,
              kEeCd = 0x001E0000u;

using Pkt = std::array<u8, 128>;
u32 rd32(const u8* p) {
    u32 v;
    std::memcpy(&v, p, 4);
    return v;
}
u32 word(const Pkt& p, unsigned i) { return rd32(p.data() + 4 * i); }

/// The EE side of SIF RPC, simulated (iop_rpc_test.cpp's EeSim, trimmed).
struct EeSim {
    std::unique_ptr<Machine> m;
    std::vector<Pkt> got;
    u32 next_pkt = 0;

    explicit EeSim(std::vector<u8> iso) {
        MachineConfig cfg;
        cfg.libc_fio_hook = false;
        m = std::make_unique<Machine>(cfg);
        std::string err;
        REQUIRE(m->attach_disc(std::make_unique<disc::MemoryBlockDevice>(std::move(iso), disc::Media::DVD), &err));
        g_counters.clear();
        m->reset();
        m->core().s.idle = true;
        m->dmac().sif0_set_dchain();
    }
    u8* ee(u32 a) { return m->ee_mem().ram + (a & 0x01FFFFFFu); }
    u32 ee32(u32 a) { return rd32(ee(a)); }
    void ee_w32(u32 a, u32 v) { std::memcpy(ee(a), &v, 4); }

    void send(u32 cid, u32 psize, const std::vector<u32>& words, const std::vector<u8>& payload = {}, u32 dest = 0) {
        const u32 pkt = kEePkt + (next_pkt++ % 64) * 0x80;
        std::memset(ee(pkt), 0, 0x80);
        const u32 dsize = static_cast<u32>(payload.size());
        ee_w32(pkt, (psize & 0xFF) | (dsize << 8));
        ee_w32(pkt + 4, dsize ? dest : 0);
        ee_w32(pkt + 8, cid);
        for (size_t i = 0; i < words.size(); ++i) ee_w32(pkt + 12 + 4 * static_cast<u32>(i), words[i]);
        sif::Transfer t[2]{};
        unsigned n = 0;
        if (dsize) {
            const u32 src = kEeData + (next_pkt % 16) * 0x1000;
            std::memcpy(ee(src), payload.data(), dsize);
            t[n].src = src;
            t[n].dest = dest;
            t[n].bytes = dsize;
            ++n;
        }
        t[n].src = pkt;
        t[n].dest = m->sif_hw().smcom();
        t[n].bytes = psize;
        t[n].attr = sif::kAttrIntO | sif::kAttrErt;
        ++n;
        REQUIRE(m->sif_hw().ee_set_dma(t, n) > 0);
    }
    void pump(s64 cycles) {
        for (s64 done = 0; done < cycles; done += 2000) {
            RunBudget b;
            b.cycles = 2000;
            m->run(b);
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
    size_t ends() const {
        size_t n = 0;
        for (const Pkt& p : got) n += word(p, 2) == kCidEnd;
        return n;
    }
    Pkt last_end() const {
        for (size_t i = got.size(); i-- > 0;)
            if (word(got[i], 2) == kCidEnd) return got[i];
        return Pkt{};
    }
    void init_rpc() {
        send(kCidInitCmd, 20, {0, kEeCmdBuf});
        pump(40000);
        send(kCidInitCmd, 16, {1});
        pump(20000);
    }
    Pkt bind(u32 sid) {
        const size_t before = ends();
        send(kCidBind, 64, {0, 0x10005, kEePkt, 1, kEeCd, sid});
        pump(40000);
        REQUIRE(ends() == before + 1);
        return last_end();
    }
    /// sceSifCallRpc (rmode 1); waits for its END.
    void call(const Pkt& b, u32 fno, const std::vector<u8>& data, u32 rsize, s64 cycles = 4'000'000) {
        const size_t before = ends();
        send(kCidCall, 64,
             {0, 0x10005, kEePkt, 2, kEeCd, fno, static_cast<u32>(data.size()), kEeRecv, rsize, 1, word(b, 9)}, data,
             word(b, 10));
        for (s64 t = 0; t < cycles && ends() == before; t += 20000) pump(20000);
        REQUIRE(ends() == before + 1);
    }
};

/// A loadfile packet: leading words, then strings at byte 8 and byte 260.
std::vector<u8> lf_packet(const std::vector<u32>& head, const std::string& s8, const std::string& s260) {
    std::vector<u8> p(512, 0);
    for (size_t i = 0; i < head.size(); ++i) std::memcpy(&p[4 * i], &head[i], 4);
    std::memcpy(&p[8], s8.data(), s8.size());
    std::memcpy(&p[260], s260.data(), s260.size());
    return p;
}

/// An EE ELF: PT_LOAD 0 at 0x00200000 (0x100 bytes), a PT_LOAD with no file
/// data (skipped), PT_LOAD 2 at 0x00300000 (0x12345 bytes: more than one
/// 64 KB staging chunk); sections .text (= segment 0) and .shstrtab.
std::vector<u8> ee_elf() {
    const u32 seg0 = 0x100, seg2 = 0x12345, off0 = 0x1000, off2 = off0 + seg0;
    const std::string shstr = std::string("\0.text\0.shstrtab\0", 17);
    const u32 stroff = off2 + seg2, shoff = (stroff + static_cast<u32>(shstr.size()) + 3) & ~3u;
    std::vector<u8> f(shoff + 3 * 40, 0);
    auto w16 = [&](u32 o, u16 v) { std::memcpy(&f[o], &v, 2); };
    auto w32 = [&](u32 o, u32 v) { std::memcpy(&f[o], &v, 4); };
    f[0] = 0x7F;
    f[1] = 'E';
    f[2] = 'L';
    f[3] = 'F';
    f[4] = 1;
    f[5] = 1;
    f[6] = 1;
    w16(16, 2);
    w16(18, 8);
    w32(20, 1);
    w32(24, 0x00200010u);  // e_entry
    w32(28, 52);
    w32(32, shoff);
    w16(40, 52);
    w16(42, 32);
    w16(44, 3);
    w16(46, 40);
    w16(48, 3);
    w16(50, 2);
    const u32 ph[3][3] = {{off0, 0x00200000u, seg0}, {0, 0x00280000u, 0}, {off2, 0x00300000u, seg2}};
    for (u32 i = 0; i < 3; ++i) {
        const u32 p = 52 + 32 * i;
        w32(p, 1);
        w32(p + 4, ph[i][0]);
        w32(p + 8, ph[i][1]);
        w32(p + 16, ph[i][2]);
        w32(p + 20, ph[i][2] + 0x40);
    }
    for (u32 i = 0; i < seg0 + seg2; ++i) f[off0 + i] = static_cast<u8>(i * 7 + (i >> 9) + 1);
    std::memcpy(&f[stroff], shstr.data(), shstr.size());
    // [1] .text: name 1, PROGBITS, addr 0x00200000; [2] .shstrtab: name 7, STRTAB.
    w32(shoff + 40 + 0, 1);
    w32(shoff + 40 + 4, 1);
    w32(shoff + 40 + 12, 0x00200000u);
    w32(shoff + 40 + 16, off0);
    w32(shoff + 40 + 20, seg0);
    w32(shoff + 80 + 0, 7);
    w32(shoff + 80 + 4, 3);
    w32(shoff + 80 + 16, stroff);
    w32(shoff + 80 + 20, static_cast<u32>(shstr.size()));
    return f;
}


s32 sw(u32 v) { return static_cast<s32>(v); }

}  // namespace

TEST_CASE("IOP modload: the start argv is the path then the args block byte for byte (C2)") {
    // ps2sdk modload start_module: one argv entry per NUL-terminated string
    // of the args block, empty ones too, the block copied verbatim after the
    // path's NUL (Up Your Arsenal's IOP_stas reads argv[1] + 1 past a NUL).
    constexpr u32 t2 = 10, t3 = 11;
    Fix f;
    Code c;
    c.li(t0, kData);
    c.op(A::sw(a0, t0, 0x40));  // argc
    c.op(A::lw(t1, a1, 4));     // argv[1]
    c.op(A::lw(t2, a1, 0));     // argv[0]
    c.op(A::nop());
    c.op(A::subu(t3, t1, t2));
    c.op(A::sw(t3, t0, 0x44));  // argv[1] - argv[0]
    for (u32 k = 1; k <= 4; ++k) {
        c.op(A::lbu(t3, t1, static_cast<s32>(k)));
        c.op(A::nop());
        c.op(A::sw(t3, t0, static_cast<s32>(0x44 + 4 * k)));
    }
    c.op(A::jr(ra));
    c.op(A::or_(v0, zero, zero));  // RESIDENT_END
    std::string err;
    const std::string args("\0\0\xfc\x12\x80\0", 6);
    const s32 id = f.h.module_load_start(irx("argv", c.w), "LBbyEE", args, 0, Site::BetweenInstructions, &err);
    REQUIRE_MESSAGE(id > 0, err);
    f.run();
    CHECK(f.rd(kData + 0x40) == 4);  // "LBbyEE", "", "", "\xfc\x12\x80"
    CHECK(f.rd(kData + 0x44) == 7);
    CHECK(f.rd(kData + 0x48) == 0x00);
    CHECK(f.rd(kData + 0x4C) == 0xFC);
    CHECK(f.rd(kData + 0x50) == 0x12);
    CHECK(f.rd(kData + 0x54) == 0x80);
}

TEST_CASE("IOP loadfile RPC: MOD_LOAD, MOD_STOP, MOD_UNLOAD, ELF_LOAD (all / one section / missing)") {
    // DRV.IRX starts REMOVABLE_END and agrees to stop (NO_RESIDENT_END).
    Code c;
    c.op(A::bltz(a0, 3));
    c.op(A::nop());
    c.op(A::jr(ra));
    c.op(A::addiu(v0, zero, 2));
    c.op(A::jr(ra));
    c.op(A::addiu(v0, zero, 1));
    const std::vector<u8> elf = ee_elf();
    // BAD.ELF: .shstrtab claims 0xFFFFFFFF bytes (its +1 used to wrap to an
    // empty buffer that the read then overran).
    std::vector<u8> bad = elf;
    u32 shoff = 0;
    std::memcpy(&shoff, &bad[32], 4);
    const u32 huge = 0xFFFFFFFFu;
    std::memcpy(&bad[shoff + 80 + 20], &huge, 4);
    EeSim e(iso_of({{"DRV.IRX", irx("drv", c.w)}, {"GAME.ELF", elf}, {"BAD.ELF", bad}}));
    e.init_rpc();
    const Pkt lf = e.bind(0x80000006u);

    // MOD_LOAD {arg_len, modres, path, args} -> {id, modres}
    e.call(lf, 0, lf_packet({0, 0}, "cdrom0:\\DRV.IRX;1", ""), 8);
    const s32 id = sw(e.ee32(kEeRecv));
    REQUIRE(id > 0);
    CHECK(e.ee32(kEeRecv + 4) == 2);
    // MOD_STOP {id, arg_len, dummy, args} -> {id, the stop entry's result}
    e.call(lf, 7, lf_packet({static_cast<u32>(id), 0}, "", ""), 8);
    CHECK(sw(e.ee32(kEeRecv)) == id);
    CHECK(e.ee32(kEeRecv + 4) == 1);
    e.call(lf, 7, lf_packet({static_cast<u32>(id), 0}, "", ""), 8);
    CHECK(sw(e.ee32(kEeRecv)) == -208);  // KE_ALREADY_STOPPED
    // MOD_UNLOAD {id} -> {id}; then the id is gone.
    e.call(lf, 8, lf_packet({static_cast<u32>(id)}, "", ""), 4);
    CHECK(sw(e.ee32(kEeRecv)) == id);
    e.call(lf, 8, lf_packet({static_cast<u32>(id)}, "", ""), 4);
    CHECK(sw(e.ee32(kEeRecv)) == kKeUnknownModule);
    const std::string& log = e.m->iop_hle().event_log();
    CHECK(log.find("module: stop drv") != std::string::npos);
    CHECK(log.find("modload: UnloadModule(") != std::string::npos);

    // ELF_LOAD "all": every PT_LOAD with file data; e_entry back, gp 0.
    e.call(lf, 1, lf_packet({0, 0}, "cdrom0:\\GAME.ELF;1", "all"), 16, 40'000'000);
    CHECK(e.ee32(kEeRecv) == 0x00200010u);
    CHECK(e.ee32(kEeRecv + 4) == 0);
    CHECK(std::memcmp(e.ee(0x00200000u), &elf[0x1000], 0x100) == 0);
    CHECK(std::memcmp(e.ee(0x00300000u), &elf[0x1100], 0x12345) == 0);
    // p_memsz beyond p_filesz is not written (past the last SIF quadword).
    CHECK(e.ee32(0x00300000u + 0x12350u) == 0);

    // One section (".text" only).
    std::memset(e.ee(0x00200000u), 0, 0x100);
    std::memset(e.ee(0x00300000u), 0, 0x12345);
    e.call(lf, 1, lf_packet({0, 0}, "cdrom0:\\GAME.ELF;1", ".text"), 16);
    CHECK(e.ee32(kEeRecv) != 0);
    CHECK(std::memcmp(e.ee(0x00200000u), &elf[0x1000], 0x100) == 0);
    CHECK(e.ee32(0x00300000u) == 0);

    // A section-name table larger than 1 MB is refused: epc 0.
    e.call(lf, 1, lf_packet({0, 0}, "cdrom0:\\BAD.ELF;1", ".text"), 16);
    CHECK(e.ee32(kEeRecv) == 0);

    // Missing file: epc 0 (the EE's -SCE_ELOADMISS), KE_NOFILE in word 3.
    e.call(lf, 1, lf_packet({0, 0}, "cdrom0:\\NONE.ELF;1", "all"), 16);
    CHECK(e.ee32(kEeRecv) == 0);
    CHECK(sw(e.ee32(kEeRecv + 12)) == -203);
    CHECK(g_counters.total(Cat::iop_import) == 0);
}
