// IOP HLE, lane R: the SIF command layer (ps2sdk iop/system/sifcmd/src/sifcmd.c,
// iop/system/sifman/src/sifman.c; wire format common/include/sifcmd-common.h).
//
//   - sif_boot: SMCOM = kSifRecvBuf, SMFLG |= SIFINIT | CMDINIT | BOOTEND (the
//     HLE boot is instantaneous; after a RESET it runs once the reboot delay
//     elapsed), INTC line DMA unmasked, the HLE RPC servers registered.
//   - SIF1 arrival: Sif calls sif1_arrived() when a transfer with INT_O
//     completed; the packet (<= 128 bytes) is copied out of the receive buffer
//     right away (on hardware the next one cannot land before the handler
//     re-armed the channel), its psize byte cleared like sif_cmd_int_handler
//     does, and INTC line 3 (DMA: SIF1 is IOP DMA channel 10) raised. The
//     packets are dispatched from sif_interrupt(), i.e. in interrupt context.
//   - IOP -> EE: sceSifSendCmd's wire format - [payload (attr 0)] + header
//     (attr INT_O) to the EE's command buffer, as one SIF0 batch. HLE-built
//     packets come from a 32-slot ring in the HLE area (the real sifrpc's
//     rdata_table); a full SIF0 queue parks HLE sends in a backlog that a
//     timed retry drains in order.
//   - RESET (0x80000003): the reboot happens after kRebootDelay
//     (TODO(verify): no source pins the duration; the EE only polls SMFLG
//     BOOTEND) - drop every LLE module/thread/server (IopHle::reset), list the
//     IOPRP image's modules ("<image>: <name> <ver> -> HLE"), boot again.
//   - M6 library callbacks (RState::cbs): functions the real libraries call
//     from interrupt context - sceCdCallback's completion callback, the
//     sceSifSetDmaIntr / sceSifSendCmdIntr completion function (sifman's
//     SIF0 DMA interrupt), the IOP RPC client's end function, guest SIF
//     command handlers (sceSifAddCmdHandler) and the SIF1 callback - are
//     queued and run in an fkind::Callback interrupt frame (return slot
//     kIopCallback), oldest first, one after another in the same frame. A
//     queued callback is delivered at the end of the SIF interrupt that
//     queued it, or by an rkind::Callback event (kCbDelay later, then polling
//     every kCbPoll while one waits for its SIF0 batch or the IOP does not
//     take interrupts: no frame open, IEc, I_CTRL - the alarm rule).
//   - Guest SIF command handlers: sceSifSetCmdBuffer's SifCmdHandlerData_t
//     table lives in guest memory; a user command (cid bit 31 clear) with a
//     handler there gets a copy of the packet (psize bytes, kCbPkt ring, the
//     real handler copies it to its stack) and harg. System commands stay
//     HLE; a guest handler for one is recorded but never called (counted).
#include <algorithm>
#include <cstdarg>
#include <cstring>
#include <string>
#include <vector>

#include "common/counters.h"
#include "common/log.h"
#include "common/memory.h"
#include "common/savestate.h"
#include "disc/block_device.h"
#include "disc/iso9660.h"
#include "disc/romdir.h"
#include "iop/hle/iop_hle.h"
#include "iop/hle/iop_hle_kpriv.h"
#include "iop/iop_dmac.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"
#include "sif/sif.h"

namespace ps2::iop::hle {

namespace psif = ::ps2::sif;

namespace {

constexpr u32 kCidSystem = 0x80000000u;
constexpr u32 kCidChangeSaddr = 0x80000000u;
constexpr u32 kCidSetSreg = 0x80000001u;
constexpr u32 kCidInitCmd = 0x80000002u;
constexpr u32 kCidReset = 0x80000003u;
constexpr u32 kCidRpcEnd = 0x80000008u;
constexpr u32 kCidRpcBind = 0x80000009u;
constexpr u32 kCidRpcCall = 0x8000000Au;
constexpr u32 kCidRpcRdata = 0x8000000Cu;

/// Delay between a RESET packet and the reboot's SMFLG BOOTEND (EE cycles;
/// ~34 ms). TODO(verify): hardware takes longer (the IOPRP modules load from
/// disc); nothing the EE does depends on the exact value.
constexpr u64 kRebootDelay = 10'000'000;
/// Backlog retry period (EE cycles).
constexpr u64 kRetryDelay = 2048;
/// M6: first delivery attempt of a queued callback after it was queued, and
/// the poll period while one waits (EE cycles). TODO(verify): the HLE drive
/// and SIF complete instantly; these only keep the callback after the call
/// that queued it returned.
constexpr u64 kCbDelay = 2048;
constexpr u64 kCbPoll = 2048;

u32 le32(const u8* p) { return static_cast<u32>(p[0]) | (static_cast<u32>(p[1]) << 8) | (static_cast<u32>(p[2]) << 16) | (static_cast<u32>(p[3]) << 24); }

/// The IOPRP module names that exist as HLE libraries (DECISIONS.md #41c:
/// every IOPRP270 module stays HLE).
bool is_hle_module_name(const std::string& n) {
    static const char* const kNames[] = {"LOADCORE", "SIFCMD",  "SIFMAN",  "THREADMAN", "IOMAN",   "IOMANX",
                                         "MODLOAD",  "FILEIO",  "CDVDMAN", "CDVDFSV",   "LOADFILE", "TIMEMANI",
                                         "TIMRMAN",  "ROMDRV",  "EESYNC",  "SYSCLIB",   "STDIO",   "SYSMEM",
                                         "INTRMAN",  "DMACMAN", "HEAPLIB", "SECRMAN",   "VBLANK"};
    for (const char* k : kNames)
        if (n == k) return true;
    return false;
}

/// "%x.%02x" of an iopmod version from an IRX image, or "?" if it has none.
std::string irx_version(std::span<const u8> img) {
    if (img.size() < 0x34 || img[0] != 0x7F || img[1] != 'E' || img[2] != 'L' || img[3] != 'F') return "?";
    const u32 phoff = le32(&img[0x1C]);
    const u32 phnum = static_cast<u32>(img[0x2C]) | (static_cast<u32>(img[0x2D]) << 8);
    if (phnum == 0 || phoff > img.size() || img.size() - phoff < 32) return "?";
    if (le32(&img[phoff]) != 0x70000080u) return "?";
    const u32 off = le32(&img[phoff + 4]);
    if (off > img.size() || img.size() - off < 26) return "?";
    const u32 v = static_cast<u32>(img[off + 24]) | (static_cast<u32>(img[off + 25]) << 8);
    char buf[16];
    std::snprintf(buf, sizeof buf, "%x.%02x", v >> 8, v & 0xFFu);
    return buf;
}

/// The iopmod version word (0xMMmm) of an IRX image, 0 if it has none.
u32 irx_version_word(std::span<const u8> img) {
    if (img.size() < 0x34 || img[0] != 0x7F || img[1] != 'E' || img[2] != 'L' || img[3] != 'F') return 0;
    const u32 phoff = le32(&img[0x1C]);
    const u32 phnum = static_cast<u32>(img[0x2C]) | (static_cast<u32>(img[0x2D]) << 8);
    if (phnum == 0 || phoff > img.size() || img.size() - phoff < 32) return 0;
    if (le32(&img[phoff]) != 0x70000080u) return 0;
    const u32 off = le32(&img[phoff + 4]);
    if (off > img.size() || img.size() - off < 26) return 0;
    return static_cast<u32>(img[off + 24]) | (static_cast<u32>(img[off + 25]) << 8);
}

/// Whole file `e` of the attached disc (host bytes), bounded by `limit`.
bool read_disc_file(const disc::Iso9660& iso, const disc::DirEntry& e, u32 limit, std::vector<u8>& out) {
    disc::BlockDevice* dev = iso.device();
    if (!dev) return false;
    const u32 n = std::min(e.size, limit);
    out.assign(n, 0);
    u8 sec[2048];
    for (u32 done = 0; done < n;) {
        const u32 lba = e.lba + done / 2048;
        if (!dev->read_sector(lba, sec)) return false;
        const u32 chunk = std::min<u32>(2048, n - done);
        std::memcpy(out.data() + done, sec, chunk);
        done += chunk;
    }
    return true;
}

bool rstate_valid(const RState& r) {
    if (r.in_head >= rcfg::kInQueue || r.in_count > rcfg::kInQueue) return false;
    if (r.send_next >= rlay::kSendSlots || r.reply_next >= rlay::kReplySlots) return false;
    if (r.bl_head >= rcfg::kBacklog || r.bl_count > rcfg::kBacklog) return false;
    for (const RSend& s : r.backlog)
        if (s.n > 2 || s.job > rcfg::kJobs) return false;
    for (const RInPkt& p : r.in)
        if (p.size > sizeof p.bytes) return false;
    if (r.nsid_logged > rcfg::kSidLog) return false;
    for (const RServer& s : r.servers)
        if (s.npending > rcfg::kPending) return false;
    for (const RJob& j : r.jobs)
        if (j.used && (j.kind > jkind::CdStRead || j.server >= rcfg::kServers)) return false;
    if (r.fio_next > 1) return false;
    if (std::memchr(r.reboot_arg, 0, sizeof r.reboot_arg) == nullptr) return false;
    for (const RDriver& d : r.drivers)
        if (std::memchr(d.name, 0, sizeof d.name) == nullptr) return false;
    for (const RCallback& c : r.cbs)
        if (c.kind > cbkind::Sif1) return false;
    if (r.cb_pkt_next >= rlay::kCbPktSlots) return false;
    return true;
}

}  // namespace

// --- rint: shared helpers ---------------------------------------------------------------

u64 rint::now(const IopHle& h) {
    u64 t = h.sched_ ? static_cast<u64>(h.sched_->now()) : 0;
    if (h.core_) t = std::max<u64>(t, static_cast<u64>(h.core_->s.cycles));
    return t;
}

u32 rint::ring_slot(IopHle& h) {
    const u32 a = rlay::kSendRing + (h.r.send_next % rlay::kSendSlots) * 0x80u;
    h.r.send_next = (h.r.send_next + 1) % rlay::kSendSlots;
    return a;
}

u32 rint::reply_slot(IopHle& h) {
    const u32 a = rlay::kReplyRing + (h.r.reply_next % rlay::kReplySlots) * rlay::kReplyCap;
    h.r.reply_next = (h.r.reply_next + 1) % rlay::kReplySlots;
    std::span<u8> sp = h.ram_span(a, rlay::kReplyCap);
    if (!sp.empty()) std::memset(sp.data(), 0, sp.size());
    return a;
}

namespace {

s32 submit(IopHle& h, const RSend& s, bool may_backlog) {
    if (h.r.bl_count == 0) {
        psif::Transfer t[2]{};
        for (u32 i = 0; i < s.n; ++i) {
            t[i].src = s.src[i];
            t[i].dest = s.dest[i];
            t[i].bytes = s.size[i];
            t[i].attr = s.attr[i];
        }
        const s32 id = h.sif_->iop_set_dma(t, s.n);
        if (id > 0) {
            if (s.job && s.job <= rcfg::kJobs) h.r.jobs[s.job - 1].dma_id = static_cast<u32>(id);
            return id;
        }
    }
    if (!may_backlog) return 0;
    if (h.r.bl_count >= rcfg::kBacklog) {
        LOG_ONCE(sif, "SIF0 backlog full: an HLE send was dropped");
        STUB("iop.sif", "SIF0 backlog overflow (send dropped)");
        return 0;
    }
    RSend& slot = h.r.backlog[(h.r.bl_head + h.r.bl_count) % rcfg::kBacklog];
    std::memcpy(&slot, &s, sizeof slot);
    ++h.r.bl_count;
    if (!h.r.retry_armed) {
        h.r.retry_armed = 1;
        h.schedule_timed(rkind::SendRetry, 0, static_cast<Cycles>(rint::now(h) + kRetryDelay));
    }
    return 1;
}

void flush_backlog(IopHle& h) {
    while (h.r.bl_count) {
        const RSend& s = h.r.backlog[h.r.bl_head];
        psif::Transfer t[2]{};
        for (u32 i = 0; i < s.n; ++i) {
            t[i].src = s.src[i];
            t[i].dest = s.dest[i];
            t[i].bytes = s.size[i];
            t[i].attr = s.attr[i];
        }
        const s32 id = h.sif_->iop_set_dma(t, s.n);
        if (id <= 0) break;
        if (s.job && s.job <= rcfg::kJobs) h.r.jobs[s.job - 1].dma_id = static_cast<u32>(id);
        std::memset(&h.r.backlog[h.r.bl_head], 0, sizeof(RSend));
        h.r.bl_head = (h.r.bl_head + 1) % rcfg::kBacklog;
        --h.r.bl_count;
    }
    if (h.r.bl_count) {
        h.r.retry_armed = 1;
        h.schedule_timed(rkind::SendRetry, 0, static_cast<Cycles>(rint::now(h) + kRetryDelay));
    }
}

}  // namespace

s32 rint::send_cmd(IopHle& h, u32 cid, u32 pkt, u32 psize, u32 src, u32 dest, u32 size, bool may_backlog) {
    if (!h.sif_) return 0;
    if (psize < 16 || psize > 0x70) return 0;  // ps2sdk: (packet_size - 16) >= 0x61 -> 0
    if (h.r.ee_cmd_buf == 0) {
        LOG_ONCE(sif, "IOP->EE command 0x%08x before the EE sent its buffer (INIT_CMD): dropped", cid);
        STUB("iop.sif", "send before INIT_CMD (dropped)");
        return 0;
    }
    size &= 0x00FFFFFFu;
    h.wr32(pkt, (psize & 0xFFu) | (size << 8));
    h.wr32(pkt + 4, size ? dest : 0);
    h.wr32(pkt + 8, cid);
    RSend s{};
    if (size) {
        s.src[0] = src;
        s.dest[0] = dest;
        s.size[0] = size;
        s.attr[0] = 0;
        s.n = 1;
    }
    s.src[s.n] = pkt;
    s.dest[s.n] = h.r.ee_cmd_buf;
    s.size[s.n] = psize;
    s.attr[s.n] = psif::kAttrIntO;
    ++s.n;
    LOG(sif, "IOP->EE cmd %08x psize %u payload %08x->%08x (%u)", cid, psize, src, dest, size);
    return submit(h, s, may_backlog);
}

s32 rint::dma_to_ee(IopHle& h, u32 src, u32 dest, u32 size, u32 job) {
    if (!h.sif_ || size == 0) return 0;
    RSend s{};
    s.job = job;
    s.src[0] = src;
    s.dest[0] = dest;
    s.size[0] = size;
    s.n = 1;
    return submit(h, s, true);
}

s32 rint::dma_to_ee2(IopHle& h, u32 src0, u32 dest0, u32 size0, u32 src1, u32 dest1, u32 size1) {
    if (!h.sif_) return 0;
    RSend s{};
    if (size0) {
        s.src[0] = src0;
        s.dest[0] = dest0;
        s.size[0] = size0;
        s.n = 1;
    }
    s.src[s.n] = src1;
    s.dest[s.n] = dest1;
    s.size[s.n] = size1;
    ++s.n;
    return submit(h, s, true);
}

void rint::release_waiters(IopHle& h, u8 kind, u32 key, s32 result) {
    for (RWaiter& w : h.r.waiters) {
        if (w.kind != kind) continue;
        if (kind == wkind::OtherData && w.key != key) continue;
        const u32 th = w.thread;
        std::memset(&w, 0, sizeof w);
        h.thread_release(th, result, true);
    }
}

bool rint::add_waiter(IopHle& h, u8 kind, u32 key, Site site) {
    for (RWaiter& w : h.r.waiters) {
        if (w.kind != wkind::None) continue;
        w.kind = kind;
        w.thread = h.current_thread();
        w.key = key;
        h.thread_block(wait::Rpc, key, site);
        return true;
    }
    LOG_ONCE(sif, "IOP RPC waiter table full");
    STUB("iop.sif", "waiter table full (call returns immediately)");
    return false;
}

// --- M6: library callbacks -------------------------------------------------------------------

namespace {

void cb_arm(IopHle& h, u64 delay) {
    if (h.r.cb_armed) return;
    h.r.cb_armed = 1;
    h.schedule_timed(rkind::Callback, 0, static_cast<Cycles>(rint::now(h) + delay));
}

bool cb_pending(const IopHle& h) {
    for (const RCallback& c : h.r.cbs)
        if (c.kind != cbkind::None) return true;
    return false;
}

bool cb_ready(const IopHle& h, const RCallback& c) {
    if (c.kind == cbkind::None) return false;
    if (c.kind != cbkind::DmaIntr) return true;
    // sifman calls it from the SIF0 DMA interrupt: once the batch has moved.
    return h.sif_ && h.sif_->iop_dma_stat(c.dma_id) < 0;
}

/// The oldest ready callback (queue order), or -1.
int cb_next(const IopHle& h) {
    int best = -1;
    for (unsigned i = 0; i < rcfg::kCallbacks; ++i) {
        const RCallback& c = h.r.cbs[i];
        if (!cb_ready(h, c)) continue;
        if (best < 0 || static_cast<s32>(c.seq - h.r.cbs[best].seq) < 0) best = static_cast<int>(i);
    }
    return best;
}

/// Enter the next ready callback inside the open Callback frame.
bool cb_enter_next(IopHle& h, Site site) {
    const int i = cb_next(h);
    if (i < 0) return false;
    RCallback c;
    std::memcpy(&c, &h.r.cbs[i], sizeof c);
    std::memset(&h.r.cbs[i], 0, sizeof(RCallback));
    LOG(iop_kernel, "callback (kind %u) %08x(%08x, %08x)", c.kind, c.fn, c.a0, c.a1);
    kint::frame_call(h, c.fn, c.a0, c.a1, slot::kIopCallback, site);
    return true;
}

/// The IOP takes an interrupt now (the alarm rule: no frame open, IEc, I_CTRL).
bool takes_interrupts(const IopHle& h) {
    if (!h.core_ || h.core_->s.halted || !h.intc_) return false;
    const IopState& s = h.core_->s;
    return !kint::in_intr(h) && (s.cop0[cop0::STATUS] & cop0::status::IEC) != 0 && h.intc_->ctrl() != 0;
}

}  // namespace

bool rint::cb_queue(IopHle& h, u8 kind, u32 fn, u32 a0, u32 a1, s32 dma_id) {
    if ((fn & ~3u) == 0) return false;
    for (RCallback& c : h.r.cbs) {
        if (c.kind != cbkind::None) continue;
        std::memset(&c, 0, sizeof c);
        c.kind = kind;
        c.seq = ++h.r.cb_seq;
        c.fn = fn;
        c.a0 = a0;
        c.a1 = a1;
        c.dma_id = dma_id;
        cb_arm(h, kCbDelay);
        return true;
    }
    LOG_ONCE(iop_kernel, "IOP library callback table full: callback %08x dropped", fn);
    STUB("iop.sif", "library callback table full (callback dropped)");
    return false;
}

bool rint::cb_deliver(IopHle& h, Site site) {
    const int i = takes_interrupts(h) ? cb_next(h) : -1;
    if (i < 0) {
        if (cb_pending(h)) cb_arm(h, kCbPoll);
        return false;
    }
    h.core_->commit_load();
    h.k.site_now = static_cast<u8>(site);
    if (!kint::push_frame(h, fkind::Callback, site)) return false;
    return cb_enter_next(h, site);
}

bool rint::cb_returned(IopHle& h, Site site) {
    if (cb_enter_next(h, site)) return true;
    kint::pop_frame(h, site);
    if (cb_pending(h)) cb_arm(h, kCbPoll);
    return true;
}

// --- boot / reset / serialize -----------------------------------------------------------------

void IopHle::reset_r() { std::memset(static_cast<void*>(&r), 0, sizeof r); }

void IopHle::serialize_r(Stream& st) {
    st.bytes(&r, sizeof r);
    if (st.loading() && !rstate_valid(r)) st.fail("IOPK: lane R state out of range");
}

void IopHle::sif_boot() {
    if (!sif_) return;
    sif_->iop_write_reg(psif::SUBADDR, kSifRecvBuf);
    sif_->iop_write_reg(psif::SMFLAG, psif::kStatSifInit | psif::kStatCmdInit | psif::kStatBootEnd);
    // sifcmd's EnableIntr(IOP_IRQ_DMA_SIF1): the HLE delivers SIF1 packets on
    // INTC line DMA.
    if (intc_) intc_->set_mask(intc_->mask() | (1u << intc::DMA));
    rint::rpc_boot(*this);
    r.booted = 1;
    LOG(sif, "SIF boot: SMCOM %08x, SMFLG %08x", sif_->smcom(), sif_->smflg());
}

// --- SIF1 arrival --------------------------------------------------------------------------------

void IopHle::sif1_arrived(const psif::Transfer& t) {
    if (!mem_) return;
    const u32 off = t.dest & (IopMemory::kRamSize - 1u);
    const u32 n = std::min<u32>(t.bytes, 128u);
    if (n < 16 || off > IopMemory::kRamSize - n) {
        LOG_ONCE(sif, "SIF1 INT_O transfer too small / out of range (dest %08x bytes %u): ignored", t.dest, t.bytes);
        STUB("iop.sif", "malformed SIF1 command transfer");
        return;
    }
    if (r.in_count >= rcfg::kInQueue) {
        LOG_ONCE(sif, "SIF1 command queue full: packet dropped");
        STUB("iop.sif", "SIF1 command queue overflow (dropped)");
        return;
    }
    RInPkt& p = r.in[(r.in_head + r.in_count) % rcfg::kInQueue];
    std::memset(&p, 0, sizeof p);
    std::memcpy(p.bytes, mem_->ram + off, n);
    p.size = n;
    ++r.in_count;
    mem_->ram[off] = 0;  // sif_cmd_int_handler: *(u8 *)pktbuf = 0
    if (intc_) {
        intc_->set_mask(intc_->mask() | (1u << intc::DMA));
        intc_->raise(intc::DMA);
    }
    if (core_) core_->s.irq_recheck = true;
}

namespace {

void handle_packet(IopHle& h, const RInPkt& p, Site site) {
    const u8* b = p.bytes;
    const u32 psize = b[0];
    const u32 cid = le32(b + 8);
    const u32 opt = le32(b + 12);
    if (psize < 16 || psize > p.size) {
        LOG_ONCE(sif, "SIF1 packet with psize %u (captured %u): dropped", psize, p.size);
        STUB("iop.sif", "SIF1 packet with a bad psize");
        return;
    }
    switch (cid) {
        case kCidChangeSaddr:
            h.r.ee_cmd_buf = le32(b + 16);
            LOG(sif, "CHANGE_SADDR: EE command buffer %08x", h.r.ee_cmd_buf);
            return;
        case kCidSetSreg: {
            const u32 idx = le32(b + 16), val = le32(b + 20);
            if (idx < 32) {
                h.r.sregs[idx] = val;
            } else {
                STUB("iop.sif", "SET_SREG index out of range");
            }
            return;
        }
        case kCidInitCmd:
            if (opt == 0) {
                h.r.ee_cmd_buf = le32(b + 16);
                h.r.cmd_init = 1;
                // sif_sys_cmd_handler_init_from_ee: sceSifSetMSFlag(CMDINIT)
                // (an IOP write clears MSFLG bits).
                h.sif_->iop_write_reg(psif::MSFLAG, psif::kStatCmdInit);
                rint::release_waiters(h, wkind::InitCmd, 0, 0);
                LOG(sif, "INIT_CMD: EE command buffer %08x", h.r.ee_cmd_buf);
                if (!h.r.sreg_sent) {
                    // The IOP's sceSifInitRpc: SET_SREG {SIF_SREG_RPCINIT, 1}
                    // (TODO(verify) the 24-byte layout {hdr, index, value}).
                    const u32 pkt = rint::ring_slot(h);
                    h.wr32(pkt + 16, 0);
                    h.wr32(pkt + 20, 1);
                    rint::send_cmd(h, kCidSetSreg, pkt, 24, 0, 0, 0, true);
                    h.r.sreg_sent = 1;
                }
            } else {
                h.r.rpc_init = 1;
                rint::release_waiters(h, wkind::InitRpc, 0, 0);
                LOG(sif, "INIT_CMD opt %u: RPC init", opt);
            }
            return;
        case kCidReset: {
            const u32 arglen = std::min<u32>(le32(b + 16), 79u);
            const u32 room = p.size > 0x18 ? p.size - 0x18 : 0;
            const u32 n = std::min(arglen, room);
            std::memset(h.r.reboot_arg, 0, sizeof h.r.reboot_arg);
            std::memcpy(h.r.reboot_arg, b + 0x18, n);
            h.r.reboot_arg[n] = 0;
            h.r.reboot_pending = 1;
            h.note_event("sif reset: \"%s\" (mode %d) -> IOP reboot", h.r.reboot_arg, static_cast<s32>(le32(b + 20)));
            h.schedule_timed(rkind::Reboot, 0, static_cast<Cycles>(rint::now(h) + kRebootDelay));
            return;
        }
        case kCidRpcEnd:
        case kCidRpcBind:
        case kCidRpcCall:
        case kCidRpcRdata:
            rint::rpc_packet(h, cid, b, p.size, site);
            return;
        default:
            break;
    }
    // M6: a user command with a guest handler (sceSifSetCmdBuffer's table):
    // handler(packet copy, harg) in interrupt context.
    if (!(cid & kCidSystem) && cid < h.r.usr_cmd_n && h.r.usr_cmd_buf) {
        const u32 e = h.r.usr_cmd_buf + cid * 8u;
        const u32 fn = h.rd32(e), harg = h.rd32(e + 4);
        if (fn) {
            const u32 copy = rlay::kCbPkt + (h.r.cb_pkt_next % rlay::kCbPktSlots) * 0x80u;
            h.r.cb_pkt_next = (h.r.cb_pkt_next + 1) % rlay::kCbPktSlots;
            std::span<u8> sp = h.ram_span(copy, 0x80);
            std::memset(sp.data(), 0, sp.size());
            // ps2sdk sif_cmd_int_handler copies (psize + 3) / 4 words, the
            // size byte already cleared.
            std::memcpy(sp.data(), b, (psize + 3u) & ~3u);
            sp[0] = 0;
            LOG(sif, "SIF1 user command %08x -> guest handler %08x (harg %08x)", cid, fn, harg);
            rint::cb_queue(h, cbkind::SifCmd, fn, copy, harg);
            return;
        }
    }
    // User commands and unknown system commands without a handler.
    LOG(sif, "SIF1 command %08x without a handler: ignored (psize %u, opt %08x, %08x %08x %08x %08x)", cid, psize,
        opt, le32(b + 16), le32(b + 20), le32(b + 24), le32(b + 28));
    if (cid & kCidSystem)
        STUB("iop.sif", "system command without a handler");
    else
        STUB("iop.sif", "user command without a handler");
}

/// The RPC version word a Sony LOADFILE / FILEIO module answers to fno 0xFF:
/// the module's only NUL-terminated run of exactly four ASCII digits (the
/// IOPRP234/250/270 modules of Disgaea, FFX and Kingdom Hearts each hold one:
/// "2340", "2500", "2700" - the SDK release the image belongs to). EE
/// libraries compare it with the release they were built for (Kingdom
/// Hearts' libloadfile rejects anything but "2500"), so it has to come from
/// the game's own image. ps2sdk's reimplementation answers its own "3100"
/// (iop/system/loadfile loadfile_get_version). 0 if not found.
u32 rpc_version_word(std::span<const u8> body) {
    auto digit = [](u8 c) { return c >= '0' && c <= '9'; };
    for (size_t i = 0; i + 5 <= body.size(); ++i) {
        if (i > 0 && digit(body[i - 1])) continue;
        if (!digit(body[i]) || !digit(body[i + 1]) || !digit(body[i + 2]) || !digit(body[i + 3]) || body[i + 4] != 0)
            continue;
        return static_cast<u32>(body[i]) | (static_cast<u32>(body[i + 1]) << 8) | (static_cast<u32>(body[i + 2]) << 16) |
               (static_cast<u32>(body[i + 3]) << 24);
    }
    return 0;
}

/// "rom0:UDNL <image>": list the replacement image's modules. Every one stays
/// HLE (DECISIONS.md #41c).
void list_ioprp(IopHle& h, const std::string& path) {
    const disc::Iso9660* iso = h.disc();
    if (!iso) {
        h.note_event("reboot image %s: no disc attached", path.c_str());
        return;
    }
    const disc::DirEntry* e = iso->find(path);
    if (!e || e->is_dir) {
        h.note_event("reboot image %s: not found on the disc", path.c_str());
        return;
    }
    std::vector<u8> img;
    if (!read_disc_file(*iso, *e, 16u << 20, img)) {
        h.note_event("reboot image %s: unreadable", path.c_str());
        return;
    }
    std::vector<disc::RomDirEntry> dir;
    std::string err;
    if (!disc::parse_romdir(img, dir, &err)) {
        h.note_event("reboot image %s: bad ROMDIR (%s)", path.c_str(), err.c_str());
        return;
    }
    // Label: the file name without directories, extension or ";1".
    std::string label = e->path;
    const size_t slash = label.find_last_of("\\/");
    if (slash != std::string::npos) label.erase(0, slash + 1);
    const size_t dot = label.find('.');
    if (dot != std::string::npos) label.erase(dot);
    // Versions come from this image only (not a previous reboot's).
    h.r.lf_version = h.r.fio_version = 0;
    for (const disc::RomDirEntry& d : dir) {
        if (d.name.empty() || d.name == "RESET" || d.name == "ROMDIR" || d.name == "EXTINFO") continue;
        std::span<const u8> body;
        if (d.offset <= img.size() && d.size <= img.size() - d.offset)
            body = std::span<const u8>(img.data() + d.offset, d.size);
        const std::string ver = irx_version(body);
        // M6: the EE libcdvd checks cdvdfsv's init reply against the
        // release it was built for (Star Wars Battlefront needs major >= 2
        // after its DNAS280 reboot), so answer with the image's own modules.
        if (d.name == "CDVDFSV") h.r.cdvdfsv_ver = irx_version_word(body);
        if (d.name == "CDVDMAN") h.r.cdvdman_ver = irx_version_word(body);
        if (d.name == "LOADFILE" || d.name == "FILEIO") {
            const u32 v = rpc_version_word(body);
            if (v) {
                (d.name == "LOADFILE" ? h.r.lf_version : h.r.fio_version) = v;
                const char txt[5] = {static_cast<char>(v), static_cast<char>(v >> 8), static_cast<char>(v >> 16),
                                     static_cast<char>(v >> 24), 0};
                h.note_event("%s: %s RPC version \"%s\"", label.c_str(), d.name.c_str(), txt);
            }
        }
        if (is_hle_module_name(d.name)) {
            h.note_event("%s: %s %s -> HLE", label.c_str(), d.name.c_str(), ver.c_str());
        } else {
            h.note_event("%s: %s %s -> HLE (no HLE module of that name: not loaded)", label.c_str(), d.name.c_str(),
                         ver.c_str());
            STUB("iop.sif", "IOPRP module without an HLE counterpart");
        }
    }
    // An image whose LOADFILE carries no version string (DNAS280) answers
    // with its FILEIO's, and vice versa: both belong to the same SDK release
    // (TODO(verify)).
    if (!h.r.lf_version && h.r.fio_version) h.r.lf_version = h.r.fio_version;
    if (!h.r.fio_version && h.r.lf_version) h.r.fio_version = h.r.lf_version;
}

void do_reboot(IopHle& h) {
    const std::string arg(h.r.reboot_arg);
    // The IOP's DMAC is reset with it: SIF0 transfers still queued (the EE
    // stopped ch5 before sending RESET) are dropped.
    psif::Transfer t;
    while (h.sif_ && h.sif_->sif0_front(t)) h.sif_->sif0_pop();
    const std::string log = h.event_log_;
    const std::string out = h.stdout_;
    const disc::Iso9660* disc = h.disc();
    const u32 sectors = h.r.cd_sectors, opens = h.r.fio_opens, binds = h.r.binds;
    const u32 lf_version = h.r.lf_version, fio_version = h.r.fio_version;
    const u32 cdvdfsv_ver = h.r.cdvdfsv_ver, cdvdman_ver = h.r.cdvdman_ver;
    h.reset();  // K: threads, modules, memory, libraries; R: reset_r()
    h.set_disc(disc);
    h.event_log_ = log;
    h.stdout_ = out;
    // The run-summary counters span reboots.
    h.r.cd_sectors = sectors;
    h.r.fio_opens = opens;
    h.r.binds = binds;
    h.r.lf_version = lf_version;
    h.r.fio_version = fio_version;
    h.r.cdvdfsv_ver = cdvdfsv_ver;
    h.r.cdvdman_ver = cdvdman_ver;
    h.note_event("IOP reboot \"%s\"", arg.c_str());
    const std::string udnl = "rom0:UDNL ";
    if (arg.compare(0, udnl.size(), udnl) == 0) {
        std::string path = arg.substr(udnl.size());
        while (!path.empty() && (path.back() == ' ' || path.back() == '\n')) path.pop_back();
        while (!path.empty() && path.front() == ' ') path.erase(0, 1);
        list_ioprp(h, path);
    }
    h.boot();
    if (!h.r.booted) h.sif_boot();
}

}  // namespace

bool IopHle::sif_interrupt(Site site) {
    if (r.in_count == 0) return false;
    while (r.in_count) {
        RInPkt p;
        std::memcpy(&p, &r.in[r.in_head], sizeof p);
        std::memset(&r.in[r.in_head], 0, sizeof(RInPkt));
        r.in_head = (r.in_head + 1) % rcfg::kInQueue;
        --r.in_count;
        // sif_cmd_int_handler calls the SIF1 callback first, per packet.
        if (r.sif1_cb) rint::cb_queue(*this, cbkind::Sif1, r.sif1_cb, r.sif1_cb_arg, 0);
        handle_packet(*this, p, site);
    }
    // Leave the line up if an IOP DMAC channel flag also drives it.
    const bool dmac_flag = dmac_ && (dmac_->read(dma::DICR, 4) >> 31) != 0;
    if (intc_ && !dmac_flag) intc_->ack(intc::DMA);
    // Callbacks the packets queued run now, still in interrupt context (the
    // frame's pop dispatches); otherwise threads released by the packets
    // (i-variant semantics) are dispatched now, like the end of an interrupt
    // frame (this runs outside K's frames).
    if (!rint::cb_deliver(*this, site) && k.dispatch_pending) reschedule(site);
    return true;
}

void IopHle::r_timed(u32 kind, u32 index) {
    switch (kind) {
        case rkind::Reboot:
            if (r.reboot_pending) do_reboot(*this);
            return;
        case rkind::Job:
            rint::job_step(*this, index);
            return;
        case rkind::SendRetry:
            r.retry_armed = 0;
            flush_backlog(*this);
            return;
        case rkind::Callback:
            r.cb_armed = 0;
            rint::cb_deliver(*this, Site::BetweenInstructions);
            return;
        default:
            LOG_ONCE(iop_kernel, "r_timed: unknown kind %x", kind);
            return;
    }
}

// --- sifman / sifcmd exports (LLE modules) ---------------------------------------------------------

bool IopHle::call_sif(Lib lib, u16 ord, Site site) {
    if (lib == Lib::sifcmd) {
        switch (ord) {
            case ord::sifcmd::sceSifInitCmd:
                // SMFLG CMDINIT, then wait for the EE's INIT_CMD opt 0.
                sif_->iop_write_reg(psif::SMFLAG, psif::kStatCmdInit);
                ret(0);
                if (!r.cmd_init) rint::add_waiter(*this, wkind::InitCmd, 0, site);
                return true;
            case ord::sifcmd::sceSifGetSreg: {
                const u32 i = arg(0);
                ret(static_cast<s32>(i < 32 ? r.sregs[i] : 0));
                return true;
            }
            case ord::sifcmd::sceSifSetSreg: {
                const u32 i = arg(0);
                if (i < 32) r.sregs[i] = arg(1);
                ret(0);
                return true;
            }
            case ord::sifcmd::sceSifSetCmdBuffer:
                // (SifCmdHandlerData_t *db, int size): user command handlers.
                r.usr_cmd_buf = arg(0);
                r.usr_cmd_n = arg(1);
                LOG(sif, "sceSifSetCmdBuffer(%08x, %u)", r.usr_cmd_buf, r.usr_cmd_n);
                ret(0);
                return true;
            case ord::sifcmd::sceSifSetSysCmdBuffer:
                r.sys_cmd_buf = arg(0);
                r.sys_cmd_n = arg(1);
                STUB("iop.sif", "guest system command table (system commands stay HLE)");
                ret(0);
                return true;
            case ord::sifcmd::sceSifAddCmdHandler:
            case ord::sifcmd::sceSifRemoveCmdHandler: {
                // (cid, handler, harg) / (cid)
                const u32 cid = arg(0);
                const bool add = ord == ord::sifcmd::sceSifAddCmdHandler;
                LOG(sif, "%s(%08x, %08x, %08x)", add ? "sceSifAddCmdHandler" : "sceSifRemoveCmdHandler", cid,
                    add ? arg(1) : 0u, add ? arg(2) : 0u);
                if (cid & kCidSystem) {
                    STUB("iop.sif", "guest handler for a system command (recorded, not called)");
                } else if (!r.usr_cmd_buf) {
                    STUB("iop.sif", "sceSifAddCmdHandler before sceSifSetCmdBuffer (ignored)");
                } else {
                    // ps2sdk does not bound cid: the table is the module's own.
                    if (cid >= r.usr_cmd_n) STUB("iop.sif", "user command handler beyond the table size");
                    wr32(r.usr_cmd_buf + cid * 8u, add ? arg(1) : 0u);
                    if (add) wr32(r.usr_cmd_buf + cid * 8u + 4u, arg(2));
                }
                ret(0);
                return true;
            }
            case ord::sifcmd::sceSifSendCmdIntr:
            case ord::sifcmd::isceSifSendCmdIntr: {
                // (cid, packet, packet_size, src, dest, size, completion_cb, userdata)
                const s32 size = static_cast<s32>(arg(5));
                const s32 id = rint::send_cmd(*this, arg(0), arg(1), arg(2), arg(3), arg(4),
                                              size > 0 ? static_cast<u32>(size) : 0, false);
                if (id > 0 && arg(6)) rint::cb_queue(*this, cbkind::DmaIntr, arg(6), arg(7), 0, id);
                ret(id);
                return true;
            }
            case ord::sifcmd::sceSifSetSif1CB:
                r.sif1_cb = arg(0);
                r.sif1_cb_arg = arg(1);
                ret(0);
                return true;
            case ord::sifcmd::sceSifClearSif1CB:
                r.sif1_cb = r.sif1_cb_arg = 0;
                ret(0);
                return true;
            case ord::sifcmd::sceSifSendCmd:
            case ord::sifcmd::isceSifSendCmd: {
                // (cid, packet, packet_size, src_extra, dest_extra, size_extra)
                const u32 cid = arg(0), pkt = arg(1), psize = arg(2);
                const u32 src = arg(3), dest = arg(4);
                const s32 size = static_cast<s32>(arg(5));
                const s32 id = rint::send_cmd(*this, cid, pkt, psize, src, dest, size > 0 ? static_cast<u32>(size) : 0,
                                              false);
                ret(id);
                return true;
            }
            default:
                if (rint::call_rpc_client(*this, ord, site)) return true;
                return rint::call_sifrpc(*this, ord, site);
        }
    }
    if (lib != Lib::sifman) return false;
    switch (ord) {
        case ord::sifman::sceSifDma2Init:  // SIF2 is not used by any HLE path
        case ord::sifman::sceSifInit:      // the HLE boot initialized SIF
        case ord::sifman::sceSifSetDChain: // SIF1 receive is always armed in the HLE
            ret(0);
            return true;
        case ord::sifman::sceSifCheckInit:
            ret(1);
            return true;
        case ord::sifman::sceSifSetDma:
        case ord::sifman::sceSifSetDmaIntr: {
            // (SifDmaTransfer_t *list {src, dest, size, attr}, count
            //  [, completion_cb, userdata])
            const u32 list = arg(0);
            const s32 n = static_cast<s32>(arg(1));
            if (n <= 0 || n > static_cast<s32>(psif::kQueueDepth)) {
                ret(0);
                return true;
            }
            psif::Transfer t[psif::kQueueDepth]{};
            for (s32 i = 0; i < n; ++i) {
                const u32 e = list + static_cast<u32>(i) * 16u;
                t[i].src = rd32(e);
                t[i].dest = rd32(e + 4);
                t[i].bytes = rd32(e + 8);
                t[i].attr = rd32(e + 12);
            }
            const s32 id = r.bl_count ? 0 : sif_->iop_set_dma(t, static_cast<unsigned>(n));
            // M6: sifman calls completion_cb(userdata) from its SIF0 DMA
            // interrupt once this batch moved.
            if (id > 0 && ord == ord::sifman::sceSifSetDmaIntr && arg(2))
                rint::cb_queue(*this, cbkind::DmaIntr, arg(2), arg(3), 0, id);
            ret(id);
            return true;
        }
        case ord::sifman::sceSifDmaStat:
            ret(sif_->iop_dma_stat(static_cast<s32>(arg(0))));
            return true;
        case ord::sifman::sceSifGetMSFlag:
            ret(static_cast<s32>(sif_->msflg()));
            return true;
        case ord::sifman::sceSifSetMSFlag:
            sif_->iop_write_reg(psif::MSFLAG, arg(0));
            ret(static_cast<s32>(sif_->msflg()));
            return true;
        case ord::sifman::sceSifGetSMFlag:
            ret(static_cast<s32>(sif_->smflg()));
            return true;
        case ord::sifman::sceSifSetSMFlag:
            sif_->iop_write_reg(psif::SMFLAG, arg(0));
            ret(static_cast<s32>(sif_->smflg()));
            return true;
        case ord::sifman::sceSifGetMainAddr:
            ret(static_cast<s32>(sif_->mscom()));
            return true;
        case ord::sifman::sceSifGetSubAddr:
            ret(static_cast<s32>(sif_->smcom()));
            return true;
        case ord::sifman::sceSifSetSubAddr:
            sif_->iop_write_reg(psif::SUBADDR, arg(0));
            ret(static_cast<s32>(sif_->smcom()));
            return true;
        default:
            return false;
    }
}

}  // namespace ps2::iop::hle
