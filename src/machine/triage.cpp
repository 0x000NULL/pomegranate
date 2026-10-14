#include "machine/triage.h"

#include <algorithm>
#include <cinttypes>
#include <cstdarg>
#include <cstring>
#include <vector>

#include "common/triage.h"
#include "ee/ee_regs.h"
#include "iop/hle/iop_hle.h"
#include "iop/iop_regs.h"
#include "machine/machine.h"

namespace ps2 {

namespace {

/// Frames the idle verdict looks back over, and the parked share that counts
/// as "idle" (PS2EMU_PROMPT_PHASE2.md §1: both CPUs idle = lost wakeup).
constexpr u64 kVerdictFrames = 60;
constexpr double kIdleShare = 0.90;
/// RPC records printed per direction (older ones only while still pending).
constexpr unsigned kRpcShown = 8;
/// Waiting threads per CPU named in the verdict.
constexpr unsigned kVerdictThreads = 2;
/// Poll-loop detection: the EE pc at every frame end of the verdict window
/// lies within kSpinWindow bytes (over at least kSpinMinFrames frames).
constexpr u32 kSpinWindow = 0x40;
constexpr u64 kSpinMinFrames = 16;

// SifRpcServerData_t / SifRpcDataQueue_t offsets (ps2sdk sifrpc-common.h),
// for naming the servers behind an RPC wait.
constexpr u32 kSdSid = 0x00, kSdLink = 0x38, kQdLink = 0x08;

void appendf(std::string& out, const char* fmt, ...) __attribute__((format(printf, 2, 3)));
void appendf(std::string& out, const char* fmt, ...) {
    char buf[512];
    va_list ap, ap2;
    va_start(ap, fmt);
    va_copy(ap2, ap);
    const int n = std::vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n > 0 && static_cast<size_t>(n) < sizeof buf) {
        out.append(buf, static_cast<size_t>(n));
    } else if (n > 0) {
        std::vector<char> big(static_cast<size_t>(n) + 1);
        std::vsnprintf(big.data(), big.size(), fmt, ap2);
        out.append(big.data(), static_cast<size_t>(n));
    }
    va_end(ap2);
}

const char* ths_name(u8 status) {
    // Same THS_* values on both CPUs (ps2sdk kernel.h / thbase.h).
    switch (status) {
        case 0x01: return "run";
        case 0x02: return "ready";
        case 0x04: return "wait";
        case 0x08: return "suspend";
        case 0x0C: return "wait+suspend";
        case 0x10: return "dormant";
        default: return "?";
    }
}

bool ths_waiting(u8 status) { return (status & 0x04u) != 0; }

const char* ee_line_name(unsigned l) {
    static const char* const k[] = {"gs",     "sbus",   "vblank_start", "vblank_end", "vif0",  "vif1",
                                    "vu0",    "vu1",    "ipu",          "timer0",     "timer1", "timer2",
                                    "timer3", "sfifo",  "vu0wd"};
    return l < sizeof k / sizeof k[0] ? k[l] : "?";
}

const char* iop_line_name(unsigned l) {
    static const char* const k[] = {"vblank", "sbus", "cdvd",  "dma",  "rtc0", "rtc1", "rtc2", "sio0", "sio1",
                                    "spu2",   "pio",  "evblank", "dvd", "dev9", "rtc3", "rtc4", "rtc5", "sio2",
                                    "htr0",   "htr1", "htr2",  "htr3", "usb",  "extr", "ilink", "fdma"};
    return l < sizeof k / sizeof k[0] ? k[l] : "?";
}

const char* ee_dma_name(unsigned ch) {
    static const char* const k[] = {"vif0", "vif1", "gif", "fromipu", "toipu", "sif0", "sif1", "sif2", "fromspr", "tospr"};
    return ch < sizeof k / sizeof k[0] ? k[ch] : "?";
}

const char* iop_dma_name(unsigned ch) {
    static const char* const k[] = {"mdec_in", "mdec_out", "sif2", "cdvd", "spu2c0", "pio", "otc",
                                    "spu2c1",  "dev9",     "sif0", "sif1", "sio2in", "sio2out"};
    return ch < sizeof k / sizeof k[0] ? k[ch] : "?";
}

const char* cb_kind_name(u8 kind) {
    namespace cb = iop::hle::cbkind;
    switch (kind) {
        case cb::CdUser: return "cd_user";
        case cb::DmaIntr: return "dma_intr";
        case cb::RpcEnd: return "rpc_end";
        case cb::SifCmd: return "sif_cmd";
        case cb::Sif1: return "sif1";
        default: return "?";
    }
}

/// EE RAM word (0 when the address is not host-backed).
u32 ee_word(Machine& m, u32 addr) {
    const std::span<u8> sp = m.bus().host_span(addr & ~3u, 4);
    u32 w = 0;
    if (sp.size() == 4) std::memcpy(&w, sp.data(), 4);
    return w;
}

// --- EE threads -------------------------------------------------------------------------------

std::string ee_wait_object(Machine& m, const ee::HleKernel::Tcb& t) {
    std::string s;
    if (t.wait_type == ee::tsw::SEMA) {
        const ee::HleKernel::Sema& se = m.kernel().sema(t.wait_id);
        appendf(s, "ee sema %u (count %d/%d, %d waiting%s)", t.wait_id, se.count, se.max_count, se.wait_threads,
                se.used ? "" : ", deleted");
    } else if (t.wait_type == ee::tsw::SLEEP) {
        appendf(s, "ee sleep (wakeups %u)", t.wakeup_count);
    } else {
        appendf(s, "ee wait type %u id %u", t.wait_type, t.wait_id);
    }
    return s;
}

struct Waiter {
    s32 prio;
    unsigned id;
    std::string what;
};

void ee_threads(Machine& m, std::string& out, std::vector<Waiter>& waits) {
    ee::HleKernel& k = m.kernel();
    const u32 cur = k.current_thread();
    unsigned used = 0;
    for (unsigned id = 0; id < ee::HleKernel::kMaxThreads; ++id) used += k.thread(id).used ? 1u : 0u;
    appendf(out, "ee_threads: %u used, current %u%s, dispatch_pending %d, frames %u, core_idle %d\n", used, cur,
            k.hle_active() ? "" : " (hle inactive)", k.dispatch_pending() ? 1 : 0, k.frame_depth(),
            m.core().s.idle ? 1 : 0);
    for (unsigned id = 0; id < ee::HleKernel::kMaxThreads; ++id) {
        const ee::HleKernel::Tcb& t = k.thread(id);
        if (!t.used) continue;
        const bool running = id == cur && !m.core().s.idle;
        const u32 pc = running ? m.core().s.pc : t.ctx.pc;
        appendf(out, "ee_thread: %u %s prio %d pc %08x entry %08x", id, ths_name(t.status), t.cur_prio, pc, t.func);
        if (ths_waiting(t.status)) {
            std::string w = ee_wait_object(m, t);
            appendf(out, " wait %s", w.c_str());
            waits.push_back(Waiter{t.cur_prio, id, "ee thread " + std::to_string(id) + " on " + w});
        }
        if (t.wakeup_count && t.wait_type != ee::tsw::SLEEP) appendf(out, " wakeups %u", t.wakeup_count);
        appendf(out, "\n");
    }
}

// --- IOP threads -------------------------------------------------------------------------------

using iop::hle::IopHle;

u32 iop_handle(u32 type, u32 slot, u8 gen) { return (type << 16) | (slot << 8) | gen; }

/// Slot of a kernel-object handle of `type`, or -1.
int handle_slot(u32 h, u32 type, unsigned count) {
    if ((h >> 16) != type) return -1;
    const u32 slot = (h >> 8) & 0xFFu;
    return slot < count ? static_cast<int>(slot) : -1;
}

/// "cdvdman" for an address inside an LLE module, "" otherwise.
std::string iop_module_of(const IopHle& h, u32 addr) {
    for (const iop::hle::Module& mod : h.k.modules) {
        if (!mod.used || !mod.lle || addr < mod.base || addr - mod.base >= mod.mem_size) continue;
        char nm[sizeof mod.name + 1];
        std::memcpy(nm, mod.name, sizeof mod.name);
        nm[sizeof mod.name] = 0;
        return nm;
    }
    return {};
}

/// The sids registered on an RPC queue (IOP RAM), comma-separated.
std::string queue_sids(const IopHle& h, u32 qd) {
    std::string s;
    u32 sd = h.rd32(qd + kQdLink);
    for (unsigned n = 0; sd && n < 8; ++n) {
        appendf(s, "%s%08x", s.empty() ? "" : ",", h.rd32(sd + kSdSid));
        sd = h.rd32(sd + kSdLink);
    }
    return s.empty() ? "-" : s;
}

/// Describe an IOP wait. `benign` = a wait that ends on its own or is a
/// server's normal idle state (delay, parked sceSifRpcLoop): not a lost
/// wakeup candidate.
std::string iop_wait_object(Machine& m, const IopHle& h, u32 slot, bool& benign) {
    namespace w = iop::hle::wait;
    namespace kc = iop::hle::kcfg;
    namespace ht = iop::hle::htype;
    const iop::hle::Tcb& t = h.k.threads[slot];
    const u32 handle = iop_handle(ht::Thread, slot, t.gen);
    benign = false;
    std::string s;
    switch (t.wait_type) {
        case w::Sleep: appendf(s, "iop sleep (wakeups %u)", t.wakeup_count); break;
        case w::Delay: {
            benign = true;
            const iop::hle::Alarm* a = t.wait_id < kc::kMaxAlarms ? &h.k.alarms[t.wait_id] : nullptr;
            appendf(s, "iop delay (alarm %u, due %" PRId64 ")", t.wait_id, a && a->used ? static_cast<s64>(a->target) : s64{-1});
            break;
        }
        case w::Sema: {
            const int i = handle_slot(t.wait_id, ht::Sema, kc::kMaxSemas);
            if (i < 0) {
                appendf(s, "iop sema %08x (bad handle)", t.wait_id);
                break;
            }
            const iop::hle::Sema& se = h.k.semas[i];
            appendf(s, "iop sema %08x (count %d/%d, %d waiting%s)", t.wait_id, se.count, se.max, se.w.count,
                    se.used ? "" : ", deleted");
            break;
        }
        case w::EventFlag: {
            const int i = handle_slot(t.wait_id, ht::Evf, kc::kMaxEvfs);
            if (i < 0) {
                appendf(s, "iop evf %08x (bad handle)", t.wait_id);
                break;
            }
            const iop::hle::EventFlag& e = h.k.evfs[i];
            appendf(s, "iop evf %08x (bits %08x, wants %08x %s%s, %d waiting%s)", t.wait_id, e.bits, t.wait_bits,
                    (t.wait_mode & 1u) ? "or" : "and", (t.wait_mode & 0x10u) ? "+clear" : "", e.w.count,
                    e.used ? "" : ", deleted");
            break;
        }
        case w::Mbx: {
            const int i = handle_slot(t.wait_id, ht::Mbx, kc::kMaxMbxs);
            if (i < 0) {
                appendf(s, "iop mbx %08x (bad handle)", t.wait_id);
                break;
            }
            appendf(s, "iop mbx %08x (%d messages, %d waiting)", t.wait_id, h.k.mbxs[i].msg_count, h.k.mbxs[i].w.count);
            break;
        }
        case w::Vpl: appendf(s, "iop vpl %08x (size %u)", t.wait_id, t.wait_arg); break;
        case w::Fpl: appendf(s, "iop fpl %08x", t.wait_id); break;
        case w::Rpc: {
            for (const iop::hle::RExec& e : h.r.exec) {
                if (e.used && e.thread == handle && e.loop && e.parked) {
                    benign = true;
                    appendf(s, "iop rpc loop qd %08x (sids %s)", e.qd, queue_sids(h, e.qd).c_str());
                    return s;
                }
            }
            for (const iop::hle::RWaiter& rw : h.r.waiters) {
                if (rw.kind == iop::hle::wkind::None || rw.thread != handle) continue;
                switch (rw.kind) {
                    case iop::hle::wkind::InitCmd: appendf(s, "iop sif init cmd (EE sifcmd not up)"); break;
                    case iop::hle::wkind::InitRpc: appendf(s, "iop sif init rpc (EE sifrpc not up)"); break;
                    case iop::hle::wkind::OtherData: appendf(s, "iop rpc rdata rd %08x", rw.key); break;
                    case iop::hle::wkind::Client: {
                        const u32 esd = h.rd32(rw.key + 0x24);
                        appendf(s, "iop rpc client cd %08x -> ee sd %08x sid %08x", rw.key, esd,
                                esd ? ee_word(m, esd + kSdSid) : 0u);
                        break;
                    }
                    default: appendf(s, "iop rpc waiter kind %u key %08x", rw.kind, rw.key); break;
                }
                return s;
            }
            appendf(s, "iop rpc %08x", t.wait_id);
            break;
        }
        default: appendf(s, "iop wait type %u id %08x", t.wait_type, t.wait_id); break;
    }
    return s;
}

void iop_threads(Machine& m, std::string& out, std::vector<Waiter>& waits) {
    const IopHle& h = m.iop_hle();
    namespace kc = iop::hle::kcfg;
    unsigned used = 0;
    for (unsigned i = 1; i < kc::kMaxThreads; ++i) used += h.k.threads[i].used ? 1u : 0u;
    appendf(out, "iop_threads: %u used, current slot %u, frames %u, dispatch_pending %u, core_idle %d\n", used,
            h.k.current, h.k.frame_depth, h.k.dispatch_pending, m.iop_core().s.idle ? 1 : 0);
    for (u32 slot = 1; slot < kc::kMaxThreads; ++slot) {
        const iop::hle::Tcb& t = h.k.threads[slot];
        if (!t.used) continue;
        const u32 handle = iop_handle(iop::hle::htype::Thread, slot, t.gen);
        const bool running = slot == h.k.current && !m.iop_core().s.idle;
        const u32 pc = running ? m.iop_core().s.pc : t.ctx.pc;
        const std::string mod = iop_module_of(h, t.entry);
        appendf(out, "iop_thread: %08x %s prio %d pc %08x entry %08x (%s)", handle, ths_name(t.status), t.prio, pc,
                t.entry, mod.empty() ? (t.hle_owned ? "hle" : "?") : mod.c_str());
        if (ths_waiting(t.status)) {
            bool benign = false;
            std::string w = iop_wait_object(m, h, slot, benign);
            appendf(out, " wait %s", w.c_str());
            if (!benign) {
                char id[16];
                std::snprintf(id, sizeof id, "%08x", handle);
                waits.push_back(Waiter{t.prio, slot,
                                       "iop thread " + std::string(id) + (mod.empty() ? "" : " (" + mod + ")") + " on " + w});
            }
        }
        appendf(out, "\n");
    }
}

// --- interrupts ---------------------------------------------------------------------------------

void intc_lines(std::string& out, const char* prefix, const triage::IrqLineStats& d, u32 stat, u32 mask,
                const char* (*name)(unsigned), unsigned nlines, const u32* handlers) {
    for (unsigned l = 0; l < nlines; ++l) {
        const u32 b = 1u << l;
        if (!(stat & b) && !(mask & b) && d.raises[l] == 0) continue;
        appendf(out,
                "%s: %u %s stat %u mask %u raises %" PRIu64 " last_raise %" PRId64 " acks %" PRIu64
                " last_ack %" PRId64,
                prefix, l, name(l), (stat & b) ? 1 : 0, (mask & b) ? 1 : 0, d.raises[l], static_cast<s64>(d.last_raise[l]),
                d.acks[l], static_cast<s64>(d.last_ack[l]));
        if (handlers) appendf(out, " handler %08x", handlers[l]);
        if ((stat & b) && !(mask & b)) appendf(out, " PENDING-MASKED");
        appendf(out, "\n");
    }
}

void ee_intc(Machine& m, std::string& out) {
    ee::Intc& in = m.intc();
    appendf(out, "ee_intc: stat %04x mask %04x int0 %d now %" PRId64 "\n", in.stat(), in.mask(), in.int0_level() ? 1 : 0,
            static_cast<s64>(m.core().s.cycles));
    u32 handlers[16]{};
    for (unsigned l = 0; l < 15; ++l) {
        const u32 ovr = m.kernel().kernel_intc_override(l);
        const u16 head = m.kernel().intc_chain_head(l);
        handlers[l] = ovr ? ovr : (head != ee::HleKernel::kNoLink ? m.kernel().intc_handler(head).fn : 0u);
    }
    intc_lines(out, "ee_intc_line", in.diag(), in.stat(), in.mask(), ee_line_name, 15, handlers);
}

void ee_dmac(Machine& m, std::string& out) {
    ee::EeDmac& d = m.dmac();
    const Machine::TriageDiag& td = m.triage_diag();
    const u32 st = d.stat();
    appendf(out, "ee_dmac: ctrl %08x stat %08x pcr %08x int1 %d int1_rises %" PRIu64 " last_rise %" PRId64 "\n",
            d.ctrl(), st, d.pcr(), d.int1_level() ? 1 : 0, td.int1_rises, static_cast<s64>(td.int1_last_rise));
    for (unsigned ch = 0; ch < ee::EeDmac::kChannels; ++ch) {
        const u32 chcr = d.chcr(ch);
        appendf(out, "ee_dmac_ch: %u %s str %u cis %u cim %u chcr %08x qwc %04x madr %08x tadr %08x\n", ch,
                ee_dma_name(ch), ee::dmac::chcr_str(chcr) ? 1 : 0, (st >> ch) & 1u, (st >> (16 + ch)) & 1u, chcr,
                d.qwc(ch), d.madr(ch), d.tadr(ch));
    }
    // The units a GS path-idle poll reads (VIF STAT, VU1 run state, GIF_STAT).
    appendf(out,
            "ee_gfx: vif0_stat %08x vif0_code %08x vif1_stat %08x vif1_code %08x gif_stat %08x vu0 %s vu1 %s pc %04x "
            "xgkick %u\n",
            m.vif(0).read32(ee::vif::VIF0_STAT), m.vif(0).read32(ee::vif::VIF0_STAT + 0x80),
            m.vif(1).read32(ee::vif::VIF1_STAT), m.vif(1).read32(ee::vif::VIF1_STAT + 0x80),
            m.gif().read32(ee::gif::STAT), m.vu(0).busy() ? "run" : "idle", m.vu(1).busy() ? "run" : "idle",
            m.vu(1).pc(), m.vu(1).xgkick_pending() ? 1u : 0u);
}

void iop_intc(Machine& m, std::string& out) {
    iop::IopIntc& in = m.iop_intc();
    const IopHle& h = m.iop_hle();
    appendf(out, "iop_intc: stat %08x mask %08x ctrl %u level %d now %" PRId64 "\n", in.stat(), in.mask(), in.ctrl(),
            in.level() ? 1 : 0, static_cast<s64>(m.iop_core().s.cycles));
    u32 handlers[32]{};
    for (unsigned l = 0; l < 32 && l < iop::hle::kcfg::kIntrSlots; ++l) handlers[l] = h.k.intr[l].handler;
    intc_lines(out, "iop_intc_line", in.diag(), in.stat(), in.mask(), iop_line_name, 26, handlers);
}

void iop_dmac(Machine& m, std::string& out) {
    iop::IopDmac& d = m.iop_dmac();
    namespace dr = iop::dma;
    const u32 dicr = d.read(dr::DICR, 4), dicr2 = d.read(dr::DICR2, 4);
    appendf(out,
            "iop_dmac: dpcr %08x dicr %08x dpcr2 %08x dicr2 %08x dmacen %08x master_en %u master %u bus_error %u\n",
            d.read(dr::DPCR, 4), dicr, d.read(dr::DPCR2, 4), dicr2, d.read(dr::DMACEN, 4),
            (dicr & dr::dicr::MASTER_ENABLE) ? 1 : 0, (dicr & dr::dicr::MASTER_FLAG) ? 1 : 0,
            (dicr & dr::dicr::BUS_ERROR) ? 1 : 0);
    for (unsigned ch = 0; ch < dr::NUM_CHANNELS; ++ch) {
        // The channel's DICR (0..6) / DICR2 (7..12) interrupt mask and flag.
        const bool hi = dr::uses_dpcr2(ch);
        const u32 im = hi ? (dicr2 & dr::dicr2::mask_bit(ch)) : (dicr & dr::dicr::mask_bit(ch));
        const u32 fl = hi ? (dicr2 & dr::dicr2::flag_bit(ch)) : (dicr & dr::dicr::flag_bit(ch));
        if (d.chcr(ch) == 0 && !d.busy(ch) && d.madr(ch) == 0 && !im && !fl) continue;
        appendf(out, "iop_dmac_ch: %u %s busy %d mask %u flag %u chcr %08x madr %08x bcr %08x words_left %u\n", ch,
                iop_dma_name(ch), d.busy(ch) ? 1 : 0, im ? 1 : 0, fl ? 1 : 0, d.chcr(ch), d.madr(ch), d.bcr(ch),
                d.pending_words(ch));
    }
}

void sif_state(Machine& m, std::string& out) {
    sif::Sif& s = m.sif_hw();
    const IopHle& h = m.iop_hle();
    sif::Transfer t{};
    const bool sif0 = s.sif0_front(t);
    appendf(out,
            "sif: mscom %08x smcom %08x msflg %08x smflg %08x sif0_queued %d iop_inbox %u iop_sif0_backlog %u "
            "cmd_init %u rpc_init %u\n",
            s.mscom(), s.smcom(), s.msflg(), s.smflg(), sif0 ? 1 : 0, h.r.in_count, h.r.bl_count, h.r.cmd_init,
            h.r.rpc_init);
}

void iop_callbacks(Machine& m, std::string& out) {
    const IopHle& h = m.iop_hle();
    std::vector<const iop::hle::RCallback*> q;
    for (const iop::hle::RCallback& c : h.r.cbs)
        if (c.kind != iop::hle::cbkind::None) q.push_back(&c);
    std::sort(q.begin(), q.end(), [](const iop::hle::RCallback* a, const iop::hle::RCallback* b) { return a->seq < b->seq; });
    appendf(out, "iop_callbacks: %u queued, armed %u, next seq %u\n", static_cast<unsigned>(q.size()), h.r.cb_armed, h.r.cb_seq);
    for (const iop::hle::RCallback* c : q)
        appendf(out, "iop_callback: seq %u %s fn %08x a0 %08x a1 %08x dma_id %d\n", c->seq, cb_kind_name(c->kind), c->fn,
                c->a0, c->a1, c->dma_id);
}

// --- RPC history ------------------------------------------------------------------------------------

void rpc_ring(Machine& m, std::string& out, const char* prefix, const triage::RpcRing& ring, bool ee_servers) {
    appendf(out, "%s_total: %" PRIu64 "\n", prefix, ring.total);
    const unsigned n = ring.size();
    for (unsigned i = 0; i < n; ++i) {
        const triage::RpcRecord& r = ring.at(i);
        const bool recent = i + kRpcShown >= n;
        if (!recent && r.state != triage::rpc_state::Pending) continue;
        u32 sid = r.sid;
        if (!sid && ee_servers && r.sd) sid = ee_word(m, r.sd + kSdSid);
        appendf(out, "%s: #%" PRIu64 " %s sid %08x", prefix, r.seq, r.kind == triage::rpc_kind::Bind ? "bind" : "call",
                sid);
        if (r.kind == triage::rpc_kind::Call)
            appendf(out, " fno %u send %u recv %u", r.fno, r.send_size, r.recv_size);
        appendf(out, " sd %08x cd %08x %s at %" PRId64, r.sd, r.cd, triage::rpc_state_name(r.state),
                static_cast<s64>(r.t_call));
        if (r.state == triage::rpc_state::Done) appendf(out, " done %" PRId64, static_cast<s64>(r.t_done));
        appendf(out, "\n");
    }
}

// --- verdict --------------------------------------------------------------------------------------------

std::string pct(Cycles part, Cycles whole) {
    char b[16];
    std::snprintf(b, sizeof b, "%.1f%%", whole > 0 ? 100.0 * static_cast<double>(part) / static_cast<double>(whole) : 0.0);
    return b;
}

std::string top_waits(std::vector<Waiter> w) {
    std::stable_sort(w.begin(), w.end(), [](const Waiter& a, const Waiter& b) { return a.prio < b.prio; });
    std::string s;
    for (unsigned i = 0; i < w.size() && i < kVerdictThreads; ++i) s += (i ? "; " : "") + w[i].what;
    return s;
}

/// Who serves IOP server `sd`: "hle server" or the thread its queue names
/// (SifRpcDataQueue_t.thread_id, IOP handle) with that thread's state and
/// wait. The thread a CALL should have woken is the usual lost wakeup.
std::string iop_server_thread(Machine& m, u32 sd) {
    const IopHle& h = m.iop_hle();
    if (iop::hle::rint::hle_server_of(sd) >= 0) return "hle server";
    const u32 qd = h.rd32(sd + 0x40);  // sd->base
    const u32 tid = qd ? h.rd32(qd + 0x00) : 0;
    std::string s;
    appendf(s, "iop thread %08x (queue %08x active %u", tid, qd, qd ? h.rd32(qd + 0x04) : 0u);  // qd->active
    for (u32 slot = 1; slot < iop::hle::kcfg::kMaxThreads; ++slot) {
        const iop::hle::Tcb& t = h.k.threads[slot];
        if (!t.used || iop_handle(iop::hle::htype::Thread, slot, t.gen) != tid) continue;
        appendf(s, ", %s", ths_name(t.status));
        if (ths_waiting(t.status)) {
            bool benign = false;
            s += " on " + iop_wait_object(m, h, slot, benign);
        }
        break;
    }
    s += ")";
    return s;
}

/// Pending EE->IOP calls and the server threads that never answered them.
std::vector<std::string> pending_rpc_servers(Machine& m) {
    std::vector<std::string> v;
    const triage::RpcRing& ring = triage::g_rpc.ee_to_iop;
    for (unsigned i = 0; i < ring.size(); ++i) {
        const triage::RpcRecord& r = ring.at(i);
        if (r.state != triage::rpc_state::Pending || r.kind != triage::rpc_kind::Call) continue;
        std::string s;
        appendf(s, "rpc sid %08x fno %u (#%" PRIu64 ") served by ", r.sid, r.fno, r.seq);
        v.push_back(s + iop_server_thread(m, r.sd));
    }
    return v;
}

void hints(Machine& m, std::string& out) {
    for (const std::string& s : pending_rpc_servers(m)) appendf(out, "triage_hint: unanswered %s\n", s.c_str());
    const triage::RpcRing* rings[2] = {&triage::g_rpc.ee_to_iop, &triage::g_rpc.iop_to_ee};
    const char* dir[2] = {"ee->iop", "iop->ee"};
    for (unsigned k = 0; k < 2; ++k) {
        const triage::RpcRing& ring = *rings[k];
        for (unsigned i = 0; i < ring.size(); ++i) {
            const triage::RpcRecord& r = ring.at(i);
            if (r.state != triage::rpc_state::Pending) continue;
            u32 sid = r.sid;
            if (!sid && k == 1 && r.sd) sid = ee_word(m, r.sd + kSdSid);
            appendf(out, "triage_hint: rpc %s #%" PRIu64 " %s sid %08x fno %u unanswered since %" PRId64 "\n", dir[k],
                    r.seq, r.kind == triage::rpc_kind::Bind ? "bind" : "call", sid, r.fno, static_cast<s64>(r.t_call));
        }
    }
    const u32 ee_pm = m.intc().stat() & ~m.intc().mask() & ee::intc::VALID_MASK;
    for (unsigned l = 0; l < 15; ++l)
        if (ee_pm & (1u << l)) appendf(out, "triage_hint: ee intc line %u %s pending but masked\n", l, ee_line_name(l));
    const u32 iop_pm = m.iop_intc().stat() & ~m.iop_intc().mask() & iop::intc::VALID_MASK;
    for (unsigned l = 0; l < 26; ++l)
        if (iop_pm & (1u << l)) appendf(out, "triage_hint: iop intc line %u %s pending but masked\n", l, iop_line_name(l));
    if (m.iop_intc().ctrl() == 0 && m.iop_intc().stat() & m.iop_intc().mask())
        appendf(out, "triage_hint: iop I_CTRL is 0 with lines pending (interrupts globally off)\n");
    const u32 dst = m.dmac().stat();
    const u32 cis_masked = dst & ~(dst >> 16) & 0x3FFu;
    for (unsigned ch = 0; ch < ee::EeDmac::kChannels; ++ch)
        if (cis_masked & (1u << ch))
            appendf(out, "triage_hint: ee dmac ch%u %s complete (CIS) but CIM off\n", ch, ee_dma_name(ch));
    sif::Transfer t{};
    if (m.sif_hw().sif0_front(t) && !ee::dmac::chcr_str(m.dmac().chcr(ee::dmac::CH_SIF0)))
        appendf(out, "triage_hint: SIF0 data queued but EE DMAC ch5 is stopped (EE never re-armed SifSetDChain)\n");
    unsigned ncb = 0;
    for (const iop::hle::RCallback& c : m.iop_hle().r.cbs) ncb += c.kind != iop::hle::cbkind::None ? 1u : 0u;
    if (ncb) appendf(out, "triage_hint: %u IOP library callbacks queued, not delivered\n", ncb);
}

void verdict(Machine& m, std::string& out, const std::vector<Waiter>& ee_w, const std::vector<Waiter>& iop_w) {
    const Machine::TriageDiag& d = m.triage_diag();
    const u64 n = std::min<u64>(d.frames, std::min<u64>(kVerdictFrames, Machine::TriageDiag::kFrames));
    Cycles cyc = 0, ee_idle = 0, iop_idle = 0;
    u32 pc_lo = ~0u, pc_hi = 0;
    for (u64 i = 0; i < n; ++i) {
        const Machine::TriageDiag::Frame& f = d.frame[(d.frames - 1 - i) % Machine::TriageDiag::kFrames];
        cyc += f.cycles;
        ee_idle += f.ee_idle;
        iop_idle += f.iop_idle;
        pc_lo = std::min(pc_lo, f.ee_pc);
        pc_hi = std::max(pc_hi, f.ee_pc);
    }
    // A busy EE whose pc sat in one small window at every frame end is a
    // poll loop: a wait the idle accounting cannot see (the loop's load
    // names the register or flag it waits on; see ee_hot_pcs / ee_code_).
    std::string spin;
    if (n >= kSpinMinFrames && pc_hi - pc_lo < kSpinWindow &&
        static_cast<double>(ee_idle) <= kIdleShare * static_cast<double>(cyc))
        appendf(spin, "ee spins in %08x..%08x at every frame end", pc_lo, pc_hi);
    appendf(out, "idle: ee %s iop %s over last %" PRIu64 " frames\n", pct(ee_idle, cyc).c_str(), pct(iop_idle, cyc).c_str(),
            n);
    if (!spin.empty()) appendf(out, "triage_hint: %s over the last %" PRIu64 " frames (poll loop)\n", spin.c_str(), n);
    hints(m, out);
    if (n == 0 || cyc <= 0) {
        appendf(out, "triage: no frames recorded\n");
        return;
    }
    const bool ee_idle_b = static_cast<double>(ee_idle) > kIdleShare * static_cast<double>(cyc);
    const bool iop_idle_b = static_cast<double>(iop_idle) > kIdleShare * static_cast<double>(cyc);
    const std::string ew = top_waits(ee_w), iw = top_waits(iop_w);
    const std::string span = " (ee idle " + pct(ee_idle, cyc) + ", iop idle " + pct(iop_idle, cyc) + " over last " +
                             std::to_string(n) + " frames)";
    // An unanswered EE->IOP call names its server thread first: that is the
    // wakeup the IOP side lost.
    std::string rpcs;
    for (const std::string& s : pending_rpc_servers(m)) rpcs += (rpcs.empty() ? "" : "; ") + s;
    if (ee_idle_b && iop_idle_b) {
        std::string objs = rpcs;
        if (!ew.empty()) objs += (objs.empty() ? "" : "; ") + ew;
        if (!iw.empty()) objs += (objs.empty() ? "" : "; ") + iw;
        appendf(out, "triage: lost wakeup: nobody signals %s%s\n", objs.empty() ? "(no waiting thread)" : objs.c_str(),
                span.c_str());
    } else if (ee_idle_b) {
        appendf(out, "triage: ee blocked, iop running: ee waits on %s%s%s%s\n", ew.empty() ? "(no waiting thread)" : ew.c_str(),
                rpcs.empty() ? "" : "; ", rpcs.c_str(), span.c_str());
    } else if (iop_idle_b && !spin.empty()) {
        // The EE is not parked but polls: the same hang as both idle, with
        // the polled object in place of a wait object.
        appendf(out, "triage: ee polling, iop idle: %s; iop waits on %s%s\n", spin.c_str(),
                iw.empty() ? "(no waiting thread)" : iw.c_str(), span.c_str());
    } else if (iop_idle_b) {
        appendf(out, "triage: ee running, iop idle%s%s%s\n", iw.empty() ? "" : ": iop waits on ", iw.c_str(), span.c_str());
    } else {
        appendf(out, "triage: running%s%s%s\n", spin.empty() ? "" : ": ", spin.c_str(), span.c_str());
    }
}

}  // namespace

std::string triage_report(Machine& m) {
    std::string out;
    std::vector<Waiter> ee_w, iop_w;
    ee_threads(m, out, ee_w);
    iop_threads(m, out, iop_w);
    ee_intc(m, out);
    ee_dmac(m, out);
    iop_intc(m, out);
    iop_dmac(m, out);
    sif_state(m, out);
    iop_callbacks(m, out);
    rpc_ring(m, out, "rpc_ee_to_iop", triage::g_rpc.ee_to_iop, false);
    rpc_ring(m, out, "rpc_iop_to_ee", triage::g_rpc.iop_to_ee, true);
    verdict(m, out, ee_w, iop_w);
    return out;
}

}  // namespace ps2
