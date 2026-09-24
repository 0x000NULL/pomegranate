// IOP HLE kernel core (lane K, M3): the IopKernelHook entry points (import
// traps, trampolines, interrupts), boot/reset, the load_irx harness, save
// state, and the shared guest-memory/argument helpers.
//
// Import traps (DECISIONS.md #40b): `break 0x80000 | lib<<8 | ordinal` is
// dispatched to the library family's call_<family>(); a family that returns
// false (the entry exists in the export table but is not implemented) goes
// through import_unimpl(): counted under Cat::iop_import, logged once per
// (lib, ordinal), $v0 = -1. `break 0x70000 | index` is an import the loader
// could not resolve at link time (IMPORT-MISSING, index into KState::missing):
// counted, logged once per stub, $v0 = -1.
//
// Continuations: ret() is "return from the import trap being serviced"
// ($v0, then $ra). Inside a continuation (a guest call the kernel made on a
// thread's behalf returned, iop_threads.cpp) the thread's registers belong to
// the finished guest function, so ret() instead sets the $v0 of the context
// the chain resumes (Tcb::outer) - the result of the HLE call that started
// the chain.
#include "iop/hle/iop_hle.h"

#include <cstdarg>
#include <cstdio>
#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "iop/hle/iop_hle_kpriv.h"
#include "iop/iop_dmac.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"

namespace ps2::iop::hle {

using namespace kint;

namespace {

/// Non-RAM guest pointers go to the bus as physical addresses (the IopBus
/// MMIO ranges are registered at their physical bases, so a KSEG1 address
/// such as 0xBF801494 would not find its handler).
constexpr u32 kPhysMask = 0x1FFFFFFFu;

/// IOP RAM offset of `addr` (KUSEG/KSEG0/KSEG1, the 2 MB RAM mirrored 4x in
/// the first 8 MB), or false for anything else.
bool ram_offset(u32 addr, u32& off) {
    const u32 phys = addr & 0x1FFFFFFFu;
    if (phys >= 0x00800000u) return false;
    off = phys & (IopHle::kRamSize - 1u);
    return true;
}

}  // namespace

// --- kint: contexts ----------------------------------------------------------------------

namespace kint {

void ctx_save(IopHle& h, IopContext& c, Site site) {
    const IopState& s = h.core_->s;
    std::memcpy(c.gpr, s.gpr, sizeof c.gpr);
    c.gpr[0] = 0;
    c.hi = s.hi;
    c.lo = s.lo;
    c.pc = resume_pc(s, site);
    c.sr = s.cop0[cop0::STATUS];
    c.ictrl = h.intc_ ? h.intc_->ctrl() : 1u;
}

void ctx_restore(IopHle& h, const IopContext& c, Site site) {
    IopState& s = h.core_->s;
    std::memcpy(s.gpr, c.gpr, sizeof s.gpr);
    s.gpr[0] = 0;
    s.hi = c.hi;
    s.lo = c.lo;
    s.load_reg = 0;
    s.load_delay_watch = 0;
    s.cop0[cop0::STATUS] = c.sr;
    if (h.intc_) h.intc_->set_ctrl(c.ictrl);
    redirect(s, c.pc, site);
    s.irq_recheck = true;
}

bool in_intr(const IopHle& h) { return h.k.frame_depth > 0; }

Cycles now(const IopHle& h) { return h.core_ ? h.core_->s.cycles : 0; }

}  // namespace kint

// --- Machine-facing ------------------------------------------------------------------------

void IopHle::attach(IopCore& core, IopBus& bus, IopMemory& mem, IopIntc& intc, IopDmac& dmac, ::ps2::sif::Sif& sif) {
    core_ = &core;
    bus_ = &bus;
    mem_ = &mem;
    intc_ = &intc;
    dmac_ = &dmac;
    sif_ = &sif;
}

void IopHle::bind(Scheduler& sched) {
    sched_ = &sched;
    sched.bind(
        EventKind::IopKernel, this,
        [](void* self, u64 param, Cycles) {
            auto* h = static_cast<IopHle*>(self);
            const u32 kind = static_cast<u32>(param >> 32);
            const u32 index = static_cast<u32>(param);
            if (kind >= 0x100u) {
                h->r_timed(kind, index);
                return;
            }
            timed_event(*h, kind, index, Site::BetweenInstructions);
        });
}

void IopHle::reset() {
    stdout_.clear();
    event_log_.clear();
    kzero(k);
    reset_r();
    if (core_) core_->s.idle = true;
}

void IopHle::boot() {
    kzero(k);
    for (auto& h : k.ready_head) h = kcfg::kNoLink;
    for (auto& t : k.ready_tail) t = kcfg::kNoLink;
    for (auto& t : k.threads) t.q_prev = t.q_next = kcfg::kNoLink;
    auto init_wl = [](WaitList& w) { w.head = w.tail = kcfg::kNoLink; };
    for (auto& s : k.semas) init_wl(s.w);
    for (auto& e : k.evfs) init_wl(e.w);
    for (auto& m : k.mbxs) init_wl(m.w);
    for (auto& v : k.vpls) init_wl(v.w);
    for (auto& f : k.fpls) init_wl(f.w);
    for (auto& v : k.vblank) v.next = kcfg::kNoLink;
    k.vblank_head[0] = k.vblank_head[1] = kcfg::kNoLink;
    k.next_module_id = 1;
    k.call_id = 0xFFFF;
    k.timer_users[5] = 1;  // threadman owns T5 (AllocHardTimer(1, 32, 1) picks it first)

    if (mem_) {
        // look_ctype_table / get_ctype_table (ps2sdk ctype.h flags).
        for (u32 c = 0; c < 256; ++c) {
            u8 f = 0;
            if (c >= 'A' && c <= 'Z') f |= 0x01;
            if (c >= 'a' && c <= 'z') f |= 0x02;
            if (c >= '0' && c <= '9') f |= 0x04;
            if (c == ' ' || (c >= 9 && c <= 13)) f |= 0x08;
            if (c >= 0x21 && c <= 0x7E && !(f & 0x07)) f |= 0x10;
            if (c < 0x20 || c == 0x7F) f |= 0x20;
            if ((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F')) f |= 0x40;
            if (c == ' ') f |= 0x80;
            mem_->ram[kCtypeTable + c] = f;
        }
    }
    mem_boot(*this);
    k.system_status_evf = static_cast<u32>(evf_create_internal(*this, 2 /*EA_MULTI*/, 0));
    intr_boot(*this);
    // dmacman's module start (ps2sdk iop/system/dmacman _start): every
    // channel priority 7 with no channel enabled, then DMACEN = 1. Without it
    // a driver that enables its channel through DPCR alone (Fantavision's
    // FANSOUND SPU2 DMA) never sees the transfer start.
    if (dmac_) {
        dmac_->write(dma::DPCR, 4, 0x07777777u);
        dmac_->write(dma::DPCR2, 4, 0x07777777u);
        dmac_->write(dma::DMACEN, 4, 1u);
        // DMACINTEN bit 0 (channel interrupts on): neither ps2sdk's intrman
        // nor its dmacman writes 0x1F80157C, yet intrman's DMA dispatcher
        // depends on channel interrupts reaching INTC line 3, so the
        // post-BIOS state must have it set. TODO(verify) (Fantavision's SPU2
        // transfer-end handler, IOP interrupt 40, hangs without it).
        dmac_->write(dma::DMACINTEN, 4, dma::dmacinten::CHANNEL_IRQ_ENABLE);
    }
    modules_boot(*this);
    k.booted = 1;
    if (core_) {
        k.site_now = static_cast<u8>(Site::BetweenInstructions);
        go_idle(*this, Site::BetweenInstructions);
        core_->s.stop = StopReason::None;
    }
    sif_boot();
}

bool IopHle::load_irx(std::span<const u8> bytes, const std::string& argv0, std::string* err) {
    if (!k.booted) {
        if (err) *err = "IOP HLE kernel not booted";
        return false;
    }
    k.harness = 1;
    k.site_now = static_cast<u8>(Site::BetweenInstructions);
    const s32 id = module_load_start(bytes, argv0, std::string(), 0, Site::BetweenInstructions, err);
    if (id < 0) {
        k.harness = 0;
        return false;
    }
    for (u32 i = 0; i < kcfg::kModules; ++i)
        if (k.modules[i].used && k.modules[i].id == static_cast<u32>(id)) k.harness_module = i + 1;
    core_->s.stop = StopReason::None;
    return true;
}

// --- IopKernelHook ---------------------------------------------------------------------------

bool IopHle::on_syscall(IopCore&) {
    // The HLE kernel implements CpuSuspendIntr & co. as exports; nothing
    // issues the BIOS kernel's intrman syscalls. A SYSCALL is fatal.
    return false;
}

bool IopHle::on_break(IopCore& core, u32 code) {
    core.commit_load();
    k.site_now = static_cast<u8>(Site::InInstruction);
    const Site site = Site::InInstruction;
    if ((code & 0xF8000u) == kImportTrapBase) {
        const u32 libn = (code >> 8) & 0x7Fu;
        const u16 ord = static_cast<u16>(code & 0xFFu);
        if (libn >= static_cast<u32>(Lib::Count)) return false;
        const Lib lib = static_cast<Lib>(libn);
        k.call_id = static_cast<u16>((libn << 8) | ord);
        bool handled = false;
        switch (lib) {
            case Lib::thbase:
            case Lib::thsemap:
            case Lib::thevent:
            case Lib::thmsgbx:
            case Lib::thfpool:
            case Lib::thvpool:
            case Lib::thrdman: handled = call_thread(lib, ord, site); break;
            case Lib::intrman: handled = call_intrman(ord, site); break;
            case Lib::sysmem:
            case Lib::heaplib: handled = call_sysmem(lib, ord, site); break;
            case Lib::loadcore: handled = call_loadcore(ord, site); break;
            case Lib::modload: handled = call_modload(ord, site); break;
            case Lib::sysclib: handled = call_sysclib(ord, site); break;
            case Lib::stdio: handled = call_stdio(ord, site); break;
            case Lib::vblank:
            case Lib::dmacman:
            case Lib::timrman:
            case Lib::secrman:
            case Lib::eesync:
            case Lib::romdrv: handled = call_misc(lib, ord, site); break;
            case Lib::sifman:
            case Lib::sifcmd: handled = call_sif(lib, ord, site); break;
            case Lib::ioman:
            case Lib::cdvdman:
            case Lib::cdvdfsv: handled = call_io(lib, ord, site); break;
            case Lib::Count: break;
        }
        if (!handled) {
            // Export-table stub slots do exactly what their name says on
            // hardware (_retonly returns, _retzero 0, _retneg -1).
            const LibraryDesc& d = kLibraries[libn];
            const char* nm = ord < d.count ? d.names[ord] : "";
            if (std::strcmp(nm, "_retonly") == 0)
                redirect(core.s, core.s.gpr[kRa], site);
            else if (std::strcmp(nm, "_retzero") == 0)
                ret(0);
            else if (std::strcmp(nm, "_retneg") == 0)
                ret(-1);
            else
                import_unimpl(lib, ord);
        }
        k.call_id = 0xFFFF;
        return true;
    }
    if ((code & 0xF0000u) == kMissingTrapBase) {
        const u32 idx = code & 0xFFFFu;
        char name[64];
        if (idx < k.nmissing && idx < kcfg::kMissing) {
            MissingImport& m = k.missing[idx];
            std::snprintf(name, sizeof name, "IMPORT-MISSING %.8s:%u", m.lib, m.ordinal);
            if (!m.logged) {
                m.logged = 1;
                g_log.printf(LogCh::iop_kernel, "%s (v%x) called from %08x", name, m.version, core.s.gpr[kRa]);
            }
        } else {
            std::snprintf(name, sizeof name, "IMPORT-MISSING #%u", idx);
        }
        g_counters.bump(Cat::iop_import, fnv1a32(name), name);
        ret(-1);
        return true;
    }
    return false;
}

bool IopHle::on_trampoline(IopCore& core, u32 slot_no) {
    core.commit_load();
    k.site_now = static_cast<u8>(Site::InInstruction);
    const Site site = Site::InInstruction;
    switch (slot_no) {
        case slot::kThreadExit: {
            if (in_intr(*this) || k.current == 0) {
                core.fatal("IOP thread-exit trampoline outside a thread");
                return true;
            }
            exit_current(*this, site, k.threads[k.current].hle_owned != 0);
            return true;
        }
        case slot::kModuleEntry:
        case slot::kRpcFunction:
        case slot::kGuestCall: return guest_call_returned(*this, slot_no, site);
        case slot::kIntrHandler:
        case slot::kVblankHandler:
        case slot::kAlarmHandler:
        case slot::kTimerHandler:
        case slot::kIopCallback: return frame_returned(*this, slot_no, site);
        case slot::kIdle:
            if (k.current != 0 || in_intr(*this)) {
                core.fatal("IOP idle trampoline reached by a thread");
                return true;
            }
            go_idle(*this, site);
            return true;
        default: return false;
    }
}

bool IopHle::on_interrupt(IopCore& core) {
    core.commit_load();
    k.site_now = static_cast<u8>(Site::BetweenInstructions);
    const Site site = Site::BetweenInstructions;
    if (sif_interrupt(site)) return true;
    return intr_dispatch(*this, site);
}

// --- save state ---------------------------------------------------------------------------------

void IopHle::serialize(Stream& st) {
    if (st.section_begin("IOPK", 7)) {
        u32 n = static_cast<u32>(stdout_.size());
        st.value(n);
        if (st.loading()) {
            if (n > (64u << 20)) {
                st.fail("IOPK: stdout size out of range");
                n = 0;
            }
            stdout_.assign(n, '\0');
        }
        if (n) st.bytes(stdout_.data(), n);
        u32 e = static_cast<u32>(event_log_.size());
        st.value(e);
        if (st.loading()) {
            if (e > (64u << 20)) {
                st.fail("IOPK: event log size out of range");
                e = 0;
            }
            event_log_.assign(e, '\0');
        }
        if (e) st.bytes(event_log_.data(), e);
        serialize_k(st);
        serialize_r(st);
        st.section_end();
    }
}

namespace {

bool link_ok(u16 l, unsigned n) { return l == kcfg::kNoLink || l < n; }

bool wl_ok(const WaitList& w) { return link_ok(w.head, kcfg::kMaxThreads) && link_ok(w.tail, kcfg::kMaxThreads); }

/// Every index KState stores, checked after a load (a corrupt file must fail
/// the load, never index out of range).
const char* kstate_invalid(const KState& k) {
    using namespace kcfg;
    if (k.current >= kMaxThreads || (k.current != 0 && !k.threads[k.current].used)) return "current thread";
    for (unsigned p = 0; p < kMaxPrio; ++p)
        if (!link_ok(k.ready_head[p], kMaxThreads) || !link_ok(k.ready_tail[p], kMaxThreads)) return "ready queue";
    for (const Tcb& t : k.threads) {
        if (!link_ok(t.q_prev, kMaxThreads) || !link_ok(t.q_next, kMaxThreads)) return "thread link";
        if (t.used && (t.prio < 0 || t.prio >= static_cast<s16>(kMaxPrio) || t.init_prio < 0 ||
                       t.init_prio >= static_cast<s16>(kMaxPrio)))
            return "thread priority";
        if (t.used && t.status != ths::RUN && t.status != ths::READY && t.status != ths::WAIT &&
            t.status != ths::SUSPEND && t.status != ths::WAITSUSPEND && t.status != ths::DORMANT)
            return "thread status";
    }
    for (const auto& s : k.semas)
        if (!wl_ok(s.w)) return "sema waiters";
    for (const auto& e : k.evfs)
        if (!wl_ok(e.w)) return "evf waiters";
    for (const auto& m : k.mbxs)
        if (!wl_ok(m.w)) return "mbx waiters";
    for (const auto& v : k.vpls)
        if (!wl_ok(v.w)) return "vpl waiters";
    for (const auto& f : k.fpls)
        if (!wl_ok(f.w)) return "fpl waiters";
    for (const auto& a : k.alarms)
        if (a.used && a.thread >= kMaxThreads) return "alarm thread";
    if (k.frame_depth > kMaxFrames) return "frame depth";
    for (const auto& v : k.vblank)
        if (!link_ok(v.next, kVblankItems) || v.list > 1) return "vblank link";
    if (!link_ok(k.vblank_head[0], kVblankItems) || !link_ok(k.vblank_head[1], kVblankItems)) return "vblank head";
    if (k.nblocks > kMemBlocks) return "sysmem blocks";
    if (k.nmissing > kMissing) return "missing imports";
    if (k.harness_module > kModules) return "harness module";
    if (k.line_len > kLineBuf) return "line buffer";
    return nullptr;
}

}  // namespace

void IopHle::serialize_k(Stream& st) {
    u32 size = static_cast<u32>(sizeof(KState));
    st.value(size);
    if (st.loading() && size != sizeof(KState)) {
        st.fail("IOPK: kernel state layout differs");
        return;
    }
    st.bytes(&k, sizeof(KState));
    if (st.loading()) {
        if (const char* why = kstate_invalid(k)) {
            static char msg[96];
            std::snprintf(msg, sizeof msg, "IOPK: %s out of range", why);
            st.fail(msg);
        }
    }
}

// --- shared helpers ---------------------------------------------------------------------------------

u32 IopHle::rd32(u32 addr) const {
    u32 off;
    if (ram_offset(addr, off) && off + 4 <= kRamSize) {
        u32 v;
        std::memcpy(&v, mem_->ram + off, 4);
        return v;
    }
    return bus_ ? bus_->read<u32>(addr & kPhysMask) : 0u;
}

u16 IopHle::rd16(u32 addr) const {
    u32 off;
    if (ram_offset(addr, off) && off + 2 <= kRamSize) {
        u16 v;
        std::memcpy(&v, mem_->ram + off, 2);
        return v;
    }
    return bus_ ? bus_->read<u16>(addr & kPhysMask) : u16{0};
}

u8 IopHle::rd8(u32 addr) const {
    u32 off;
    if (ram_offset(addr, off)) return mem_->ram[off];
    return bus_ ? bus_->read<u8>(addr & kPhysMask) : u8{0};
}

void IopHle::wr32(u32 addr, u32 v) {
    u32 off;
    if (ram_offset(addr, off) && off + 4 <= kRamSize) {
        std::memcpy(mem_->ram + off, &v, 4);
        return;
    }
    if (bus_) bus_->write<u32>(addr & kPhysMask, v);
}

void IopHle::wr16(u32 addr, u16 v) {
    u32 off;
    if (ram_offset(addr, off) && off + 2 <= kRamSize) {
        std::memcpy(mem_->ram + off, &v, 2);
        return;
    }
    if (bus_) bus_->write<u16>(addr & kPhysMask, v);
}

void IopHle::wr8(u32 addr, u8 v) {
    u32 off;
    if (ram_offset(addr, off)) {
        mem_->ram[off] = v;
        return;
    }
    if (bus_) bus_->write<u8>(addr & kPhysMask, v);
}

std::string IopHle::rd_string(u32 addr, u32 max) const {
    std::string s;
    for (u32 i = 0; i < max; ++i) {
        const u8 c = rd8(addr + i);
        if (c == 0) break;
        s.push_back(static_cast<char>(c));
    }
    return s;
}

std::span<u8> IopHle::ram_span(u32 addr, u32 bytes) {
    u32 off;
    if (!ram_offset(addr, off)) return {};
    if (static_cast<u64>(off) + bytes > kRamSize) return {};
    return std::span<u8>(mem_->ram + off, bytes);
}

u32 IopHle::arg(unsigned n) const {
    const IopState& s = core_->s;
    if (n < 4) return s.gpr[kA0 + n];
    return rd32(s.gpr[kSp] + 16u + 4u * (n - 4u));
}

void IopHle::ret(s32 v) {
    IopState& s = core_->s;
    if (k.in_cont && k.current != 0) {
        Tcb& t = k.threads[k.current];
        if (t.in_call) {
            t.outer.gpr[kV0] = static_cast<u32>(v);
            return;
        }
        if (t.cont_block) {
            t.ctx.gpr[kV0] = static_cast<u32>(v);
            return;
        }
    }
    s.gpr[kV0] = static_cast<u32>(v);
    redirect(s, s.gpr[kRa], static_cast<Site>(k.site_now));
}

void IopHle::import_unimpl(Lib lib, u16 ordinal) {
    const unsigned li = static_cast<unsigned>(lib);
    const LibraryDesc& d = kLibraries[li < static_cast<unsigned>(Lib::Count) ? li : 0];
    const char* fn = ordinal < d.count ? d.names[ordinal] : "?";
    char name[96];
    std::snprintf(name, sizeof name, "IMPORT-UNIMPL %s:%u %s", d.name, ordinal, fn);
    const u32 ord8 = ordinal & 0xFFu;
    if (li < 32 && !(k.unimpl_logged[li][ord8 >> 5] & (1u << (ord8 & 31)))) {
        k.unimpl_logged[li][ord8 >> 5] |= 1u << (ord8 & 31);
        g_log.printf(LogCh::iop_kernel, "%s called from %08x", name, core_ ? core_->s.gpr[kRa] : 0u);
    }
    g_counters.bump(Cat::iop_import, fnv1a32(name), name);
    ret(-1);
}

void IopHle::print(std::string_view text) {
    stdout_.append(text);
    for (char c : text) {
        if (c == '\n') {
            flush_line(*this);
            continue;
        }
        if (k.line_len >= kcfg::kLineBuf - 1) flush_line(*this);
        k.line[k.line_len++] = c;
    }
}

namespace kint {
void flush_line(IopHle& h) {
    if (h.k.line_len > kcfg::kLineBuf) h.k.line_len = 0;
    LOG(iop_stdout, "%.*s", static_cast<int>(h.k.line_len), h.k.line);
    h.k.line_len = 0;
}
}  // namespace kint

void IopHle::note_event(const char* fmt, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    event_log_ += buf;
    event_log_ += '\n';
    LOG(iop_kernel, "%s", buf);
}

}  // namespace ps2::iop::hle
