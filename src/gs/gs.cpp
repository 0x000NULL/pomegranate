// GS front end (lane G). Step 0: privileged registers store/read back,
// general registers store raw; no vertex queue or transfers yet.
#include "gs/gs.h"

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_intc.h"
#include "ee/ee_regs.h"
#include "gs/gs_raster.h"

namespace ps2::gs {

namespace G = ::ps2::ee::gs;

Gs::Gs(GsMemory& mem, Rasterizer& raster, ee::Intc& intc) : mem_(mem), raster_(raster), intc_(intc) {}

void Gs::reset() {
    regs_ = GsRegs{};
    priv_ = GsPriv{};
    trx_ = GsMemory::Trx{};
    for (Vertex& v : queue_) v = Vertex{};
    queued_ = 0;
    strip_n_ = 0;
}

void Gs::write_reg(u32 reg, u64 value) {
    if (reg >= GsRegs::kCount) {
        g_counters.bump(Cat::gs_reg, reg, "gs: register out of range");
        return;
    }
    regs_.r[reg] = value;
}

size_t Gs::image_write(std::span<const u8> bytes) { return bytes.size(); }

void Gs::vertex_kick(bool) { (void)raster_; }

void Gs::attach(EeBus& bus) {
    bus.map_mmio(0x12000000u, 0x2000u, this);
    bus.map_mmio(0x92000000u, 0x2000u, this);
    bus.map_mmio(0xB2000000u, 0x2000u, this);
}

u64 Gs::csr() const { return (priv_.csr & ~(G::csr::FIFO_MASK | G::csr::REV_MASK | G::csr::ID_MASK)) | G::csr::FIFO_EMPTY | kCsrRevId; }

void Gs::set_events(u64 bits) {
    const u64 before = priv_.csr & G::csr::EVENT_MASK;
    priv_.csr |= bits;
    const u64 fresh = bits & ~before & G::csr::EVENT_MASK;
    const u64 unmasked = ~(priv_.imr >> G::imr::CSR_TO_IMR_SHIFT);
    if (fresh & unmasked) intc_.raise(ee::intc::GS);
}

void Gs::put_imr(u64 v) {
    const u64 old = priv_.imr;
    priv_.imr = v;
    const u64 newly_unmasked = (old & ~v) >> G::imr::CSR_TO_IMR_SHIFT;
    if (priv_.csr & G::csr::EVENT_MASK & newly_unmasked) intc_.raise(ee::intc::GS);
}

u64 Gs::read(u32 phys, unsigned bytes) {
    const u32 a = phys & 0x1FFFFFFFu;
    const u32 reg = a & ~7u;
    u64 v = 0;
    switch (reg) {
        case G::PMODE: v = priv_.pmode; break;
        case G::SMODE1: v = priv_.smode1; break;
        case G::SMODE2: v = priv_.smode2; break;
        case G::SRFSH: v = priv_.srfsh; break;
        case G::SYNCH1: v = priv_.synch1; break;
        case G::SYNCH2: v = priv_.synch2; break;
        case G::SYNCV: v = priv_.syncv; break;
        case G::DISPFB1: v = priv_.dispfb[0]; break;
        case G::DISPLAY1: v = priv_.display[0]; break;
        case G::DISPFB2: v = priv_.dispfb[1]; break;
        case G::DISPLAY2: v = priv_.display[1]; break;
        case G::EXTBUF: v = priv_.extbuf; break;
        case G::EXTDATA: v = priv_.extdata; break;
        case G::EXTWRITE: v = priv_.extwrite; break;
        case G::BGCOLOR: v = priv_.bgcolor; break;
        case G::CSR: v = csr(); break;
        case G::IMR: v = priv_.imr; break;
        case G::BUSDIR: v = priv_.busdir; break;
        case G::SIGLBLID: v = priv_.siglblid; break;
        default:
            if ((a & 0xFu) < 8) {
                LOG_ONCE(gs, "GS privileged read of an unknown register (first: %08x)", a);
                g_counters.bump(Cat::unmapped, a, "gs.priv read");
            }
            return 0;
    }
    const unsigned shift = (a & 7u) * 8u;
    v >>= shift;
    if (bytes < 8) v &= (u64{1} << (bytes * 8u)) - 1u;
    return v;
}

void Gs::write(u32 phys, unsigned bytes, u64 value) {
    const u32 a = phys & 0x1FFFFFFFu;
    const u32 reg = a & ~7u;
    const unsigned shift = (a & 7u) * 8u;
    const u64 lane = bytes >= 8 ? ~u64{0} : ((u64{1} << (bytes * 8u)) - 1u) << shift;
    const u64 val = (value << shift) & lane;
    auto merge = [&](u64& r) { r = (r & ~lane) | val; };
    switch (reg) {
        case G::PMODE: merge(priv_.pmode); return;
        case G::SMODE1: merge(priv_.smode1); return;
        case G::SMODE2: merge(priv_.smode2); return;
        case G::SRFSH: merge(priv_.srfsh); return;
        case G::SYNCH1: merge(priv_.synch1); return;
        case G::SYNCH2: merge(priv_.synch2); return;
        case G::SYNCV: merge(priv_.syncv); return;
        case G::DISPFB1: merge(priv_.dispfb[0]); return;
        case G::DISPLAY1: merge(priv_.display[0]); return;
        case G::DISPFB2: merge(priv_.dispfb[1]); return;
        case G::DISPLAY2: merge(priv_.display[1]); return;
        case G::EXTBUF: merge(priv_.extbuf); return;
        case G::EXTDATA: merge(priv_.extdata); return;
        case G::EXTWRITE: merge(priv_.extwrite); return;
        case G::BGCOLOR: merge(priv_.bgcolor); return;
        case G::CSR:
            priv_.csr &= ~(val & G::csr::EVENT_MASK);
            if (val & G::csr::RESET) {
                regs_ = GsRegs{};
                trx_ = GsMemory::Trx{};
                queued_ = strip_n_ = 0;
            }
            return;
        case G::IMR: {
            u64 v = priv_.imr;
            v = (v & ~lane) | val;
            put_imr(v);
            return;
        }
        case G::BUSDIR: merge(priv_.busdir); return;
        case G::SIGLBLID: merge(priv_.siglblid); return;
        default:
            LOG_ONCE(gs, "GS privileged write of an unknown register (first: %08x)", a);
            g_counters.bump(Cat::unmapped, a, "gs.priv write");
            return;
    }
}

void Gs::on_vblank_start(u64 field) {
    if (field & 1)
        priv_.csr |= G::csr::FIELD;
    else
        priv_.csr &= ~G::csr::FIELD;
    set_events(G::csr::VSINT);
}

void Gs::on_vblank_end(u64) {}

void Gs::serialize(Stream& s) {
    if (s.section_begin("GS  ", 1)) {
        for (Vertex& v : queue_) {
            s.value(v.x);
            s.value(v.y);
            s.value(v.z);
            s.value(v.r);
            s.value(v.g);
            s.value(v.b);
            s.value(v.a);
            s.value(v.q);
            s.value(v.s);
            s.value(v.t);
            s.value(v.u);
            s.value(v.v);
            s.value(v.fog);
        }
        s.value(queued_);
        s.value(strip_n_);
        if (s.loading() && (queued_ > 3)) queued_ = 0;
        s.section_end();
    }
    regs_.serialize(s);
    priv_.serialize(s);
    trx_.serialize(s);
}

}  // namespace ps2::gs
