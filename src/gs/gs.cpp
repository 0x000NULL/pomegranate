// GS front end (lane G): general-register writes, the vertex queue and
// drawing kick, host<->local transfer control, SIGNAL/FINISH/LABEL, and the
// privileged register block. Sources: ps2tek "GS" (register list,
// primitives / drawing kick, PRMODECONT, TEX2, XYZF2 fog, HWREG, TRXDIR);
// the CSR/IMR/SIGLBLID bit layouts are the ones recorded in ee_regs.h.
#include "gs/gs.h"

#include "common/counters.h"
#include "common/log.h"
#include "common/phase.h"
#include "common/savestate.h"
#include "ee/ee_intc.h"
#include "ee/ee_regs.h"
#include "gs/gs_raster.h"
#include "gs/gs_backend.h"

namespace ps2::gs {

namespace G = ::ps2::ee::gs;
namespace R = ::ps2::ee::gs::reg;

namespace {

/// Registers of the ps2tek "GS Register List"; every other id in 0x00..0x63
/// is a hole.
constexpr bool reg_exists(u32 r) {
    switch (r) {
        case R::PRIM: case R::RGBAQ: case R::ST: case R::UV: case R::XYZF2: case R::XYZ2:
        case R::TEX0_1: case R::TEX0_2: case R::CLAMP_1: case R::CLAMP_2: case R::FOG:
        case R::XYZF3: case R::XYZ3: case R::TEX1_1: case R::TEX1_2: case R::TEX2_1: case R::TEX2_2:
        case R::XYOFFSET_1: case R::XYOFFSET_2: case R::PRMODECONT: case R::PRMODE: case R::TEXCLUT:
        case R::SCANMSK: case R::MIPTBP1_1: case R::MIPTBP1_2: case R::MIPTBP2_1: case R::MIPTBP2_2:
        case R::TEXA: case R::FOGCOL: case R::TEXFLUSH: case R::SCISSOR_1: case R::SCISSOR_2:
        case R::ALPHA_1: case R::ALPHA_2: case R::DIMX: case R::DTHE: case R::COLCLAMP: case R::TEST_1:
        case R::TEST_2: case R::PABE: case R::FBA_1: case R::FBA_2: case R::FRAME_1: case R::FRAME_2:
        case R::ZBUF_1: case R::ZBUF_2: case R::BITBLTBUF: case R::TRXPOS: case R::TRXREG: case R::TRXDIR:
        case R::HWREG: case R::SIGNAL: case R::FINISH: case R::LABEL:
            return true;
        default: return false;
    }
}

/// PRIM/PRMODE bits 3..10.
constexpr u32 kAttrMask = 0x7F8u;

/// TEX2 carries TEX0's PSM (25..20) and CLUT fields (63..37).
constexpr u64 kTex2Mask = (u64{0x3F} << 20) | (~u64{0} << 37);

/// Counter ids for guest errors that are not register holes.
constexpr u32 kIdPrim7 = 0x1000u;
constexpr u32 kIdTrxBegin = 0x1001u;
constexpr u32 kIdHwregDrop = 0x1002u;

const char* prim_name(u32 t) {
    switch (t) {
        case prim_type::POINT: return "point";
        case prim_type::LINE: return "line";
        case prim_type::TRIANGLE: return "triangle";
        case prim_type::SPRITE: return "sprite";
        default: return "?";
    }
}

}  // namespace

Gs::Gs(GsMemory& mem, Rasterizer& raster, ee::Intc& intc) : mem_(mem), raster_(raster), intc_(intc) {}

void Gs::reset() {
    regs_ = GsRegs{};
    priv_ = GsPriv{};
    trx_ = GsMemory::Trx{};
    for (Vertex& v : queue_) v = Vertex{};
    queued_ = 0;
    strip_n_ = 0;
}

// --- general registers ------------------------------------------------------------------

void Gs::write_reg(u32 reg, u64 value) {
    if (reg >= GsRegs::kCount || !reg_exists(reg)) {
        // M8: an address with no register (a hole in 0x00..0x63, anything
        // above it; 0x7F is the padding address the SDK's A+D packets use)
        // is a no-op on hardware (ps2tek "GS Register List" defines no
        // register there; PS2EMU_PROMPT_PHASE2 §4 M8). Logged once per
        // address, counted as information, never as unimplemented.
        const u32 a = reg & 0xFFu;
        const u8 bit = static_cast<u8>(1u << (a & 7u));
        if (!(undef_seen_[a >> 3] & bit)) {
            undef_seen_[a >> 3] |= bit;
            g_log.printf(LogCh::gs, "GS write to undefined register address %02x (value %016llx) ignored",
                         reg, static_cast<unsigned long long>(value));
        }
        g_counters.bump(Cat::gs_undef, reg, "gs: write to an undefined register address (no-op)");
        return;
    }
    write_reg_known(reg, value);
}

void Gs::write_reg_known(u32 reg, u64 value) {
    regs_.r[reg] = value;

    switch (reg) {
        case R::PRIM:
            queued_ = 0;
            strip_n_ = 0;
            return;
        case R::RGBAQ: regs_.q = f::rgbaq_q(value); return;
        case R::XYZ2:
        case R::XYZF2:
        case R::XYZ3:
        case R::XYZF3: {
            const bool fz = reg == R::XYZF2 || reg == R::XYZF3;
            if (fz) regs_.r[R::FOG] = value & (u64{0xFF} << 56);  // F lands in FOG (ps2tek)
            Vertex& v = queue_[queued_ < 3 ? queued_ : 2];
            v.x = static_cast<u16>(f::xyz_x(value));
            v.y = static_cast<u16>(f::xyz_y(value));
            v.z = fz ? f::bits(value, 32, 24) : static_cast<u32>(value >> 32);
            const u64 rgbaq = regs_.r[R::RGBAQ];
            v.r = static_cast<u8>(rgbaq);
            v.g = static_cast<u8>(rgbaq >> 8);
            v.b = static_cast<u8>(rgbaq >> 16);
            v.a = static_cast<u8>(rgbaq >> 24);
            v.q = regs_.q;
            const u64 st = regs_.r[R::ST];
            v.s = static_cast<u32>(st);
            v.t = static_cast<u32>(st >> 32);
            const u64 uv = regs_.r[R::UV];
            v.u = static_cast<u16>(f::uv_u(uv));
            v.v = static_cast<u16>(f::uv_v(uv));
            v.fog = static_cast<u8>(f::fog_f(regs_.r[R::FOG]));
            vertex_kick(reg == R::XYZ2 || reg == R::XYZF2);
            return;
        }
        case R::TEX0_1:
        case R::TEX0_2:
            LOG(gs, "TEX0_%u %016llx TBP0 %04x TBW %u PSM %02x TW %u TH %u CBP %04x CPSM %x CSM %u CLD %u",
                reg - R::TEX0_1 + 1, static_cast<unsigned long long>(value), f::tex0_tbp0(value),
                f::tex0_tbw(value), f::tex0_psm(value), f::tex0_tw(value), f::tex0_th(value), f::tex0_cbp(value),
                f::tex0_cpsm(value), f::tex0_csm(value), f::tex0_cld(value));
            ++traffic_.tex0_writes;
            if (async_)
                async_->clut_load(value, regs_.r[R::TEXCLUT]);
            else
                mem_.clut_maybe_load(value, regs_.r[R::TEXCLUT]);
            return;
        case R::TEX2_1:
        case R::TEX2_2: {
            // TODO(verify): TEX2 rewrites the context's TEX0 PSM + CLUT fields
            // (ps2tek: "TEX2 is a subset of TEX0").
            const u32 t0 = R::TEX0_1 + (reg - R::TEX2_1);
            const u64 merged = (regs_.r[t0] & ~kTex2Mask) | (value & kTex2Mask);
            regs_.r[t0] = merged;
            LOG(gs, "TEX2_%u %016llx -> TEX0 PSM %02x CBP %04x CPSM %x CLD %u", reg - R::TEX2_1 + 1,
                static_cast<unsigned long long>(value), f::tex0_psm(merged), f::tex0_cbp(merged),
                f::tex0_cpsm(merged), f::tex0_cld(merged));
            ++traffic_.tex0_writes;
            if (async_)
                async_->clut_load(merged, regs_.r[R::TEXCLUT]);
            else
                mem_.clut_maybe_load(merged, regs_.r[R::TEXCLUT]);
            return;
        }
        case R::TRXDIR: {
            LOG(gs, "TRXDIR %llu BITBLTBUF %016llx TRXPOS %016llx TRXREG %016llx", static_cast<unsigned long long>(value & 3u),
                static_cast<unsigned long long>(regs_.r[R::BITBLTBUF]), static_cast<unsigned long long>(regs_.r[R::TRXPOS]),
                static_cast<unsigned long long>(regs_.r[R::TRXREG]));
            const u32 dir = static_cast<u32>(value & 3u);
            switch (dir) {
                case 0:
                    if (!GsMemory::trx_begin(trx_, 0, regs_.r[R::BITBLTBUF], regs_.r[R::TRXPOS],
                                             regs_.r[R::TRXREG])) {
                        LOG_ONCE(gs, "GS host->local transfer rejected (invalid PSM or empty region)");
                        g_counters.bump(Cat::gs_reg, kIdTrxBegin, "gs: TRXDIR 0 begin failed");
                    } else {
                        ++traffic_.images;
                    }
                    return;
                case 1:
                    // M8: a download (gs.h); the host reads it through the GIF.
                    if (!GsMemory::trx_begin(trx_, 1, regs_.r[R::BITBLTBUF], regs_.r[R::TRXPOS],
                                             regs_.r[R::TRXREG])) {
                        LOG_ONCE(gs, "GS local->host transfer rejected (invalid PSM or empty region)");
                        g_counters.bump(Cat::gs_reg, kIdTrxBegin, "gs: TRXDIR 1 begin failed");
                    } else {
                        ++traffic_.downloads;
                    }
                    return;
                case 2:
                    trx_ = GsMemory::Trx{};
                    ++traffic_.copies;
                    if (async_)
                        async_->copy_local(regs_.r[R::BITBLTBUF], regs_.r[R::TRXPOS], regs_.r[R::TRXREG]);
                    else
                        mem_.copy_local(regs_.r[R::BITBLTBUF], regs_.r[R::TRXPOS], regs_.r[R::TRXREG]);
                    return;
                default: trx_ = GsMemory::Trx{}; return;
            }
        }
        case R::HWREG: {
            u8 b[8];
            for (unsigned i = 0; i < 8; ++i) b[i] = static_cast<u8>(value >> (8 * i));
            if (image_write(std::span<const u8>(b, 8)) < 8) {
                LOG_ONCE(gs, "GS HWREG data outside an active host->local transfer dropped");
                g_counters.bump(Cat::gs_reg, kIdHwregDrop, "gs: HWREG data dropped");
            }
            return;
        }
        case R::SIGNAL: {
            const u64 id = value & 0xFFFFFFFFu, mask = value >> 32;
            const u64 sig = priv_.siglblid & G::siglblid::SIGID_MASK;
            priv_.siglblid = (priv_.siglblid & ~G::siglblid::SIGID_MASK) | ((sig & ~mask) | (id & mask));
            // TODO(verify): a SIGNAL while CSR.SIGNAL is still set stalls the
            // GS on hardware; here the new ID is taken at once.
            set_events(G::csr::SIGNAL);
            return;
        }
        case R::FINISH: set_events(G::csr::FINISH); return;
        case R::LABEL: {
            const u64 id = value & 0xFFFFFFFFu, mask = value >> 32;
            const u64 lbl = priv_.siglblid >> 32;
            const u64 nl = (lbl & ~mask) | (id & mask);
            priv_.siglblid = (priv_.siglblid & G::siglblid::SIGID_MASK) | (nl << 32);
            return;
        }
        default: return;  // stored only; consumed by the rasterizer / later milestones
    }
}

void Gs::vertex_kick(bool draw) {
    // The new vertex sits at queue_[queued_] (queued_ <= 2 between kicks).
    const u64 prim = regs_.r[R::PRIM];
    const u32 type = f::prim_type(prim);
    const u32 attr = static_cast<u32>(
        (f::prmodecont_ac(regs_.r[R::PRMODECONT]) ? prim : regs_.r[R::PRMODE]) & kAttrMask);
    ++strip_n_;

    Prim p;
    p.attr = attr;
    unsigned need = 0;
    switch (type) {
        case prim_type::POINT: need = 1; p.type = prim_type::POINT; break;
        case prim_type::LINE: need = 2; p.type = prim_type::LINE; break;
        case prim_type::LINE_STRIP: need = 2; p.type = prim_type::LINE; break;
        case prim_type::TRIANGLE: need = 3; p.type = prim_type::TRIANGLE; break;
        case prim_type::TRIANGLE_STRIP:
        case prim_type::TRIANGLE_FAN: need = 3; p.type = prim_type::TRIANGLE; break;
        case prim_type::SPRITE: need = 2; p.type = prim_type::SPRITE; break;
        default:
            LOG_ONCE(gs, "GS vertex with PRIM type 7 (prohibited): nothing drawn");
            g_counters.bump(Cat::gs_reg, kIdPrim7, "gs: PRIM type 7 vertex");
            queued_ = 0;
            return;
    }
    const unsigned have = queued_ + 1;
    if (have < need) {
        queued_ = have;
        return;
    }
    p.nverts = need;
    for (unsigned i = 0; i < need; ++i) p.v[i] = queue_[i];
    if (draw) {
        LOG(gs_prim, "%s attr %03x ctx %u v0 (%04x,%04x) rgba %02x%02x%02x%02x", prim_name(p.type), p.attr, p.ctx(),
            p.v[0].x, p.v[0].y, p.v[0].r, p.v[0].g, p.v[0].b, p.v[0].a);
        if (async_)
            async_->draw(p, regs_, Rasterizer::precheck(p, regs_));
        else
            raster_.draw(p, regs_, mem_);
        ++prims_drawn_;
    }
    // Advance the queue.
    switch (type) {
        case prim_type::LINE_STRIP:
            queue_[0] = queue_[1];
            queued_ = 1;
            break;
        case prim_type::TRIANGLE_STRIP:
            queue_[0] = queue_[1];
            queue_[1] = queue_[2];
            queued_ = 2;
            break;
        case prim_type::TRIANGLE_FAN:
            queue_[1] = queue_[2];  // vertex 0 stays the fan centre
            queued_ = 2;
            break;
        default: queued_ = 0; break;
    }
}

size_t Gs::image_write(std::span<const u8> bytes) {
    if (!trx_active()) return 0;
    if (async_) {
        // The cursor advances here (the GIF needs the count now); the GS
        // thread stores the same bytes from the same starting cursor.
        const GsMemory::Trx before = trx_;
        const size_t n = mem_.trx_write(trx_, bytes, false);
        async_->image(before, trx_, bytes.first(n));
        traffic_.image_bytes += n;
        return n;
    }
    const size_t n = mem_.trx_write(trx_, bytes);
    traffic_.image_bytes += n;
    return n;
}

size_t Gs::image_read(std::span<u8> out) {
    if (!download_active()) return 0;
    if (async_) {
        // The download reads memory: every earlier command's writes to the
        // pages it reads first.
        PageSet ps;
        pages::add_rect_wrap(ps, GsMemory::swz(trx_.psm, trx_.bp, trx_.bw), trx_.bp, trx_.x0, trx_.w, trx_.y0, trx_.h);
        async_->sync_read(ps, phase::GsWaitDownload);
    }
    const size_t n = mem_.trx_read(trx_, out);
    if (n) {
        ++traffic_.download_reads;
        traffic_.download_bytes += n;
    }
    return n;
}

bool Gs::bus_to_host() const { return (priv_.busdir & G::BUSDIR_DIR) != 0; }

// --- privileged registers ---------------------------------------------------------------

void Gs::attach(EeBus& bus) {
    bus.map_mmio(0x12000000u, 0x2000u, this);
    bus.map_mmio(0x92000000u, 0x2000u, this);
    bus.map_mmio(0xB2000000u, 0x2000u, this);
}

u64 Gs::csr() const {
    return (priv_.csr & ~(G::csr::FIFO_MASK | G::csr::REV_MASK | G::csr::ID_MASK)) | G::csr::FIFO_EMPTY | kCsrRevId;
}

void Gs::set_events(u64 bits) {
    const u64 before = priv_.csr & G::csr::EVENT_MASK;
    priv_.csr |= bits & G::csr::EVENT_MASK;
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
    v >>= (a & 7u) * 8u;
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
    if (reg != G::CSR) LOG(gs, "privileged write %08x <- %016llx (%u bytes)", a, static_cast<unsigned long long>(value), bytes);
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
        case G::EXTWRITE:
            merge(priv_.extwrite);
            // The feedback write (and its EDWINT) is not implemented.
            if (priv_.extwrite & G::EXTWRITE_WRITE) STUB("gs", "EXTWRITE feedback write");
            return;
        case G::BGCOLOR: merge(priv_.bgcolor); return;
        case G::CSR:
            // Events clear by writing 1; FLUSH is accepted (drawing is
            // synchronous, so it reads 0); FIELD/NFIELD/FIFO/REV/ID are
            // read-only.
            priv_.csr &= ~(val & G::csr::EVENT_MASK);
            if (val & G::csr::RESET) {
                // TODO(verify) extent: drawing state only; local memory, the
                // display (PCRTC) registers, CSR events, IMR and SIGLBLID stay.
                regs_ = GsRegs{};
                trx_ = GsMemory::Trx{};
                for (Vertex& v : queue_) v = Vertex{};
                queued_ = strip_n_ = 0;
            }
            return;
        case G::IMR: put_imr((priv_.imr & ~lane) | val); return;
        case G::BUSDIR:
            merge(priv_.busdir);  // M8: read by Gif::read_fifo (a download needs DIR = 1)
            return;
        case G::SIGLBLID: merge(priv_.siglblid); return;
        default:
            LOG_ONCE(gs, "GS privileged write of an unknown register (first: %08x)", a);
            g_counters.bump(Cat::unmapped, a, "gs.priv write");
            return;
    }
}

// --- timing -----------------------------------------------------------------------------

void Gs::on_vblank_start(u64 field) {
    // TODO(verify): FIELD and NFIELD both report the parity of the field
    // that starts at this vblank.
    if (field & 1)
        priv_.csr |= G::csr::FIELD | G::csr::NFIELD;
    else
        priv_.csr &= ~(G::csr::FIELD | G::csr::NFIELD);
    set_events(G::csr::VSINT);
}

void Gs::on_vblank_end(u64) {}

// --- save state -------------------------------------------------------------------------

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
        if (s.loading() && queued_ > 2) queued_ = 0;
        s.section_end();
    }
    regs_.serialize(s);
    priv_.serialize(s);
    trx_.serialize(s);
}

}  // namespace ps2::gs
