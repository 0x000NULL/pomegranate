// SPU2 registers, SPU RAM transfers (PIO, DMA, AutoDMA), the IRQA check,
// the per-sample mixer and save state. Voices: spu2_voice.cpp; reverb:
// spu2_reverb.cpp; primitives: spu2_dsp.h.
//
// Assumptions no allowed source states (TODO(verify) each):
//  - STATX: bit 7 reads 1 while ATTR selects a PIO/DMA transfer mode (bits
//    5..4 != 0; freesd's transfer-end handler waits for it to be 1 before
//    clearing the mode, Fantavision's libspu _spu_FiDMA likewise; freesd's
//    and libspu2's reset loops wait for STATX & 0x7FF == 0 after ATTR =
//    0x8000), bit 6 mirrors the latched IRQ flag, bit 10 (SD_IO_IN_PROCESS)
//    is always clear because PIO writes land at once.
//  - The IRQ flag stays latched (no new INTC pulses) until software clears
//    ATTR bit 6, which is what libsd/libspu2 do in their SPU interrupt
//    handlers; IRQINFO (0x7C2) bits 2/3 show the flagged cores (freesd's
//    Spu2Interrupt reads them).
//  - Writing ENDX (either half) clears that half (freesd writes 0).
//  - Writing ESA restarts the reverb work-area pointer at ESA.
//  - AutoDMA: setting a core's ADMAS bit resets its MEMIN state (both
//    halves empty, playing half 0). The port takes 1024-byte blocks (512
//    bytes left, 512 right; a shorter tail lands in order, left first) into
//    the free half, at most two ahead; the mixer plays a half at 48 kHz and,
//    when it is used up, frees it and kicks the IOP DMAC (so libsd/libspu's
//    per-transfer interrupts fire at the playback rate). With no data the
//    input reads 0 and the position holds (underrun, counted).
//  - ATTR bit 14 (SD_MUTE) is not applied: freesd sets it at init and never
//    clears it, so it cannot be a plain output mute.
//  - Core 1's external input is core 0's output (freesd comment on AVOL),
//    after core 0's master volume, regardless of ATTR bit 0.
//  - Core output L/R and voices 1 and 3 are captured into SPU RAM rings
//    (iop_regs.h spu2::capture); the sound data input areas are not
//    written.
#include "iop/spu2/spu2.h"

#include <algorithm>
#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"
#include "iop/spu2/spu2_dsp.h"

namespace ps2::iop {

using namespace spu2dsp;

namespace {
constexpr u32 kAddrMask = Spu2::kRamHalfwords - 1u;
constexpr u32 kVolBlock = spu2::vol::CORE0_BASE - spu2::BASE;  // 0x760
constexpr unsigned kDmaCh[2] = {dma::CH_SPU2_CORE0, dma::CH_SPU2_CORE1};
}  // namespace

unsigned Spu2::core_of(u32 addr) { return (addr - spu2::BASE) >= spu2::CORE_STRIDE ? 1u : 0u; }
u32 Spu2::core_offset(u32 addr) { return (addr - spu2::BASE) % spu2::CORE_STRIDE; }

u32 Spu2::Port::dma_to_device(const u8* src, u32 bytes) { return owner_.dma_write(core_, src, bytes); }
u32 Spu2::Port::dma_from_device(u8* dst, u32 bytes) { return owner_.dma_read(core_, dst, bytes); }

Spu2::Spu2(IopIntc& intc, const Cycles* clock)
    : intc_(intc), clock_(clock), ram_(new u8[kRamBytes]()), ports_{Port(*this, 0), Port(*this, 1)} {}
Spu2::~Spu2() { delete[] ram_; }

void Spu2::bind(Scheduler& sched) {
    sched_ = &sched;
    sched.bind(EventKind::Spu2Sample, this, &Spu2::on_event);
}

void Spu2::reset() {
    std::memset(regs_, 0, sizeof regs_);
    std::memset(ram_, 0, kRamBytes);
    tsa_[0] = tsa_[1] = 0;
    core_[0] = Core{};
    core_[1] = Core{};
    last_ = 0;
    samples_ = 0;
    keyons_ = 0;
    irqs_ = 0;
    if (sched_) sched_->cancel(event_);
    event_ = EventId{};
    event_at_ = -1;
    out_n_ = 0;
}

IopDmaPort& Spu2::port(unsigned core) { return ports_[core & 1u]; }

// --- register helpers --------------------------------------------------------

u16 Spu2::creg(unsigned c, u32 off) const { return reg(spu2::core::reg(c, off)); }
u32 Spu2::addr_pair(unsigned c, u32 off) const {
    return ((static_cast<u32>(creg(c, off)) & 0xFu) << 16) | creg(c, off + 2);
}
u32 Spu2::mask24(unsigned c, u32 off) const {
    return (static_cast<u32>(creg(c, off + 2) & 0xFFu) << 16) | creg(c, off);
}
u16 Spu2::vreg(unsigned c, unsigned v, u32 off) const { return reg(spu2::voice::reg(c, v, off)); }
u16 Spu2::volreg(unsigned c, u32 off) const { return reg(spu2::vol::base(c) + off); }

u16 Spu2::ram16(u32 hw) const {
    const u32 a = (hw & kAddrMask) * 2u;
    return static_cast<u16>(ram_[a] | (ram_[a + 1] << 8));
}
void Spu2::wram16(u32 hw, u16 v) {
    const u32 a = (hw & kAddrMask) * 2u;
    ram_[a] = static_cast<u8>(v);
    ram_[a + 1] = static_cast<u8>(v >> 8);
}

// --- IRQ -----------------------------------------------------------------------

void Spu2::check_irq(u32 hw, u32 len) {
    for (unsigned c = 0; c < 2; ++c) {
        if (!(creg(c, spu2::core::ATTR) & spu2::attr::IRQ_ENABLE)) continue;
        if (core_[c].irq_flag) continue;
        const u32 irqa = addr_pair(c, spu2::core::IRQA_HI) & kAddrMask;
        const u32 rel = (irqa - hw) & kAddrMask;
        if (rel >= len) continue;
        core_[c].irq_flag = 1;
        ++irqs_;
        LOG(spu2, "core %u IRQA %05x hit (access %05x+%u)", c, irqa, hw & kAddrMask, len);
        intc_.raise(intc::SPU);
    }
}

// --- transfers -----------------------------------------------------------------

u32 Spu2::dma_write(unsigned core, const u8* src, u32 bytes) {
    if (core_[core].adma.active) return adma_write(core, src, bytes);
    const u32 hw = tsa_[core] & kAddrMask;
    const u32 n = bytes / 2u;
    for (u32 i = 0; i < n; ++i) wram16(hw + i, static_cast<u16>(src[2 * i] | (src[2 * i + 1] << 8)));
    check_irq(hw, n);
    tsa_[core] = (hw + n) & kAddrMask;
    return bytes;
}

u32 Spu2::dma_read(unsigned core, u8* dst, u32 bytes) {
    const u32 hw = tsa_[core] & kAddrMask;
    const u32 n = bytes / 2u;
    for (u32 i = 0; i < n; ++i) {
        const u16 v = ram16(hw + i);
        dst[2 * i] = static_cast<u8>(v);
        dst[2 * i + 1] = static_cast<u8>(v >> 8);
    }
    check_irq(hw, n);
    tsa_[core] = (hw + n) & kAddrMask;
    return bytes;
}

u32 Spu2::adma_write(unsigned core, const u8* src, u32 bytes) {
    Adma& a = core_[core].adma;
    u32 taken = 0;
    while (taken < bytes && a.fill < 2) {
        const u32 n = std::min<u32>(bytes - taken, spu2::adma::BLOCK_BYTES);
        const u32 base = spu2::adma::memin(core) + a.wr * spu2::adma::HALF_SAMPLES;
        for (u32 i = 0; i < n / 2u; ++i) {
            const u32 hw = i < spu2::adma::HALF_SAMPLES ? base + i : base + spu2::adma::MEMIN_RIGHT + (i - spu2::adma::HALF_SAMPLES);
            wram16(hw, static_cast<u16>(src[taken + 2 * i] | (src[taken + 2 * i + 1] << 8)));
        }
        check_irq(base, spu2::adma::HALF_SAMPLES);
        check_irq(base + spu2::adma::MEMIN_RIGHT, spu2::adma::HALF_SAMPLES);
        a.wr ^= 1u;
        ++a.fill;
        ++a.blocks;
        taken += n;
    }
    if (taken) schedule_event();
    return taken;
}

void Spu2::write_admas(unsigned c, u16 value) {
    Adma& a = core_[c].adma;
    const bool on = (value & (1u << c)) != 0;
    if (value & spu2::adma::READ) STUB("iop.spu2", "ADMA read (ADMAS bit 2)");
    LOG(spu2, "core %u ADMAS <- %04x", c, value);
    if (on && !a.active) {
        a.active = 1;
        a.fill = a.rd = a.wr = 0;
        a.pos = 0;
    } else if (!on) {
        a.active = 0;
    }
    schedule_event();
}

// --- register file -------------------------------------------------------------

u32 Spu2::read(u32 addr, unsigned) {
    run_to(*clock_);
    const u32 a = addr - spu2::BASE;
    if (a >= kVolBlock) {
        if (a < kVolBlock + 2u * spu2::vol::CORE_STRIDE) {
            const unsigned c = (a - kVolBlock) / spu2::vol::CORE_STRIDE;
            const u32 off = (a - kVolBlock) % spu2::vol::CORE_STRIDE;
            if (off == spu2::vol::MVOLXL) return static_cast<u16>(core_[c].mvol[0].level);
            if (off == spu2::vol::MVOLXR) return static_cast<u16>(core_[c].mvol[1].level);
        }
        if (addr == spu2::spdif::IRQINFO)
            return static_cast<u32>((reg(addr) & ~0xCu) | (core_[0].irq_flag ? 4u : 0u) | (core_[1].irq_flag ? 8u : 0u));
        return reg(addr);
    }
    const unsigned c = core_of(addr);
    const u32 off = core_offset(addr);
    if (off < spu2::core::PMON_HI) {
        const unsigned v = off / spu2::voice::STRIDE;
        const Voice& V = core_[c].v[v];
        switch (off % spu2::voice::STRIDE) {
            case spu2::voice::ENVX: return static_cast<u32>(V.adsr.level);
            case spu2::voice::VOLXL: return static_cast<u16>(V.vol[0].level);
            case spu2::voice::VOLXR: return static_cast<u16>(V.vol[1].level);
            default: return reg(addr);
        }
    }
    if (off >= spu2::voice::ADDR_BLOCK_OFFSET && off < spu2::voice::ADDR_BLOCK_OFFSET + kVoices * spu2::voice::ADDR_STRIDE) {
        const u32 r = off - spu2::voice::ADDR_BLOCK_OFFSET;
        const Voice& V = core_[c].v[r / spu2::voice::ADDR_STRIDE];
        switch (r % spu2::voice::ADDR_STRIDE) {
            case spu2::voice::LSAX_HI: return (V.lsa >> 16) & 0xFu;
            case spu2::voice::LSAX_LO: return V.lsa & 0xFFFFu;
            case spu2::voice::NAX_HI: return (V.cur >> 16) & 0xFu;
            case spu2::voice::NAX_LO: return V.cur & 0xFFFFu;
            default: return reg(addr);
        }
    }
    switch (off) {
        case spu2::core::TSA_HI: return (tsa_[c] >> 16) & 0xFu;
        case spu2::core::TSA_LO: return tsa_[c] & 0xFFFFu;
        case spu2::core::DATA: {
            const u16 v = ram16(tsa_[c]);
            check_irq(tsa_[c], 1);
            tsa_[c] = (tsa_[c] + 1u) & kAddrMask;
            return v;
        }
        case spu2::core::ENDX_HI: return core_[c].endx & 0xFFFFu;
        case spu2::core::ENDX_LO: return (core_[c].endx >> 16) & 0xFFu;
        case spu2::core::STATX: {
            u32 v = 0;
            if (creg(c, spu2::core::ATTR) & spu2::attr::DMA_MASK) v |= 0x80u;
            if (core_[c].irq_flag) v |= 0x40u;
            return v;
        }
        default: break;
    }
    return reg(addr);
}

void Spu2::write(u32 addr, unsigned, u32 value) {
    run_to(*clock_);
    const u16 v16 = static_cast<u16>(value);
    const u32 a = addr - spu2::BASE;
    if (a >= kVolBlock) {
        reg(addr) = v16;
        return;
    }
    const unsigned c = core_of(addr);
    const u32 off = core_offset(addr);
    if (off < spu2::core::PMON_HI) {
        reg(addr) = v16;
        if (off % spu2::voice::STRIDE == spu2::voice::ENVX) core_[c].v[off / spu2::voice::STRIDE].adsr.level = v16 & 0x7FFF;
        return;
    }
    if (off >= spu2::voice::ADDR_BLOCK_OFFSET && off < spu2::voice::ADDR_BLOCK_OFFSET + kVoices * spu2::voice::ADDR_STRIDE) {
        reg(addr) = v16;
        const u32 r = off - spu2::voice::ADDR_BLOCK_OFFSET;
        const unsigned v = r / spu2::voice::ADDR_STRIDE;
        const u32 slot = r % spu2::voice::ADDR_STRIDE;
        if (slot == spu2::voice::LSAX_HI || slot == spu2::voice::LSAX_LO) {
            Voice& V = core_[c].v[v];
            const u32 hi_off = spu2::voice::ADDR_BLOCK_OFFSET + v * spu2::voice::ADDR_STRIDE + spu2::voice::LSAX_HI;
            V.lsa = addr_pair(c, hi_off) & kAddrMask;
            V.lsa_written = 1;
        }
        return;
    }
    switch (off) {
        case spu2::core::TSA_HI: tsa_[c] = ((static_cast<u32>(v16) & 0xFu) << 16) | (tsa_[c] & 0xFFFFu); return;
        case spu2::core::TSA_LO: tsa_[c] = (tsa_[c] & 0xF0000u) | v16; return;
        case spu2::core::DATA:
            wram16(tsa_[c], v16);
            check_irq(tsa_[c], 1);
            tsa_[c] = (tsa_[c] + 1u) & kAddrMask;
            return;
        case spu2::core::KON_HI: reg(addr) = v16; key_on(c, v16); return;
        case spu2::core::KON_LO: reg(addr) = v16; key_on(c, static_cast<u32>(v16 & 0xFFu) << 16); return;
        case spu2::core::KOFF_HI: reg(addr) = v16; key_off(c, v16); return;
        case spu2::core::KOFF_LO: reg(addr) = v16; key_off(c, static_cast<u32>(v16 & 0xFFu) << 16); return;
        case spu2::core::ENDX_HI: core_[c].endx &= ~0xFFFFu; return;
        case spu2::core::ENDX_LO: core_[c].endx &= 0xFFFFu; return;
        case spu2::core::STATX: return;  // read-only
        case spu2::core::ADMAS: reg(addr) = v16; write_admas(c, v16); return;
        case spu2::core::ATTR:
            reg(addr) = v16;
            if (!(v16 & spu2::attr::IRQ_ENABLE)) core_[c].irq_flag = 0;
            return;
        case spu2::core::ESA_HI:
        case spu2::core::ESA_LO:
            reg(addr) = v16;
            core_[c].rev.cur = addr_pair(c, spu2::core::ESA_HI) & kAddrMask;
            return;
        default: break;
    }
    reg(addr) = v16;
}

// --- time and mixing -------------------------------------------------------------

void Spu2::sample_tick() {
    s32 ext_l = 0, ext_r = 0;  // core 1's external input = core 0's output
    s32 out_l = 0, out_r = 0;
    for (unsigned c = 0; c < 2; ++c) {
        Core& k = core_[c];
        noise_tick(k, c);
        const s32 noise = static_cast<s16>(static_cast<u16>(k.noise));
        const u32 vmixl = mask24(c, spu2::core::VMIXL_HI), vmixr = mask24(c, spu2::core::VMIXR_HI);
        const u32 vmixel = mask24(c, spu2::core::VMIXEL_HI), vmixer = mask24(c, spu2::core::VMIXER_HI);
        s32 dry_l = 0, dry_r = 0, wet_l = 0, wet_r = 0;
        s32 prev = 0;
        s32 cap_v1 = 0, cap_v3 = 0;  // voice 1 and 3 after the envelope, 0 when off
        for (unsigned v = 0; v < kVoices; ++v) {
            if (!k.v[v].running) {
                prev = 0;
                continue;
            }
            const s32 s = voice_tick(c, v, prev, noise);
            prev = s;
            if (v == 1) cap_v1 = s;
            if (v == 3) cap_v3 = s;
            const s32 l = mul15(s, volume(c, v, 0));
            const s32 r = mul15(s, volume(c, v, 1));
            const u32 bit = 1u << v;
            if (vmixl & bit) dry_l += l;
            if (vmixr & bit) dry_r += r;
            if (vmixel & bit) wet_l += l;
            if (vmixer & bit) wet_r += r;
        }

        // Voice 1 and 3 capture rings (iop_regs.h spu2::capture), one
        // halfword a sample, written whether or not the voice plays.
        // After the envelope and before the volume, a 16-bit sample at a
        // time: PS1 lineage, psx-spx "SPU Memory layout" ("Voice 1 and 3
        // after ADSR processing", 1 KB = 200h samples each); the PS2 area
        // placement is iop_regs.h spu2::capture's open question.
        const u32 vcap = c * spu2::capture::CORE_STRIDE + (static_cast<u32>(samples_) & (spu2::capture::RING - 1u));
        wram16(vcap + spu2::capture::VOICE1, static_cast<u16>(sat16(cap_v1)));
        wram16(vcap + spu2::capture::VOICE3, static_cast<u16>(sat16(cap_v3)));
        check_irq(vcap + spu2::capture::VOICE1, 1);
        check_irq(vcap + spu2::capture::VOICE3, 1);

        // Sound data input (MEMIN, fed by AutoDMA).
        s32 in_l = 0, in_r = 0;
        Adma& a = k.adma;
        if (a.active) {
            if (a.fill) {
                const u32 base = spu2::adma::memin(c) + a.rd * spu2::adma::HALF_SAMPLES + a.pos;
                in_l = static_cast<s16>(ram16(base));
                in_r = static_cast<s16>(ram16(base + spu2::adma::MEMIN_RIGHT));
                check_irq(base, 1);
                if (++a.pos == spu2::adma::HALF_SAMPLES) {
                    a.pos = 0;
                    a.rd ^= 1u;
                    --a.fill;
                    if (dmac_) dmac_->kick(kDmaCh[c]);
                }
            } else {
                ++a.underruns;
            }
            in_l = mul15(in_l, static_cast<s16>(volreg(c, spu2::vol::BVOLL)));
            in_r = mul15(in_r, static_cast<s16>(volreg(c, spu2::vol::BVOLR)));
        }
        const s32 x_l = mul15(ext_l, static_cast<s16>(volreg(c, spu2::vol::AVOLL)));
        const s32 x_r = mul15(ext_r, static_cast<s16>(volreg(c, spu2::vol::AVOLR)));

        const u32 mmix = creg(c, spu2::core::MMIX);
        s32 ol = 0, orr = 0, fl = 0, fr = 0;
        if (mmix & spu2::mmix::VOICE_DRY_L) ol += dry_l;
        if (mmix & spu2::mmix::VOICE_DRY_R) orr += dry_r;
        if (mmix & spu2::mmix::VOICE_WET_L) fl += wet_l;
        if (mmix & spu2::mmix::VOICE_WET_R) fr += wet_r;
        if (mmix & spu2::mmix::IN_DRY_L) ol += in_l;
        if (mmix & spu2::mmix::IN_DRY_R) orr += in_r;
        if (mmix & spu2::mmix::IN_WET_L) fl += in_l;
        if (mmix & spu2::mmix::IN_WET_R) fr += in_r;
        if (mmix & spu2::mmix::EXT_DRY_L) ol += x_l;
        if (mmix & spu2::mmix::EXT_DRY_R) orr += x_r;
        if (mmix & spu2::mmix::EXT_WET_L) fl += x_l;
        if (mmix & spu2::mmix::EXT_WET_R) fr += x_r;

        if (creg(c, spu2::core::ATTR) & spu2::attr::EFFECTS) {
            reverb_tick(c, sat16(fl), sat16(fr));
        } else {
            k.rev.out_l = k.rev.out_r = 0;
        }
        ol += mul15(k.rev.out_l, static_cast<s16>(volreg(c, spu2::vol::EVOLL)));
        orr += mul15(k.rev.out_r, static_cast<s16>(volreg(c, spu2::vol::EVOLR)));

        // Output capture rings (iop_regs.h spu2::capture), before the master
        // volume (TODO(verify): psx-spx's CD capture is before volume). An
        // even sample is held and lands with the odd one as one 32-bit pair.
        const u32 pos = static_cast<u32>(samples_) & (spu2::capture::RING - 1u);
        if (!(pos & 1u)) {
            k.cap_hold[0] = static_cast<s16>(sat16(ol));
            k.cap_hold[1] = static_cast<s16>(sat16(orr));
        } else {
            const u32 cap = c * spu2::capture::CORE_STRIDE + pos - 1u;
            wram16(cap + spu2::capture::OUT_L, static_cast<u16>(k.cap_hold[0]));
            wram16(cap + spu2::capture::OUT_L + 1u, static_cast<u16>(sat16(ol)));
            wram16(cap + spu2::capture::OUT_R, static_cast<u16>(k.cap_hold[1]));
            wram16(cap + spu2::capture::OUT_R + 1u, static_cast<u16>(sat16(orr)));
            check_irq(cap + spu2::capture::OUT_L, 2);
            check_irq(cap + spu2::capture::OUT_R, 2);
        }

        const s32 fin_l = sat16(mul15(sat16(ol), master_volume(c, 0)));
        const s32 fin_r = sat16(mul15(sat16(orr), master_volume(c, 1)));
        ext_l = fin_l;
        ext_r = fin_r;
        out_l = fin_l;
        out_r = fin_r;
    }
    out_[out_n_ * 2] = static_cast<s16>(out_l);
    out_[out_n_ * 2 + 1] = static_cast<s16>(out_r);
    if (++out_n_ == kOutFrames) flush_output();
}

void Spu2::flush_output() {
    if (out_n_ && sink_) sink_->push(out_, out_n_);
    out_n_ = 0;
}

void Spu2::run_to(Cycles t) {
    if (t - last_ < kCyclesPerSample) return;
    while (t - last_ >= kCyclesPerSample) {
        last_ += kCyclesPerSample;
        ++samples_;
        sample_tick();
    }
    flush_output();
    schedule_event();
}

void Spu2::schedule_event() {
    if (!sched_) return;
    Cycles at = -1;
    for (unsigned c = 0; c < 2; ++c) {
        const Adma& a = core_[c].adma;
        if (!a.active || !a.fill) continue;
        const Cycles t = last_ + static_cast<Cycles>(spu2::adma::HALF_SAMPLES - a.pos) * kCyclesPerSample;
        if (at < 0 || t < at) at = t;
    }
    if (at == event_at_) return;
    sched_->cancel(event_);
    event_ = EventId{};
    event_at_ = at;
    if (at >= 0) event_ = sched_->schedule(EventKind::Spu2Sample, at);
}

void Spu2::on_event(void* self, u64, Cycles now) {
    auto* s = static_cast<Spu2*>(self);
    s->event_ = EventId{};
    s->event_at_ = -1;
    s->run_to(now);
    s->schedule_event();
}

// --- save state ------------------------------------------------------------------

namespace {
void ser_env(Stream& s, s32& level, u32& counter) {
    s.value(level);
    s.value(counter);
}
}  // namespace

void Spu2::serialize(Stream& s) {
    if (!s.section_begin("SPU2", 4)) return;
    s.array(regs_);
    s.bytes(ram_, kRamBytes);
    s.array(tsa_);
    for (Core& k : core_) {
        for (Voice& V : k.v) {
            s.value(V.cur);
            s.value(V.lsa);
            s.value(V.counter);
            if (s.loading() && V.counter >= (static_cast<u32>(std::size(V.buf)) << 12))
                s.fail("SPU2: voice pitch counter past its block");
            s.value(V.hist1);
            s.value(V.hist2);
            s.array(V.buf);
            s.value(V.tail);
            s.value(V.flags);
            u8 ph = static_cast<u8>(V.phase);
            s.value(ph);
            V.phase = static_cast<Phase>(ph);
            s.value(V.lsa_written);
            s.value(V.running);
            ser_env(s, V.adsr.level, V.adsr.counter);
            ser_env(s, V.vol[0].level, V.vol[0].counter);
            ser_env(s, V.vol[1].level, V.vol[1].counter);
            s.value(V.out);
        }
        ser_env(s, k.mvol[0].level, k.mvol[0].counter);
        ser_env(s, k.mvol[1].level, k.mvol[1].counter);
        s.value(k.endx);
        s.value(k.irq_flag);
        s.value(k.noise);
        s.value(k.noise_timer);
        s.value(k.rev.cur);
        s.value(k.rev.phase);
        s.value(k.rev.out_l);
        s.value(k.rev.out_r);
        s.value(k.rev.in_l);
        s.value(k.rev.in_r);
        s.value(k.adma.active);
        s.value(k.adma.fill);
        s.value(k.adma.rd);
        s.value(k.adma.wr);
        s.value(k.adma.pos);
        s.value(k.adma.blocks);
        s.value(k.adma.underruns);
        s.array(k.cap_hold);
    }
    s.value(last_);
    s.value(samples_);
    s.value(keyons_);
    s.value(irqs_);
    s.value(event_.slot);
    s.value(event_.gen);
    s.value(event_at_);
    s.section_end();
}

}  // namespace ps2::iop
