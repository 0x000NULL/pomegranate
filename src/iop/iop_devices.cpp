// IopTimers, Sio2, Spu2, UsbOhci: register-honest at M3 (see iop_devices.h).
// IopDebugExit is final (owned by an earlier lane).
#include "iop/iop_devices.h"

#include <algorithm>
#include <cstring>

#include "common/log.h"
#include "common/savestate.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"
#include "iop/iop_state.h"  // kEeCyclesPerInstr

namespace ps2::iop {

// --- IopTimers -------------------------------------------------------------------
//
// Every timer is a lazy counter on an integer (or, for timer 0's pixel
// clock, rational) tick grid, exactly like ee::EeTimers (ee_timers.cpp),
// with two scheduler events per timer so a late dispatch is still exact.
// Differences from the EE (all ps2tek "IOP Timers" / iop_regs.h namespace
// timer): no software counter-enable bit (every timer counts from reset -
// there is no `paused` state at all); MODE is read-clear for CMPF/OVFF
// (ps2tek: "cleared by reading MODE") instead of the EE's write-1-clear;
// IRQEN (mode bit 10) arms/disarms delivery per REPEAT/LEVL (one-shot,
// pulse-every-time, or toggle) instead of the EE's plain enable bits.
// GATE/GATM (external gate) and the HBLANK clock source (timers 1/3 with
// EXT set) are STUB-counted and fall back to counting ungated / on
// sysclock: IopTimers has no vblank/hblank pulse wired to it at M3 (its
// frozen constructor takes no VideoTiming), so modelling either exactly
// would need a public API change this milestone does not require.
namespace {
using namespace timer::mode;

constexpr EventKind timer_kind(unsigned n) { return static_cast<EventKind>(static_cast<u16>(EventKind::IopTimer0) + (n & 7u)); }
constexpr u32 kEvCompare = 0, kEvOverflow = 1;
/// Writable MODE bits from a plain register write: GATE..PRE2 (0..9) and
/// PRE45 (13..14). IRQEN(10)/CMPF(11)/OVFF(12) are handled separately.
constexpr u32 kModeWritable = 0x3FFu | PRE45_MASK;
/// EE cycles per tick of the fixed 13.5 MHz pixel clock: kEeHz / 13,500,000
/// reduced (294912000/13500000 = 8192/375). Timer 0 only; independent of
/// NTSC/PAL (pixel clock does not vary by region).
constexpr Rational kPixelClockTicks{8192, 375};

}  // namespace

IopTimers::IopTimers(Scheduler& sched, IopIntc& intc, const Cycles* clock) : sched_(&sched), intc_(intc), clock_(clock) {}

void IopTimers::bind(Scheduler& sched) {
    sched_ = &sched;
    for (unsigned n = 0; n < 6; ++n) sched.bind(timer_kind(n), this, &IopTimers::on_event);
}

void IopTimers::reset() {
    for (unsigned n = 0; n < 6; ++n) {
        sched_->cancel_all(timer_kind(n));
        t_[n] = Timer{};
    }
    for (unsigned n = 0; n < 6; ++n) reschedule(n, 0);
}

Cycles IopTimers::sysclock_period(unsigned n) const {
    if (n == 2) return (t_[2].mode & PRE2) ? kEeCyclesPerInstr * 8 : kEeCyclesPerInstr;
    if (n == 4 || n == 5) return kEeCyclesPerInstr * static_cast<Cycles>(PRESCALE_DIV[(t_[n].mode & PRE45_MASK) >> PRE45_SHIFT]);
    return kEeCyclesPerInstr;
}

s64 IopTimers::ticks_at(unsigned n, Cycles t) const {
    if (t < 0) return 0;
    if (n == 0 && (t_[0].mode & EXT)) {
        // Pixel clock (fixed 13.5 MHz): same split-division technique as
        // ee_timers.cpp's HBLANK branch, so a huge `t` never overflows.
        const s64 num = kPixelClockTicks.num, den = kPixelClockTicks.den;
        const s64 T = t + 1;
        const s64 q = T / num, r = T % num;
        return r == 0 ? q * den - 1 : q * den + (r * den - 1) / num;
    }
    return t / sysclock_period(n);
}

Cycles IopTimers::tick_time(unsigned n, s64 k) const {
    if (n == 0 && (t_[0].mode & EXT)) return kPixelClockTicks.nth(k);
    return k * sysclock_period(n);
}

u32 IopTimers::count_at_tick(unsigned n, s64 k) const {
    const Timer& t = t_[n];
    if (k < t.epoch_ticks) k = t.epoch_ticks;  // slice skew: an event older than the last anchor
    const u64 elapsed = static_cast<u64>(k - t.epoch_ticks);
    return static_cast<u32>((static_cast<u64>(t.base) + elapsed) & wrap_mask(n));
}

void IopTimers::anchor(unsigned n, s64 k, u32 count) {
    Timer& t = t_[n];
    t.base = count & wrap_mask(n);
    t.epoch_ticks = k;
}

void IopTimers::cancel_events(unsigned n) {
    Timer& t = t_[n];
    sched_->cancel(t.cmp_id);
    sched_->cancel(t.ovf_id);
    t.cmp_id = EventId{};
    t.ovf_id = EventId{};
}

void IopTimers::reschedule(unsigned n, s64 k) {
    Timer& t = t_[n];
    cancel_events(n);
    if (k < t.epoch_ticks) k = t.epoch_ticks;
    const u32 c = count_at_tick(n, k);
    const u64 mask = wrap_mask(n);
    u64 d_cmp = (static_cast<u64>(t.target) - c) & mask;
    if (d_cmp == 0) d_cmp = mask + 1u;
    const u64 d_ovf = mask + 1u - c;
    t.next_cmp_tick = k + static_cast<s64>(d_cmp);
    t.next_ovf_tick = k + static_cast<s64>(d_ovf);
    t.cmp_id = sched_->schedule(timer_kind(n), tick_time(n, t.next_cmp_tick), n | (kEvCompare << 8));
    t.ovf_id = sched_->schedule(timer_kind(n), tick_time(n, t.next_ovf_tick), n | (kEvOverflow << 8));
}

void IopTimers::on_event(void* self, u64 param, Cycles) {
    auto* self_t = static_cast<IopTimers*>(self);
    self_t->handle_event(static_cast<unsigned>(param & 0xFFu), static_cast<u32>((param >> 8) & 0xFFu));
}

void IopTimers::handle_event(unsigned n, u32 kind) {
    Timer& t = t_[n];
    const s64 k = kind == kEvOverflow ? t.next_ovf_tick : t.next_cmp_tick;
    const bool ovf = kind == kEvOverflow || t.next_ovf_tick == k;
    const bool cmp = kind == kEvCompare || t.next_cmp_tick == k;
    auto fire = [&](u32 enable_bit) {
        if ((t.mode & enable_bit) && (t.mode & IRQEN)) {
            intc_.raise(intc::timer_line(n));
            if (!(t.mode & REPEAT))
                t.mode &= ~IRQEN;  // one-shot: disarm until MODE/TARGET re-arms it
            else if (t.mode & LEVL)
                t.mode ^= IRQEN;  // level/toggle mode: flip armed state each occurrence
            // REPEAT && !LEVL: stays armed (pulses every occurrence)
        }
    };
    if (ovf) {
        t.mode |= OVFF;
        anchor(n, k, 0);
        LOG(timer, "IOP T%u overflow at tick %lld", n, static_cast<long long>(k));
        fire(OVFE);  // TODO(verify): overflow gated by IRQEN like compare - ps2tek only states the compare rule explicitly
    }
    if (cmp) {
        t.mode |= CMPF;
        LOG(timer, "IOP T%u compare %08x at tick %lld", n, t.target, static_cast<long long>(k));
        if (t.mode & ZRET) anchor(n, k, 0);
        fire(CMPE);
    }
    reschedule(n, k);
}

u32 IopTimers::read_mode(unsigned n) {
    Timer& t = t_[n];
    const u32 v = t.mode;
    t.mode &= ~(CMPF | OVFF);  // ps2tek: "cleared by reading MODE"
    return v;
}

void IopTimers::write_mode(unsigned n, u32 v) {
    Timer& t = t_[n];
    if (v & GATE) STUB("iop.timer", "GATE (external gate input not modelled: counts ungated)");
    if ((v & EXT) && (n == 1 || n == 3)) STUB("iop.timer", "HBLANK clock source not modelled (counts sysclock)");
    const u32 status_flags = t.mode & (CMPF | OVFF);  // only a MODE *read* clears these
    t.mode = (v & kModeWritable) | status_flags | IRQEN;  // a MODE write re-arms IRQEN
    const s64 k = now_ticks(n);
    anchor(n, k, 0);  // ps2tek: "Writing MODE resets COUNT to 0"
    reschedule(n, k);
}

void IopTimers::write_target(unsigned n, u32 v) {
    Timer& t = t_[n];
    t.target = v & wrap_mask(n);
    if (!(t.mode & LEVL)) t.mode |= IRQEN;  // ps2tek: "A TARGET write sets bit 10 unless LEVL is set"
    reschedule(n, now_ticks(n));
}

namespace {
bool timer_reg(u32 a, unsigned& n, u32& reg) {
    if (a >= timer::BASE_16BIT && a < timer::BASE_16BIT + 3u * timer::STRIDE) {
        n = (a - timer::BASE_16BIT) / timer::STRIDE;
        reg = (a - timer::BASE_16BIT) % timer::STRIDE;
        return true;
    }
    if (a >= timer::BASE_32BIT && a < timer::BASE_32BIT + 3u * timer::STRIDE) {
        n = 3u + (a - timer::BASE_32BIT) / timer::STRIDE;
        reg = (a - timer::BASE_32BIT) % timer::STRIDE;
        return true;
    }
    return false;
}
}  // namespace

u32 IopTimers::read(u32 addr, unsigned) {
    unsigned n;
    u32 reg;
    if (!timer_reg(addr & ~3u, n, reg)) return unimpl_read(addr);
    switch (reg) {
        case timer::COUNT: return count_at_tick(n, now_ticks(n));
        case timer::MODE: return read_mode(n);
        case timer::TARGET: return t_[n].target;
        default: return unimpl_read(addr);
    }
}

void IopTimers::write(u32 addr, unsigned, u32 value) {
    unsigned n;
    u32 reg;
    if (!timer_reg(addr & ~3u, n, reg)) {
        unimpl_write(addr, value);
        return;
    }
    switch (reg) {
        case timer::COUNT: {
            const s64 k = now_ticks(n);
            anchor(n, k, value & wrap_mask(n));
            reschedule(n, k);
            return;
        }
        case timer::MODE: write_mode(n, value); return;
        case timer::TARGET: write_target(n, value); return;
        default: unimpl_write(addr, value); return;
    }
}

void IopTimers::serialize(Stream& s) {
    if (s.section_begin("ITMR", 1)) {
        for (auto& t : t_) {
            s.value(t.mode);
            s.value(t.target);
            s.value(t.base);
            s.value(t.epoch_ticks);
            s.value(t.next_cmp_tick);
            s.value(t.next_ovf_tick);
            s.value(t.cmp_id.slot);
            s.value(t.cmp_id.gen);
            s.value(t.ovf_id.slot);
            s.value(t.ovf_id.gen);
        }
        s.section_end();
    }
}

// --- Sio2 -------------------------------------------------------------------------------
//
// No memory card / pad protocol at M3 (that is M6): every started transfer
// answers as if nothing were plugged into any port. RECV1's "no device"
// pattern and the FIFO_OUT/ch12 0xFF fill are what ps2sdk's sio2man /
// padman / mcman probes actually check during their (successful) init, so
// this is enough for those drivers to get past detection without a real
// peripheral.

u32 Sio2::InPort::dma_to_device(const u8*, u32 bytes) {
    owner_.in_count_ += bytes;
    return bytes;
}
u32 Sio2::InPort::dma_from_device(u8*, u32) { return 0; }
u32 Sio2::OutPort::dma_to_device(const u8*, u32 bytes) { return bytes; }
u32 Sio2::OutPort::dma_from_device(u8* dst, u32 bytes) {
    std::memset(dst, 0xFF, bytes);
    owner_.out_pos_ += bytes;
    return bytes;
}

Sio2::Sio2(IopIntc& intc) : intc_(intc) {}

void Sio2::reset() {
    std::memset(send3_, 0, sizeof send3_);
    std::memset(send1_, 0, sizeof send1_);
    std::memset(send2_, 0, sizeof send2_);
    std::memset(fifo_out_, 0xFF, sizeof fifo_out_);
    ctrl_ = sio2::CTRL_RESET_VALUE;
    recv1_ = sio2::recv1::VALUE_DISCONNECTED;
    recv2_ = 0;
    recv3_ = 0;
    istat_ = 0;
    out_len_ = out_pos_ = in_count_ = 0;
}

IopDmaPort& Sio2::in_port() { return in_port_; }
IopDmaPort& Sio2::out_port() { return out_port_; }

void Sio2::complete_transfer() {
    u32 total = 0;
    for (u32 v : send3_) total += sio2::send3::rx_size(v);
    out_len_ = std::min(total, static_cast<u32>(sizeof fifo_out_));
    out_pos_ = 0;
    ctrl_ &= ~sio2::ctrl::START;  // momentary trigger, like real "start transfer" bits elsewhere
    istat_ |= sio2::istat::TR_COMP;
    LOG(sio2, "iop sio2 transfer complete, %u expected reply bytes (no device on any port)", total);
    if (ctrl_ & sio2::ctrl::TR_COMP_INTR_EN) intc_.raise(intc::SIO2);
}

u32 Sio2::read(u32 addr, unsigned) {
    switch (addr) {
        case sio2::FIFO_OUT: return 0xFFu;  // "no device": every reply byte is 0xFF
        case sio2::RECV1: return recv1_;
        case sio2::RECV2: return recv2_;
        case sio2::RECV3: return recv3_;
        case sio2::ISTAT: return istat_;
        case sio2::CTRL: return ctrl_;
        default: break;
    }
    const u32 a = addr & ~3u;
    if (a >= sio2::SEND3 && a < sio2::SEND3 + sio2::SEND3_COUNT * 4u) return send3_[(a - sio2::SEND3) / 4u];
    if (a >= sio2::SEND1 && a < sio2::SEND1 + sio2::NUM_PORTS * sio2::PORT_CTRL_STRIDE) {
        const unsigned port = (a - sio2::SEND1) / sio2::PORT_CTRL_STRIDE;
        return (a & 4u) ? send2_[port] : send1_[port];
    }
    return unimpl_read(addr);
}

void Sio2::write(u32 addr, unsigned, u32 value) {
    switch (addr) {
        case sio2::FIFO_IN: ++in_count_; return;
        case sio2::CTRL: {
            const bool was_start = (ctrl_ & sio2::ctrl::START) != 0;
            ctrl_ = value;
            if (value & sio2::ctrl::RESET_FIFOS) {
                std::memset(fifo_out_, 0xFF, sizeof fifo_out_);
                out_len_ = out_pos_ = in_count_ = 0;
            }
            if (!was_start && (value & sio2::ctrl::START)) complete_transfer();
            return;
        }
        case sio2::ISTAT: istat_ &= ~value; return;  // ps2sdk: read then write back to clear
        case sio2::RECV1:
        case sio2::RECV2:
        case sio2::RECV3: return;  // read-only status
        default: break;
    }
    const u32 a = addr & ~3u;
    if (a >= sio2::SEND3 && a < sio2::SEND3 + sio2::SEND3_COUNT * 4u) {
        send3_[(a - sio2::SEND3) / 4u] = value;
        return;
    }
    if (a >= sio2::SEND1 && a < sio2::SEND1 + sio2::NUM_PORTS * sio2::PORT_CTRL_STRIDE) {
        const unsigned port = (a - sio2::SEND1) / sio2::PORT_CTRL_STRIDE;
        if (a & 4u)
            send2_[port] = value;
        else
            send1_[port] = value;
        return;
    }
    unimpl_write(addr, value);
}

void Sio2::serialize(Stream& s) {
    if (s.section_begin("SIO2", 1)) {
        s.array(send3_);
        s.array(send1_);
        s.array(send2_);
        s.value(ctrl_);
        s.value(recv1_);
        s.value(recv2_);
        s.value(recv3_);
        s.value(istat_);
        s.value(out_len_);
        s.value(out_pos_);
        s.value(in_count_);
        s.section_end();
    }
}

// --- Spu2 -------------------------------------------------------------------------------

unsigned Spu2::core_of(u32 addr) { return (addr - mem::SPU2_BASE) >= spu2::CORE_STRIDE ? 1u : 0u; }
u32 Spu2::core_offset(u32 addr) { return (addr - mem::SPU2_BASE) % spu2::CORE_STRIDE; }

u32 Spu2::Port::dma_to_device(const u8* src, u32 bytes) { return owner_.dma_write(core_, src, bytes); }
u32 Spu2::Port::dma_from_device(u8* dst, u32 bytes) { return owner_.dma_read(core_, dst, bytes); }

Spu2::Spu2(IopIntc& intc) : intc_(intc), ram_(new u8[kRamBytes]()), ports_{Port(*this, 0), Port(*this, 1)} {}
Spu2::~Spu2() { delete[] ram_; }

void Spu2::reset() {
    std::memset(regs_, 0, sizeof regs_);
    std::memset(ram_, 0, kRamBytes);
    tsa_[0] = tsa_[1] = 0;
}

IopDmaPort& Spu2::port(unsigned core) { return ports_[core & 1u]; }

void Spu2::check_irq(unsigned core, u32 byte_addr, u32 len) {
    // M5: gated by CORE_ATTR bit 6 (ps2sdk libsd-common.h SD_ENABLE_IRQ).
    // Without the gate every DMA over IRQA 0 fired INTC SPU, and Fantavision's
    // libspu called its (unset) IRQ callback through address 0.
    const u32 idx_attr = (spu2::core::reg(core, spu2::core::ATTR) - mem::SPU2_BASE) >> 1;
    if (!(regs_[idx_attr] & kAttrIrqEnable)) return;
    const u32 idx_hi = (spu2::core::reg(core, spu2::core::IRQA_HI) - mem::SPU2_BASE) >> 1;
    const u32 idx_lo = (spu2::core::reg(core, spu2::core::IRQA_LO) - mem::SPU2_BASE) >> 1;
    const u32 irqa = ((static_cast<u32>(regs_[idx_hi]) << 16) | regs_[idx_lo]) & (kRamBytes - 1u);
    if (irqa >= byte_addr && irqa < byte_addr + len) intc_.raise(intc::SPU);
}

u32 Spu2::dma_write(unsigned core, const u8* src, u32 bytes) {
    const u32 a = tsa_[core] & (kRamBytes - 1u);
    for (u32 i = 0; i < bytes; ++i) ram_[(a + i) & (kRamBytes - 1u)] = src[i];
    check_irq(core, a, bytes);
    tsa_[core] += bytes;
    return bytes;
}

u32 Spu2::dma_read(unsigned core, u8* dst, u32 bytes) {
    const u32 a = tsa_[core] & (kRamBytes - 1u);
    for (u32 i = 0; i < bytes; ++i) dst[i] = ram_[(a + i) & (kRamBytes - 1u)];
    tsa_[core] += bytes;
    return bytes;
}

u32 Spu2::read(u32 addr, unsigned) {
    const unsigned c = core_of(addr);
    switch (core_offset(addr)) {
        case spu2::core::TSA_HI: return (tsa_[c] >> 16) & 0xFFFFu;
        case spu2::core::TSA_LO: return tsa_[c] & 0xFFFFu;
        case spu2::core::DATA: {
            const u32 a = tsa_[c] & (kRamBytes - 1u);
            u16 v;
            std::memcpy(&v, ram_ + a, 2);
            tsa_[c] += 2u;
            return v;
        }
        case spu2::core::STATX: {
            // Transfers complete at once, so the status always reads idle:
            // bit 10 (ps2sdk libsd-common.h SD_IO_IN_PROCESS) clear, bit 7
            // set. Bit 7 is undocumented; Fantavision's libspu transfer-end
            // handler (_spu_FiDMA) waits up to 16M polls for it to become 1
            // after a DMA, so 1 = "ready" (TODO(verify)).
            const u32 idx = ((addr - mem::SPU2_BASE) >> 1) & 0x3FFu;
            return static_cast<u32>((regs_[idx] & ~0x480u) | 0x80u);
        }
        default: break;
    }
    const u32 idx = ((addr - mem::SPU2_BASE) >> 1) & 0x3FFu;
    return regs_[idx];
}

void Spu2::write(u32 addr, unsigned, u32 value) {
    const unsigned c = core_of(addr);
    switch (core_offset(addr)) {
        case spu2::core::TSA_HI: tsa_[c] = (tsa_[c] & 0x0000FFFFu) | ((value & 0xFFFFu) << 16); return;
        case spu2::core::TSA_LO: tsa_[c] = (tsa_[c] & 0xFFFF0000u) | (value & 0xFFFFu); return;
        case spu2::core::DATA: {
            const u32 a = tsa_[c] & (kRamBytes - 1u);
            const u16 v16 = static_cast<u16>(value);
            std::memcpy(ram_ + a, &v16, 2);
            check_irq(c, a, 2);
            tsa_[c] += 2u;
            return;
        }
        case spu2::core::ADMAS:
            LOG(spu2, "core %u ADMAS <- %04x", c, value & 0xFFFFu);
            STUB("iop.spu2", "ADMA streaming not modelled");
            break;
        default: break;
    }
    const u32 idx = ((addr - mem::SPU2_BASE) >> 1) & 0x3FFu;
    regs_[idx] = static_cast<u16>(value);
}

void Spu2::serialize(Stream& s) {
    if (s.section_begin("SPU2", 1)) {
        s.array(regs_);
        s.bytes(ram_, kRamBytes);
        s.array(tsa_);
        s.section_end();
    }
}

// --- UsbOhci --------------------------------------------------------------------------
//
// A generic OHCI 1.0a register file (see iop_regs.h usb::ohci) with nothing
// plugged in: HcRevision and HcRhDescriptorA.NDP are fixed, HCR
// self-clears (the "reset" is instantaneous), the two root-hub port status
// registers always read "not connected", everything else is plain
// store/readback (STUB-counted: it is protocol-honest, not a real
// controller). The USB INTC line (22) is never raised.

void UsbOhci::reset() {
    std::memset(regs_, 0, sizeof regs_);
    regs_[usb::ohci::HC_REVISION / 4] = usb::ohci::REVISION_1_0;
    regs_[usb::ohci::HC_RH_DESCRIPTOR_A / 4] = usb::ohci::RH_DESCRIPTOR_A_NDP;
}

u32 UsbOhci::read(u32 addr, unsigned) {
    const u32 idx = ((addr - usb::BASE) >> 2) & 0x3Fu;
    return regs_[idx];
}

void UsbOhci::write(u32 addr, unsigned, u32 value) {
    const u32 off = (addr - usb::BASE) & ~3u;
    const u32 idx = (off >> 2) & 0x3Fu;
    if (off == usb::ohci::HC_REVISION) {
        STUB("iop.usb", "write to HcRevision ignored (fixed 0x10)");
        return;
    }
    if (off == usb::ohci::HC_RH_DESCRIPTOR_A) {
        STUB("iop.usb", "write to HcRhDescriptorA ignored (NDP fixed at 2; no other field is modelled)");
        return;
    }
    if (off == usb::ohci::HC_COMMAND_STATUS) {
        if (value & usb::ohci::COMMAND_STATUS_HCR) STUB("iop.usb", "HostControllerReset (completes instantly)");
        regs_[idx] = value & ~usb::ohci::COMMAND_STATUS_HCR;  // HCR self-clears
        return;
    }
    if (off == usb::ohci::HC_RH_PORT_STATUS1 || off == usb::ohci::HC_RH_PORT_STATUS2) {
        STUB("iop.usb", "root hub port status write: no device ever connects");
        regs_[idx] = 0;
        return;
    }
    STUB("iop.usb", "generic OHCI register store/readback");
    regs_[idx] = value;
}

void UsbOhci::serialize(Stream& s) {
    if (s.section_begin("USBO", 1)) {
        s.array(regs_);
        s.section_end();
    }
}

// --- IopDebugExit --------------------------------------------------------------------

u32 IopDebugExit::read(u32, unsigned) { return 0; }

void IopDebugExit::write(u32 addr, unsigned bytes, u32 value) {
    if ((addr & ~3u) != debug::EXIT_PORT || bytes != 4) return;
    exited_ = true;
    code_ = static_cast<s32>(value);
    LOG(iop_cpu, "IOP exit port: code %d", code_);
    if (sink_.fn) sink_.fn(sink_.self, code_);
}

void IopDebugExit::serialize(Stream& s) {
    if (s.section_begin("IDBX", 1)) {
        u8 e = exited_ ? 1 : 0;
        s.value(e);
        exited_ = e != 0;
        s.value(code_);
        s.section_end();
    }
}

}  // namespace ps2::iop
