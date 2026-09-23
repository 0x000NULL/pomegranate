// IOP INTC, DMAC, Timers, SIO2, SPU2 and USB OHCI: register rules and
// serialization of every device (lane I; IopIoHub/IopDebugExit are earlier
// lanes' work and already have their own coverage).
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <vector>

#include "common/counters.h"
#include "common/memory.h"
#include "common/savestate.h"
#include "common/scheduler.h"
#include "iop/iop_devices.h"
#include "iop/iop_dmac.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"
#include "iop/iop_state.h"

using namespace ps2;
using namespace ps2::iop;

namespace {

struct IrqRec {
    bool level = false;
    int rises = 0;
};
void irq_fn(void* self, bool level) {
    auto* r = static_cast<IrqRec*>(self);
    if (level && !r->level) ++r->rises;
    r->level = level;
}

/// A recording device port for IopDmac transfer-engine tests.
struct RecordPort final : IopDmaPort {
    std::vector<u8> received;
    std::vector<u8> to_hand_back;  ///< pattern dma_from_device() fills with
    bool done_called = false;
    u32 dma_to_device(const u8* src, u32 bytes) override {
        received.assign(src, src + bytes);
        return bytes;
    }
    u32 dma_from_device(u8* dst, u32 bytes) override {
        for (u32 i = 0; i < bytes; ++i) dst[i] = to_hand_back.empty() ? 0xAAu : to_hand_back[i % to_hand_back.size()];
        return bytes;
    }
    void dma_done() override { done_called = true; }
};

/// Every device lane I owns, wired to one Scheduler/IopIntc, like
/// ee_timers_test.cpp's Fix.
struct Fix {
    Scheduler sched;
    Cycles clock = 0;
    IrqRec rec;
    IopIntc intc;
    IopMemory mem;
    IopDmac dmac;
    IopTimers timers;
    Sio2 sio2;
    Spu2 spu2;
    UsbOhci usb;

    Fix() : intc(CoreLine{&rec, &irq_fn}), dmac(sched, intc, mem), timers(sched, intc, &clock), sio2(intc), spu2(intc) {
        intc.reset();
        // I_MASK gates whether a raised line ever reaches the CoreLine (real
        // hardware semantics - see "IOP devices: INTC ..." below); tests in
        // this file care about "did the device raise its line", not about
        // I_MASK bookkeeping, so unmask everything once, here.
        intc.set_mask(0xFFFFFFFFu);
        dmac.bind(sched);
        dmac.reset();
        timers.bind(sched);
        timers.reset();
        sio2.reset();
        spu2.reset();
        usb.reset();
        g_counters.clear();
    }

    void advance(Cycles t) {
        clock = t;
        sched.advance_to(t);
    }
    void run(Cycles delta) { advance(clock + delta); }
};

}  // namespace

// --- IopIntc -------------------------------------------------------------------------

TEST_CASE("IOP devices: INTC I_STAT write-0-clears, I_MASK plain, level = ctrl && (stat & mask)") {
    Fix f;
    f.intc.set_mask(1u << intc::SPU);
    f.intc.write(intc::I_CTRL, 4, 1);  // ensure global enable
    f.intc.raise(intc::SPU);
    CHECK((f.intc.stat() & (1u << intc::SPU)) != 0);
    CHECK(f.rec.rises == 1);
    CHECK(f.rec.level);
    // Write 0 to the SPU bit (others 1) acknowledges it; a game does
    // `I_STAT &= ~bit` which is exactly this.
    f.intc.write(intc::I_STAT, 4, ~(1u << intc::SPU));
    CHECK((f.intc.stat() & (1u << intc::SPU)) == 0);
    CHECK_FALSE(f.rec.level);
}

TEST_CASE("IOP devices: INTC I_CTRL read returns the value and clears it") {
    Fix f;
    f.intc.write(intc::I_CTRL, 4, 1);
    CHECK(f.intc.read(intc::I_CTRL, 4) == 1u);
    CHECK(f.intc.read(intc::I_CTRL, 4) == 0u);  // cleared by the read
}

TEST_CASE("IOP devices: INTC serialize round trip") {
    Fix f;
    f.intc.set_mask(0x1234u);
    f.intc.raise(intc::SIO2);
    MemoryStream save;
    f.intc.serialize(save);
    REQUIRE(save.ok());
    Fix g;
    MemoryStream load(save.data());
    g.intc.serialize(load);
    REQUIRE(load.ok());
    CHECK(g.intc.mask() == 0x1234u);
    CHECK((g.intc.stat() & (1u << intc::SIO2)) != 0);
}

// --- IopDmac ---------------------------------------------------------------------------

namespace {
void dmac_enable_all(Fix& f, unsigned ch) {
    f.dmac.write(dma::DMACEN, 4, dma::dmacen::ENABLE);
    f.dmac.write(dma::DMACINTEN, 4, dma::dmacinten::CHANNEL_IRQ_ENABLE);
    const u32 dpcr_reg = dma::uses_dpcr2(ch) ? dma::DPCR2 : dma::DPCR;
    f.dmac.write(dpcr_reg, 4, dma::dpcr_enable_bit(ch));
    if (ch < 7) {
        f.dmac.write(dma::DICR, 4, dma::dicr::mask_bit(ch) | dma::dicr::MASTER_ENABLE);
    } else {
        f.dmac.write(dma::DICR, 4, dma::dicr::MASTER_ENABLE);
        f.dmac.write(dma::DICR2, 4, dma::dicr2::mask_bit(ch));
    }
}
}  // namespace

TEST_CASE("IOP devices: DMAC channel with no port completes immediately and is STUB-counted") {
    Fix f;
    dmac_enable_all(f, dma::CH_MDEC_IN);  // never attached a port
    const u32 base = dma::channel_base(dma::CH_MDEC_IN);
    f.dmac.write(base + dma::BCR, 4, 4);
    f.dmac.write(base + dma::CHCR, 4, dma::chcr::START);
    CHECK_FALSE(f.dmac.busy(dma::CH_MDEC_IN));
    CHECK(g_counters.get(Cat::stub, fnv1a32("iop.dmac: channel start with no attached device port")) == 1);
}

TEST_CASE("IOP devices: DMAC channel with a port transfers after a duration proportional to words") {
    Fix f;
    RecordPort port;
    f.dmac.attach_port(dma::CH_SPU2_CORE0, &port);
    dmac_enable_all(f, dma::CH_SPU2_CORE0);
    const u32 base = dma::channel_base(dma::CH_SPU2_CORE0);
    for (u32 i = 0; i < 4; ++i) std::memcpy(f.mem.ram + i * 4, &i, 4);
    f.dmac.write(base + dma::MADR, 4, 0);
    f.dmac.write(base + dma::BCR, 4, 4);  // burst, 4 words
    f.dmac.write(base + dma::CHCR, 4, dma::chcr::START | dma::chcr::DIR);  // memory -> device
    CHECK(f.dmac.busy(dma::CH_SPU2_CORE0));
    CHECK(port.received.empty());
    f.run(4 * 8 - 1);
    CHECK(f.dmac.busy(dma::CH_SPU2_CORE0));  // not yet
    f.run(1);
    CHECK_FALSE(f.dmac.busy(dma::CH_SPU2_CORE0));
    REQUIRE(port.received.size() == 16);
    u32 v;
    std::memcpy(&v, port.received.data(), 4);
    CHECK(v == 0u);
    std::memcpy(&v, port.received.data() + 12, 4);
    CHECK(v == 3u);
    CHECK(port.done_called);
    CHECK(f.dmac.madr(dma::CH_SPU2_CORE0) == 16u);
}

TEST_CASE("IOP devices: DMAC DICR flag is only latched when that channel's MASK bit is set [hw]") {
    Fix f;
    RecordPort port;
    f.dmac.attach_port(dma::CH_SPU2_CORE0, &port);
    f.dmac.write(dma::DMACEN, 4, dma::dmacen::ENABLE);
    f.dmac.write(dma::DPCR, 4, dma::dpcr_enable_bit(dma::CH_SPU2_CORE0));
    // MASK bit for channel 4 left clear.
    const u32 base = dma::channel_base(dma::CH_SPU2_CORE0);
    f.dmac.write(base + dma::BCR, 4, 1);
    f.dmac.write(base + dma::CHCR, 4, dma::chcr::START | dma::chcr::DIR);
    f.run(1 * 8);
    CHECK((f.dmac.read(dma::DICR, 4) & dma::dicr::flag_bit(dma::CH_SPU2_CORE0)) == 0u);
    CHECK(f.rec.rises == 0);
}

TEST_CASE("IOP devices: DMAC master flag rises INTC line DMA(3) only when MASTER_ENABLE and a flag are both set") {
    Fix f;
    RecordPort port;
    f.dmac.attach_port(dma::CH_SPU2_CORE0, &port);
    dmac_enable_all(f, dma::CH_SPU2_CORE0);
    const u32 base = dma::channel_base(dma::CH_SPU2_CORE0);
    f.dmac.write(base + dma::BCR, 4, 1);
    f.dmac.write(base + dma::CHCR, 4, dma::chcr::START | dma::chcr::DIR);
    f.run(8);
    CHECK((f.dmac.read(dma::DICR, 4) & dma::dicr::flag_bit(dma::CH_SPU2_CORE0)) != 0u);
    CHECK((f.dmac.read(dma::DICR, 4) & dma::dicr::MASTER_FLAG) != 0u);
    CHECK(f.rec.rises == 1);
    CHECK((f.intc.stat() & (1u << intc::DMA)) != 0);
}

TEST_CASE("IOP devices: DMAC DPCR-disabled channel stalls (stays busy) and is STUB-counted") {
    Fix f;
    // DMACEN left disabled entirely.
    const u32 base = dma::channel_base(dma::CH_MDEC_IN);
    f.dmac.write(base + dma::CHCR, 4, dma::chcr::START);
    CHECK(f.dmac.busy(dma::CH_MDEC_IN));
    CHECK(g_counters.get(Cat::stub, fnv1a32("iop.dmac: channel start with DPCR/DMACEN disabled")) == 1);
}

TEST_CASE("IOP devices: DMAC serialize round trip (registers)") {
    Fix f;
    f.dmac.write(dma::DPCR, 4, 0x1234u);
    f.dmac.write(dma::channel_base(2) + dma::MADR, 4, 0x40u);
    MemoryStream save;
    f.dmac.serialize(save);
    REQUIRE(save.ok());
    IopMemory mem2;
    IopIntc intc2(CoreLine{});
    IopDmac dmac2(f.sched, intc2, mem2);
    MemoryStream load(save.data());
    dmac2.serialize(load);
    REQUIRE(load.ok());
    CHECK(dmac2.read(dma::DPCR, 4) == 0x1234u);
    CHECK(dmac2.madr(2) == 0x40u);
}

// --- IopTimers ---------------------------------------------------------------------------

namespace {
u32 t_count(Fix& f, unsigned n) { return f.timers.read(timer::base(n) + timer::COUNT, 4); }
u32 t_mode(Fix& f, unsigned n) { return f.timers.read(timer::base(n) + timer::MODE, 4); }
void t_set_mode(Fix& f, unsigned n, u32 v) { f.timers.write(timer::base(n) + timer::MODE, 4, v); }
void t_set_target(Fix& f, unsigned n, u32 v) { f.timers.write(timer::base(n) + timer::TARGET, 4, v); }
using namespace timer::mode;
}  // namespace

TEST_CASE("IOP devices: timers always count (no enable bit); sysclock ticks every 8 EE cycles") {
    Fix f;
    CHECK(t_count(f, 0) == 0);
    f.run(80);
    CHECK(t_count(f, 0) == 10);
}

TEST_CASE("IOP devices: writing MODE resets COUNT to 0") {
    Fix f;
    f.run(80);
    CHECK(t_count(f, 1) == 10);
    t_set_mode(f, 1, 0);
    CHECK(t_count(f, 1) == 0);
}

TEST_CASE("IOP devices: writing MODE always re-arms IRQEN, and reading MODE clears CMPF/OVFF") {
    Fix f;
    t_set_mode(f, 0, 0);
    CHECK((t_mode(f, 0) & IRQEN) != 0);  // ps2tek: "a MODE write ... sets bit 10"
    t_set_target(f, 0, 5);
    t_set_mode(f, 0, CMPE);  // REPEAT clear: one-shot, so this fire also disarms IRQEN
    f.run(5 * 8);
    CHECK((t_mode(f, 0) & CMPF) != 0);
    CHECK((f.timers.read(timer::base(0) + timer::MODE, 4) & CMPF) == 0);  // the read above cleared it
    CHECK((t_mode(f, 0) & IRQEN) == 0);  // one-shot: disarmed by the fire itself
}

TEST_CASE("IOP devices: compare match with CMPE armed raises the timer's INTC line [tek]") {
    Fix f;
    t_set_target(f, 0, 5);
    t_set_mode(f, 0, CMPE);
    f.run(5 * 8);
    CHECK((f.intc.stat() & (1u << intc::timer_line(0))) != 0);
    CHECK(f.rec.rises == 1);
}

TEST_CASE("IOP devices: one-shot (REPEAT clear) disarms IRQEN after firing once") {
    Fix f;
    t_set_target(f, 0, 5);   // timer 0: 16-bit, sysclock
    t_set_mode(f, 0, CMPE);  // REPEAT clear
    f.run(5 * 8);
    CHECK(f.rec.rises == 1);
    f.rec.rises = 0;
    f.intc.ack(intc::timer_line(0));
    // COUNT keeps going, wraps a 16-bit timer back to 0 and around to the
    // same target again, but IRQEN is disarmed: no second IRQ.
    f.run(static_cast<Cycles>(0x10000) * 8);
    CHECK(f.rec.rises == 0);
}

TEST_CASE("IOP devices: REPEAT with LEVL clear pulses every occurrence") {
    Fix f;
    t_set_target(f, 0, 5);
    t_set_mode(f, 0, CMPE | REPEAT);
    f.run(5 * 8);
    CHECK(f.rec.rises == 1);
    f.rec.rises = 0;
    f.intc.ack(intc::timer_line(0));
    f.run(0x10000ull * 8);  // one full 16-bit wrap: target hit again
    CHECK(f.rec.rises == 1);
}

TEST_CASE("IOP devices: ZRET resets COUNT to 0 at the compare match") {
    Fix f;
    t_set_target(f, 0, 100);
    t_set_mode(f, 0, ZRET);
    f.run(100 * 8);
    CHECK(t_count(f, 0) == 0);
}

TEST_CASE("IOP devices: 16-bit timers wrap at 0xFFFF, 32-bit timers do not") {
    Fix f;
    f.run(static_cast<Cycles>(0x10000) * 8);
    CHECK(t_count(f, 0) == 0);  // 16-bit: wrapped
    CHECK(t_count(f, 3) == 0x10000u);  // 32-bit: kept counting
}

TEST_CASE("IOP devices: timer 2 PRE2 divides the sysclock tick by 8") {
    Fix f;
    t_set_mode(f, 2, PRE2);
    f.run(80 * 8);
    CHECK(t_count(f, 2) == 10);
}

TEST_CASE("IOP devices: timers serialize round trip") {
    Fix f;
    t_set_target(f, 0, 42);
    t_set_mode(f, 0, CMPE);
    f.run(16);
    MemoryStream save;
    f.timers.serialize(save);
    REQUIRE(save.ok());
    Fix g;
    MemoryStream load(save.data());
    g.timers.serialize(load);
    REQUIRE(load.ok());
    CHECK(t_mode(g, 0) == (CMPE | IRQEN));  // a MODE write always re-arms IRQEN
}

// --- Sio2 -------------------------------------------------------------------------------

TEST_CASE("IOP devices: SIO2 RECV1 reports 'no device' and FIFO_OUT always yields 0xFF") {
    Fix f;
    CHECK(f.sio2.read(sio2::RECV1, 4) == sio2::recv1::VALUE_DISCONNECTED);
    for (int i = 0; i < 8; ++i) CHECK(f.sio2.read(sio2::FIFO_OUT, 1) == 0xFFu);
}

TEST_CASE("IOP devices: SIO2 CTRL.START completes at once and raises INTC SIO2 (17)") {
    Fix f;
    f.sio2.write(sio2::SEND3 + 0, 4, 5u << sio2::send3::RX_SIZE_SHIFT);
    f.sio2.write(sio2::CTRL, 4, sio2::CTRL_RESET_VALUE | sio2::ctrl::START);
    CHECK((f.sio2.read(sio2::CTRL, 4) & sio2::ctrl::START) == 0);  // momentary trigger, self-clears
    CHECK((f.sio2.read(sio2::ISTAT, 4) & sio2::istat::TR_COMP) != 0);
    CHECK(f.rec.rises == 1);
    CHECK((f.intc.stat() & (1u << intc::SIO2)) != 0);
}

TEST_CASE("IOP devices: SIO2 ISTAT write acknowledges (write value back to clear)") {
    Fix f;
    f.sio2.write(sio2::CTRL, 4, sio2::CTRL_RESET_VALUE | sio2::ctrl::START);
    REQUIRE((f.sio2.read(sio2::ISTAT, 4) & sio2::istat::TR_COMP) != 0);
    f.sio2.write(sio2::ISTAT, 4, sio2::istat::TR_COMP);
    CHECK((f.sio2.read(sio2::ISTAT, 4) & sio2::istat::TR_COMP) == 0);
}

TEST_CASE("IOP devices: SIO2 DMA ports (ch11 in / ch12 out)") {
    Fix f;
    IopDmaPort& in = f.sio2.in_port();
    IopDmaPort& out = f.sio2.out_port();
    const u8 src[4] = {1, 2, 3, 4};
    CHECK(in.dma_to_device(src, 4) == 4u);
    u8 dst[4] = {};
    CHECK(out.dma_from_device(dst, 4) == 4u);
    for (u8 b : dst) CHECK(b == 0xFFu);
}

TEST_CASE("IOP devices: SIO2 serialize round trip") {
    Fix f;
    f.sio2.write(sio2::send1(2), 4, 0xABCDu);
    MemoryStream save;
    f.sio2.serialize(save);
    REQUIRE(save.ok());
    Fix g;
    MemoryStream load(save.data());
    g.sio2.serialize(load);
    REQUIRE(load.ok());
    CHECK(g.sio2.read(sio2::send1(2), 4) == 0xABCDu);
}

// --- Spu2 -------------------------------------------------------------------------------

TEST_CASE("IOP devices: SPU2 generic register store/readback (per core)") {
    Fix f;
    f.spu2.write(spu2::core::reg(0, spu2::core::ATTR), 2, 0x1234u);
    f.spu2.write(spu2::core::reg(1, spu2::core::ATTR), 2, 0x5678u);
    CHECK(f.spu2.read(spu2::core::reg(0, spu2::core::ATTR), 2) == 0x1234u);
    CHECK(f.spu2.read(spu2::core::reg(1, spu2::core::ATTR), 2) == 0x5678u);
}

TEST_CASE("IOP devices: SPU2 TSA/DATA stores to SPU RAM and auto-increments") {
    Fix f;
    f.spu2.write(spu2::core::reg(0, spu2::core::TSA_HI), 2, 0);
    f.spu2.write(spu2::core::reg(0, spu2::core::TSA_LO), 2, 0x100);
    f.spu2.write(spu2::core::reg(0, spu2::core::DATA), 2, 0x1234u);
    f.spu2.write(spu2::core::reg(0, spu2::core::DATA), 2, 0x5678u);
    // Re-point TSA at 0x100 and read back through DATA.
    f.spu2.write(spu2::core::reg(0, spu2::core::TSA_LO), 2, 0x100);
    CHECK(f.spu2.read(spu2::core::reg(0, spu2::core::DATA), 2) == 0x1234u);
    CHECK(f.spu2.read(spu2::core::reg(0, spu2::core::DATA), 2) == 0x5678u);
}

TEST_CASE("IOP devices: SPU2 DMA port (ch4/ch7) stores into SPU RAM at TSA") {
    Fix f;
    f.spu2.write(spu2::core::reg(1, spu2::core::TSA_LO), 2, 0x200);
    IopDmaPort& p = f.spu2.port(1);
    const u8 src[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
    CHECK(p.dma_to_device(src, 6) == 6u);
    f.spu2.write(spu2::core::reg(1, spu2::core::TSA_LO), 2, 0x200);
    CHECK(f.spu2.read(spu2::core::reg(1, spu2::core::DATA), 2) == 0x2211u);
    CHECK(f.spu2.read(spu2::core::reg(1, spu2::core::DATA), 2) == 0x4433u);
    CHECK(f.spu2.read(spu2::core::reg(1, spu2::core::DATA), 2) == 0x6655u);
}

TEST_CASE("IOP devices: SPU2 IRQA hit raises INTC line SPU (9) only with ATTR IRQ enable") {
    Fix f;
    f.spu2.write(spu2::core::reg(0, spu2::core::IRQA_HI), 2, 0);
    f.spu2.write(spu2::core::reg(0, spu2::core::IRQA_LO), 2, 0x300);
    // ATTR bit 6 clear: a hit is ignored.
    f.spu2.write(spu2::core::reg(0, spu2::core::TSA_LO), 2, 0x300);
    f.spu2.write(spu2::core::reg(0, spu2::core::DATA), 2, 0x1111u);
    CHECK((f.intc.stat() & (1u << intc::SPU)) == 0);
    CHECK(f.rec.rises == 0);
    // SD_ENABLE_IRQ (bit 6): the same hit raises line 9.
    f.spu2.write(spu2::core::reg(0, spu2::core::ATTR), 2, 0x40);
    f.spu2.write(spu2::core::reg(0, spu2::core::TSA_LO), 2, 0x300);
    f.spu2.write(spu2::core::reg(0, spu2::core::DATA), 2, 0x1111u);
    CHECK((f.intc.stat() & (1u << intc::SPU)) != 0);
    CHECK(f.rec.rises == 1);
}

TEST_CASE("IOP devices: SPU2 serialize round trip (registers and RAM)") {
    Fix f;
    f.spu2.write(spu2::core::reg(0, spu2::core::TSA_LO), 2, 0x400);
    f.spu2.write(spu2::core::reg(0, spu2::core::DATA), 2, 0xBEEFu);
    MemoryStream save;
    f.spu2.serialize(save);
    REQUIRE(save.ok());
    Fix g;
    MemoryStream load(save.data());
    g.spu2.serialize(load);
    REQUIRE(load.ok());
    g.spu2.write(spu2::core::reg(0, spu2::core::TSA_LO), 2, 0x400);
    CHECK(g.spu2.read(spu2::core::reg(0, spu2::core::DATA), 2) == 0xBEEFu);
}

// --- UsbOhci --------------------------------------------------------------------------

TEST_CASE("IOP devices: USB HcRevision is fixed at 0x10 and read-only") {
    Fix f;
    CHECK(f.usb.read(usb::BASE + usb::ohci::HC_REVISION, 4) == usb::ohci::REVISION_1_0);
    f.usb.write(usb::BASE + usb::ohci::HC_REVISION, 4, 0xDEADBEEFu);
    CHECK(f.usb.read(usb::BASE + usb::ohci::HC_REVISION, 4) == usb::ohci::REVISION_1_0);
}

TEST_CASE("IOP devices: USB HcRhDescriptorA.NDP is fixed at 2") {
    Fix f;
    CHECK(f.usb.read(usb::BASE + usb::ohci::HC_RH_DESCRIPTOR_A, 4) == usb::ohci::RH_DESCRIPTOR_A_NDP);
}

TEST_CASE("IOP devices: USB HcCommandStatus.HCR self-clears") {
    Fix f;
    f.usb.write(usb::BASE + usb::ohci::HC_COMMAND_STATUS, 4, usb::ohci::COMMAND_STATUS_HCR | 0x10u);
    const u32 v = f.usb.read(usb::BASE + usb::ohci::HC_COMMAND_STATUS, 4);
    CHECK((v & usb::ohci::COMMAND_STATUS_HCR) == 0u);
    CHECK((v & 0x10u) != 0u);
}

TEST_CASE("IOP devices: USB root hub ports always read 'not connected' (CCS clear)") {
    Fix f;
    f.usb.write(usb::BASE + usb::ohci::HC_RH_PORT_STATUS1, 4, 0xFFFFFFFFu);
    CHECK((f.usb.read(usb::BASE + usb::ohci::HC_RH_PORT_STATUS1, 4) & 1u) == 0u);
}

TEST_CASE("IOP devices: USB generic register store/readback is STUB-counted") {
    Fix f;
    f.usb.write(usb::BASE + usb::ohci::HC_CONTROL, 4, 0x77u);
    CHECK(f.usb.read(usb::BASE + usb::ohci::HC_CONTROL, 4) == 0x77u);
    CHECK(g_counters.total(Cat::stub) > 0);
}

TEST_CASE("IOP devices: USB serialize round trip") {
    Fix f;
    f.usb.write(usb::BASE + usb::ohci::HC_FM_INTERVAL, 4, 0x2EDFu);
    MemoryStream save;
    f.usb.serialize(save);
    REQUIRE(save.ok());
    Fix g;
    MemoryStream load(save.data());
    g.usb.serialize(load);
    REQUIRE(load.ok());
    CHECK(g.usb.read(usb::BASE + usb::ohci::HC_FM_INTERVAL, 4) == 0x2EDFu);
}
