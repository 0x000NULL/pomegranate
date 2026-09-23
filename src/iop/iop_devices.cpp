// STEP 0 STUBS (M3): register files that store and read back. Lane I gives
// the timers, SIO2, SPU2 and USB OHCI their register-honest behaviour.
// IopDebugExit is final.
#include "iop/iop_devices.h"

#include <cstring>

#include "common/log.h"
#include "common/savestate.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"

namespace ps2::iop {

namespace {
/// A port that accepts and produces nothing (step 0).
class NullPort final : public IopDmaPort {
public:
    u32 dma_to_device(const u8*, u32 bytes) override { return bytes; }
    u32 dma_from_device(u8*, u32) override { return 0; }
};
NullPort g_null_port;
}  // namespace

// --- IopTimers -------------------------------------------------------------------

IopTimers::IopTimers(Scheduler& sched, IopIntc& intc, const Cycles* clock) : sched_(&sched), intc_(intc), clock_(clock) {}
void IopTimers::bind(Scheduler& sched) {
    sched_ = &sched;
    sched.bind(EventKind::IopTimer0, this, &IopTimers::on_event);
}
void IopTimers::reset() {
    (void)intc_;
    (void)clock_;
    for (unsigned i = 0; i < 6; ++i) {
        count_[i] = mode_[i] = target_[i] = 0;
        base_[i] = 0;
        ev_[i] = EventId{};
    }
}
u32 IopTimers::read(u32, unsigned) { return 0; }
void IopTimers::write(u32, unsigned, u32) {}
void IopTimers::on_event(void*, u64, Cycles) {}
void IopTimers::serialize(Stream& s) {
    if (s.section_begin("ITMR", 1)) {
        s.array(count_);
        s.array(mode_);
        s.array(target_);
        s.array(base_);
        s.section_end();
    }
}

// --- Sio2 -------------------------------------------------------------------------------

Sio2::Sio2(IopIntc& intc) : intc_(intc) {}
void Sio2::reset() {
    (void)intc_;
    std::memset(send3_, 0, sizeof send3_);
    std::memset(send1_, 0, sizeof send1_);
    std::memset(send2_, 0, sizeof send2_);
    std::memset(fifo_out_, 0, sizeof fifo_out_);
    ctrl_ = recv1_ = recv2_ = recv3_ = istat_ = 0;
    out_len_ = out_pos_ = in_count_ = 0;
}
IopDmaPort& Sio2::in_port() { return g_null_port; }
IopDmaPort& Sio2::out_port() { return g_null_port; }
u32 Sio2::read(u32, unsigned) { return 0; }
void Sio2::write(u32, unsigned, u32) {}
void Sio2::serialize(Stream& s) {
    if (s.section_begin("SIO2", 1)) {
        s.array(send3_);
        s.array(send1_);
        s.array(send2_);
        s.value(ctrl_);
        s.value(istat_);
        s.section_end();
    }
}

// --- Spu2 -------------------------------------------------------------------------------

Spu2::Spu2(IopIntc& intc) : intc_(intc), ram_(new u8[kRamBytes]()) {}
Spu2::~Spu2() { delete[] ram_; }
void Spu2::reset() {
    (void)intc_;
    std::memset(regs_, 0, sizeof regs_);
    std::memset(ram_, 0, kRamBytes);
}
IopDmaPort& Spu2::port(unsigned) { return g_null_port; }
u32 Spu2::read(u32 addr, unsigned) { return regs_[((addr - mem::SPU2_BASE) >> 1) & 0x3FFu]; }
void Spu2::write(u32 addr, unsigned, u32 value) { regs_[((addr - mem::SPU2_BASE) >> 1) & 0x3FFu] = static_cast<u16>(value); }
void Spu2::serialize(Stream& s) {
    if (s.section_begin("SPU2", 1)) {
        s.array(regs_);
        s.bytes(ram_, kRamBytes);
        s.section_end();
    }
}

// --- UsbOhci --------------------------------------------------------------------------

void UsbOhci::reset() { std::memset(regs_, 0, sizeof regs_); }
u32 UsbOhci::read(u32 addr, unsigned) { return regs_[((addr - 0x1F801600u) >> 2) & 0x3Fu]; }
void UsbOhci::write(u32 addr, unsigned, u32 value) { regs_[((addr - 0x1F801600u) >> 2) & 0x3Fu] = value; }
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
