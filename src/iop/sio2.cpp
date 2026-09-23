#include "iop/sio2.h"

#include <algorithm>
#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"

namespace ps2::iop {

// M6 step 0: the M3 "no device on any port" behaviour moved here unchanged;
// lane P routes each queued command through peripheral().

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
    std::memset(fifo_in_, 0, sizeof fifo_in_);
    std::memset(fifo_out_, 0xFF, sizeof fifo_out_);
    ctrl_ = sio2::CTRL_RESET_VALUE;
    recv1_ = sio2::recv1::VALUE_DISCONNECTED;
    recv2_ = 0;
    recv3_ = 0;
    istat_ = 0;
    in_len_ = out_len_ = out_pos_ = in_count_ = 0;
    pad_cmds_ = card_cmds_ = 0;
    for (auto& p : pads_) p.reset();
    for (auto& c : cards_) c.reset();
}

IopDmaPort& Sio2::in_port() { return in_port_; }
IopDmaPort& Sio2::out_port() { return out_port_; }

Sio2Peripheral& Sio2::peripheral(unsigned port) {
    port &= 3u;
    if (port < 2) return pads_[port];
    return cards_[port - 2];
}

void Sio2::complete_transfer() {
    u32 total = 0;
    for (u32 v : send3_) total += sio2::send3::rx_size(v);
    out_len_ = std::min(total, static_cast<u32>(sizeof fifo_out_));
    out_pos_ = 0;
    ctrl_ &= ~sio2::ctrl::START;
    istat_ |= sio2::istat::TR_COMP;
    LOG(sio2, "iop sio2 transfer complete, %u expected reply bytes (no device on any port)", total);
    if (ctrl_ & sio2::ctrl::TR_COMP_INTR_EN) intc_.raise(intc::SIO2);
}

u32 Sio2::read(u32 addr, unsigned) {
    switch (addr) {
        case sio2::FIFO_OUT: return 0xFFu;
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
                in_len_ = out_len_ = out_pos_ = in_count_ = 0;
            }
            if (!was_start && (value & sio2::ctrl::START)) complete_transfer();
            return;
        }
        case sio2::ISTAT: istat_ &= ~value; return;
        case sio2::RECV1:
        case sio2::RECV2:
        case sio2::RECV3: return;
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
    if (s.section_begin("SIO2", 2)) {
        s.array(send3_);
        s.array(send1_);
        s.array(send2_);
        s.value(ctrl_);
        s.value(recv1_);
        s.value(recv2_);
        s.value(recv3_);
        s.value(istat_);
        s.array(fifo_in_);
        s.array(fifo_out_);
        s.value(in_len_);
        s.value(out_len_);
        s.value(out_pos_);
        s.value(in_count_);
        s.value(pad_cmds_);
        s.value(card_cmds_);
        s.section_end();
    }
    for (auto& p : pads_) p.serialize(s);
    for (auto& c : cards_) c.serialize(s);
}

}  // namespace ps2::iop
