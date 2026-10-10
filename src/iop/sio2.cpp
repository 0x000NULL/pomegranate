#include "iop/sio2.h"

#include <algorithm>
#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"

namespace ps2::iop {

namespace {
/// Longest single command: SEND3 TX/RX sizes are 9-bit fields.
constexpr u32 kMaxCmd = 0x200;
}  // namespace

u32 Sio2::InPort::dma_to_device(const u8* src, u32 bytes) { return owner_.dma_in(src, bytes); }
u32 Sio2::InPort::dma_from_device(u8*, u32) { return 0; }
u32 Sio2::OutPort::dma_to_device(const u8*, u32 bytes) { return bytes; }
u32 Sio2::OutPort::dma_from_device(u8* dst, u32 bytes) { return owner_.dma_out(dst, bytes); }

Sio2::Sio2(IopIntc& intc) : intc_(intc) {}

void Sio2::reset() {
    std::memset(send3_, 0, sizeof send3_);
    std::memset(send1_, 0, sizeof send1_);
    std::memset(send2_, 0, sizeof send2_);
    // RESET bits are strobes (see write()); they never read back.
    ctrl_ = sio2::CTRL_RESET_VALUE & ~sio2::ctrl::RESET;
    recv1_ = sio2::recv1::VALUE_DISCONNECTED;
    recv2_ = sio2::RECV2_VALUE;
    recv3_ = 0;
    istat_ = 0;
    phase_ = kIdle;
    reset_fifos();
    std::memset(in_fifo_, 0, sizeof in_fifo_);
    std::memset(in_dma_, 0, sizeof in_dma_);
    std::memset(out_fifo_, 0xFF, sizeof out_fifo_);
    std::memset(out_dma_, 0xFF, sizeof out_dma_);
    pad_cmds_ = card_cmds_ = 0;
    for (auto& p : pads_) p.reset();
    for (auto& c : cards_) c.reset();
}

void Sio2::reset_fifos() {
    in_fifo_len_ = 0;
    in_dma_len_ = 0;
    in_dma_seen_ = 0;
    out_fifo_len_ = out_fifo_pos_ = 0;
    std::memset(out_dma_len_, 0, sizeof out_dma_len_);
}

IopDmaPort& Sio2::in_port() { return in_port_; }
IopDmaPort& Sio2::out_port() { return out_port_; }

Sio2Peripheral& Sio2::peripheral(unsigned port) {
    port &= 3u;
    if (port < 2) return pads_[port];
    return cards_[port - 2];
}

unsigned Sio2::queue_len() const {
    // TODO(verify): a zero SEND3 word ends the queue (ps2sdk sio2man drivers
    // always write one after their last command).
    unsigned n = 0;
    while (n < kSlots && send3_[n] != 0) ++n;
    return n;
}

bool Sio2::input_ready() const {
    const unsigned n = queue_len();
    for (unsigned i = 0; i < n; ++i)
        if ((send3_[i] & sio2::send3::TX_DMA) && sio2::send3::tx_size(send3_[i]) != 0 && !in_dma_seen_) return false;
    return true;
}

void Sio2::try_run() {
    if (phase_ == kWaitInput && input_ready()) run_queue();
}

void Sio2::run_queue() {
    const unsigned n = queue_len();
    unsigned tx_dma = 0;
    for (unsigned i = 0; i < n; ++i)
        if (send3_[i] & sio2::send3::TX_DMA) ++tx_dma;
    // ch11 delivers one slice block per TX_DMA descriptor.
    const u32 in_block = tx_dma ? in_dma_len_ / tx_dma : 0;

    u32 recv1 = sio2::recv1::VALUE_CONNECTED;
    bool missing = false, any_rx_dma = false;
    u32 fifo_rd = 0, dma_wr = 0;
    unsigned k_tx = 0;
    out_fifo_len_ = out_fifo_pos_ = 0;
    std::memset(out_dma_len_, 0, sizeof out_dma_len_);

    for (unsigned i = 0; i < n; ++i) {
        const u32 v = send3_[i];
        const unsigned port = sio2::send3::port(v);
        const u32 tx = sio2::send3::tx_size(v);
        const u32 rx = sio2::send3::rx_size(v);
        const u32 len = std::max(tx, rx);
        u8 cmd[kMaxCmd]{};
        u8 reply[kMaxCmd];
        std::memset(reply, 0xFF, sizeof reply);

        // Command bytes: TX from ch11's k-th block or from FIFO_IN; the rest
        // of a longer exchange clocks out zeros.
        if (v & sio2::send3::TX_DMA) {
            const u32 off = k_tx++ * in_block;
            const u32 take = std::min({tx, in_block, in_dma_len_ - std::min(off, in_dma_len_)});
            if (take) std::memcpy(cmd, in_dma_ + off, take);
            if (take < tx) STUB("iop.sio2", "ch11 block shorter than a command's TX size (zero-filled)");
        } else {
            const u32 take = std::min(tx, in_fifo_len_ - std::min(fifo_rd, in_fifo_len_));
            if (take) std::memcpy(cmd, in_fifo_ + fifo_rd, take);
            if (take < tx) STUB("iop.sio2", "FIFO_IN underrun (command zero-filled)");
            fifo_rd += tx;
        }

        bool answered = false;
        if (len != 0) {
            answered = peripheral(port).exchange(std::span<const u8>(cmd, len), std::span<u8>(reply, len));
            if (port < 2)
                ++pad_cmds_;
            else
                ++card_cmds_;
        }
        if (!answered) {
            recv1 |= sio2::recv1::slot_error(i);
            missing = true;
        }
        LOG(sio2, "iop sio2 [%u] port %u tx %u rx %u cmd %02x %02x -> %s %02x %02x %02x", i, port, tx, rx, cmd[0],
            cmd[1], answered ? "reply" : "no device", reply[0], reply[1], reply[2]);

        // Reply bytes: RX of them, to ch12's buffer or to FIFO_OUT.
        if (v & sio2::send3::RX_DMA) {
            any_rx_dma = true;
            const u32 put = std::min(rx, kBufBytes - dma_wr);
            std::memcpy(out_dma_ + dma_wr, reply, put);
            out_dma_len_[i] = put;
            dma_wr += put;
            if (put < rx) STUB("iop.sio2", "DMA reply buffer overflow (reply truncated)");
        } else {
            const u32 put = std::min(rx, kBufBytes - out_fifo_len_);
            std::memcpy(out_fifo_ + out_fifo_len_, reply, put);
            out_fifo_len_ += put;
            if (put < rx) STUB("iop.sio2", "FIFO_OUT overflow (reply truncated)");
        }
    }
    if (missing) recv1 |= sio2::recv1::ERROR_BITS;
    recv1_ = recv1;
    // The input is consumed; the next transfer starts from empty FIFOs even
    // if its driver skips the CTRL reset strobe.
    in_fifo_len_ = in_dma_len_ = 0;
    in_dma_seen_ = 0;
    LOG(sio2, "iop sio2 queue of %u done, recv1 %08x, %u FIFO reply bytes%s", n, recv1_, out_fifo_len_,
        any_rx_dma ? ", DMA replies pending ch12" : "");
    if (any_rx_dma)
        phase_ = kWaitOutDma;
    else
        complete_transfer();
}

void Sio2::complete_transfer() {
    phase_ = kIdle;
    istat_ |= sio2::istat::TR_COMP;
    if (ctrl_ & sio2::ctrl::TR_COMP_INTR_EN) intc_.raise(intc::SIO2);
}

u32 Sio2::dma_in(const u8* src, u32 bytes) {
    // Descriptors with TX_DMA take ch11's blocks; a DMA with none queued
    // feeds FIFO_IN (TODO(verify)).
    bool dma_queue = false;
    const unsigned n = queue_len();
    for (unsigned i = 0; i < n; ++i)
        if (send3_[i] & sio2::send3::TX_DMA) dma_queue = true;
    u8* buf = dma_queue ? in_dma_ : in_fifo_;
    u32& len = dma_queue ? in_dma_len_ : in_fifo_len_;
    const u32 put = std::min(bytes, kBufBytes - len);
    std::memcpy(buf + len, src, put);
    len += put;
    if (put < bytes) STUB("iop.sio2", "ch11 input beyond the 2 KB buffer dropped");
    if (dma_queue) in_dma_seen_ = 1;
    try_run();
    return bytes;
}

u32 Sio2::dma_out(u8* dst, u32 bytes) {
    try_run();
    bool early = false;
    if (phase_ == kIdle) {
        // ch12 before CTRL.START (see sio2.h): serve it from the queue when
        // the queue expects DMA replies and its fresh input is present.
        bool rx_dma = false, tx_dma = false;
        const unsigned n = queue_len();
        for (unsigned i = 0; i < n; ++i) {
            if (send3_[i] & sio2::send3::RX_DMA) rx_dma = true;
            if (send3_[i] & sio2::send3::TX_DMA) tx_dma = true;
        }
        if (rx_dma && (tx_dma ? in_dma_seen_ != 0 : in_fifo_len_ != 0)) {
            LOG(sio2, "iop sio2 ch12 before CTRL.START: running the queue for it");
            run_queue();
            early = phase_ == kWaitOutDma;
        }
    }
    if (phase_ != kWaitOutDma) {
        STUB("iop.sio2", "ch12 drain with no DMA replies pending (reads FF)");
        std::memset(dst, 0xFF, bytes);
        return bytes;
    }
    const unsigned n = queue_len();
    unsigned rx_dma = 0;
    for (unsigned i = 0; i < n; ++i)
        if (send3_[i] & sio2::send3::RX_DMA) ++rx_dma;
    const u32 block = rx_dma ? bytes / rx_dma : 0;
    std::memset(dst, 0, bytes);  // TODO(verify): the unused tail of a block
    u32 off = 0;
    unsigned k = 0;
    for (unsigned i = 0; i < n; ++i) {
        if (!(send3_[i] & sio2::send3::RX_DMA)) continue;
        const u32 len = out_dma_len_[i];
        std::memcpy(dst + k * block, out_dma_ + off, std::min(len, block));
        off += len;
        ++k;
    }
    if (early)
        phase_ = kPreRun;
    else
        complete_transfer();
    return bytes;
}

u32 Sio2::read(u32 addr, unsigned) {
    switch (addr) {
        case sio2::FIFO_OUT: return out_fifo_pos_ < out_fifo_len_ ? out_fifo_[out_fifo_pos_++] : 0xFFu;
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
        case sio2::FIFO_IN:
            if (in_fifo_len_ < kBufBytes)
                in_fifo_[in_fifo_len_++] = static_cast<u8>(value);
            else
                STUB("iop.sio2", "FIFO_IN beyond the 2 KB buffer dropped");
            return;
        case sio2::CTRL: {
            // START and the RESET bits are strobes: they act and do not read
            // back. ps2sdk sio2man writes CTRL | 0x0C before queueing and
            // CTRL | 0x01 after; were the RESET bits latched, the START write
            // would repeat them and wipe the queued FIFO bytes.
            // TODO(verify): strobe behaviour and a write with START and RESET
            // together (taken as START only) are inferred from that sequence.
            const bool start = (value & sio2::ctrl::START) != 0;
            if (!start && (value & sio2::ctrl::RESET_FIFOS)) reset_fifos();
            if (!start && (value & sio2::ctrl::RESET_STATE)) phase_ = kIdle;
            ctrl_ = value & ~(sio2::ctrl::START | sio2::ctrl::RESET);
            if (start && phase_ == kPreRun) {
                complete_transfer();  // ch12 already took the replies
            } else if (start) {
                phase_ = kWaitInput;
                try_run();
            }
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
    if (s.section_begin("SIO2", 3)) {
        s.array(send3_);
        s.array(send1_);
        s.array(send2_);
        s.value(ctrl_);
        s.value(recv1_);
        s.value(recv2_);
        s.value(recv3_);
        s.value(istat_);
        s.value(phase_);
        s.array(in_fifo_);
        s.value(in_fifo_len_);
        s.array(in_dma_);
        s.value(in_dma_len_);
        s.value(in_dma_seen_);
        s.array(out_fifo_);
        s.value(out_fifo_len_);
        s.value(out_fifo_pos_);
        s.array(out_dma_);
        s.array(out_dma_len_);
        s.value(pad_cmds_);
        s.value(card_cmds_);
        s.section_end();
        if (s.loading()) {
            in_fifo_len_ = std::min(in_fifo_len_, kBufBytes);
            in_dma_len_ = std::min(in_dma_len_, kBufBytes);
            out_fifo_len_ = std::min(out_fifo_len_, kBufBytes);
            out_fifo_pos_ = std::min(out_fifo_pos_, out_fifo_len_);
            u32 sum = 0;
            for (u32& l : out_dma_len_) sum += l = std::min(l, kBufBytes);
            if (sum > kBufBytes) s.fail("SIO2: output DMA lengths exceed the buffer");
        }
    }
    for (auto& p : pads_) p.serialize(s);
    for (auto& c : cards_) c.serialize(s);
}

}  // namespace ps2::iop
