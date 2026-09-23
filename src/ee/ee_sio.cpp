#include "ee/ee_sio.h"

#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_regs.h"

namespace ps2::ee {

namespace {

void serialize_string(Stream& s, std::string& str) {
    u32 len = static_cast<u32>(str.size());
    s.value(len);
    if (s.loading()) {
        if (!s.ok() || len > (64u << 20)) {
            s.fail("ESIO: implausible string length");
            return;
        }
        str.assign(static_cast<size_t>(len), '\0');
    }
    if (len) s.bytes(str.data(), static_cast<size_t>(len));
}

}  // namespace

void Sio::reset() {
    flush();
    captured_.clear();
    line_.clear();
    lcr_ = ier_ = fcr_ = bgr_ = 0;
}

void Sio::flush() {
    if (line_.empty()) return;
    LOG(ee_stdout, "%s", line_.c_str());
    line_.clear();
}

void Sio::tx_byte(u8 c) {
    captured_.push_back(static_cast<char>(c));
    if (c == '\n') {
        LOG(ee_stdout, "%s", line_.c_str());
        line_.clear();
        return;
    }
    line_.push_back(static_cast<char>(c));
    if (line_.size() >= kMaxLine) flush();
}

u32 Sio::read32(u32 addr) {
    if (addr & 0xCu) return 0;
    switch (addr & ~0xFu) {
        case sio::LCR: return lcr_;
        case sio::LSR: return 0;  // no data ready, no errors
        case sio::IER: return ier_;
        case sio::ISR: return sio::isr::TX_EMPTY;
        case sio::FCR: return fcr_;
        case sio::BGR: return bgr_;
        case sio::TXFIFO: return 0;
        case sio::RXFIFO: return 0;
        default: return 0;
    }
}

void Sio::write32(u32 addr, u32 v) {
    if (addr & 0xCu) return;
    switch (addr & ~0xFu) {
        case sio::LCR: lcr_ = v; return;
        case sio::IER: ier_ = v; return;
        case sio::FCR: fcr_ = v; return;
        case sio::BGR: bgr_ = v; return;
        case sio::TXFIFO: tx_byte(static_cast<u8>(v & 0xFFu)); return;  // 32-bit store sends the low byte
        default: return;  // LSR/ISR/RXFIFO are read-only; other offsets ignored
    }
}

void Sio::write_narrow(u32 addr, unsigned bytes, u32 v) {
    if ((addr & ~0xFu) == sio::TXFIFO) {
        if (addr & 0xCu) return;
        tx_byte(static_cast<u8>(v & 0xFFu));  // `sb` (and `sh`: low byte only)
        return;
    }
    IoDevice::write_narrow(addr, bytes, v);
}

void Sio::serialize(Stream& s) {
    if (!s.section_begin("ESIO", 1)) return;
    s.value(lcr_);
    s.value(ier_);
    s.value(fcr_);
    s.value(bgr_);
    serialize_string(s, captured_);
    serialize_string(s, line_);
    s.section_end();
}

}  // namespace ps2::ee
