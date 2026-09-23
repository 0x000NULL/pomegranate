// EE SIO (0x1000F100..0x1000F1FF): the kernel's debug UART. The emulator taps
// every byte stored to TXFIFO (0x1000F180, KPUTCHAR) into the `ee.stdout`
// log channel, line-buffered, and keeps the whole byte stream for --expect.
// Nothing is ever received: RXFIFO reads 0, LSR reads 0 (no data ready),
// ISR reads TX_EMPTY so a polling writer never waits. LCR/IER/FCR/BGR are
// plain latches. Sources: ps2tek (KPUTCHAR), ps2sdk ee/kernel/include/sio.h.
#pragma once
#include <string>

#include "common/types.h"
#include "ee/io_device.h"

namespace ps2 {
class Stream;
}

namespace ps2::ee {

class Sio final : public IoDevice {
public:
    static constexpr size_t kMaxLine = 512;  ///< a partial line this long is flushed early

    void reset();
    void flush();                                  ///< emit a pending partial line to the log
    const std::string& captured() const { return captured_; }  ///< every byte ever sent

    u32 read32(u32 addr) override;
    void write32(u32 addr, u32 v) override;
    void write_narrow(u32 addr, unsigned bytes, u32 v) override;   ///< the normal `sb` path to TXFIFO
    const char* name() const override { return "ee.sio"; }

    void serialize(Stream& s);                     ///< "ESIO" v1 (captured bytes included)

private:
    void tx_byte(u8 c);

    std::string captured_;
    std::string line_;
    u32 lcr_ = 0;
    u32 ier_ = 0;
    u32 fcr_ = 0;
    u32 bgr_ = 0;
};

}  // namespace ps2::ee
