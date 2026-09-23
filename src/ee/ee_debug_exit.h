// Emulator-only exit port (ee::debug::EXIT_PORT, 0x1000FFF0): a 32-bit store
// stops the machine with the stored value as the guest exit code
// (tests/mips/ee/ps2test.h `test_exit`). No hardware lives here. The rest of
// block 0x1000FF00 is unimplemented (counted, reads 0).
#pragma once
#include "common/types.h"
#include "ee/io_device.h"

namespace ps2 {
class Stream;
}

namespace ps2::ee {

/// Called once per exit-port store with the guest's code.
struct StopSink {
    void* self = nullptr;
    void (*fn)(void*, int code) = nullptr;
};

class DebugExit final : public IoDevice {
public:
    explicit DebugExit(StopSink sink);

    void reset();
    bool exited() const { return exited_; }
    s32 code() const { return code_; }

    u32 read32(u32 addr) override;
    void write32(u32 addr, u32 v) override;   ///< EXIT_PORT: code = (s32)v, LOG(ee_cpu), sink.fn(self, code)
    const char* name() const override { return "ee.debug_exit"; }

    void serialize(Stream& s);                ///< "DBGX" v1

private:
    StopSink sink_;
    bool exited_ = false;
    s32 code_ = 0;
};

}  // namespace ps2::ee
