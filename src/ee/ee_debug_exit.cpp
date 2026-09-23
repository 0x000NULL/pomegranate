#include "ee/ee_debug_exit.h"

#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_regs.h"

namespace ps2::ee {

DebugExit::DebugExit(StopSink sink) : sink_(sink) {}

void DebugExit::reset() {
    exited_ = false;
    code_ = 0;
}

u32 DebugExit::read32(u32 addr) {
    if ((addr & ~0xFu) == debug::EXIT_PORT) {
        if (addr & 0xCu) return 0;
        return static_cast<u32>(code_);
    }
    return unimpl_read(addr);
}

void DebugExit::write32(u32 addr, u32 v) {
    if ((addr & ~0xFu) == debug::EXIT_PORT) {
        if (addr & 0xCu) return;
        code_ = static_cast<s32>(v);
        exited_ = true;
        LOG(ee_cpu, "guest wrote exit port: code %d (0x%08x)", code_, v);
        if (sink_.fn) sink_.fn(sink_.self, code_);
        return;
    }
    unimpl_write(addr, v);
}

void DebugExit::serialize(Stream& s) {
    if (!s.section_begin("DBGX", 1)) return;
    u8 exited = exited_ ? 1 : 0;
    s.value(exited);
    s.value(code_);
    if (s.loading()) exited_ = exited != 0;
    s.section_end();
}

}  // namespace ps2::ee
