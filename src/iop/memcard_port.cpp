#include "iop/memcard_port.h"

#include <cstring>

#include "common/log.h"
#include "common/savestate.h"

namespace ps2::iop {

// An empty slot: nothing drives the line, so every command - mcman's PS2
// probe (81 11 / 81 28), its auth reset (81 F3), the PS1 probe (81 52) and
// the PDA probe (81 58) - goes unanswered. The SIO2 then reports the queued
// command as missing in RECV1 ((RECV1 & 0xF000) != 0x1000, ps2sdk mcman
// mcsio2.c) and the reply bytes read as FF. mcman retries each probe 5 times
// and McDetectCard resolves to a "no card" error (< -9; ps2sdk
// libmc-common.h sceMcResFailResetAuth -11 / sceMcResFailDetect -12,
// depending on the mcman version), which libmc returns from mcGetInfo with
// type sceMcTypeNoCard.

bool MemCardPort::exchange(std::span<const u8> in, std::span<u8> out) {
    ++probes_;
    std::memset(out.data(), 0xFF, out.size());
    LOG(sio2, "memcard slot empty: cmd %02x %02x (%zu bytes) unanswered", in.empty() ? 0 : in[0],
        in.size() > 1 ? in[1] : 0, in.size());
    return false;
}

void MemCardPort::reset() { probes_ = 0; }

void MemCardPort::serialize(Stream& s) {
    if (s.section_begin("MCRD", 1)) {
        s.value(probes_);
        s.section_end();
    }
}

}  // namespace ps2::iop
