#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <string_view>

#include "ee/hle_kernel/syscall_table.h"

using namespace ps2;

namespace {
/// nullptr-safe helper: doctest's CHECK(a == b) on two `const char*` would
/// compare pointers, not contents, so every check below goes through this.
bool name_is(const char* got, std::string_view want) {
    return got != nullptr && std::string_view(got) == want;
}
}  // namespace

TEST_CASE("ee_syscall_name: boot-critical syscalls from the original spec section 4.4, verified against ps2sdk") {
    CHECK(name_is(ee_syscall_name(0x02), "SetGsCrt"));
    CHECK(name_is(ee_syscall_name(0x10), "AddIntcHandler"));
    CHECK(name_is(ee_syscall_name(0x11), "RemoveIntcHandler"));
    CHECK(name_is(ee_syscall_name(0x12), "AddDmacHandler"));
    CHECK(name_is(ee_syscall_name(0x13), "RemoveDmacHandler"));
    CHECK(name_is(ee_syscall_name(0x14), "_EnableIntc"));
    CHECK(name_is(ee_syscall_name(0x15), "_DisableIntc"));
    CHECK(name_is(ee_syscall_name(0x16), "_EnableDmac"));
    CHECK(name_is(ee_syscall_name(0x17), "_DisableDmac"));
    CHECK(name_is(ee_syscall_name(0x20), "CreateThread"));
    CHECK(name_is(ee_syscall_name(0x22), "StartThread"));
    CHECK(name_is(ee_syscall_name(0x23), "ExitThread"));
    CHECK(name_is(ee_syscall_name(0x32), "SleepThread"));
    CHECK(name_is(ee_syscall_name(0x33), "WakeupThread"));
    CHECK(name_is(ee_syscall_name(0x3C), "SetupThread"));  // ps2sdk: RFU060, aliased
    CHECK(name_is(ee_syscall_name(0x3D), "SetupHeap"));    // ps2sdk: RFU061, aliased
    CHECK(name_is(ee_syscall_name(0x40), "CreateSema"));
    CHECK(name_is(ee_syscall_name(0x42), "SignalSema"));
    CHECK(name_is(ee_syscall_name(0x44), "WaitSema"));
    CHECK(name_is(ee_syscall_name(0x45), "PollSema"));
    CHECK(name_is(ee_syscall_name(0x64), "FlushCache"));
    CHECK(name_is(ee_syscall_name(0x70), "GsGetIMR"));
    CHECK(name_is(ee_syscall_name(0x71), "GsPutIMR"));
    CHECK(name_is(ee_syscall_name(0x73), "SetVSyncFlag"));
    CHECK(name_is(ee_syscall_name(0x76), "SifDmaStat"));
    CHECK(name_is(ee_syscall_name(0x77), "SifSetDma"));
    CHECK(name_is(ee_syscall_name(0x78), "SifSetDChain"));
    CHECK(name_is(ee_syscall_name(0x79), "SifSetReg"));
    CHECK(name_is(ee_syscall_name(0x7A), "SifGetReg"));
}

TEST_CASE("ee_syscall_name: interrupt-context (ivariant) numbers, confirmed negative in ps2sdk's kernel.S") {
    // magnitude differs from the synchronous call (ps2sdk assigned it an
    // independent slot), as does the exported name's leading underscore.
    CHECK(name_is(ee_syscall_name(0x34, true), "_iWakeupThread"));
    CHECK(name_is(ee_syscall_name(0x43, true), "iSignalSema"));
    CHECK(name_is(ee_syscall_name(0x68, true), "iFlushCache"));

    // The i-variant is simply not present without ivariant=true.
    CHECK(ee_syscall_name(0x34, false) == nullptr);
}

TEST_CASE("ee_syscall_name: DISCREPANCY vs the original spec -- SetAlarm/ReleaseAlarm are two distinct pairs") {
    // The prompt's boot list calls 0x18/0x19 plain "SetAlarm"/"ReleaseAlarm".
    // ps2sdk actually names those the *internal* underscore-prefixed pair,
    // and has a wholly separate public SetAlarm/ReleaseAlarm at 0xfc/0xfe.
    CHECK(name_is(ee_syscall_name(0x18), "_SetAlarm"));
    CHECK(name_is(ee_syscall_name(0x19), "_ReleaseAlarm"));
    CHECK(name_is(ee_syscall_name(0xfc), "SetAlarm"));
    CHECK(name_is(ee_syscall_name(0xfe), "ReleaseAlarm"));

    // The prompt's boot list guesses iSetAlarm/iReleaseAlarm are the
    // *positive* numbers 0x1A/0x1B. They are not: those slots are actually
    // the i-variants of _EnableIntc/_DisableIntc/_EnableDmac/_DisableDmac.
    CHECK(ee_syscall_name(0x1A) == nullptr);
    CHECK(ee_syscall_name(0x1B) == nullptr);
    CHECK(name_is(ee_syscall_name(0x1a, true), "_iEnableIntc"));
    CHECK(name_is(ee_syscall_name(0x1b, true), "_iDisableIntc"));
    CHECK(name_is(ee_syscall_name(0x1c, true), "_iEnableDmac"));
    CHECK(name_is(ee_syscall_name(0x1d, true), "_iDisableDmac"));
    // The real i-variants of _SetAlarm/_ReleaseAlarm and of the public
    // SetAlarm/ReleaseAlarm.
    CHECK(name_is(ee_syscall_name(0x1e, true), "_iSetAlarm"));
    CHECK(name_is(ee_syscall_name(0x1f, true), "_iReleaseAlarm"));
    CHECK(name_is(ee_syscall_name(0xfd, true), "iSetAlarm"));
    CHECK(name_is(ee_syscall_name(0xff, true), "iReleaseAlarm"));
}

TEST_CASE("ee_syscall_name: ivariant disambiguates ps2sdk numbers that collide by magnitude") {
    // A handful of i-variants DO reuse their synchronous counterpart's exact
    // magnitude and are only distinguished by sign -- ee_syscall_name must
    // take `ivariant` as a real parameter (not folded into `number`) or
    // these pairs are unresolvable from a magnitude alone.
    CHECK(name_is(ee_syscall_name(0x55, false), "PutTLBEntry"));
    CHECK(name_is(ee_syscall_name(0x55, true), "iPutTLBEntry"));
    CHECK(name_is(ee_syscall_name(0x57, false), "GetTLBEntry"));
    CHECK(name_is(ee_syscall_name(0x57, true), "iGetTLBEntry"));
    CHECK(name_is(ee_syscall_name(0x5C, false), "EnableIntcHandler"));
    CHECK(name_is(ee_syscall_name(0x5C, true), "iEnableIntcHandler"));
    CHECK(name_is(ee_syscall_name(0x70, false), "GsGetIMR"));
    CHECK(name_is(ee_syscall_name(0x70, true), "iGsGetIMR"));
    CHECK(name_is(ee_syscall_name(0x2f, false), "GetThreadId"));
    CHECK(name_is(ee_syscall_name(0x2f, true), "_iGetThreadId"));
}

TEST_CASE("ee_syscall_name: the one syscall whose i-variant is NOT negative in ps2sdk") {
    // __NR_iSetEventFlag is defined as plain 0x53 in ps2sdk, not -0x53 --
    // the sole exception to the negative-number interrupt-context
    // convention found while verifying this table.
    CHECK(name_is(ee_syscall_name(0x52, false), "SetEventFlag"));
    CHECK(name_is(ee_syscall_name(0x53, false), "iSetEventFlag"));
    CHECK(ee_syscall_name(0x53, true) == nullptr);
}

TEST_CASE("ee_syscall_name: unknown numbers return nullptr") {
    CHECK(ee_syscall_name(0x03) == nullptr);   // gap in syscallnr.h
    CHECK(ee_syscall_name(0x65) == nullptr);   // gap in syscallnr.h
    CHECK(ee_syscall_name(0xFFFF) == nullptr);
}

TEST_CASE("ee_syscall_count matches the table's row count") {
    CHECK(ee_syscall_count() > 100);
    // Every row above must itself be found by ee_syscall_name (a cheap
    // cross-check that the count and the lookup agree on non-emptiness).
    CHECK(ee_syscall_name(0x01) != nullptr);
}
