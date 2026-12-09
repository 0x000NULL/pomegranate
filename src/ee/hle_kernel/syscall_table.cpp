#include "ee/hle_kernel/syscall_table.h"

#include <cstring>

namespace ps2 {

namespace {

/// One row: `number` is the *signed* ps2sdk __NR_ value exactly as
/// ee/kernel/include/syscallnr.h spells it (negative literal = ps2sdk's own
/// interrupt-context encoding), `name` is the macro name with the __NR_
/// prefix stripped and nothing else changed -- including any leading
/// underscore ps2sdk itself put on the name (e.g. "_iWakeupThread",
/// "_SetAlarm"). Where ps2sdk defines two macros for the same slot (the
/// RFU060/SetupThread, RFU061/SetupHeap and the *Handler2 aliases), the
/// clearer public alias is used instead of the raw RFU/alias name -- this
/// matches how the original spec itself asked for SetupThread/SetupHeap.
/// Likewise the SifXxx family uses the clean alias over the internal
/// sceSifXxx/isceSifXxx spelling ps2sdk's asm actually exports.
struct Row {
    s32 number;
    const char* name;
};

// clang-format off
constexpr Row kSyscalls[] = {
    {0x01, "ResetEE"},
    {0x02, "SetGsCrt"},
    {0x04, "KExit"},
    {0x05, "ResumeIntrDispatch"},
    {0x06, "_LoadExecPS2"},
    {0x07, "_ExecPS2"},
    {0x08, "ResumeT3IntrDispatch"},
    {0x09, "RFU009"},
    {0x0a, "AddSbusIntcHandler"},
    {0x0b, "RemoveSbusIntcHandler"},
    {0x0c, "Interrupt2Iop"},
    {0x0d, "SetVTLBRefillHandler"},
    {0x0e, "SetVCommonHandler"},
    {0x0f, "SetVInterruptHandler"},
    {0x10, "AddIntcHandler"},
    {0x11, "RemoveIntcHandler"},
    {0x12, "AddDmacHandler"},
    {0x13, "RemoveDmacHandler"},
    {0x14, "_EnableIntc"},
    {0x15, "_DisableIntc"},
    {0x16, "_EnableDmac"},
    {0x17, "_DisableDmac"},
    // DISCREPANCY vs the original spec: the prompt's boot list calls these
    // plain "SetAlarm"/"ReleaseAlarm" at 0x18/0x19. ps2sdk actually has TWO
    // distinct pairs: the internal, underscore-prefixed 0x18/0x19 below, and
    // a *separate* public SetAlarm/ReleaseAlarm at 0xfc/0xfe (see below).
    {0x18, "_SetAlarm"},
    {0x19, "_ReleaseAlarm"},
    // DISCREPANCY vs the original spec: the prompt's boot list guesses
    // iSetAlarm/iReleaseAlarm are 0x1A/0x1B (a positive continuation of the
    // 0x14-0x17 Intc/Dmac block). They are not -- 0x1a-0x1d are the
    // i-variants of _EnableIntc/_DisableIntc/_EnableDmac/_DisableDmac
    // (immediately below), and _iSetAlarm/_iReleaseAlarm are -0x1e/-0x1f.
    {-0x1a, "_iEnableIntc"},
    {-0x1b, "_iDisableIntc"},
    {-0x1c, "_iEnableDmac"},
    {-0x1d, "_iDisableDmac"},
    {-0x1e, "_iSetAlarm"},
    {-0x1f, "_iReleaseAlarm"},
    {0x20, "CreateThread"},
    {0x21, "DeleteThread"},
    {0x22, "StartThread"},
    {0x23, "ExitThread"},
    {0x24, "ExitDeleteThread"},
    {0x25, "TerminateThread"},
    {-0x26, "iTerminateThread"},
    {0x27, "DisableDispatchThread"},
    {0x28, "EnableDispatchThread"},
    {0x29, "ChangeThreadPriority"},
    {-0x2a, "iChangeThreadPriority"},
    {0x2b, "RotateThreadReadyQueue"},
    {-0x2c, "_iRotateThreadReadyQueue"},
    {0x2d, "ReleaseWaitThread"},
    {-0x2e, "iReleaseWaitThread"},
    {0x2f, "GetThreadId"},
    {-0x2f, "_iGetThreadId"},  // same magnitude as GetThreadId; sign-only
    {0x30, "ReferThreadStatus"},
    {-0x31, "iReferThreadStatus"},
    {0x32, "SleepThread"},
    {0x33, "WakeupThread"},
    {-0x34, "_iWakeupThread"},
    {0x35, "CancelWakeupThread"},
    {-0x36, "iCancelWakeupThread"},
    {0x37, "SuspendThread"},
    {-0x38, "_iSuspendThread"},
    {0x39, "ResumeThread"},
    {-0x3a, "iResumeThread"},
    {0x3b, "RFU059"},
    {0x3c, "SetupThread"},   // ps2sdk: RFU060, aliased to SetupThread
    {0x3d, "SetupHeap"},     // ps2sdk: RFU061, aliased to SetupHeap
    {0x3e, "EndOfHeap"},
    {0x40, "CreateSema"},
    {0x41, "DeleteSema"},
    {0x42, "SignalSema"},
    {-0x43, "iSignalSema"},
    {0x44, "WaitSema"},
    {0x45, "PollSema"},
    {-0x46, "iPollSema"},
    {0x47, "ReferSemaStatus"},
    {-0x48, "iReferSemaStatus"},
    {-0x49, "iDeleteSema"},
    {0x4a, "SetOsdConfigParam"},
    {0x4b, "GetOsdConfigParam"},
    {0x4c, "GetGsHParam"},
    {0x4d, "GetGsVParam"},
    {0x4e, "SetGsHParam"},
    {0x4f, "SetGsVParam"},
    {0x50, "CreateEventFlag"},
    {0x51, "DeleteEventFlag"},
    {0x52, "SetEventFlag"},
    // DISCREPANCY / notable exception: ps2sdk defines this as *positive*
    // 0x53, not -0x53. It is the one "i"-prefixed syscall in the whole
    // table that does NOT follow the negative-number convention.
    {0x53, "iSetEventFlag"},
    {0x54, "xlaunch"},
    {0x55, "PutTLBEntry"},
    {-0x55, "iPutTLBEntry"},  // same magnitude as PutTLBEntry, sign-only
    {0x56, "_SetTLBEntry"},
    {-0x56, "iSetTLBEntry"},  // same magnitude, sign-only
    {0x57, "GetTLBEntry"},
    {-0x57, "iGetTLBEntry"},  // same magnitude, sign-only
    {0x58, "ProbeTLBEntry"},
    {-0x58, "iProbeTLBEntry"},  // same magnitude, sign-only
    {0x59, "ExpandScratchPad"},
    {0x5a, "Copy"},
    {0x5b, "GetEntryAddress"},
    {0x5c, "EnableIntcHandler"},
    {-0x5c, "iEnableIntcHandler"},  // same magnitude, sign-only
    {0x5d, "DisableIntcHandler"},
    {-0x5d, "iDisableIntcHandler"},  // same magnitude, sign-only
    {0x5e, "EnableDmacHandler"},
    {-0x5e, "iEnableDmacHandler"},  // same magnitude, sign-only
    {0x5f, "DisableDmacHandler"},
    {-0x5f, "iDisableDmacHandler"},  // same magnitude, sign-only
    {0x60, "KSeg0"},
    {0x61, "EnableCache"},
    {0x62, "DisableCache"},
    {0x63, "GetCop0"},
    {0x64, "FlushCache"},
    {0x66, "CpuConfig"},
    // Note: unlike the TLB/Handler/Gs/Sif pairs above, iGetCop0/iFlushCache/
    // iCpuConfig do NOT share their sync counterpart's magnitude (0x63/0x64/
    // 0x66 vs 0x67/0x68/0x6a) -- ps2sdk just picked the next free slots.
    // the original spec's "iFlushCache 0x68" magnitude is correct; only the
    // sign (negative, confirmed here) was left implicit there.
    {-0x67, "iGetCop0"},
    {-0x68, "iFlushCache"},
    {0x69, "RFU105"},
    {-0x6a, "iCpuConfig"},
    {0x6b, "SifStopDma"},  // ps2sdk: sceSifStopDma
    {0x6c, "SetCPUTimerHandler"},
    {0x6d, "SetCPUTimer"},
    {0x6e, "SetOsdConfigParam2"},
    {0x6f, "GetOsdConfigParam2"},
    {0x70, "GsGetIMR"},
    {-0x70, "iGsGetIMR"},  // same magnitude, sign-only
    {0x71, "GsPutIMR"},
    {-0x71, "iGsPutIMR"},  // same magnitude, sign-only
    {0x72, "SetPgifHandler"},
    {0x73, "SetVSyncFlag"},
    {0x74, "SetSyscall"},
    {0x75, "_print"},
    {0x76, "SifDmaStat"},   // ps2sdk: sceSifDmaStat
    {-0x76, "iSifDmaStat"},  // ps2sdk: isceSifDmaStat; same magnitude, sign-only
    {0x77, "SifSetDma"},    // ps2sdk: sceSifSetDma
    {-0x77, "iSifSetDma"},  // ps2sdk: isceSifSetDma; same magnitude, sign-only
    {0x78, "SifSetDChain"},   // ps2sdk: sceSifSetDChain
    {-0x78, "iSifSetDChain"}, // ps2sdk: isceSifSetDChain; same magnitude, sign-only
    {0x79, "SifSetReg"},    // ps2sdk: sceSifSetReg
    {0x7a, "SifGetReg"},    // ps2sdk: sceSifGetReg
    {0x7b, "_ExecOSD"},
    {0x7c, "Deci2Call"},
    {0x7d, "PSMode"},
    {0x7e, "MachineType"},
    {0x7f, "GetMemorySize"},
    {0x80, "_GetGsDxDyOffset"},
    {0x82, "_InitTLB"},
    {0x83, "FindAddress"},
    {0x85, "SetMemoryMode"},
    {0x86, "GetMemoryMode"},
    {0x87, "ExecPSX"},
    // The public SetAlarm/ReleaseAlarm and their "i" counterparts: ps2sdk
    // assigns these completely different numbers from the internal
    // _SetAlarm/_ReleaseAlarm pair at 0x18/0x19 above.
    {0xfc, "SetAlarm"},
    {-0xfd, "iSetAlarm"},
    {0xfe, "ReleaseAlarm"},
    {-0xff, "iReleaseAlarm"},
};
// clang-format on

constexpr int kSyscallCount = static_cast<int>(sizeof(kSyscalls) / sizeof(kSyscalls[0]));

}  // namespace

int ee_syscall_count() {
    return kSyscallCount;
}

const char* ee_syscall_name(u32 number, bool ivariant) {
    const s32 want = ivariant ? -static_cast<s32>(number) : static_cast<s32>(number);
    for (const auto& row : kSyscalls) {
        if (row.number == want) return row.name;
    }
    return nullptr;
}

}  // namespace ps2
