// IOP library export ordinal tables for the HLE IOP kernel (frozen).
//
// Each table maps an export ordinal (position in the library's export table, starting at 0) to a name. Ordinals
// 0-3 are the standard module-control slots (_start, reinit/deinit, internal data, or stubs). Names come from the
// DECLARE_EXPORT lists in the ps2sdk exports.tab files (github.com/ps2dev/ps2sdk, master), one per library:
//   sysmem   iop/system/sysmem/src/exports.tab
//   loadcore iop/system/loadcore/src/exports.tab
//   intrman  iop/system/intrman/src/exports.tab
//   dmacman  iop/system/dmacman/src/exports.tab
//   timrman  iop/system/timrman/src/exports.tab
//   heaplib  iop/system/heaplib/src/exports.tab
//   sysclib  iop/system/sysclib/src/exports.tab
//   stdio    iop/system/stdio/src/exports.tab
//   thbase   iop/system/threadman/src/exports.tab
//   thsemap  iop/system/threadman/src/exports.tab
//   thevent  iop/system/threadman/src/exports.tab
//   thmsgbx  iop/system/threadman/src/exports.tab
//   thfpool  iop/system/threadman/src/exports.tab
//   thvpool  iop/system/threadman/src/exports.tab
//   thrdman  iop/system/threadman/src/exports.tab
//   vblank   iop/system/vblank/src/exports.tab
//   ioman    iop/system/iomanx/src/exports.tab
//   modload  iop/system/modload/src/exports.tab
//   sifman   iop/system/sifman/src/exports.tab
//   sifcmd   iop/system/sifcmd/src/exports.tab
//   cdvdman  iop/cdvd/cdvdman/src/exports.tab
//   cdvdfsv  iop/cdvd/cdvdfsv/src/exports.tab
//   secrman  iop/security/secrman/src/exports.tab
//   eesync   iop/system/eesync/src/exports.tab
//   romdrv   iop/fs/romdrv/src/exports.tab
// ps2sdk #ifdef handling: the ioman table is iomanx's IOMANX_ENABLE_LEGACY_IOMAN_HOOK "ioman 1.4" table (the
// standalone iop/system/ioman table is v1.1 with only 25 entries); eesync's table is under
// EESYNC_REGISTER_EXPORTS (taken); cdvdman uses the CDVD_VARIANT_DNAS names (same ordinals either way);
// romdrv excludes ROMDRV_EXPORT_DEVICES and secrman excludes BUILDING_ARCADE_SECRMAN.
//
// Table length and version are reconciled against the IOPRP270 module binaries of the target game (export count
// including ordinals 0-3). Where IOPRP data exists it wins; sysmem, intrman, dmacman, heaplib, secrman and vblank
// have no IOPRP data and use ps2sdk's count and version. Names of the form <lib>_unknown_<ord> are placeholders.
//
// Mismatches (library: ps2sdk count -> IOPRP count, action):
//   ioman    ps2sdk  25, IOPRP  35: iop/system/ioman is v1.01 with 25 entries; used iomanx's legacy ioman v1.04
//                                  table instead (35 entries, matches IOPRP). Its names are iomanx's internal
//                                  ones (ioman_open, iomanX_close, ...); ordinal 14 (dclose) repeats iomanX_close.
//   sysclib  ps2sdk  45, IOPRP  43:
//       - truncated to 43 (dropped 2 entries: _retnegativeone, strtok_r)
//       - version 1.03 taken from IOPRP (ps2sdk says 1.01)
//   stdio    ps2sdk  15, IOPRP  15:
//       - version 1.03 taken from IOPRP (ps2sdk says 1.02)
//   modload  ps2sdk  32, IOPRP  32:
//       - version 1.06 taken from IOPRP (ps2sdk says 1.07)
//   cdvdman  ps2sdk 191, IOPRP 123:
//       - truncated to 123 (dropped 68 entries: sceCdDoesUniqueKeyExist)
#pragma once

#include <iterator>
#include <string_view>

#include "common/types.h"

namespace ps2::iop::hle {

enum class Lib : u8 {
    sysmem,
    loadcore,
    intrman,
    dmacman,
    timrman,
    heaplib,
    sysclib,
    stdio,
    thbase,
    thsemap,
    thevent,
    thmsgbx,
    thfpool,
    thvpool,
    thrdman,
    vblank,
    ioman,
    modload,
    sifman,
    sifcmd,
    cdvdman,
    cdvdfsv,
    secrman,
    eesync,
    romdrv,
    Count,
};

struct LibraryDesc {
    const char* name;
    u16 version;  // (major << 8) | minor
    u16 count;    // number of exports, including ordinals 0-3
    const char* const* names;
};

namespace names {

// sysmem 1.02, 16 exports
inline constexpr const char* sysmem[] = {
    "_start",  // 0
    "sysmem_reinit",  // 1
    "_retonly",  // 2
    "GetSysmemInternalData",  // 3
    "AllocSysMemory",  // 4
    "FreeSysMemory",  // 5
    "QueryMemSize",  // 6
    "QueryMaxFreeMemSize",  // 7
    "QueryTotalFreeMemSize",  // 8
    "QueryBlockTopAddress",  // 9
    "QueryBlockSize",  // 10
    "GetSysMemoryInfo",  // 11
    "_retonly",  // 12
    "_retonly",  // 13
    "Kprintf",  // 14
    "KprintfSet",  // 15
};

// loadcore 1.03, 28 exports
inline constexpr const char* loadcore[] = {
    "_start",  // 0
    "_retonly",  // 1
    "_retonly",  // 2
    "GetLoadcoreInternalData",  // 3
    "FlushIcache",  // 4
    "FlushDcache",  // 5
    "RegisterLibraryEntries",  // 6
    "ReleaseLibraryEntries",  // 7
    "LinkLibraryEntries",  // 8
    "UnLinkLibraryEntries",  // 9
    "RegisterNonAutoLinkEntries",  // 10
    "QueryLibraryEntryTable",  // 11
    "QueryBootMode",  // 12
    "RegisterBootMode",  // 13
    "LockLibraryClient",  // 14
    "UnLockLibraryClient",  // 15
    "RegisterModule",  // 16
    "ReleaseModule",  // 17
    "_retonly",  // 18
    "_retonly",  // 19
    "AddRebootNotifyHandler",  // 20
    "SetCacheCtrl",  // 21
    "ProbeExecutableObject",  // 22
    "LoadExecutableObject",  // 23
    "SearchModuleCBByAddr",  // 24
    "ApplyElfRelSection",  // 25
    "CopyModInfo",  // 26
    "SetRebootTimeLibraryHandlingMode",  // 27
};

// intrman 1.02, 32 exports
inline constexpr const char* intrman[] = {
    "_start",  // 0
    "_retonly",  // 1
    "intrman_deinit",  // 2
    "GetIntrmanInternalData",  // 3
    "RegisterIntrHandler",  // 4
    "ReleaseIntrHandler",  // 5
    "EnableIntr",  // 6
    "DisableIntr",  // 7
    "CpuDisableIntr",  // 8
    "CpuEnableIntr",  // 9
    "intrman_syscall_04_CpuDisableIntr",  // 10
    "intrman_syscall_08_CpuEnableIntr",  // 11
    "CpuGetICTRL",  // 12
    "CpuEnableICTRL",  // 13
    "CpuInvokeInKmode",  // 14
    "DisableDispatchIntr",  // 15
    "EnableDispatchIntr",  // 16
    "CpuSuspendIntr",  // 17
    "CpuResumeIntr",  // 18
    "CpuSuspendIntr",  // 19
    "CpuResumeIntr",  // 20
    "intrman_syscall_10",  // 21
    "intrman_syscall_14",  // 22
    "QueryIntrContext",  // 23
    "QueryIntrStack",  // 24
    "iCatchMultiIntr",  // 25
    "_retonly",  // 26
    "intrman_set_dmac2_interrupt_handler_mask",  // 27
    "SetNewCtxCb",  // 28
    "ResetNewCtxCb",  // 29
    "SetShouldPreemptCb",  // 30
    "ResetShouldPreemptCb",  // 31
};

// dmacman 1.02, 36 exports
inline constexpr const char* dmacman[] = {
    "_start",  // 0
    "_retonly",  // 1
    "dmacman_deinit",  // 2
    "_retonly",  // 3
    "dmac_ch_set_madr",  // 4
    "dmac_ch_get_madr",  // 5
    "dmac_ch_set_bcr",  // 6
    "dmac_ch_get_bcr",  // 7
    "dmac_ch_set_chcr",  // 8
    "dmac_ch_get_chcr",  // 9
    "dmac_ch_set_tadr",  // 10
    "dmac_ch_get_tadr",  // 11
    "dmac_set_4_9_a",  // 12
    "dmac_get_4_9_a",  // 13
    "dmac_set_dpcr",  // 14
    "dmac_get_dpcr",  // 15
    "dmac_set_dpcr2",  // 16
    "dmac_get_dpcr2",  // 17
    "dmac_set_dpcr3",  // 18
    "dmac_get_dpcr3",  // 19
    "dmac_set_dicr",  // 20
    "dmac_get_dicr",  // 21
    "dmac_set_dicr2",  // 22
    "dmac_get_dicr2",  // 23
    "dmac_set_BF80157C",  // 24
    "dmac_get_BF80157C",  // 25
    "dmac_set_BF801578",  // 26
    "dmac_get_BF801578",  // 27
    "sceSetSliceDMA",  // 28
    "dmac_set_dma_chained_spu_sif0",  // 29
    "dmac_set_dma_sif0",  // 30
    "dmac_set_dma_sif1",  // 31
    "sceStartDMA",  // 32
    "sceSetDMAPriority",  // 33
    "sceEnableDMAChannel",  // 34
    "sceDisableDMAChannel",  // 35
};

// timrman 1.03, 28 exports
inline constexpr const char* timrman[] = {
    "_start",  // 0
    "_retonly",  // 1
    "_retonly",  // 2
    "GetTimersTable",  // 3
    "AllocHardTimer",  // 4
    "ReferHardTimer",  // 5
    "FreeHardTimer",  // 6
    "SetTimerMode",  // 7
    "GetTimerStatus",  // 8
    "SetTimerCounter",  // 9
    "GetTimerCounter",  // 10
    "SetTimerCompare",  // 11
    "GetTimerCompare",  // 12
    "SetHoldMode",  // 13
    "GetHoldMode",  // 14
    "GetHoldReg",  // 15
    "GetHardTimerIntrCode",  // 16
    "GetTimerMode",  // 17
    "GetTimerReadFunc",  // 18
    "_retneg",  // 19
    "SetTimerHandler",  // 20
    "SetOverflowHandler",  // 21
    "SetupHardTimer",  // 22
    "StartHardTimer",  // 23
    "StopHardTimer",  // 24
    "_retneg",  // 25
    "_retneg",  // 26
    "_retneg",  // 27
};

// heaplib 1.01, 18 exports
inline constexpr const char* heaplib[] = {
    "_start",  // 0
    "_retonly",  // 1
    "_retonly",  // 2
    "_retonly",  // 3
    "CreateHeap",  // 4
    "DeleteHeap",  // 5
    "AllocHeapMemory",  // 6
    "FreeHeapMemory",  // 7
    "HeapTotalFreeSize",  // 8
    "_retonly",  // 9
    "_retonly",  // 10
    "HeapPrepare",  // 11
    "heaplib_12_chunk_is_valid",  // 12
    "heaplib_13_chunk_do_allocate",  // 13
    "heaplib_14_chunk_do_iterate",  // 14
    "HeapChunkSize",  // 15
    "_retonly",  // 16
    "_retonly",  // 17
};

// sysclib 1.03, 43 exports
inline constexpr const char* sysclib[] = {
    "_start",  // 0
    "_retonly",  // 1
    "_retonly",  // 2
    "_retonly",  // 3
    "setjmp",  // 4
    "longjmp",  // 5
    "_toupper",  // 6
    "_tolower",  // 7
    "look_ctype_table",  // 8
    "get_ctype_table",  // 9
    "memchr",  // 10
    "memcmp",  // 11
    "memcpy",  // 12
    "memmove",  // 13
    "memset",  // 14
    "bcmp",  // 15
    "bcopy",  // 16
    "bzero",  // 17
    "prnt",  // 18
    "sprintf",  // 19
    "strcat",  // 20
    "strchr",  // 21
    "strcmp",  // 22
    "strcpy",  // 23
    "strcspn",  // 24
    "index",  // 25
    "rindex",  // 26
    "strlen",  // 27
    "strncat",  // 28
    "strncmp",  // 29
    "strncpy",  // 30
    "strpbrk",  // 31
    "strrchr",  // 32
    "strspn",  // 33
    "strstr",  // 34
    "strtok",  // 35
    "strtol",  // 36
    "atob",  // 37
    "strtoul",  // 38
    "_retonly",  // 39
    "_wmemcopy",  // 40
    "_wmemset",  // 41
    "vsprintf",  // 42
};

// stdio 1.03, 15 exports
inline constexpr const char* stdio[] = {
    "_start",  // 0
    "_retonly",  // 1
    "_retonly",  // 2
    "_retonly",  // 3
    "printf",  // 4
    "getchar",  // 5
    "putchar",  // 6
    "puts",  // 7
    "gets",  // 8
    "fdprintf",  // 9
    "fdgetc",  // 10
    "fdputc",  // 11
    "fdputs",  // 12
    "fdgets",  // 13
    "vfdprintf",  // 14
};

// thbase 1.02, 52 exports
inline constexpr const char* thbase[] = {
    "_start",  // 0
    "_retonly",  // 1
    "_retonly",  // 2
    "GetThreadCtx",  // 3
    "CreateThread",  // 4
    "DeleteThread",  // 5
    "StartThread",  // 6
    "StartThreadArgs",  // 7
    "ExitThread",  // 8
    "ExitDeleteThread",  // 9
    "TerminateThread",  // 10
    "iTerminateThread",  // 11
    "DisableDispatchThread",  // 12
    "EnableDispatchThread",  // 13
    "ChangeThreadPriority",  // 14
    "iChangeThreadPriority",  // 15
    "RotateThreadReadyQueue",  // 16
    "iRotateThreadReadyQueue",  // 17
    "ReleaseWaitThread",  // 18
    "iReleaseWaitThread",  // 19
    "GetThreadId",  // 20
    "CheckThreadStack",  // 21
    "ReferThreadStatus",  // 22
    "iReferThreadStatus",  // 23
    "SleepThread",  // 24
    "WakeupThread",  // 25
    "iWakeupThread",  // 26
    "CancelWakeupThread",  // 27
    "iCancelWakeupThread",  // 28
    "SuspendThread",  // 29
    "iSuspendThread",  // 30
    "ResumeThread",  // 31
    "iResumeThread",  // 32
    "DelayThread",  // 33
    "GetSystemTime",  // 34
    "SetAlarm",  // 35
    "iSetAlarm",  // 36
    "CancelAlarm",  // 37
    "iCancelAlarm",  // 38
    "USec2SysClock",  // 39
    "SysClock2USec",  // 40
    "GetSystemStatusFlag",  // 41
    "GetThreadCurrentPriority",  // 42
    "GetSystemTimeLow",  // 43
    "ReferSystemStatus",  // 44
    "ReferThreadRunStatus",  // 45
    "GetThreadStackFreeSize",  // 46
    "GetThreadmanIdList",  // 47
    "_retonly",  // 48
    "_retonly",  // 49
    "_retonly",  // 50
    "_retonly",  // 51
};

// thsemap 1.01, 13 exports
inline constexpr const char* thsemap[] = {
    "_retonly",  // 0
    "_retonly",  // 1
    "_retonly",  // 2
    "_retonly",  // 3
    "CreateSema",  // 4
    "DeleteSema",  // 5
    "SignalSema",  // 6
    "iSignalSema",  // 7
    "WaitSema",  // 8
    "PollSema",  // 9
    "_retonly",  // 10
    "ReferSemaStatus",  // 11
    "iReferSemaStatus",  // 12
};

// thevent 1.01, 15 exports
inline constexpr const char* thevent[] = {
    "_retonly",  // 0
    "_retonly",  // 1
    "_retonly",  // 2
    "_retonly",  // 3
    "CreateEventFlag",  // 4
    "DeleteEventFlag",  // 5
    "SetEventFlag",  // 6
    "iSetEventFlag",  // 7
    "ClearEventFlag",  // 8
    "iClearEventFlag",  // 9
    "WaitEventFlag",  // 10
    "PollEventFlag",  // 11
    "_retonly",  // 12
    "ReferEventFlagStatus",  // 13
    "iReferEventFlagStatus",  // 14
};

// thmsgbx 1.01, 13 exports
inline constexpr const char* thmsgbx[] = {
    "_retonly",  // 0
    "_retonly",  // 1
    "_retonly",  // 2
    "_retonly",  // 3
    "CreateMbx",  // 4
    "DeleteMbx",  // 5
    "SendMbx",  // 6
    "iSendMbx",  // 7
    "ReceiveMbx",  // 8
    "PollMbx",  // 9
    "_retonly",  // 10
    "ReferMbxStatus",  // 11
    "iReferMbxStatus",  // 12
};

// thfpool 1.01, 13 exports
inline constexpr const char* thfpool[] = {
    "_retonly",  // 0
    "_retonly",  // 1
    "_retonly",  // 2
    "_retonly",  // 3
    "CreateFpl",  // 4
    "DeleteFpl",  // 5
    "AllocateFpl",  // 6
    "pAllocateFpl",  // 7
    "ipAllocateFpl",  // 8
    "FreeFpl",  // 9
    "_retonly",  // 10
    "ReferFplStatus",  // 11
    "iReferFplStatus",  // 12
};

// thvpool 1.01, 13 exports
inline constexpr const char* thvpool[] = {
    "_retonly",  // 0
    "_retonly",  // 1
    "_retonly",  // 2
    "_retonly",  // 3
    "CreateVpl",  // 4
    "DeleteVpl",  // 5
    "AllocateVpl",  // 6
    "pAllocateVpl",  // 7
    "ipAllocateVpl",  // 8
    "FreeVpl",  // 9
    "_retonly",  // 10
    "ReferVplStatus",  // 11
    "iReferVplStatus",  // 12
};

// thrdman 1.02, 4 exports
inline constexpr const char* thrdman[] = {
    "_retonly",  // 0
    "_retonly",  // 1
    "_retonly",  // 2
    "_retonly",  // 3
};

// vblank 1.01, 10 exports
inline constexpr const char* vblank[] = {
    "_start",  // 0
    "_retonly",  // 1
    "_retonly",  // 2
    "GetVblankInternalData",  // 3
    "WaitVblankStart",  // 4
    "WaitVblankEnd",  // 5
    "WaitVblank",  // 6
    "WaitNonVblank",  // 7
    "RegisterVblankHandler",  // 8
    "ReleaseVblankHandler",  // 9
};

// ioman 1.04, 35 exports
inline constexpr const char* ioman[] = {
    "_start",  // 0
    "_retonly",  // 1
    "_retonly",  // 2
    "_retonly",  // 3
    "ioman_open",  // 4
    "iomanX_close",  // 5
    "iomanX_read",  // 6
    "iomanX_write",  // 7
    "iomanX_lseek",  // 8
    "iomanX_ioctl",  // 9
    "iomanX_remove",  // 10
    "ioman_mkdir",  // 11
    "iomanX_rmdir",  // 12
    "iomanX_dopen",  // 13
    "iomanX_close",  // 14
    "ioman_dread",  // 15
    "ioman_getstat",  // 16
    "ioman_chstat",  // 17
    "ioman_format",  // 18
    "_retonly",  // 19
    "iomanX_AddDrv",  // 20
    "iomanX_DelDrv",  // 21
    "iomanX_GetDevType",  // 22
    "iomanX_StdioInit",  // 23
    "_retonly",  // 24
    "iomanX_rename",  // 25
    "iomanX_chdir",  // 26
    "iomanX_sync",  // 27
    "iomanX_mount",  // 28
    "iomanX_umount",  // 29
    "iomanX_lseek64",  // 30
    "iomanX_devctl",  // 31
    "iomanX_symlink",  // 32
    "iomanX_readlink",  // 33
    "iomanX_ioctl2",  // 34
};

// modload 1.06, 32 exports
inline constexpr const char* modload[] = {
    "_start",  // 0
    "_retonly",  // 1
    "_retonly",  // 2
    "GetModloadInternalData",  // 3
    "ReBootStart",  // 4
    "LoadModuleAddress",  // 5
    "LoadModule",  // 6
    "LoadStartModule",  // 7
    "StartModule",  // 8
    "LoadModuleBufferAddress",  // 9
    "LoadModuleBuffer",  // 10
    "LoadStartKelfModule",  // 11
    "SetSecrmanCallbacks",  // 12
    "SetCheckKelfPathCallback",  // 13
    "GetLoadfileCallbacks",  // 14
    "IsIllegalBootDevice",  // 15
    "GetModuleIdList",  // 16
    "ReferModuleStatus",  // 17
    "GetModuleIdListByName",  // 18
    "LoadModuleWithOption",  // 19
    "StopModule",  // 20
    "UnloadModule",  // 21
    "SearchModuleByName",  // 22
    "SearchModuleByAddress",  // 23
    "_retonly",  // 24
    "_retonly",  // 25
    "SelfStopModule",  // 26
    "SelfUnloadModule",  // 27
    "AllocLoadMemory",  // 28
    "FreeLoadMemory",  // 29
    "SetModuleFlags",  // 30
    "_retonly",  // 31
};

// sifman 1.01, 36 exports
inline constexpr const char* sifman[] = {
    "_start",  // 0
    "_retonly",  // 1
    "sifman_deinit",  // 2
    "_retonly",  // 3
    "sceSifDma2Init",  // 4
    "sceSifInit",  // 5
    "sceSifSetDChain",  // 6
    "sceSifSetDma",  // 7
    "sceSifDmaStat",  // 8
    "sceSifSetOneDma",  // 9
    "sceSifSendSync",  // 10
    "sceSifIsSending",  // 11
    "sceSifDma0Transfer",  // 12
    "sceSifDma0Sync",  // 13
    "sceSifDma0Sending",  // 14
    "sceSifDma1Transfer",  // 15
    "sceSifDma1Sync",  // 16
    "sceSifDma1Sending",  // 17
    "sceSifDma2Transfer",  // 18
    "sceSifDma2Sync",  // 19
    "sceSifDma2Sending",  // 20
    "sceSifGetMSFlag",  // 21
    "sceSifSetMSFlag",  // 22
    "sceSifGetSMFlag",  // 23
    "sceSifSetSMFlag",  // 24
    "sceSifGetMainAddr",  // 25
    "sceSifGetSubAddr",  // 26
    "sceSifSetSubAddr",  // 27
    "sceSifIntrMain",  // 28
    "sceSifCheckInit",  // 29
    "sceSifSetDmaIntrHandler",  // 30
    "sceSifResetDmaIntrHandler",  // 31
    "sceSifSetDmaIntr",  // 32
    "_retonly",  // 33
    "_retonly",  // 34
    "_retonly",  // 35
};

// sifcmd 1.01, 32 exports
inline constexpr const char* sifcmd[] = {
    "_start",  // 0
    "_retonly",  // 1
    "sifcmd_deinit",  // 2
    "_retonly",  // 3
    "sceSifInitCmd",  // 4
    "sceSifExitCmd",  // 5
    "sceSifGetSreg",  // 6
    "sceSifSetSreg",  // 7
    "sceSifSetCmdBuffer",  // 8
    "sceSifSetSysCmdBuffer",  // 9
    "sceSifAddCmdHandler",  // 10
    "sceSifRemoveCmdHandler",  // 11
    "sceSifSendCmd",  // 12
    "isceSifSendCmd",  // 13
    "sceSifInitRpc",  // 14
    "sceSifBindRpc",  // 15
    "sceSifCallRpc",  // 16
    "sceSifRegisterRpc",  // 17
    "sceSifCheckStatRpc",  // 18
    "sceSifSetRpcQueue",  // 19
    "sceSifGetNextRequest",  // 20
    "sceSifExecRequest",  // 21
    "sceSifRpcLoop",  // 22
    "sceSifGetOtherData",  // 23
    "sceSifRemoveRpc",  // 24
    "sceSifRemoveRpcQueue",  // 25
    "sceSifSetSif1CB",  // 26
    "sceSifClearSif1CB",  // 27
    "sceSifSendCmdIntr",  // 28
    "isceSifSendCmdIntr",  // 29
    "_retonly",  // 30
    "_retonly",  // 31
};

// cdvdman 1.01, 123 exports
inline constexpr const char* cdvdman[] = {
    "_start",  // 0
    "_retonly",  // 1
    "cdvdman_termcall",  // 2
    "_retonly",  // 3
    "sceCdInit",  // 4
    "sceCdStandby",  // 5
    "sceCdRead",  // 6
    "sceCdSeek",  // 7
    "sceCdGetError",  // 8
    "sceCdGetToc",  // 9
    "sceCdSearchFile",  // 10
    "sceCdSync",  // 11
    "sceCdGetDiskType",  // 12
    "sceCdDiskReady",  // 13
    "sceCdTrayReq",  // 14
    "sceCdStop",  // 15
    "sceCdPosToInt",  // 16
    "sceCdIntToPos",  // 17
    "_retzero",  // 18
    "_retzero",  // 19
    "_retzero",  // 20
    "sceCdCheckCmd",  // 21
    "sceCdRI",  // 22
    "_retzero",  // 23
    "sceCdReadClock",  // 24
    "_retzero",  // 25
    "_retzero",  // 26
    "_retzero",  // 27
    "sceCdStatus",  // 28
    "sceCdApplySCmd",  // 29
    "_retzero",  // 30
    "_retzero",  // 31
    "_retzero",  // 32
    "_retzero",  // 33
    "_retzero",  // 34
    "_retzero",  // 35
    "_retzero",  // 36
    "sceCdCallback",  // 37
    "sceCdPause",  // 38
    "sceCdBreak",  // 39
    "sceCdReadCDDA",  // 40
    "_retzero",  // 41
    "_retzero",  // 42
    "_retzero",  // 43
    "sceCdGetReadPos",  // 44
    "sceCdCtrlADout",  // 45
    "sceCdNop",  // 46
    "sceGetFsvRbuf",  // 47
    "sceCdstm0Cb",  // 48
    "sceCdstm1Cb",  // 49
    "sceCdSC",  // 50
    "sceCdRC",  // 51
    "_retzero",  // 52
    "_retzero",  // 53
    "sceCdApplyNCmd",  // 54
    "_retzero",  // 55
    "sceCdStInit",  // 56
    "sceCdStRead",  // 57
    "sceCdStSeek",  // 58
    "sceCdStStart",  // 59
    "sceCdStStat",  // 60
    "sceCdStStop",  // 61
    "sceCdRead0",  // 62
    "sceCdRV",  // 63
    "sceCdRM",  // 64
    "_retzero",  // 65
    "sceCdReadChain",  // 66
    "sceCdStPause",  // 67
    "sceCdStResume",  // 68
    "_retzero",  // 69
    "_retzero",  // 70
    "_retzero",  // 71
    "_retzero",  // 72
    "_retzero",  // 73
    "sceCdPowerOff",  // 74
    "sceCdMmode",  // 75
    "_retzero",  // 76
    "sceCdStSeekF",  // 77
    "sceCdPOffCallback",  // 78
    "sceCdReadDiskID",  // 79
    "sceCdReadGUID",  // 80
    "sceCdSetTimeout",  // 81
    "sceCdReadModelID",  // 82
    "sceCdReadDvdDualInfo",  // 83
    "sceCdLayerSearchFile",  // 84
    "_retzero",  // 85
    "_retzero",  // 86
    "_retzero",  // 87
    "_retzero",  // 88
    "_retzero",  // 89
    "_retzero",  // 90
    "_retzero",  // 91
    "_retzero",  // 92
    "_retzero",  // 93
    "_retzero",  // 94
    "_retzero",  // 95
    "_retzero",  // 96
    "_retzero",  // 97
    "_retzero",  // 98
    "_retzero",  // 99
    "_retzero",  // 100
    "_retzero",  // 101
    "_retzero",  // 102
    "_retzero",  // 103
    "_retzero",  // 104
    "_retzero",  // 105
    "_retzero",  // 106
    "_retzero",  // 107
    "_retzero",  // 108
    "_retzero",  // 109
    "_retzero",  // 110
    "_retzero",  // 111
    "sceCdApplySCmd2",  // 112
    "_retzero",  // 113
    "sceCdRE",  // 114
    "_retzero",  // 115
    "_retzero",  // 116
    "_retzero",  // 117
    "_retzero",  // 118
    "_retzero",  // 119
    "_retzero",  // 120
    "_retzero",  // 121
    "_retzero",  // 122
};

// cdvdfsv 1.01, 6 exports
inline constexpr const char* cdvdfsv[] = {
    "_start",  // 0
    "_retonly",  // 1
    "_retonly",  // 2
    "_retonly",  // 3
    "cdvdfsv_dummyentry",  // 4
    "sceCdChangeThreadPriority",  // 5
};

// secrman 1.04, 20 exports
inline constexpr const char* secrman[] = {
    "_start",  // 0
    "_retonly",  // 1
    "_exit",  // 2
    "_retonly",  // 3
    "SecrSetMcCommandHandler",  // 4
    "SecrSetMcDevIDHandler",  // 5
    "SecrAuthCard",  // 6
    "SecrResetAuthCard",  // 7
    "SecrCardBootHeader",  // 8
    "SecrCardBootBlock",  // 9
    "SecrCardBootFile",  // 10
    "SecrDiskBootHeader",  // 11
    "SecrDiskBootBlock",  // 12
    "SecrDiskBootFile",  // 13
    "SecrDownloadHeader",  // 14
    "SecrDownloadBlock",  // 15
    "SecrDownloadFile",  // 16
    "SecrDownloadGetKbit",  // 17
    "SecrDownloadGetKc",  // 18
    "SecrDownloadGetICVPS2",  // 19
};

// eesync 1.01, 6 exports
inline constexpr const char* eesync[] = {
    "_start",  // 0
    "_retonly",  // 1
    "_retonly",  // 2
    "_retonly",  // 3
    "_retonly",  // 4
    "_retonly",  // 5
};

// romdrv 2.01, 6 exports
inline constexpr const char* romdrv[] = {
    "_start",  // 0
    "_retonly",  // 1
    "_retonly",  // 2
    "_retonly",  // 3
    "romAddDevice",  // 4
    "romDelDevice",  // 5
};

}  // namespace names

inline constexpr LibraryDesc kLibraries[] = {
    {"sysmem", 0x0102, 16, names::sysmem},
    {"loadcore", 0x0103, 28, names::loadcore},
    {"intrman", 0x0102, 32, names::intrman},
    {"dmacman", 0x0102, 36, names::dmacman},
    {"timrman", 0x0103, 28, names::timrman},
    {"heaplib", 0x0101, 18, names::heaplib},
    {"sysclib", 0x0103, 43, names::sysclib},
    {"stdio", 0x0103, 15, names::stdio},
    {"thbase", 0x0102, 52, names::thbase},
    {"thsemap", 0x0101, 13, names::thsemap},
    {"thevent", 0x0101, 15, names::thevent},
    {"thmsgbx", 0x0101, 13, names::thmsgbx},
    {"thfpool", 0x0101, 13, names::thfpool},
    {"thvpool", 0x0101, 13, names::thvpool},
    {"thrdman", 0x0102, 4, names::thrdman},
    {"vblank", 0x0101, 10, names::vblank},
    {"ioman", 0x0104, 35, names::ioman},
    {"modload", 0x0106, 32, names::modload},
    {"sifman", 0x0101, 36, names::sifman},
    {"sifcmd", 0x0101, 32, names::sifcmd},
    {"cdvdman", 0x0101, 123, names::cdvdman},
    {"cdvdfsv", 0x0101, 6, names::cdvdfsv},
    {"secrman", 0x0104, 20, names::secrman},
    {"eesync", 0x0101, 6, names::eesync},
    {"romdrv", 0x0201, 6, names::romdrv},
};
static_assert(std::size(kLibraries) == static_cast<size_t>(Lib::Count));
static_assert(std::size(names::sysmem) == 16);
static_assert(std::size(names::loadcore) == 28);
static_assert(std::size(names::intrman) == 32);
static_assert(std::size(names::dmacman) == 36);
static_assert(std::size(names::timrman) == 28);
static_assert(std::size(names::heaplib) == 18);
static_assert(std::size(names::sysclib) == 43);
static_assert(std::size(names::stdio) == 15);
static_assert(std::size(names::thbase) == 52);
static_assert(std::size(names::thsemap) == 13);
static_assert(std::size(names::thevent) == 15);
static_assert(std::size(names::thmsgbx) == 13);
static_assert(std::size(names::thfpool) == 13);
static_assert(std::size(names::thvpool) == 13);
static_assert(std::size(names::thrdman) == 4);
static_assert(std::size(names::vblank) == 10);
static_assert(std::size(names::ioman) == 35);
static_assert(std::size(names::modload) == 32);
static_assert(std::size(names::sifman) == 36);
static_assert(std::size(names::sifcmd) == 32);
static_assert(std::size(names::cdvdman) == 123);
static_assert(std::size(names::cdvdfsv) == 6);
static_assert(std::size(names::secrman) == 20);
static_assert(std::size(names::eesync) == 6);
static_assert(std::size(names::romdrv) == 6);

/// Ordinal constants for every real export name. Stubs (_start, _retonly, _retzero, ...) and placeholders are
/// omitted. A leading underscore is moved to the end (_toupper -> toupper_); repeated names get a _2 suffix.
namespace ord {
namespace sysmem {
enum : u16 {
    sysmem_reinit = 1,
    GetSysmemInternalData = 3,
    AllocSysMemory = 4,
    FreeSysMemory = 5,
    QueryMemSize = 6,
    QueryMaxFreeMemSize = 7,
    QueryTotalFreeMemSize = 8,
    QueryBlockTopAddress = 9,
    QueryBlockSize = 10,
    GetSysMemoryInfo = 11,
    Kprintf = 14,
    KprintfSet = 15,
};
}  // namespace sysmem
namespace loadcore {
enum : u16 {
    GetLoadcoreInternalData = 3,
    FlushIcache = 4,
    FlushDcache = 5,
    RegisterLibraryEntries = 6,
    ReleaseLibraryEntries = 7,
    LinkLibraryEntries = 8,
    UnLinkLibraryEntries = 9,
    RegisterNonAutoLinkEntries = 10,
    QueryLibraryEntryTable = 11,
    QueryBootMode = 12,
    RegisterBootMode = 13,
    LockLibraryClient = 14,
    UnLockLibraryClient = 15,
    RegisterModule = 16,
    ReleaseModule = 17,
    AddRebootNotifyHandler = 20,
    SetCacheCtrl = 21,
    ProbeExecutableObject = 22,
    LoadExecutableObject = 23,
    SearchModuleCBByAddr = 24,
    ApplyElfRelSection = 25,
    CopyModInfo = 26,
    SetRebootTimeLibraryHandlingMode = 27,
};
}  // namespace loadcore
namespace intrman {
enum : u16 {
    intrman_deinit = 2,
    GetIntrmanInternalData = 3,
    RegisterIntrHandler = 4,
    ReleaseIntrHandler = 5,
    EnableIntr = 6,
    DisableIntr = 7,
    CpuDisableIntr = 8,
    CpuEnableIntr = 9,
    intrman_syscall_04_CpuDisableIntr = 10,
    intrman_syscall_08_CpuEnableIntr = 11,
    CpuGetICTRL = 12,
    CpuEnableICTRL = 13,
    CpuInvokeInKmode = 14,
    DisableDispatchIntr = 15,
    EnableDispatchIntr = 16,
    CpuSuspendIntr = 17,
    CpuResumeIntr = 18,
    CpuSuspendIntr_2 = 19,
    CpuResumeIntr_2 = 20,
    intrman_syscall_10 = 21,
    intrman_syscall_14 = 22,
    QueryIntrContext = 23,
    QueryIntrStack = 24,
    iCatchMultiIntr = 25,
    intrman_set_dmac2_interrupt_handler_mask = 27,
    SetNewCtxCb = 28,
    ResetNewCtxCb = 29,
    SetShouldPreemptCb = 30,
    ResetShouldPreemptCb = 31,
};
}  // namespace intrman
namespace dmacman {
enum : u16 {
    dmacman_deinit = 2,
    dmac_ch_set_madr = 4,
    dmac_ch_get_madr = 5,
    dmac_ch_set_bcr = 6,
    dmac_ch_get_bcr = 7,
    dmac_ch_set_chcr = 8,
    dmac_ch_get_chcr = 9,
    dmac_ch_set_tadr = 10,
    dmac_ch_get_tadr = 11,
    dmac_set_4_9_a = 12,
    dmac_get_4_9_a = 13,
    dmac_set_dpcr = 14,
    dmac_get_dpcr = 15,
    dmac_set_dpcr2 = 16,
    dmac_get_dpcr2 = 17,
    dmac_set_dpcr3 = 18,
    dmac_get_dpcr3 = 19,
    dmac_set_dicr = 20,
    dmac_get_dicr = 21,
    dmac_set_dicr2 = 22,
    dmac_get_dicr2 = 23,
    dmac_set_BF80157C = 24,
    dmac_get_BF80157C = 25,
    dmac_set_BF801578 = 26,
    dmac_get_BF801578 = 27,
    sceSetSliceDMA = 28,
    dmac_set_dma_chained_spu_sif0 = 29,
    dmac_set_dma_sif0 = 30,
    dmac_set_dma_sif1 = 31,
    sceStartDMA = 32,
    sceSetDMAPriority = 33,
    sceEnableDMAChannel = 34,
    sceDisableDMAChannel = 35,
};
}  // namespace dmacman
namespace timrman {
enum : u16 {
    GetTimersTable = 3,
    AllocHardTimer = 4,
    ReferHardTimer = 5,
    FreeHardTimer = 6,
    SetTimerMode = 7,
    GetTimerStatus = 8,
    SetTimerCounter = 9,
    GetTimerCounter = 10,
    SetTimerCompare = 11,
    GetTimerCompare = 12,
    SetHoldMode = 13,
    GetHoldMode = 14,
    GetHoldReg = 15,
    GetHardTimerIntrCode = 16,
    GetTimerMode = 17,
    GetTimerReadFunc = 18,
    SetTimerHandler = 20,
    SetOverflowHandler = 21,
    SetupHardTimer = 22,
    StartHardTimer = 23,
    StopHardTimer = 24,
};
}  // namespace timrman
namespace heaplib {
enum : u16 {
    CreateHeap = 4,
    DeleteHeap = 5,
    AllocHeapMemory = 6,
    FreeHeapMemory = 7,
    HeapTotalFreeSize = 8,
    HeapPrepare = 11,
    heaplib_12_chunk_is_valid = 12,
    heaplib_13_chunk_do_allocate = 13,
    heaplib_14_chunk_do_iterate = 14,
    HeapChunkSize = 15,
};
}  // namespace heaplib
namespace sysclib {
enum : u16 {
    setjmp = 4,
    longjmp = 5,
    toupper_ = 6,
    tolower_ = 7,
    look_ctype_table = 8,
    get_ctype_table = 9,
    memchr = 10,
    memcmp = 11,
    memcpy = 12,
    memmove = 13,
    memset = 14,
    bcmp = 15,
    bcopy = 16,
    bzero = 17,
    prnt = 18,
    sprintf = 19,
    strcat = 20,
    strchr = 21,
    strcmp = 22,
    strcpy = 23,
    strcspn = 24,
    index = 25,
    rindex = 26,
    strlen = 27,
    strncat = 28,
    strncmp = 29,
    strncpy = 30,
    strpbrk = 31,
    strrchr = 32,
    strspn = 33,
    strstr = 34,
    strtok = 35,
    strtol = 36,
    atob = 37,
    strtoul = 38,
    wmemcopy_ = 40,
    wmemset_ = 41,
    vsprintf = 42,
};
}  // namespace sysclib
namespace stdio {
enum : u16 {
    printf = 4,
    getchar = 5,
    putchar = 6,
    puts = 7,
    gets = 8,
    fdprintf = 9,
    fdgetc = 10,
    fdputc = 11,
    fdputs = 12,
    fdgets = 13,
    vfdprintf = 14,
};
}  // namespace stdio
namespace thbase {
enum : u16 {
    GetThreadCtx = 3,
    CreateThread = 4,
    DeleteThread = 5,
    StartThread = 6,
    StartThreadArgs = 7,
    ExitThread = 8,
    ExitDeleteThread = 9,
    TerminateThread = 10,
    iTerminateThread = 11,
    DisableDispatchThread = 12,
    EnableDispatchThread = 13,
    ChangeThreadPriority = 14,
    iChangeThreadPriority = 15,
    RotateThreadReadyQueue = 16,
    iRotateThreadReadyQueue = 17,
    ReleaseWaitThread = 18,
    iReleaseWaitThread = 19,
    GetThreadId = 20,
    CheckThreadStack = 21,
    ReferThreadStatus = 22,
    iReferThreadStatus = 23,
    SleepThread = 24,
    WakeupThread = 25,
    iWakeupThread = 26,
    CancelWakeupThread = 27,
    iCancelWakeupThread = 28,
    SuspendThread = 29,
    iSuspendThread = 30,
    ResumeThread = 31,
    iResumeThread = 32,
    DelayThread = 33,
    GetSystemTime = 34,
    SetAlarm = 35,
    iSetAlarm = 36,
    CancelAlarm = 37,
    iCancelAlarm = 38,
    USec2SysClock = 39,
    SysClock2USec = 40,
    GetSystemStatusFlag = 41,
    GetThreadCurrentPriority = 42,
    GetSystemTimeLow = 43,
    ReferSystemStatus = 44,
    ReferThreadRunStatus = 45,
    GetThreadStackFreeSize = 46,
    GetThreadmanIdList = 47,
};
}  // namespace thbase
namespace thsemap {
enum : u16 {
    CreateSema = 4,
    DeleteSema = 5,
    SignalSema = 6,
    iSignalSema = 7,
    WaitSema = 8,
    PollSema = 9,
    ReferSemaStatus = 11,
    iReferSemaStatus = 12,
};
}  // namespace thsemap
namespace thevent {
enum : u16 {
    CreateEventFlag = 4,
    DeleteEventFlag = 5,
    SetEventFlag = 6,
    iSetEventFlag = 7,
    ClearEventFlag = 8,
    iClearEventFlag = 9,
    WaitEventFlag = 10,
    PollEventFlag = 11,
    ReferEventFlagStatus = 13,
    iReferEventFlagStatus = 14,
};
}  // namespace thevent
namespace thmsgbx {
enum : u16 {
    CreateMbx = 4,
    DeleteMbx = 5,
    SendMbx = 6,
    iSendMbx = 7,
    ReceiveMbx = 8,
    PollMbx = 9,
    ReferMbxStatus = 11,
    iReferMbxStatus = 12,
};
}  // namespace thmsgbx
namespace thfpool {
enum : u16 {
    CreateFpl = 4,
    DeleteFpl = 5,
    AllocateFpl = 6,
    pAllocateFpl = 7,
    ipAllocateFpl = 8,
    FreeFpl = 9,
    ReferFplStatus = 11,
    iReferFplStatus = 12,
};
}  // namespace thfpool
namespace thvpool {
enum : u16 {
    CreateVpl = 4,
    DeleteVpl = 5,
    AllocateVpl = 6,
    pAllocateVpl = 7,
    ipAllocateVpl = 8,
    FreeVpl = 9,
    ReferVplStatus = 11,
    iReferVplStatus = 12,
};
}  // namespace thvpool
namespace thrdman {
// (no named exports: every entry is a stub)
}  // namespace thrdman
namespace vblank {
enum : u16 {
    GetVblankInternalData = 3,
    WaitVblankStart = 4,
    WaitVblankEnd = 5,
    WaitVblank = 6,
    WaitNonVblank = 7,
    RegisterVblankHandler = 8,
    ReleaseVblankHandler = 9,
};
}  // namespace vblank
namespace ioman {
enum : u16 {
    ioman_open = 4,
    iomanX_close = 5,
    iomanX_read = 6,
    iomanX_write = 7,
    iomanX_lseek = 8,
    iomanX_ioctl = 9,
    iomanX_remove = 10,
    ioman_mkdir = 11,
    iomanX_rmdir = 12,
    iomanX_dopen = 13,
    iomanX_close_2 = 14,
    ioman_dread = 15,
    ioman_getstat = 16,
    ioman_chstat = 17,
    ioman_format = 18,
    iomanX_AddDrv = 20,
    iomanX_DelDrv = 21,
    iomanX_GetDevType = 22,
    iomanX_StdioInit = 23,
    iomanX_rename = 25,
    iomanX_chdir = 26,
    iomanX_sync = 27,
    iomanX_mount = 28,
    iomanX_umount = 29,
    iomanX_lseek64 = 30,
    iomanX_devctl = 31,
    iomanX_symlink = 32,
    iomanX_readlink = 33,
    iomanX_ioctl2 = 34,
};
}  // namespace ioman
namespace modload {
enum : u16 {
    GetModloadInternalData = 3,
    ReBootStart = 4,
    LoadModuleAddress = 5,
    LoadModule = 6,
    LoadStartModule = 7,
    StartModule = 8,
    LoadModuleBufferAddress = 9,
    LoadModuleBuffer = 10,
    LoadStartKelfModule = 11,
    SetSecrmanCallbacks = 12,
    SetCheckKelfPathCallback = 13,
    GetLoadfileCallbacks = 14,
    IsIllegalBootDevice = 15,
    GetModuleIdList = 16,
    ReferModuleStatus = 17,
    GetModuleIdListByName = 18,
    LoadModuleWithOption = 19,
    StopModule = 20,
    UnloadModule = 21,
    SearchModuleByName = 22,
    SearchModuleByAddress = 23,
    SelfStopModule = 26,
    SelfUnloadModule = 27,
    AllocLoadMemory = 28,
    FreeLoadMemory = 29,
    SetModuleFlags = 30,
};
}  // namespace modload
namespace sifman {
enum : u16 {
    sifman_deinit = 2,
    sceSifDma2Init = 4,
    sceSifInit = 5,
    sceSifSetDChain = 6,
    sceSifSetDma = 7,
    sceSifDmaStat = 8,
    sceSifSetOneDma = 9,
    sceSifSendSync = 10,
    sceSifIsSending = 11,
    sceSifDma0Transfer = 12,
    sceSifDma0Sync = 13,
    sceSifDma0Sending = 14,
    sceSifDma1Transfer = 15,
    sceSifDma1Sync = 16,
    sceSifDma1Sending = 17,
    sceSifDma2Transfer = 18,
    sceSifDma2Sync = 19,
    sceSifDma2Sending = 20,
    sceSifGetMSFlag = 21,
    sceSifSetMSFlag = 22,
    sceSifGetSMFlag = 23,
    sceSifSetSMFlag = 24,
    sceSifGetMainAddr = 25,
    sceSifGetSubAddr = 26,
    sceSifSetSubAddr = 27,
    sceSifIntrMain = 28,
    sceSifCheckInit = 29,
    sceSifSetDmaIntrHandler = 30,
    sceSifResetDmaIntrHandler = 31,
    sceSifSetDmaIntr = 32,
};
}  // namespace sifman
namespace sifcmd {
enum : u16 {
    sifcmd_deinit = 2,
    sceSifInitCmd = 4,
    sceSifExitCmd = 5,
    sceSifGetSreg = 6,
    sceSifSetSreg = 7,
    sceSifSetCmdBuffer = 8,
    sceSifSetSysCmdBuffer = 9,
    sceSifAddCmdHandler = 10,
    sceSifRemoveCmdHandler = 11,
    sceSifSendCmd = 12,
    isceSifSendCmd = 13,
    sceSifInitRpc = 14,
    sceSifBindRpc = 15,
    sceSifCallRpc = 16,
    sceSifRegisterRpc = 17,
    sceSifCheckStatRpc = 18,
    sceSifSetRpcQueue = 19,
    sceSifGetNextRequest = 20,
    sceSifExecRequest = 21,
    sceSifRpcLoop = 22,
    sceSifGetOtherData = 23,
    sceSifRemoveRpc = 24,
    sceSifRemoveRpcQueue = 25,
    sceSifSetSif1CB = 26,
    sceSifClearSif1CB = 27,
    sceSifSendCmdIntr = 28,
    isceSifSendCmdIntr = 29,
};
}  // namespace sifcmd
namespace cdvdman {
enum : u16 {
    cdvdman_termcall = 2,
    sceCdInit = 4,
    sceCdStandby = 5,
    sceCdRead = 6,
    sceCdSeek = 7,
    sceCdGetError = 8,
    sceCdGetToc = 9,
    sceCdSearchFile = 10,
    sceCdSync = 11,
    sceCdGetDiskType = 12,
    sceCdDiskReady = 13,
    sceCdTrayReq = 14,
    sceCdStop = 15,
    sceCdPosToInt = 16,
    sceCdIntToPos = 17,
    sceCdCheckCmd = 21,
    sceCdRI = 22,
    sceCdReadClock = 24,
    sceCdStatus = 28,
    sceCdApplySCmd = 29,
    sceCdCallback = 37,
    sceCdPause = 38,
    sceCdBreak = 39,
    sceCdReadCDDA = 40,
    sceCdGetReadPos = 44,
    sceCdCtrlADout = 45,
    sceCdNop = 46,
    sceGetFsvRbuf = 47,
    sceCdstm0Cb = 48,
    sceCdstm1Cb = 49,
    sceCdSC = 50,
    sceCdRC = 51,
    sceCdApplyNCmd = 54,
    sceCdStInit = 56,
    sceCdStRead = 57,
    sceCdStSeek = 58,
    sceCdStStart = 59,
    sceCdStStat = 60,
    sceCdStStop = 61,
    sceCdRead0 = 62,
    sceCdRV = 63,
    sceCdRM = 64,
    sceCdReadChain = 66,
    sceCdStPause = 67,
    sceCdStResume = 68,
    sceCdPowerOff = 74,
    sceCdMmode = 75,
    sceCdStSeekF = 77,
    sceCdPOffCallback = 78,
    sceCdReadDiskID = 79,
    sceCdReadGUID = 80,
    sceCdSetTimeout = 81,
    sceCdReadModelID = 82,
    sceCdReadDvdDualInfo = 83,
    sceCdLayerSearchFile = 84,
    sceCdApplySCmd2 = 112,
    sceCdRE = 114,
};
}  // namespace cdvdman
namespace cdvdfsv {
enum : u16 {
    cdvdfsv_dummyentry = 4,
    sceCdChangeThreadPriority = 5,
};
}  // namespace cdvdfsv
namespace secrman {
enum : u16 {
    exit_ = 2,
    SecrSetMcCommandHandler = 4,
    SecrSetMcDevIDHandler = 5,
    SecrAuthCard = 6,
    SecrResetAuthCard = 7,
    SecrCardBootHeader = 8,
    SecrCardBootBlock = 9,
    SecrCardBootFile = 10,
    SecrDiskBootHeader = 11,
    SecrDiskBootBlock = 12,
    SecrDiskBootFile = 13,
    SecrDownloadHeader = 14,
    SecrDownloadBlock = 15,
    SecrDownloadFile = 16,
    SecrDownloadGetKbit = 17,
    SecrDownloadGetKc = 18,
    SecrDownloadGetICVPS2 = 19,
};
}  // namespace secrman
namespace eesync {
// (no named exports: every entry is a stub)
}  // namespace eesync
namespace romdrv {
enum : u16 {
    romAddDevice = 4,
    romDelDevice = 5,
};
}  // namespace romdrv
}  // namespace ord

/// Looks up a library by its export-table name; returns nullptr if the HLE kernel does not implement it.
constexpr const LibraryDesc* find_library(std::string_view name) {
    for (const LibraryDesc& lib : kLibraries) {
        if (name == lib.name) {
            return &lib;
        }
    }
    return nullptr;
}

}  // namespace ps2::iop::hle
