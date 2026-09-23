// Emotion Engine (EE) side register map, bit layouts and clock constants.
//
// This header is the spec every EE-side subsystem works from. Every constant
// carries the bit layout as documented by the public sources listed below;
// nothing here was derived from another emulator's source.
//
// Sources (clean room):
//   [tek]  ps2tek, https://psi-rockin.github.io/ps2tek/  (primary)
//   [wiki] psdevwiki, https://www.psdevwiki.com/ps2/Memory_Map
//   [sdk]  ps2sdk (AFL 2.0) common/include/gs_privileged.h and
//          ee/kernel/include/sio.h, used only where [tek]/[wiki] are silent
//          (GS privileged register bit layouts, EE SIO UART block).
//
// Conventions:
//   - Addresses are EE physical addresses (KSEG1/KSEG0 mirrors strip the top
//     three bits; the I/O window at 0x10000000 is identity-mapped).
//   - "bits hi..lo" in comments are inclusive bit ranges, bit 0 = LSB.
//   - Multi-bit fields come as FIELD_SHIFT + FIELD_MASK (mask already
//     shifted into place); single bits come as a pre-shifted mask.
//   - Anything the sources do not pin down is flagged `TODO(verify)`.
#pragma once

#include "common/types.h"

namespace ps2::ee {

// ---------------------------------------------------------------------------
// Tiny helpers (constexpr, no side effects)
// ---------------------------------------------------------------------------

/// Extract bits hi..lo (inclusive) of v.
constexpr u32 bits(u32 v, unsigned lo, unsigned hi) {
    const u32 width = hi - lo + 1u;
    const u32 mask = width >= 32u ? 0xFFFFFFFFu : ((1u << width) - 1u);
    return (v >> lo) & mask;
}

/// Extract bits hi..lo (inclusive) of a 64-bit v.
constexpr u64 bits64(u64 v, unsigned lo, unsigned hi) {
    const unsigned width = hi - lo + 1u;
    const u64 mask = width >= 64u ? ~u64{0} : ((u64{1} << width) - 1u);
    return (v >> lo) & mask;
}

// ---------------------------------------------------------------------------
// Clocks and video timing                                              [tek]
// ---------------------------------------------------------------------------

/// EE core clock, Hz. ps2tek: "Speed: 294.912 MHz".
inline constexpr u64 EE_CLOCK_HZ = 294'912'000;
/// Bus clock (BUSCLK), Hz. ps2tek: "Bus clock (~147 MHz)", "half the rate of
/// the EE's clock". Timers, DMAC and the GS run at this rate.
inline constexpr u64 BUS_CLOCK_HZ = EE_CLOCK_HZ / 2;   // 147'456'000
/// IOP clock, Hz, for cross-CPU scheduling. ps2tek: "IOP_CLOCK is
/// ~36,864,000 Hz" (= EE / 8).
inline constexpr u64 IOP_CLOCK_HZ = EE_CLOCK_HZ / 8;   // 36'864'000
/// EE cycles per IOP cycle.
inline constexpr u64 EE_CYCLES_PER_IOP_CYCLE = EE_CLOCK_HZ / IOP_CLOCK_HZ;  // 8

/// Horizontal / vertical timings from ps2tek "EE Timers".
namespace video {
inline constexpr u32 NTSC_LINES_PER_FRAME = 262;   ///< VBOFF 240 + VBON 22
inline constexpr u32 NTSC_VBLANK_OFF_LINES = 240;
inline constexpr u32 NTSC_VBLANK_ON_LINES = 22;
inline constexpr u32 NTSC_BUSCLK_PER_LINE = 9370;
inline constexpr u32 PAL_LINES_PER_FRAME = 312;    ///< VBOFF 286 + VBON 26
inline constexpr u32 PAL_VBLANK_OFF_LINES = 286;
inline constexpr u32 PAL_VBLANK_ON_LINES = 26;
inline constexpr u32 PAL_BUSCLK_PER_LINE = 9436;
}  // namespace video

// ---------------------------------------------------------------------------
// Memory map                                                     [tek][wiki]
// ---------------------------------------------------------------------------
namespace mem {
// Virtual segments (MIPS R5900).
inline constexpr u32 KUSEG_BASE = 0x00000000;  ///< 00000000h-7FFFFFFFh user
inline constexpr u32 KSEG0_BASE = 0x80000000;  ///< 80000000h-9FFFFFFFh cached
inline constexpr u32 KSEG1_BASE = 0xA0000000;  ///< A0000000h-BFFFFFFFh uncached
inline constexpr u32 KSSEG_BASE = 0xC0000000;  ///< C0000000h-DFFFFFFFh supervisor
inline constexpr u32 KSEG3_BASE = 0xE0000000;  ///< E0000000h-FFFFFFFFh kernel 3

// Physical regions.
inline constexpr u32 RAM_BASE = 0x00000000;            ///< 32 MB main RAM (first 1 MB kernel)
inline constexpr u32 RAM_SIZE = 32u * 1024u * 1024u;
inline constexpr u32 RAM_UNCACHED_BASE = 0x20000000;   ///< virtual mirror, uncached
inline constexpr u32 RAM_UNCACHED_ACCEL_BASE = 0x30100000;  ///< virtual, uncached accelerated, phys 00100000h, 31 MB
inline constexpr u32 IO_BASE = 0x10000000;             ///< 64 KB I/O registers
inline constexpr u32 IO_SIZE = 0x10000;
inline constexpr u32 VU0_CODE_BASE = 0x11000000;       ///< 4 KB VU0 micro memory
inline constexpr u32 VU0_CODE_SIZE = 0x1000;
inline constexpr u32 VU0_DATA_BASE = 0x11004000;       ///< 4 KB VU0 data memory
inline constexpr u32 VU0_DATA_SIZE = 0x1000;
inline constexpr u32 VU1_CODE_BASE = 0x11008000;       ///< 16 KB VU1 micro memory
inline constexpr u32 VU1_CODE_SIZE = 0x4000;
inline constexpr u32 VU1_DATA_BASE = 0x1100C000;       ///< 16 KB VU1 data memory
inline constexpr u32 VU1_DATA_SIZE = 0x4000;
inline constexpr u32 GS_PRIV_BASE = 0x12000000;        ///< 8 KB GS privileged registers
inline constexpr u32 GS_PRIV_SIZE = 0x2000;
inline constexpr u32 IOP_RAM_BASE = 0x1C000000;        ///< 2 MB IOP RAM as seen by the EE
inline constexpr u32 IOP_RAM_SIZE = 2u * 1024u * 1024u;
inline constexpr u32 BIOS_BASE = 0x1FC00000;           ///< 4 MB rom0 (uncached at 1FC00000h / BFC00000h, cached at 9FC00000h)
inline constexpr u32 BIOS_SIZE = 4u * 1024u * 1024u;
inline constexpr u32 SPR_BASE = 0x70000000;            ///< 16 KB scratchpad, virtual only
inline constexpr u32 SPR_SIZE = 0x4000;
}  // namespace mem

// ---------------------------------------------------------------------------
// COP0 (system control coprocessor)                                    [tek]
// ---------------------------------------------------------------------------
namespace cop0 {
/// COP0 register numbers (ps2tek "EE COP0 Registers").
inline constexpr unsigned INDEX = 0;
inline constexpr unsigned RANDOM = 1;
inline constexpr unsigned ENTRYLO0 = 2;
inline constexpr unsigned ENTRYLO1 = 3;
inline constexpr unsigned CONTEXT = 4;
inline constexpr unsigned PAGEMASK = 5;
inline constexpr unsigned WIRED = 6;
inline constexpr unsigned BADVADDR = 8;
inline constexpr unsigned COUNT = 9;
inline constexpr unsigned ENTRYHI = 10;
inline constexpr unsigned COMPARE = 11;
inline constexpr unsigned STATUS = 12;
inline constexpr unsigned CAUSE = 13;
inline constexpr unsigned EPC = 14;
inline constexpr unsigned PRID = 15;
inline constexpr unsigned CONFIG = 16;
inline constexpr unsigned BADPADDR = 23;
inline constexpr unsigned DEBUG = 24;
inline constexpr unsigned PERF = 25;
inline constexpr unsigned TAGLO = 28;
inline constexpr unsigned TAGHI = 29;
inline constexpr unsigned ERROREPC = 30;

/// Count increments once per EE cycle (ps2tek: "COP0 Count"); when
/// Count == Compare the COP0 timer interrupt is signalled (Cause.IP7).
/// The emulator keeps Count virtual: `u32(cycles - count_base)`.
/// PRId of the R5900: implementation 0x2E, revision 0x20.
/// TODO(verify): revision field; ps2tek does not state it (FCR0 is 0x2E30
/// per hardware-recorded ps2autotests output, so 0x2E is the family).
inline constexpr u32 PRID_R5900 = 0x00002E20;
/// Status a game sees when the Sony kernel jumps to its ELF: coprocessors
/// 0-2 usable, master interrupt enable, INT0 (INTC) and INT1 (DMAC)
/// unmasked, interrupts enabled, kernel mode, EXL/ERL/BEV clear. This is
/// the post-BIOS boot contract used by the HLE loader (DECISIONS.md M1).
inline constexpr u32 STATUS_BOOT = 0x70010C01;
/// Config after the BIOS: kseg0 cached (K0=3), 8 KB D-cache (DC=1), 16 KB
/// I-cache (IC=2), branch prediction, D/I cache enable, DIE.
/// TODO(verify): field positions beyond K0 are from memory of the R5900
/// manual, not from ps2tek; nothing at M1 depends on the value.
inline constexpr u32 CONFIG_BOOT = 0x00071443;

/// Exception vectors (ps2tek "EE COP0 Exception Handling").
///   Name           Normal      Bootstrap  Level
///   Reset/NMI      BFC00000h   BFC00000h  2
///   TLB Refill     80000000h   BFC00200h  1
///   Perf. Counter  80000080h   BFC00280h  2
///   Debug          80000100h   BFC00300h  2
///   All others     80000180h   BFC00380h  1
///   Interrupt      80000200h   BFC00400h  1
inline constexpr u32 VEC_RESET = 0xBFC00000;
inline constexpr u32 VEC_TLB_REFILL = 0x80000000;
inline constexpr u32 VEC_PERF_COUNTER = 0x80000080;
inline constexpr u32 VEC_DEBUG = 0x80000100;
inline constexpr u32 VEC_COMMON = 0x80000180;
inline constexpr u32 VEC_INTERRUPT = 0x80000200;
inline constexpr u32 VEC_BOOTSTRAP_BASE = 0xBFC00200;  ///< bootstrap = 0xBFC00200 + (normal - 0x80000000)

/// $12 Status register.
///   bit 0      IE   interrupt enable
///   bit 1      EXL  exception level (level 1 exception in progress)
///   bit 2      ERL  error level (level 2 exception in progress)
///   bits 4..3  KSU  privilege: 0 kernel, 1 supervisor, 2 user
///   bit 10     IM2  INT0 enable (INTC)
///   bit 11     IM3  INT1 enable (DMAC)
///   bit 12     BEM  bus error mask (1 = bus errors disabled)
///   bit 15     IM7  INT5 enable (COP0 timer, Count==Compare)
///   bit 16     EIE  master interrupt enable
///   bit 17     EDI  EI/DI usable outside kernel mode when set
///   bit 18     CH   result of the most recent CACHE hit instruction
///   bit 22     BEV  level 1 exceptions use bootstrap vectors
///   bit 23     DEV  level 2 exceptions use bootstrap vectors
///   bits 31..28 CU  coprocessor usable, CU0..CU3
/// Interrupts are taken only when IE && EIE && !EXL && !ERL.
/// EXL or ERL set forces kernel mode regardless of KSU.
namespace status {
inline constexpr u32 IE = 1u << 0;
inline constexpr u32 EXL = 1u << 1;
inline constexpr u32 ERL = 1u << 2;
inline constexpr unsigned KSU_SHIFT = 3;
inline constexpr u32 KSU_MASK = 3u << KSU_SHIFT;
inline constexpr u32 KSU_KERNEL = 0u << KSU_SHIFT;
inline constexpr u32 KSU_SUPERVISOR = 1u << KSU_SHIFT;
inline constexpr u32 KSU_USER = 2u << KSU_SHIFT;
inline constexpr u32 IM2 = 1u << 10;   ///< INT0 (INTC) enable
inline constexpr u32 IM3 = 1u << 11;   ///< INT1 (DMAC) enable
inline constexpr u32 BEM = 1u << 12;
inline constexpr u32 IM7 = 1u << 15;   ///< INT5 (COP0 Count/Compare) enable
inline constexpr u32 EIE = 1u << 16;
inline constexpr u32 EDI = 1u << 17;
inline constexpr u32 CH = 1u << 18;
inline constexpr u32 BEV = 1u << 22;
inline constexpr u32 DEV = 1u << 23;
inline constexpr unsigned CU_SHIFT = 28;
inline constexpr u32 CU_MASK = 0xFu << CU_SHIFT;
inline constexpr u32 CU0 = 1u << 28;
inline constexpr u32 CU1 = 1u << 29;
inline constexpr u32 CU2 = 1u << 30;
inline constexpr u32 CU3 = 1u << 31;
}  // namespace status

/// $13 Cause register.
///   bits 6..2   EXCCODE  exception code (see exc::)
///   bit 10      IP2      INTC interrupt pending (INT0)
///   bit 11      IP3      DMAC interrupt pending (INT1)
///   bit 15      IP7      COP0 timer interrupt pending (INT5)
///   bits 18..16 EXC2     level 2 error code: 0 reset, 1 NMI, 2 perf counter, 3 debug
///   bits 29..28 CE       coprocessor number of a Coprocessor Unusable exception
///   bit 30      BD2      level 2 exception occurred in a branch delay slot
///   bit 31      BD       level 1 exception occurred in a branch delay slot
namespace cause {
inline constexpr unsigned EXCCODE_SHIFT = 2;
inline constexpr u32 EXCCODE_MASK = 0x1Fu << EXCCODE_SHIFT;
inline constexpr u32 IP2 = 1u << 10;
inline constexpr u32 IP3 = 1u << 11;
inline constexpr u32 IP7 = 1u << 15;
inline constexpr unsigned EXC2_SHIFT = 16;
inline constexpr u32 EXC2_MASK = 7u << EXC2_SHIFT;
inline constexpr unsigned CE_SHIFT = 28;
inline constexpr u32 CE_MASK = 3u << CE_SHIFT;
inline constexpr u32 BD2 = 1u << 30;
inline constexpr u32 BD = 1u << 31;
}  // namespace cause

/// Level 1 exception codes (Cause.EXCCODE).
namespace exc {
inline constexpr u32 INTERRUPT = 0x00;
inline constexpr u32 TLB_MODIFIED = 0x01;
inline constexpr u32 TLB_REFILL_LOAD = 0x02;   ///< instruction fetch or load
inline constexpr u32 TLB_REFILL_STORE = 0x03;
inline constexpr u32 ADDRESS_ERROR_LOAD = 0x04;
inline constexpr u32 ADDRESS_ERROR_STORE = 0x05;
inline constexpr u32 BUS_ERROR_INSTRUCTION = 0x06;
inline constexpr u32 BUS_ERROR_DATA = 0x07;
inline constexpr u32 SYSCALL = 0x08;
inline constexpr u32 BREAKPOINT = 0x09;
inline constexpr u32 RESERVED_INSTRUCTION = 0x0A;
inline constexpr u32 COPROCESSOR_UNUSABLE = 0x0B;
inline constexpr u32 OVERFLOW = 0x0C;
inline constexpr u32 TRAP = 0x0D;
}  // namespace exc

/// Level 2 error codes (Cause.EXC2).
namespace exc2 {
inline constexpr u32 RESET = 0;
inline constexpr u32 NMI = 1;
inline constexpr u32 PERF_COUNTER = 2;
inline constexpr u32 DEBUG = 3;
}  // namespace exc2
}  // namespace cop0

// ---------------------------------------------------------------------------
// Timers T0..T3                                                        [tek]
// ---------------------------------------------------------------------------
/// Four 16-bit timers. T0 and T1 additionally have HOLD. T3 is reserved by
/// the BIOS for alarms. Register block N is at 0x10000000 + N*0x800.
namespace timer {
inline constexpr u32 BASE = 0x10000000;
inline constexpr u32 STRIDE = 0x800;
inline constexpr u32 COUNT = 0x00;  ///< bits 15..0 counter (16-bit), write sets it
inline constexpr u32 MODE = 0x10;
inline constexpr u32 COMP = 0x20;   ///< bits 15..0 compare value
inline constexpr u32 HOLD = 0x30;   ///< bits 15..0 COUNT latched on SBUS interrupt (T0, T1 only)

constexpr u32 base(unsigned n) { return BASE + n * STRIDE; }

inline constexpr u32 T0_COUNT = 0x10000000;
inline constexpr u32 T0_MODE = 0x10000010;
inline constexpr u32 T0_COMP = 0x10000020;
inline constexpr u32 T0_HOLD = 0x10000030;
inline constexpr u32 T1_COUNT = 0x10000800;
inline constexpr u32 T1_MODE = 0x10000810;
inline constexpr u32 T1_COMP = 0x10000820;
inline constexpr u32 T1_HOLD = 0x10000830;
inline constexpr u32 T2_COUNT = 0x10001000;
inline constexpr u32 T2_MODE = 0x10001010;
inline constexpr u32 T2_COMP = 0x10001020;
inline constexpr u32 T3_COUNT = 0x10001800;
inline constexpr u32 T3_MODE = 0x10001810;
inline constexpr u32 T3_COMP = 0x10001820;

/// Tn_MODE.
///   bits 1..0   CLKS  0 = BUSCLK, 1 = BUSCLK/16, 2 = BUSCLK/256, 3 = HBLANK
///   bit 2       GATE  gate enable
///   bit 3       GATS  gate source: 0 = HBLANK, 1 = VBLANK
///   bits 5..4   GATM  0 count while gate inactive, 1 reset on gate low->high,
///                     2 reset on gate high->low, 3 reset on both edges
///   bit 6       ZRET  clear counter when COUNT == COMP
///   bit 7       CUE   count enable
///   bit 8       CMPE  compare interrupt enable
///   bit 9       OVFE  overflow interrupt enable (FFFFh -> 0000h)
///   bit 10      EQUF  compare flag   (write 1 clears)
///   bit 11      OVFF  overflow flag  (write 1 clears)
/// Interrupts are edge triggered: only a 0->1 transition of EQUF/OVFF raises
/// INTC TIMERn.
namespace mode {
inline constexpr unsigned CLKS_SHIFT = 0;
inline constexpr u32 CLKS_MASK = 3u << CLKS_SHIFT;
inline constexpr u32 CLKS_BUSCLK = 0;
inline constexpr u32 CLKS_BUSCLK_DIV16 = 1;
inline constexpr u32 CLKS_BUSCLK_DIV256 = 2;
inline constexpr u32 CLKS_HBLANK = 3;
inline constexpr u32 GATE = 1u << 2;
inline constexpr u32 GATS = 1u << 3;
inline constexpr unsigned GATM_SHIFT = 4;
inline constexpr u32 GATM_MASK = 3u << GATM_SHIFT;
inline constexpr u32 ZRET = 1u << 6;
inline constexpr u32 CUE = 1u << 7;
inline constexpr u32 CMPE = 1u << 8;
inline constexpr u32 OVFE = 1u << 9;
inline constexpr u32 EQUF = 1u << 10;
inline constexpr u32 OVFF = 1u << 11;
inline constexpr u32 W1C_FLAGS = EQUF | OVFF;
}  // namespace mode
}  // namespace timer

// ---------------------------------------------------------------------------
// IPU (MPEG2 macroblock decoder)                                       [tek]
// ---------------------------------------------------------------------------
namespace ipu {
/// IPU_CMD (64-bit). Write: bits 27..0 OPTION, bits 31..28 CODE.
/// Read: bits 31..0 result of FDEC/VDEC, bit 63 BUSY.
inline constexpr u32 CMD = 0x10002000;
/// IPU_CTRL.
///   bits 3..0   IFC  quadwords in input FIFO
///   bits 7..4   OFC  quadwords in output FIFO
///   bits 13..8  CBP  coded block pattern (BDEC/IDEC)
///   bit 14      ECD  error code detected
///   bit 15      SCD  start code detected
///   bits 17..16 IDP  intra DC precision: 0 = 8, 1 = 9, 2 = 10 bits
///   bit 20      AS   scan pattern: 0 zigzag, 1 alternate
///   bit 21      IVF  intra VLC format: 0 MPEG1, 1 intra macroblock
///   bit 22      QST  quantizer step: 0 linear, 1 nonlinear
///   bit 23      MP1  1 = MPEG1 bitstream, 0 = MPEG2
///   bits 26..24 PCT  picture type for VDEC: 1 I, 2 P, 3 B, 4 D
///   bit 30      RST  write 1 resets the IPU
///   bit 31      BUSY
inline constexpr u32 CTRL = 0x10002010;
/// IPU_BP. bits 6..0 BP bit position in the quadword, bits 11..8 IFC input
/// FIFO quadwords, bits 17..16 FP quadwords in the internal buffer.
inline constexpr u32 BP = 0x10002020;
/// IPU_TOP (64-bit). bits 31..0 next 32 bits of the bitstream, bit 63 busy /
/// fewer than 32 bits available.
inline constexpr u32 TOP = 0x10002030;
inline constexpr u32 OUT_FIFO = 0x10007000;  ///< 16 bytes, read
inline constexpr u32 IN_FIFO = 0x10007010;   ///< 16 bytes, write

namespace ctrl {
inline constexpr unsigned IFC_SHIFT = 0;
inline constexpr u32 IFC_MASK = 0xFu << IFC_SHIFT;
inline constexpr unsigned OFC_SHIFT = 4;
inline constexpr u32 OFC_MASK = 0xFu << OFC_SHIFT;
inline constexpr unsigned CBP_SHIFT = 8;
inline constexpr u32 CBP_MASK = 0x3Fu << CBP_SHIFT;
inline constexpr u32 ECD = 1u << 14;
inline constexpr u32 SCD = 1u << 15;
inline constexpr unsigned IDP_SHIFT = 16;
inline constexpr u32 IDP_MASK = 3u << IDP_SHIFT;
inline constexpr u32 AS = 1u << 20;
inline constexpr u32 IVF = 1u << 21;
inline constexpr u32 QST = 1u << 22;
inline constexpr u32 MP1 = 1u << 23;
inline constexpr unsigned PCT_SHIFT = 24;
inline constexpr u32 PCT_MASK = 7u << PCT_SHIFT;
inline constexpr u32 RST = 1u << 30;
inline constexpr u32 BUSY = 1u << 31;
}  // namespace ctrl
}  // namespace ipu

// ---------------------------------------------------------------------------
// GIF                                                                  [tek]
// ---------------------------------------------------------------------------
namespace gif {
/// GIF_CTRL (W). bit 0 RST reset GIF, bit 3 PSE temporary stop (1 = stop).
inline constexpr u32 CTRL = 0x10003000;
/// GIF_MODE (W). bit 0 M3R mask PATH3, bit 2 IMT intermittent mode.
inline constexpr u32 MODE = 0x10003010;
/// GIF_STAT (R).
///   bit 0       M3R   PATH3 masked by GIF_MODE
///   bit 1       M3P   PATH3 masked by VIF1 MSKPATH3
///   bit 2       IMT   intermittent mode active
///   bit 3       PSE   temporarily stopped
///   bit 5       IP3   PATH3 interrupted
///   bit 6       P3Q   PATH3 queued
///   bit 7       P2Q   PATH2 queued
///   bit 8       P1Q   PATH1 queued
///   bit 9       OPH   output path active (transfer ongoing)
///   bits 11..10 APATH active path: 0 idle, 1 PATH1, 2 PATH2, 3 PATH3
///   bit 12      DIR   0 = EE->GS, 1 = GS->EE
///   bits 28..24 FQC   quadwords in the GIF FIFO (max 16)
inline constexpr u32 STAT = 0x10003020;
inline constexpr u32 TAG0 = 0x10003040;   ///< bits 31..0   of the last GIFtag (only while paused)
inline constexpr u32 TAG1 = 0x10003050;   ///< bits 63..32
inline constexpr u32 TAG2 = 0x10003060;   ///< bits 95..64
inline constexpr u32 TAG3 = 0x10003070;   ///< bits 127..96
/// GIF_CNT (R). bits 14..0 LOOPCNT, bits 19..16 REGCNT, bits 29..20 VUADDR.
inline constexpr u32 CNT = 0x10003080;
/// GIF_P3CNT (R). bits 14..0 P3CNT loop counter of the interrupted PATH3.
inline constexpr u32 P3CNT = 0x10003090;
/// GIF_P3TAG (R). bits 31..0 of the PATH3 GIFtag when interrupted.
inline constexpr u32 P3TAG = 0x100030A0;
inline constexpr u32 FIFO = 0x10006000;   ///< 16 bytes

namespace ctrl {
inline constexpr u32 RST = 1u << 0;
inline constexpr u32 PSE = 1u << 3;
}  // namespace ctrl
namespace mode {
inline constexpr u32 M3R = 1u << 0;
inline constexpr u32 IMT = 1u << 2;
}  // namespace mode
namespace stat {
inline constexpr u32 M3R = 1u << 0;
inline constexpr u32 M3P = 1u << 1;
inline constexpr u32 IMT = 1u << 2;
inline constexpr u32 PSE = 1u << 3;
inline constexpr u32 IP3 = 1u << 5;
inline constexpr u32 P3Q = 1u << 6;
inline constexpr u32 P2Q = 1u << 7;
inline constexpr u32 P1Q = 1u << 8;
inline constexpr u32 OPH = 1u << 9;
inline constexpr unsigned APATH_SHIFT = 10;
inline constexpr u32 APATH_MASK = 3u << APATH_SHIFT;
inline constexpr u32 DIR = 1u << 12;
inline constexpr unsigned FQC_SHIFT = 24;
inline constexpr u32 FQC_MASK = 0x1Fu << FQC_SHIFT;
}  // namespace stat
}  // namespace gif

/// GIFtag (128-bit) layout, ps2tek "GIFtags".
///   bits 14..0    NLOOP  data per register to transfer (0 = tag only, EOP still honoured)
///   bit 15        EOP    end of packet
///   bits 45..16   unused
///   bit 46        PRE    enable PRIM field
///   bits 57..47   PRIM   data for the GS PRIM register when PRE = 1
///   bits 59..58   FLG    0 PACKED, 1 REGLIST, 2 IMAGE, 3 IMAGE (disabled)
///   bits 63..60   NREG   number of registers (0 = 16)
///   bits 127..64  REGS   16 x 4-bit register descriptors, lowest nibble first
/// The GS Q register is initialised to 1.0f when a GIFtag is read.
namespace giftag {
// Low 64 bits.
inline constexpr unsigned NLOOP_SHIFT = 0;
inline constexpr u64 NLOOP_MASK = u64{0x7FFF} << NLOOP_SHIFT;
inline constexpr u64 EOP = u64{1} << 15;
inline constexpr u64 PRE = u64{1} << 46;
inline constexpr unsigned PRIM_SHIFT = 47;
inline constexpr u64 PRIM_MASK = u64{0x7FF} << PRIM_SHIFT;
inline constexpr unsigned FLG_SHIFT = 58;
inline constexpr u64 FLG_MASK = u64{3} << FLG_SHIFT;
inline constexpr unsigned NREG_SHIFT = 60;
inline constexpr u64 NREG_MASK = u64{0xF} << NREG_SHIFT;
// Data formats (FLG).
inline constexpr u32 FLG_PACKED = 0;
inline constexpr u32 FLG_REGLIST = 1;
inline constexpr u32 FLG_IMAGE = 2;
inline constexpr u32 FLG_IMAGE2 = 3;   ///< "disabled" in Sony terms, behaves as IMAGE
/// Register descriptor i (0..15) of the high 64 bits: bits 4i+3..4i.
constexpr u32 reg_descriptor(u64 hi, unsigned i) { return static_cast<u32>((hi >> (4u * i)) & 0xFu); }
/// Register descriptor codes used in PACKED/REGLIST mode.
namespace reg {
inline constexpr u32 PRIM = 0x0;
inline constexpr u32 RGBAQ = 0x1;
inline constexpr u32 ST = 0x2;
inline constexpr u32 UV = 0x3;
inline constexpr u32 XYZF2 = 0x4;
inline constexpr u32 XYZ2 = 0x5;
inline constexpr u32 TEX0_1 = 0x6;
inline constexpr u32 TEX0_2 = 0x7;
inline constexpr u32 CLAMP_1 = 0x8;
inline constexpr u32 CLAMP_2 = 0x9;
inline constexpr u32 FOG = 0xA;
inline constexpr u32 XYZF3 = 0xC;
inline constexpr u32 XYZ3 = 0xD;
inline constexpr u32 AD = 0xE;    ///< A+D: 64-bit data + register address (PACKED only)
inline constexpr u32 NOP = 0xF;
}  // namespace reg
}  // namespace giftag

// ---------------------------------------------------------------------------
// VIF0 / VIF1                                                          [tek]
// ---------------------------------------------------------------------------
namespace vif {
inline constexpr u32 VIF0_BASE = 0x10003800;
inline constexpr u32 VIF1_BASE = 0x10003C00;
constexpr u32 base(unsigned n) { return n == 0 ? VIF0_BASE : VIF1_BASE; }

// Register offsets from the VIFn base.
inline constexpr u32 STAT = 0x00;
inline constexpr u32 FBRST = 0x10;
inline constexpr u32 ERR = 0x20;
inline constexpr u32 MARK = 0x30;
inline constexpr u32 CYCLE = 0x40;
inline constexpr u32 MODE = 0x50;
inline constexpr u32 NUM = 0x60;
inline constexpr u32 MASK = 0x70;
inline constexpr u32 CODE = 0x80;
inline constexpr u32 ITOPS = 0x90;
inline constexpr u32 BASE_REG = 0xA0;   ///< VIF1 only
inline constexpr u32 OFST = 0xB0;       ///< VIF1 only
inline constexpr u32 TOPS = 0xC0;       ///< VIF1 only
inline constexpr u32 ITOP = 0xD0;
inline constexpr u32 TOP = 0xE0;        ///< VIF1 only
inline constexpr u32 R0 = 0x100;        ///< R0..R3 at +0x100, +0x110, +0x120, +0x130
inline constexpr u32 C0 = 0x140;        ///< C0..C3 at +0x140, +0x150, +0x160, +0x170

inline constexpr u32 VIF0_STAT = 0x10003800;
inline constexpr u32 VIF0_FBRST = 0x10003810;
inline constexpr u32 VIF0_ERR = 0x10003820;
inline constexpr u32 VIF0_MARK = 0x10003830;
inline constexpr u32 VIF0_CYCLE = 0x10003840;
inline constexpr u32 VIF0_MODE = 0x10003850;
inline constexpr u32 VIF0_NUM = 0x10003860;
inline constexpr u32 VIF0_MASK = 0x10003870;
inline constexpr u32 VIF0_CODE = 0x10003880;
inline constexpr u32 VIF0_ITOPS = 0x10003890;
inline constexpr u32 VIF0_ITOP = 0x100038D0;
inline constexpr u32 VIF0_R0 = 0x10003900;
inline constexpr u32 VIF0_C0 = 0x10003940;
inline constexpr u32 VIF1_STAT = 0x10003C00;
inline constexpr u32 VIF1_FBRST = 0x10003C10;
inline constexpr u32 VIF1_ERR = 0x10003C20;
inline constexpr u32 VIF1_MARK = 0x10003C30;
inline constexpr u32 VIF1_CYCLE = 0x10003C40;
inline constexpr u32 VIF1_MODE = 0x10003C50;
inline constexpr u32 VIF1_NUM = 0x10003C60;
inline constexpr u32 VIF1_MASK = 0x10003C70;
inline constexpr u32 VIF1_CODE = 0x10003C80;
inline constexpr u32 VIF1_ITOPS = 0x10003C90;
inline constexpr u32 VIF1_BASE_ = 0x10003CA0;   ///< VIF1_BASE register (trailing _ avoids clashing with the block base)
inline constexpr u32 VIF1_OFST = 0x10003CB0;
inline constexpr u32 VIF1_TOPS = 0x10003CC0;
inline constexpr u32 VIF1_ITOP = 0x10003CD0;
inline constexpr u32 VIF1_TOP = 0x10003CE0;
inline constexpr u32 VIF1_R0 = 0x10003D00;
inline constexpr u32 VIF1_C0 = 0x10003D40;

/// FIFOs. ps2tek's memory map does not list the VIF FIFO addresses; the
/// values below are the conventional ones (the I/O map has a 0x1000 slot
/// per FIFO: VIF0 0x10004000, VIF1 0x10005000, GIF 0x10006000, IPU 0x10007000).
/// TODO(verify): VIF0_FIFO / VIF1_FIFO addresses are not on ps2tek or psdevwiki.
inline constexpr u32 VIF0_FIFO = 0x10004000;   ///< 16 bytes; FQC max 8 quadwords
inline constexpr u32 VIF1_FIFO = 0x10005000;   ///< 16 bytes; FQC max 16 quadwords

/// VIFn_STAT.
///   bits 1..0   VPS  0 idle, 1 waiting for data, 2 decoding, 3 decompressing/transferring
///   bit 2       VEW  VU executing a microprogram
///   bit 3       VGW  stalled waiting for the GIF (VIF1)
///   bit 6       MRK  MARK detected
///   bit 7       DBF  double buffer flag (VIF1): 0 TOPS=BASE, 1 TOPS=BASE+OFST
///   bit 8       VSS  stalled by STOP (FBRST.STP)
///   bit 9       VFS  stalled by force break (FBRST.FBK)
///   bit 10      VIS  stalled on the interrupt bit
///   bit 11      INT  interrupt bit detected
///   bit 12      ER0  DMAtag mismatch error
///   bit 13      ER1  invalid VIFcode
///   bit 23      FDR  FIFO direction (VIF1): 0 memory->VIF, 1 VIF->memory
///   bits 28..24 FQC  quadwords in the FIFO (max 8 VIF0, 16 VIF1)
namespace stat {
inline constexpr unsigned VPS_SHIFT = 0;
inline constexpr u32 VPS_MASK = 3u << VPS_SHIFT;
inline constexpr u32 VEW = 1u << 2;
inline constexpr u32 VGW = 1u << 3;
inline constexpr u32 MRK = 1u << 6;
inline constexpr u32 DBF = 1u << 7;
inline constexpr u32 VSS = 1u << 8;
inline constexpr u32 VFS = 1u << 9;
inline constexpr u32 VIS = 1u << 10;
inline constexpr u32 INT = 1u << 11;
inline constexpr u32 ER0 = 1u << 12;
inline constexpr u32 ER1 = 1u << 13;
inline constexpr u32 FDR = 1u << 23;
inline constexpr unsigned FQC_SHIFT = 24;
inline constexpr u32 FQC_MASK = 0x1Fu << FQC_SHIFT;
}  // namespace stat

/// VIFn_FBRST (W). bit 0 RST reset (incl. FIFO), bit 1 FBK force break,
/// bit 2 STP stop after the current command, bit 3 STC stall cancel (clears
/// VSS, VFS, VIS, INT, ER0, ER1 in STAT).
namespace fbrst {
inline constexpr u32 RST = 1u << 0;
inline constexpr u32 FBK = 1u << 1;
inline constexpr u32 STP = 1u << 2;
inline constexpr u32 STC = 1u << 3;
}  // namespace fbrst

/// VIFn_ERR. bit 0 MII mask interrupt-bit stall, bit 1 ME0 mask DMAtag
/// mismatch error, bit 2 ME1 mask invalid-command error.
namespace err {
inline constexpr u32 MII = 1u << 0;
inline constexpr u32 ME0 = 1u << 1;
inline constexpr u32 ME1 = 1u << 2;
}  // namespace err

/// VIFn_CYCLE: bits 7..0 CL cycle length, bits 15..8 WL write cycle length.
/// VIFn_MODE:  bits 1..0 addition mode for UNPACK.
/// VIFn_NUM:   bits 7..0 remaining MPG/UNPACK data.
/// VIFn_CODE:  bits 15..0 IMMEDIATE, bits 23..16 NUM, bits 31..24 CMD of the
///             most recently processed VIFcode.
/// ITOPS/BASE/OFST/TOPS/ITOP/TOP: bits 9..0.
namespace cycle {
inline constexpr unsigned CL_SHIFT = 0;
inline constexpr u32 CL_MASK = 0xFFu << CL_SHIFT;
inline constexpr unsigned WL_SHIFT = 8;
inline constexpr u32 WL_MASK = 0xFFu << WL_SHIFT;
}  // namespace cycle

/// VIFcode: bits 15..0 IMMEDIATE, bits 23..16 NUM, bits 30..24 CMD,
/// bit 31 I (interrupt after the command; VIF then stalls unless MARK).
namespace code {
inline constexpr unsigned IMM_SHIFT = 0;
inline constexpr u32 IMM_MASK = 0xFFFFu << IMM_SHIFT;
inline constexpr unsigned NUM_SHIFT = 16;
inline constexpr u32 NUM_MASK = 0xFFu << NUM_SHIFT;
inline constexpr unsigned CMD_SHIFT = 24;
inline constexpr u32 CMD_MASK = 0x7Fu << CMD_SHIFT;
inline constexpr u32 IRQ = 1u << 31;
}  // namespace code

/// VIF command codes (bits 30..24 of the VIFcode).
namespace cmd {
inline constexpr u32 NOP = 0x00;
inline constexpr u32 STCYCL = 0x01;    ///< CYCLE = IMM (CL bits 7..0, WL bits 15..8)
inline constexpr u32 OFFSET = 0x02;    ///< VIF1: OFST = IMM bits 9..0, DBF = 0, BASE -> TOPS
inline constexpr u32 BASE = 0x03;      ///< VIF1: BASE = IMM bits 9..0
inline constexpr u32 ITOP = 0x04;      ///< ITOPS = IMM bits 9..0
inline constexpr u32 STMOD = 0x05;     ///< MODE = IMM bits 1..0
inline constexpr u32 MSKPATH3 = 0x06;  ///< VIF1: PATH3 mask = IMM bit 15
inline constexpr u32 MARK = 0x07;      ///< MARK = IMM
inline constexpr u32 FLUSHE = 0x10;    ///< wait for VU program end
inline constexpr u32 FLUSH = 0x11;     ///< VIF1: FLUSHE + PATH1/PATH2 idle
inline constexpr u32 FLUSHA = 0x13;    ///< VIF1: FLUSH + no pending PATH3
inline constexpr u32 MSCAL = 0x14;     ///< start microprogram at IMM*8
inline constexpr u32 MSCALF = 0x15;    ///< VIF1: MSCAL after PATH1/PATH2 idle
inline constexpr u32 MSCNT = 0x17;     ///< continue microprogram at TPC
inline constexpr u32 STMASK = 0x20;    ///< MASK = next word
inline constexpr u32 STROW = 0x30;     ///< R0..R3 = next 4 words
inline constexpr u32 STCOL = 0x31;     ///< C0..C3 = next 4 words
inline constexpr u32 MPG = 0x4A;       ///< load NUM*8 bytes (0 = 2048) of microcode at IMM*8
inline constexpr u32 DIRECT = 0x50;    ///< VIF1: IMM quadwords (0 = 65536) to GIF via PATH2
inline constexpr u32 DIRECTHL = 0x51;  ///< VIF1: DIRECT that never interrupts PATH3 IMAGE
inline constexpr u32 UNPACK = 0x60;    ///< 0x60..0x7F: bits 3..0 format, bit 4 masked
inline constexpr u32 UNPACK_MASK_BIT = 0x10;  ///< bit 4 of CMD: apply write mask
inline constexpr u32 UNPACK_RANGE_MASK = 0x60;  ///< (cmd & 0x60) == 0x60 identifies UNPACK
/// UNPACK IMMEDIATE: bits 9..0 address (in quadwords), bit 14 USN
/// (1 = zero-extend, 0 = sign-extend), bit 15 FLG (VIF1: add TOPS).
inline constexpr u32 UNPACK_IMM_ADDR_MASK = 0x3FF;
inline constexpr u32 UNPACK_IMM_USN = 1u << 14;
inline constexpr u32 UNPACK_IMM_FLG = 1u << 15;
/// UNPACK formats (bits 3..0 of CMD): vn = bits 3..2 (1..4 components),
/// vl = bits 1..0 (0 = 32-bit, 1 = 16-bit, 2 = 8-bit, 3 = V4-5 for vn=3).
inline constexpr u32 UNPACK_S_32 = 0x0;
inline constexpr u32 UNPACK_S_16 = 0x1;
inline constexpr u32 UNPACK_S_8 = 0x2;
inline constexpr u32 UNPACK_V2_32 = 0x4;
inline constexpr u32 UNPACK_V2_16 = 0x5;
inline constexpr u32 UNPACK_V2_8 = 0x6;
inline constexpr u32 UNPACK_V3_32 = 0x8;
inline constexpr u32 UNPACK_V3_16 = 0x9;
inline constexpr u32 UNPACK_V3_8 = 0xA;
inline constexpr u32 UNPACK_V4_32 = 0xC;
inline constexpr u32 UNPACK_V4_16 = 0xD;
inline constexpr u32 UNPACK_V4_8 = 0xE;
inline constexpr u32 UNPACK_V4_5 = 0xF;
}  // namespace cmd
}  // namespace vif

// ---------------------------------------------------------------------------
// DMAC                                                                 [tek]
// ---------------------------------------------------------------------------
namespace dmac {
/// Channel numbers (also the bit index in D_STAT / D_PCR).
inline constexpr unsigned CH_VIF0 = 0;
inline constexpr unsigned CH_VIF1 = 1;
inline constexpr unsigned CH_GIF = 2;
inline constexpr unsigned CH_FROM_IPU = 3;
inline constexpr unsigned CH_TO_IPU = 4;
inline constexpr unsigned CH_SIF0 = 5;   ///< IOP -> EE
inline constexpr unsigned CH_SIF1 = 6;   ///< EE -> IOP
inline constexpr unsigned CH_SIF2 = 7;   ///< bidirectional (PSX mode / debug)
inline constexpr unsigned CH_FROM_SPR = 8;
inline constexpr unsigned CH_TO_SPR = 9;
inline constexpr unsigned NUM_CHANNELS = 10;

/// Channel register block bases.
inline constexpr u32 VIF0_BASE = 0x10008000;
inline constexpr u32 VIF1_BASE = 0x10009000;
inline constexpr u32 GIF_BASE = 0x1000A000;
inline constexpr u32 FROM_IPU_BASE = 0x1000B000;
inline constexpr u32 TO_IPU_BASE = 0x1000B400;
inline constexpr u32 SIF0_BASE = 0x1000C000;
inline constexpr u32 SIF1_BASE = 0x1000C400;
inline constexpr u32 SIF2_BASE = 0x1000C800;
inline constexpr u32 FROM_SPR_BASE = 0x1000D000;
inline constexpr u32 TO_SPR_BASE = 0x1000D400;

inline constexpr u32 CHANNEL_BASES[NUM_CHANNELS] = {
    VIF0_BASE, VIF1_BASE, GIF_BASE, FROM_IPU_BASE, TO_IPU_BASE,
    SIF0_BASE, SIF1_BASE, SIF2_BASE, FROM_SPR_BASE, TO_SPR_BASE,
};
constexpr u32 channel_base(unsigned ch) { return CHANNEL_BASES[ch]; }

/// Register offsets within a channel block (Dn_xxx). Not every channel has
/// every register: ASR0/ASR1 exist on VIF0, VIF1 and GIF only; SADR on
/// FROM_SPR / TO_SPR only; TADR is absent on FROM_IPU, SIF0, SIF2, FROM_SPR.
inline constexpr u32 CHCR = 0x00;
inline constexpr u32 MADR = 0x10;
inline constexpr u32 QWC = 0x20;
inline constexpr u32 TADR = 0x30;
inline constexpr u32 ASR0 = 0x40;
inline constexpr u32 ASR1 = 0x50;
inline constexpr u32 SADR = 0x80;

/// Dn_CHCR.
///   bit 0       DIR  0 = to memory, 1 = from memory (VIF1 and SIF2 only)
///   bits 3..2   MOD  0 normal, 1 chain, 2 interleave
///   bits 5..4   ASP  address stack pointer (CALL depth, 0..2)
///   bit 6       TTE  transfer DMAtag (bits 127..64) too (source chain)
///   bit 7       TIE  enable the IRQ bit of DMAtags
///   bit 8       STR  start / busy
///   bits 31..16 TAG  bits 31..16 of the most recently read DMAtag
namespace chcr {
inline constexpr u32 DIR = 1u << 0;
inline constexpr unsigned MOD_SHIFT = 2;
inline constexpr u32 MOD_MASK = 3u << MOD_SHIFT;
inline constexpr u32 MOD_NORMAL = 0u << MOD_SHIFT;
inline constexpr u32 MOD_CHAIN = 1u << MOD_SHIFT;
inline constexpr u32 MOD_INTERLEAVE = 2u << MOD_SHIFT;
inline constexpr unsigned ASP_SHIFT = 4;
inline constexpr u32 ASP_MASK = 3u << ASP_SHIFT;
inline constexpr u32 TTE = 1u << 6;
inline constexpr u32 TIE = 1u << 7;
inline constexpr u32 STR = 1u << 8;
inline constexpr unsigned TAG_SHIFT = 16;
inline constexpr u32 TAG_MASK = 0xFFFFu << TAG_SHIFT;
}  // namespace chcr
constexpr bool chcr_str(u32 v) { return (v & chcr::STR) != 0; }
constexpr u32 chcr_mod(u32 v) { return (v & chcr::MOD_MASK) >> chcr::MOD_SHIFT; }
constexpr u32 chcr_asp(u32 v) { return (v & chcr::ASP_MASK) >> chcr::ASP_SHIFT; }

/// Dn_MADR / Dn_TADR / Dn_ASRn: bits 30..0 address (low 4 bits zero),
/// bit 31 SPR (0 = RAM, 1 = scratchpad). MADR/TADR advance during a transfer.
inline constexpr u32 ADDR_MASK = 0x7FFFFFF0;
inline constexpr u32 ADDR_SPR = 1u << 31;
/// Dn_QWC: bits 15..0 quadwords remaining.
inline constexpr u32 QWC_MASK = 0xFFFF;
/// Dn_SADR: bits 13..0 scratchpad address (low 4 bits zero).
inline constexpr u32 SADR_MASK = 0x3FF0;

// Control block.
/// D_CTRL.
///   bit 0       DMAE  DMA enable
///   bit 1       RELE  cycle stealing on
///   bits 3..2   MFD   MFIFO drain channel: 0 none, 1 reserved, 2 VIF1, 3 GIF
///   bits 5..4   STS   stall control source: 0 none, 1 SIF0, 2 FROM_SPR, 3 FROM_IPU
///   bits 7..6   STD   stall control drain:  0 none, 1 VIF1, 2 GIF, 3 SIF1
///   bits 10..8  RCYC  release cycle: 0=8, 1=16, 2=32, 3=64, 4=128, 5=256
inline constexpr u32 D_CTRL = 0x1000E000;
/// D_STAT.
///   bits 9..0   CISn  channel interrupt status (write 1 to clear)
///   bit 13      SIS   stall interrupt status
///   bit 14      MEIS  MFIFO empty interrupt status
///   bit 15      BEIS  bus error interrupt status (not maskable)
///   bits 25..16 CIMn  channel interrupt mask (write 1 to toggle)
///   bit 29      SIM   stall interrupt mask
///   bit 30      MEIM  MFIFO empty interrupt mask
/// INT1 is asserted while (status & mask) != 0 or BEIS is set.
inline constexpr u32 D_STAT = 0x1000E010;
/// D_PCR.
///   bits 9..0   CPCn  COP0 condition control; CPCOND0 = ((~CPC | CIS) == 0x3FF)
///   bits 25..16 CDEn  channel priority/enable (0 = disabled when PCE set)
///   bit 31      PCE   priority control enable
inline constexpr u32 D_PCR = 0x1000E020;
/// D_SQWC. bits 7..0 SQWC quadwords to skip, bits 23..16 TQWC quadwords to
/// transfer per interleave step.
inline constexpr u32 D_SQWC = 0x1000E030;
/// D_RBSR. bits 30..4 RBSR: MFIFO size in quadwords minus 1 (a mask).
inline constexpr u32 D_RBSR = 0x1000E040;
/// D_RBOR. bits 30..0 RBOR: MFIFO start address (low 4 bits zero).
inline constexpr u32 D_RBOR = 0x1000E050;
/// D_STADR. Stall address. TODO(verify): ps2tek lists the address only;
/// bit layout assumed bits 30..0 address like MADR.
inline constexpr u32 D_STADR = 0x1000E060;
/// D_ENABLER (R) / D_ENABLEW (W). bit 16 CPND: 1 = DMAC disabled. Other bits
/// read back as garbage but are writable; SCPH-39001 expects D_ENABLER to
/// read 0x1201 at boot.
inline constexpr u32 D_ENABLER = 0x1000F520;
inline constexpr u32 D_ENABLEW = 0x1000F590;
inline constexpr u32 D_ENABLE_CPND = 1u << 16;
inline constexpr u32 D_ENABLER_BOOT_VALUE = 0x1201;

namespace ctrl {
inline constexpr u32 DMAE = 1u << 0;
inline constexpr u32 RELE = 1u << 1;
inline constexpr unsigned MFD_SHIFT = 2;
inline constexpr u32 MFD_MASK = 3u << MFD_SHIFT;
inline constexpr u32 MFD_NONE = 0;
inline constexpr u32 MFD_VIF1 = 2;
inline constexpr u32 MFD_GIF = 3;
inline constexpr unsigned STS_SHIFT = 4;
inline constexpr u32 STS_MASK = 3u << STS_SHIFT;
inline constexpr u32 STS_NONE = 0;
inline constexpr u32 STS_SIF0 = 1;
inline constexpr u32 STS_FROM_SPR = 2;
inline constexpr u32 STS_FROM_IPU = 3;
inline constexpr unsigned STD_SHIFT = 6;
inline constexpr u32 STD_MASK = 3u << STD_SHIFT;
inline constexpr u32 STD_NONE = 0;
inline constexpr u32 STD_VIF1 = 1;
inline constexpr u32 STD_GIF = 2;
inline constexpr u32 STD_SIF1 = 3;
inline constexpr unsigned RCYC_SHIFT = 8;
inline constexpr u32 RCYC_MASK = 7u << RCYC_SHIFT;
}  // namespace ctrl

namespace stat {
inline constexpr u32 CIS_MASK = 0x3FFu;          ///< bits 9..0
inline constexpr u32 CIS_VIF0 = 1u << CH_VIF0;
inline constexpr u32 CIS_VIF1 = 1u << CH_VIF1;
inline constexpr u32 CIS_GIF = 1u << CH_GIF;
inline constexpr u32 CIS_FROM_IPU = 1u << CH_FROM_IPU;
inline constexpr u32 CIS_TO_IPU = 1u << CH_TO_IPU;
inline constexpr u32 CIS_SIF0 = 1u << CH_SIF0;
inline constexpr u32 CIS_SIF1 = 1u << CH_SIF1;
inline constexpr u32 CIS_SIF2 = 1u << CH_SIF2;
inline constexpr u32 CIS_FROM_SPR = 1u << CH_FROM_SPR;
inline constexpr u32 CIS_TO_SPR = 1u << CH_TO_SPR;
inline constexpr u32 SIS = 1u << 13;
inline constexpr u32 MEIS = 1u << 14;
inline constexpr u32 BEIS = 1u << 15;
inline constexpr unsigned CIM_SHIFT = 16;
inline constexpr u32 CIM_MASK = 0x3FFu << CIM_SHIFT;   ///< bits 25..16
inline constexpr u32 SIM = 1u << 29;
inline constexpr u32 MEIM = 1u << 30;
/// Bits cleared by writing 1 (status side).
inline constexpr u32 W1C_MASK = CIS_MASK | SIS | MEIS | BEIS;
/// Bits toggled by writing 1 (mask side).
inline constexpr u32 TOGGLE_MASK = CIM_MASK | SIM | MEIM;
constexpr u32 cis(unsigned ch) { return 1u << ch; }
constexpr u32 cim(unsigned ch) { return 1u << (CIM_SHIFT + ch); }
}  // namespace stat

namespace pcr {
inline constexpr u32 CPC_MASK = 0x3FFu;
inline constexpr unsigned CDE_SHIFT = 16;
inline constexpr u32 CDE_MASK = 0x3FFu << CDE_SHIFT;
inline constexpr u32 PCE = 1u << 31;
}  // namespace pcr

namespace sqwc {
inline constexpr unsigned SQWC_SHIFT = 0;
inline constexpr u32 SQWC_MASK = 0xFFu << SQWC_SHIFT;
inline constexpr unsigned TQWC_SHIFT = 16;
inline constexpr u32 TQWC_MASK = 0xFFu << TQWC_SHIFT;
}  // namespace sqwc
}  // namespace dmac

/// DMAtag (128-bit), ps2tek "DMAC Chain Mode".
///   bits 15..0   QWC   quadwords to transfer after the tag
///   bits 25..16  unused
///   bits 27..26  PCE   priority control: 0 none, 1 reserved, 2 disable, 3 enable
///   bits 30..28  ID    tag id (see id::)
///   bit 31       IRQ   interrupt when the tag completes (needs CHCR.TIE)
///   bits 62..32  ADDR  address (low 4 bits zero)
///   bit 63       SPR   ADDR memory select: 0 RAM, 1 scratchpad
///   bits 127..64 DATA  transferred first when CHCR.TTE = 1
namespace dmatag {
inline constexpr unsigned QWC_SHIFT = 0;
inline constexpr u64 QWC_MASK = u64{0xFFFF} << QWC_SHIFT;
inline constexpr unsigned PCE_SHIFT = 26;
inline constexpr u64 PCE_MASK = u64{3} << PCE_SHIFT;
inline constexpr unsigned ID_SHIFT = 28;
inline constexpr u64 ID_MASK = u64{7} << ID_SHIFT;
inline constexpr u64 IRQ = u64{1} << 31;
inline constexpr unsigned ADDR_SHIFT = 32;
inline constexpr u64 ADDR_MASK = u64{0x7FFFFFF0} << ADDR_SHIFT;
inline constexpr u64 SPR = u64{1} << 63;

constexpr u32 qwc(u64 tag) { return static_cast<u32>(tag & 0xFFFFu); }
constexpr u32 tag_id(u64 tag) { return static_cast<u32>((tag >> ID_SHIFT) & 7u); }
constexpr bool irq(u64 tag) { return (tag & IRQ) != 0; }
constexpr u32 addr(u64 tag) { return static_cast<u32>((tag >> ADDR_SHIFT) & 0x7FFFFFF0u); }
constexpr bool spr(u64 tag) { return (tag & SPR) != 0; }

/// Source chain tag IDs (channel reads tags from TADR).
///   REFE 0: MADR = ADDR, TADR += 16, end
///   CNT  1: MADR = TADR + 16, TADR = MADR + QWC*16
///   NEXT 2: MADR = TADR + 16, TADR = ADDR
///   REF  3: MADR = ADDR, TADR += 16
///   REFS 4: MADR = ADDR, TADR += 16 (stall control)
///   CALL 5: MADR = TADR + 16, ASR[ASP++] = MADR + QWC*16, TADR = ADDR
///   RET  6: MADR = TADR + 16, TADR = ASR[--ASP] (end if ASP == 0)
///   END  7: MADR = TADR + 16, end
namespace id {
inline constexpr u32 REFE = 0;
inline constexpr u32 CNT = 1;
inline constexpr u32 NEXT = 2;
inline constexpr u32 REF = 3;
inline constexpr u32 REFS = 4;
inline constexpr u32 CALL = 5;
inline constexpr u32 RET = 6;
inline constexpr u32 END = 7;
}  // namespace id
/// Destination chain tag IDs (tag comes from the peripheral).
///   CNT 0: MADR = ADDR;  CNTS 1: MADR = ADDR (stall control);  END 7: MADR = ADDR, end
namespace dest_id {
inline constexpr u32 CNT = 0;
inline constexpr u32 CNTS = 1;
inline constexpr u32 END = 7;
}  // namespace dest_id
}  // namespace dmatag

// ---------------------------------------------------------------------------
// INTC                                                                 [tek]
// ---------------------------------------------------------------------------
namespace intc {
/// INTC_STAT: read = pending (1 = raised), write 1 = acknowledge/clear.
inline constexpr u32 I_STAT = 0x1000F000;
/// INTC_MASK: read = mask (1 = enabled), write 1 = toggle the bit.
inline constexpr u32 I_MASK = 0x1000F010;
/// While (I_STAT & I_MASK) != 0, INT0 is asserted (Cause.IP2); taken when
/// Status.IM2 and the global enable conditions hold, vector 0x80000200.
/// INT0 has priority over INT1 (DMAC).

/// Cause bit numbers.
inline constexpr unsigned GS = 0;
inline constexpr unsigned SBUS = 1;
inline constexpr unsigned VBLANK_START = 2;
inline constexpr unsigned VBLANK_END = 3;
inline constexpr unsigned VIF0 = 4;
inline constexpr unsigned VIF1 = 5;
inline constexpr unsigned VU0 = 6;
inline constexpr unsigned VU1 = 7;
inline constexpr unsigned IPU = 8;
inline constexpr unsigned TIMER0 = 9;
inline constexpr unsigned TIMER1 = 10;
inline constexpr unsigned TIMER2 = 11;
inline constexpr unsigned TIMER3 = 12;
inline constexpr unsigned SFIFO = 13;   ///< error during SFIFO transfer
inline constexpr unsigned VU0WD = 14;   ///< VU0 watchdog (ForceBreak after a long RUN)
inline constexpr u32 VALID_MASK = 0x7FFF;
constexpr u32 bit(unsigned cause) { return 1u << cause; }
}  // namespace intc

// ---------------------------------------------------------------------------
// SIO (EE serial UART, TX79 companion-style)                           [sdk]
// ---------------------------------------------------------------------------
/// ps2tek lists only KPUTCHAR (0x1000F180, 1 byte). The rest of the block is
/// from ps2sdk ee/kernel/include/sio.h, which itself notes the register names
/// are inferred from the TX49/TX79 documentation and the kernel's SIOP handler.
/// TODO(verify): every register except TXFIFO is ps2sdk-derived, not ps2tek.
namespace sio {
inline constexpr u32 BASE = 0x1000F100;
/// SIO_LCR line control: UMODE (0 = 8-bit, 1 = 7-bit), USBL (0 = 1 stop,
/// 1 = 2 stop), UPEN (parity enable), UEPS (0 odd, 1 even). Bit positions
/// within LCR are not given by the source. TODO(verify).
inline constexpr u32 LCR = 0x1000F100;
/// SIO_LSR line status: bit 0 DR data ready, bit 1 OE overrun, bit 2 PE
/// parity error, bit 3 FE framing error.
inline constexpr u32 LSR = 0x1000F110;
/// SIO_IER interrupt enable: bit 0 ERDAI rx data available, bit 2 ELSI line status.
inline constexpr u32 IER = 0x1000F120;
/// SIO_ISR interrupt status: bit 0 RX_DATA, bit 1 TX_EMPTY, bit 2 RX_ERROR.
inline constexpr u32 ISR = 0x1000F130;
/// SIO_FCR FIFO control: bit 0 FRSTE reset enable, bit 1 RFRST rx FIFO
/// reset, bit 2 TFRST tx FIFO reset.
inline constexpr u32 FCR = 0x1000F140;
/// SIO_BGR baud rate generator.
inline constexpr u32 BGR = 0x1000F150;
/// SIO_TXFIFO. ps2tek: "1000F180h 1h KPUTCHAR - Console output". The
/// emulator taps every byte written here into the log.
inline constexpr u32 TXFIFO = 0x1000F180;
inline constexpr u32 KPUTCHAR = TXFIFO;
/// SIO_RXFIFO.
inline constexpr u32 RXFIFO = 0x1000F1C0;
/// COP0.Cause bit the kernel checks for an SIO exception (ps2sdk SIO_CAUSE_BIT).
inline constexpr u32 CAUSE_BIT = 1u << 12;

namespace lsr {
inline constexpr u32 DR = 1u << 0;
inline constexpr u32 OE = 1u << 1;
inline constexpr u32 PE = 1u << 2;
inline constexpr u32 FE = 1u << 3;
}  // namespace lsr
namespace ier {
inline constexpr u32 ERDAI = 1u << 0;
inline constexpr u32 ELSI = 1u << 2;
}  // namespace ier
namespace isr {
inline constexpr u32 RX_DATA = 1u << 0;
inline constexpr u32 TX_EMPTY = 1u << 1;
inline constexpr u32 RX_ERROR = 1u << 2;
}  // namespace isr
namespace fcr {
inline constexpr u32 FRSTE = 1u << 0;
inline constexpr u32 RFRST = 1u << 1;
inline constexpr u32 TFRST = 1u << 2;
}  // namespace fcr
}  // namespace sio

// ---------------------------------------------------------------------------
// SIF (EE side)                                                        [tek]
// ---------------------------------------------------------------------------
/// The IOP sees the same registers at 0x1D000000 + offset.
namespace sif {
inline constexpr u32 BASE = 0x1000F200;
/// SIF_MSCOM: EE -> IOP mailbox (writable by the EE only). In practice the EE
/// stores its SIF0 receive-buffer address here.
inline constexpr u32 MSCOM = 0x1000F200;
/// SIF_SMCOM: IOP -> EE mailbox (writable by the IOP only).
inline constexpr u32 SMCOM = 0x1000F210;
/// SIF_MSFLG: EE -> IOP flags. EE sets bits; the IOP clears by writing the bit.
inline constexpr u32 MSFLG = 0x1000F220;
/// SIF_SMFLG: IOP -> EE flags. IOP sets bits; the EE clears by writing the bit.
inline constexpr u32 SMFLG = 0x1000F230;
/// SIF_CTRL. bit 1 always 1?, bit 8 reads 1 on the EE / 0 on the IOP?,
/// bits 31..28 always 0xF? Very little is known. TODO(verify).
inline constexpr u32 CTRL = 0x1000F240;
/// SIF_BD6. Unknown; touched during SIF initialisation. TODO(verify).
inline constexpr u32 BD6 = 0x1000F260;

/// Flag values exchanged through MSFLG/SMFLG.
inline constexpr u32 FLAG_SIF_INIT = 0x10000;     ///< SIF DMA/hardware initialised
inline constexpr u32 FLAG_SIFCMD_INIT = 0x20000;  ///< SIFCMD initialised
inline constexpr u32 FLAG_IOP_BOOTED = 0x40000;   ///< IOP finished booting (EESYNC)
}  // namespace sif

// ---------------------------------------------------------------------------
// Misc EE registers                                                    [tek]
// ---------------------------------------------------------------------------
namespace misc {
inline constexpr u32 MCH_DRD = 0x1000F430;   ///< RDRAM initialisation data
inline constexpr u32 MCH_RICM = 0x1000F440;  ///< RDRAM initialisation command
}  // namespace misc

// ---------------------------------------------------------------------------
// Emulator-only debug ports (not hardware)                             [emu]
// ---------------------------------------------------------------------------
/// A 32-bit store to EXIT_PORT stops the machine with that value as the
/// guest exit code (tests/mips/ee/ps2test.h `test_exit`). The address is in
/// the EE register window but no real device lives at 0x1000FFF0
/// (PS2EMU_PROMPT.md 3: "an emulator-only debug port at an unused address").
namespace debug {
inline constexpr u32 EXIT_PORT = 0x1000FFF0;
}  // namespace debug

// ---------------------------------------------------------------------------
// GS privileged registers                                    [tek][wiki][sdk]
// ---------------------------------------------------------------------------
/// Addresses from ps2tek/psdevwiki; all are 64-bit. Bit layouts from ps2sdk
/// gs_privileged.h (GS_SET_* macros) because neither wiki documents them.
namespace gs {
inline constexpr u32 PMODE = 0x12000000;
inline constexpr u32 SMODE1 = 0x12000010;
inline constexpr u32 SMODE2 = 0x12000020;
inline constexpr u32 SRFSH = 0x12000030;
inline constexpr u32 SYNCH1 = 0x12000040;
inline constexpr u32 SYNCH2 = 0x12000050;
inline constexpr u32 SYNCV = 0x12000060;
inline constexpr u32 DISPFB1 = 0x12000070;
inline constexpr u32 DISPLAY1 = 0x12000080;
inline constexpr u32 DISPFB2 = 0x12000090;
inline constexpr u32 DISPLAY2 = 0x120000A0;
inline constexpr u32 EXTBUF = 0x120000B0;
inline constexpr u32 EXTDATA = 0x120000C0;
inline constexpr u32 EXTWRITE = 0x120000D0;
inline constexpr u32 BGCOLOR = 0x120000E0;
inline constexpr u32 CSR = 0x12001000;
inline constexpr u32 IMR = 0x12001010;
inline constexpr u32 BUSDIR = 0x12001040;
inline constexpr u32 SIGLBLID = 0x12001080;

/// PMODE (PCRTC mode).
///   bit 0       EN1    enable read circuit 1
///   bit 1       EN2    enable read circuit 2
///   bits 4..2   CRTMD  CRT mode, always 1
///   bit 5       MMOD   alpha source for blending: 0 = circuit 1 alpha, 1 = ALP
///   bit 6       AMOD   alpha output: 0 = circuit 1, 1 = circuit 2
///   bit 7       SLBG   blend target: 0 = circuit 2, 1 = background colour
///   bits 15..8  ALP    fixed alpha (0xFF = 1.0)
///   bit 16      NFLD
///   bits 41..32 EXVWINS, bits 51..42 EXVWINE, bits 63..52 EXSYNCMD (ext. sync)
namespace pmode {
inline constexpr u64 EN1 = u64{1} << 0;
inline constexpr u64 EN2 = u64{1} << 1;
inline constexpr unsigned CRTMD_SHIFT = 2;
inline constexpr u64 CRTMD_MASK = u64{7} << CRTMD_SHIFT;
inline constexpr u64 MMOD = u64{1} << 5;
inline constexpr u64 AMOD = u64{1} << 6;
inline constexpr u64 SLBG = u64{1} << 7;
inline constexpr unsigned ALP_SHIFT = 8;
inline constexpr u64 ALP_MASK = u64{0xFF} << ALP_SHIFT;
inline constexpr u64 NFLD = u64{1} << 16;
inline constexpr unsigned EXVWINS_SHIFT = 32;
inline constexpr u64 EXVWINS_MASK = u64{0x3FF} << EXVWINS_SHIFT;
inline constexpr unsigned EXVWINE_SHIFT = 42;
inline constexpr u64 EXVWINE_MASK = u64{0x3FF} << EXVWINE_SHIFT;
inline constexpr unsigned EXSYNCMD_SHIFT = 52;
inline constexpr u64 EXSYNCMD_MASK = u64{0x1FFF} << EXSYNCMD_SHIFT;
}  // namespace pmode

/// SMODE1 (PLL / sync setup; written by the BIOS, rarely by games).
///   bits 2..0 RC, bits 9..3 LC, bits 11..10 T1248, bit 12 SLCK,
///   bits 14..13 CMOD (2 = NTSC, 3 = PAL), bit 15 EX, bit 16 PRST, bit 17 SINT,
///   bit 18 XPCK, bits 20..19 PCK2, bits 24..21 SPML, bit 25 GCONT,
///   bit 26 PHS, bit 27 PVS, bit 28 PEHS, bit 29 PEVS, bits 31..30 CLKSEL,
///   bit 32 NVCK, bit 33 SLCK2, bits 35..34 VCKSEL, bits 37..36 VHP
namespace smode1 {
inline constexpr unsigned RC_SHIFT = 0;
inline constexpr u64 RC_MASK = u64{7} << RC_SHIFT;
inline constexpr unsigned LC_SHIFT = 3;
inline constexpr u64 LC_MASK = u64{0x7F} << LC_SHIFT;
inline constexpr unsigned T1248_SHIFT = 10;
inline constexpr u64 T1248_MASK = u64{3} << T1248_SHIFT;
inline constexpr u64 SLCK = u64{1} << 12;
inline constexpr unsigned CMOD_SHIFT = 13;
inline constexpr u64 CMOD_MASK = u64{3} << CMOD_SHIFT;
inline constexpr u64 CMOD_NTSC = u64{2} << CMOD_SHIFT;   ///< TODO(verify): CMOD encoding not in [sdk] macro, conventional
inline constexpr u64 CMOD_PAL = u64{3} << CMOD_SHIFT;    ///< TODO(verify)
inline constexpr u64 EX = u64{1} << 15;
inline constexpr u64 PRST = u64{1} << 16;
inline constexpr u64 SINT = u64{1} << 17;
inline constexpr u64 XPCK = u64{1} << 18;
inline constexpr unsigned PCK2_SHIFT = 19;
inline constexpr u64 PCK2_MASK = u64{3} << PCK2_SHIFT;
inline constexpr unsigned SPML_SHIFT = 21;
inline constexpr u64 SPML_MASK = u64{0xF} << SPML_SHIFT;
inline constexpr u64 GCONT = u64{1} << 25;
inline constexpr u64 PHS = u64{1} << 26;
inline constexpr u64 PVS = u64{1} << 27;
inline constexpr u64 PEHS = u64{1} << 28;
inline constexpr u64 PEVS = u64{1} << 29;
inline constexpr unsigned CLKSEL_SHIFT = 30;
inline constexpr u64 CLKSEL_MASK = u64{3} << CLKSEL_SHIFT;
inline constexpr u64 NVCK = u64{1} << 32;
inline constexpr u64 SLCK2 = u64{1} << 33;
inline constexpr unsigned VCKSEL_SHIFT = 34;
inline constexpr u64 VCKSEL_MASK = u64{3} << VCKSEL_SHIFT;
inline constexpr unsigned VHP_SHIFT = 36;
inline constexpr u64 VHP_MASK = u64{3} << VHP_SHIFT;
}  // namespace smode1

/// SMODE2. bit 0 INT interlace, bit 1 FFMD (0 = FIELD mode: alternate
/// lines, 1 = FRAME mode: every line), bits 3..2 DPMS power management.
namespace smode2 {
inline constexpr u64 INT = u64{1} << 0;
inline constexpr u64 FFMD = u64{1} << 1;
inline constexpr unsigned DPMS_SHIFT = 2;
inline constexpr u64 DPMS_MASK = u64{3} << DPMS_SHIFT;
}  // namespace smode2

/// SYNCH1: bits 10..0 HFP, bits 21..11 HBP, bits 31..22 HSEQ, bits 42..32 HSVS, bits 58..43 HS.
/// SYNCH2: bits 10..0 HF, bits 26..11 HB.
/// SYNCV:  bits 9..0 VFP, bits 19..10 VFPE, bits 31..20 VBP, bits 43..32 VBPE,
///         bits 52..42 VDP (overlaps VBPE in the [sdk] macro; TODO(verify)), bits 64..53 VS.
namespace synch1 {
inline constexpr unsigned HFP_SHIFT = 0;
inline constexpr u64 HFP_MASK = u64{0x7FF} << HFP_SHIFT;
inline constexpr unsigned HBP_SHIFT = 11;
inline constexpr u64 HBP_MASK = u64{0x7FF} << HBP_SHIFT;
inline constexpr unsigned HSEQ_SHIFT = 22;
inline constexpr u64 HSEQ_MASK = u64{0x3FF} << HSEQ_SHIFT;
inline constexpr unsigned HSVS_SHIFT = 32;
inline constexpr u64 HSVS_MASK = u64{0x7FF} << HSVS_SHIFT;
inline constexpr unsigned HS_SHIFT = 43;
inline constexpr u64 HS_MASK = u64{0xFFFF} << HS_SHIFT;
}  // namespace synch1
namespace synch2 {
inline constexpr unsigned HF_SHIFT = 0;
inline constexpr u64 HF_MASK = u64{0x7FF} << HF_SHIFT;
inline constexpr unsigned HB_SHIFT = 11;
inline constexpr u64 HB_MASK = u64{0xFFFF} << HB_SHIFT;
}  // namespace synch2
namespace syncv {
inline constexpr unsigned VFP_SHIFT = 0;
inline constexpr u64 VFP_MASK = u64{0x3FF} << VFP_SHIFT;
inline constexpr unsigned VFPE_SHIFT = 10;
inline constexpr u64 VFPE_MASK = u64{0x3FF} << VFPE_SHIFT;
inline constexpr unsigned VBP_SHIFT = 20;
inline constexpr u64 VBP_MASK = u64{0xFFF} << VBP_SHIFT;
inline constexpr unsigned VBPE_SHIFT = 32;
inline constexpr u64 VBPE_MASK = u64{0xFFF} << VBPE_SHIFT;
inline constexpr unsigned VDP_SHIFT = 42;   ///< TODO(verify): [sdk] uses 42 with an 11-bit field, overlapping VBPE
inline constexpr u64 VDP_MASK = u64{0x7FF} << VDP_SHIFT;
inline constexpr unsigned VS_SHIFT = 53;
inline constexpr u64 VS_MASK = u64{0x7FF} << VS_SHIFT;  ///< [sdk] masks 12 bits at 53; bit 64 does not exist, so 11 bits here
}  // namespace syncv

/// DISPFB1 / DISPFB2 (display frame buffer).
///   bits 8..0    FBP  base pointer / 2048 (i.e. in 8 KB units)
///   bits 14..9   FBW  buffer width / 64
///   bits 19..15  PSM  pixel storage format
///   bits 42..32  DBX  x offset in pixels
///   bits 53..43  DBY  y offset in pixels
namespace dispfb {
inline constexpr unsigned FBP_SHIFT = 0;
inline constexpr u64 FBP_MASK = u64{0x1FF} << FBP_SHIFT;
inline constexpr unsigned FBW_SHIFT = 9;
inline constexpr u64 FBW_MASK = u64{0x3F} << FBW_SHIFT;
inline constexpr unsigned PSM_SHIFT = 15;
inline constexpr u64 PSM_MASK = u64{0x1F} << PSM_SHIFT;
inline constexpr unsigned DBX_SHIFT = 32;
inline constexpr u64 DBX_MASK = u64{0x7FF} << DBX_SHIFT;
inline constexpr unsigned DBY_SHIFT = 43;
inline constexpr u64 DBY_MASK = u64{0x7FF} << DBY_SHIFT;
constexpr u32 fbp(u64 v) { return static_cast<u32>((v >> FBP_SHIFT) & 0x1FFu); }
constexpr u32 fbw(u64 v) { return static_cast<u32>((v >> FBW_SHIFT) & 0x3Fu); }
constexpr u32 psm(u64 v) { return static_cast<u32>((v >> PSM_SHIFT) & 0x1Fu); }
constexpr u32 dbx(u64 v) { return static_cast<u32>((v >> DBX_SHIFT) & 0x7FFu); }
constexpr u32 dby(u64 v) { return static_cast<u32>((v >> DBY_SHIFT) & 0x7FFu); }
}  // namespace dispfb

/// DISPLAY1 / DISPLAY2 (display area on screen).
///   bits 11..0   DX    x position in VCK units
///   bits 22..12  DY    y position in raster units
///   bits 26..23  MAGH  horizontal magnification minus 1
///   bits 28..27  MAGV  vertical magnification minus 1
///   bits 43..32  DW    display width minus 1 (in VCK units)
///   bits 54..44  DH    display height minus 1 (in raster units)
namespace display {
inline constexpr unsigned DX_SHIFT = 0;
inline constexpr u64 DX_MASK = u64{0xFFF} << DX_SHIFT;
inline constexpr unsigned DY_SHIFT = 12;
inline constexpr u64 DY_MASK = u64{0x7FF} << DY_SHIFT;
inline constexpr unsigned MAGH_SHIFT = 23;
inline constexpr u64 MAGH_MASK = u64{0xF} << MAGH_SHIFT;
inline constexpr unsigned MAGV_SHIFT = 27;
inline constexpr u64 MAGV_MASK = u64{3} << MAGV_SHIFT;
inline constexpr unsigned DW_SHIFT = 32;
inline constexpr u64 DW_MASK = u64{0xFFF} << DW_SHIFT;
inline constexpr unsigned DH_SHIFT = 44;
inline constexpr u64 DH_MASK = u64{0x7FF} << DH_SHIFT;
constexpr u32 dx(u64 v) { return static_cast<u32>((v >> DX_SHIFT) & 0xFFFu); }
constexpr u32 dy(u64 v) { return static_cast<u32>((v >> DY_SHIFT) & 0x7FFu); }
constexpr u32 magh(u64 v) { return static_cast<u32>((v >> MAGH_SHIFT) & 0xFu); }
constexpr u32 magv(u64 v) { return static_cast<u32>((v >> MAGV_SHIFT) & 0x3u); }
constexpr u32 dw(u64 v) { return static_cast<u32>((v >> DW_SHIFT) & 0xFFFu); }
constexpr u32 dh(u64 v) { return static_cast<u32>((v >> DH_SHIFT) & 0x7FFu); }
}  // namespace display

/// EXTBUF (feedback write buffer).
///   bits 13..0 EXBP, bits 19..14 EXBW, bits 21..20 FBIN, bit 22 WFFMD,
///   bits 24..23 EMODA, bits 26..25 EMODC, bits 42..32 WDX, bits 53..43 WDY
namespace extbuf {
inline constexpr unsigned EXBP_SHIFT = 0;
inline constexpr u64 EXBP_MASK = u64{0x3FFF} << EXBP_SHIFT;
inline constexpr unsigned EXBW_SHIFT = 14;
inline constexpr u64 EXBW_MASK = u64{0x3F} << EXBW_SHIFT;
inline constexpr unsigned FBIN_SHIFT = 20;
inline constexpr u64 FBIN_MASK = u64{3} << FBIN_SHIFT;
inline constexpr u64 WFFMD = u64{1} << 22;
inline constexpr unsigned EMODA_SHIFT = 23;
inline constexpr u64 EMODA_MASK = u64{3} << EMODA_SHIFT;
inline constexpr unsigned EMODC_SHIFT = 25;
inline constexpr u64 EMODC_MASK = u64{3} << EMODC_SHIFT;
inline constexpr unsigned WDX_SHIFT = 32;
inline constexpr u64 WDX_MASK = u64{0x7FF} << WDX_SHIFT;
inline constexpr unsigned WDY_SHIFT = 43;
inline constexpr u64 WDY_MASK = u64{0x7FF} << WDY_SHIFT;
}  // namespace extbuf

/// EXTDATA (feedback write source rectangle).
///   bits 11..0 SX, bits 22..12 SY, bits 26..23 SMPH, bits 28..27 SMPV,
///   bits 43..32 WW, bits 54..44 WH
namespace extdata {
inline constexpr unsigned SX_SHIFT = 0;
inline constexpr u64 SX_MASK = u64{0xFFF} << SX_SHIFT;
inline constexpr unsigned SY_SHIFT = 12;
inline constexpr u64 SY_MASK = u64{0x7FF} << SY_SHIFT;
inline constexpr unsigned SMPH_SHIFT = 23;
inline constexpr u64 SMPH_MASK = u64{0xF} << SMPH_SHIFT;
inline constexpr unsigned SMPV_SHIFT = 27;
inline constexpr u64 SMPV_MASK = u64{3} << SMPV_SHIFT;
inline constexpr unsigned WW_SHIFT = 32;
inline constexpr u64 WW_MASK = u64{0xFFF} << WW_SHIFT;
inline constexpr unsigned WH_SHIFT = 44;
inline constexpr u64 WH_MASK = u64{0x7FF} << WH_SHIFT;
}  // namespace extdata

/// EXTWRITE: bit 0 WRITE (1 = feedback write active).
inline constexpr u64 EXTWRITE_WRITE = u64{1} << 0;

/// BGCOLOR: bits 7..0 R, bits 15..8 G, bits 23..16 B.
namespace bgcolor {
inline constexpr unsigned R_SHIFT = 0;
inline constexpr unsigned G_SHIFT = 8;
inline constexpr unsigned B_SHIFT = 16;
inline constexpr u64 R_MASK = u64{0xFF} << R_SHIFT;
inline constexpr u64 G_MASK = u64{0xFF} << G_SHIFT;
inline constexpr u64 B_MASK = u64{0xFF} << B_SHIFT;
}  // namespace bgcolor

/// CSR (system status). Event bits are set by the GS and cleared by writing 1.
///   bit 0       SIGNAL  SIGNAL event
///   bit 1       FINISH  FINISH event
///   bit 2       HSINT   HSYNC interrupt
///   bit 3       VSINT   VSYNC interrupt
///   bit 4       EDWINT  rectangular-area write (EXTWRITE) completion
///   bit 8       FLUSH   drawing flush (write 1; reads 1 while flushing)
///   bit 9       RESET   write 1 resets the GS
///   bit 12      NFIELD  output field: 0 EVEN, 1 ODD (read only)
///   bit 13      FIELD   currently displayed field (read only)
///   bits 15..14 FIFO    host FIFO status: 0 neither, 1 empty, 2 almost full
///   bits 23..16 REV     GS revision (read only)
///   bits 31..24 ID      GS id (read only)
namespace csr {
inline constexpr u64 SIGNAL = u64{1} << 0;
inline constexpr u64 FINISH = u64{1} << 1;
inline constexpr u64 HSINT = u64{1} << 2;
inline constexpr u64 VSINT = u64{1} << 3;
inline constexpr u64 EDWINT = u64{1} << 4;
inline constexpr u64 FLUSH = u64{1} << 8;
inline constexpr u64 RESET = u64{1} << 9;
inline constexpr u64 NFIELD = u64{1} << 12;
inline constexpr u64 FIELD = u64{1} << 13;
inline constexpr unsigned FIFO_SHIFT = 14;
inline constexpr u64 FIFO_MASK = u64{3} << FIFO_SHIFT;
inline constexpr u64 FIFO_EMPTY = u64{1} << FIFO_SHIFT;
inline constexpr u64 FIFO_ALMOST_FULL = u64{2} << FIFO_SHIFT;
inline constexpr unsigned REV_SHIFT = 16;
inline constexpr u64 REV_MASK = u64{0xFF} << REV_SHIFT;
inline constexpr unsigned ID_SHIFT = 24;
inline constexpr u64 ID_MASK = u64{0xFF} << ID_SHIFT;
inline constexpr u64 EVENT_MASK = SIGNAL | FINISH | HSINT | VSINT | EDWINT;  ///< write-1-to-clear bits
}  // namespace csr

/// IMR (interrupt mask; 1 = masked). Bits 13 and 14 are always written as 1.
///   bit 8  SIGMSK, bit 9 FINISHMSK, bit 10 HSMSK, bit 11 VSMSK, bit 12 EDWMSK
/// A GS interrupt (INTC cause 0) is raised when (CSR.event & ~IMR.mask) != 0.
namespace imr {
inline constexpr u64 SIGMSK = u64{1} << 8;
inline constexpr u64 FINISHMSK = u64{1} << 9;
inline constexpr u64 HSMSK = u64{1} << 10;
inline constexpr u64 VSMSK = u64{1} << 11;
inline constexpr u64 EDWMSK = u64{1} << 12;
inline constexpr u64 MASK_ALL = SIGMSK | FINISHMSK | HSMSK | VSMSK | EDWMSK;
inline constexpr u64 RESERVED_ONES = (u64{1} << 13) | (u64{1} << 14);
inline constexpr unsigned CSR_TO_IMR_SHIFT = 8;  ///< CSR event bit n <-> IMR bit n+8
}  // namespace imr

/// BUSDIR: bit 0 DIR, 0 = host->local (EE->GS), 1 = local->host (GS->EE).
inline constexpr u64 BUSDIR_DIR = u64{1} << 0;

/// SIGLBLID: bits 31..0 SIGID (last SIGNAL value), bits 63..32 LBLID (last LABEL value).
namespace siglblid {
inline constexpr unsigned SIGID_SHIFT = 0;
inline constexpr u64 SIGID_MASK = u64{0xFFFFFFFF} << SIGID_SHIFT;
inline constexpr unsigned LBLID_SHIFT = 32;
inline constexpr u64 LBLID_MASK = u64{0xFFFFFFFF} << LBLID_SHIFT;
}  // namespace siglblid

/// GS general (GIF-accessible) register addresses, ps2tek "GS Register List".
/// Not privileged, but listed here so GIF/A+D decoding has one source.
namespace reg {
inline constexpr u32 PRIM = 0x00;
inline constexpr u32 RGBAQ = 0x01;
inline constexpr u32 ST = 0x02;
inline constexpr u32 UV = 0x03;
inline constexpr u32 XYZF2 = 0x04;
inline constexpr u32 XYZ2 = 0x05;
inline constexpr u32 TEX0_1 = 0x06;
inline constexpr u32 TEX0_2 = 0x07;
inline constexpr u32 CLAMP_1 = 0x08;
inline constexpr u32 CLAMP_2 = 0x09;
inline constexpr u32 FOG = 0x0A;
inline constexpr u32 XYZF3 = 0x0C;
inline constexpr u32 XYZ3 = 0x0D;
inline constexpr u32 TEX1_1 = 0x14;
inline constexpr u32 TEX1_2 = 0x15;
inline constexpr u32 TEX2_1 = 0x16;
inline constexpr u32 TEX2_2 = 0x17;
inline constexpr u32 XYOFFSET_1 = 0x18;
inline constexpr u32 XYOFFSET_2 = 0x19;
inline constexpr u32 PRMODECONT = 0x1A;
inline constexpr u32 PRMODE = 0x1B;
inline constexpr u32 TEXCLUT = 0x1C;
inline constexpr u32 SCANMSK = 0x22;
inline constexpr u32 MIPTBP1_1 = 0x34;
inline constexpr u32 MIPTBP1_2 = 0x35;
inline constexpr u32 MIPTBP2_1 = 0x36;
inline constexpr u32 MIPTBP2_2 = 0x37;
inline constexpr u32 TEXA = 0x3B;
inline constexpr u32 FOGCOL = 0x3D;
inline constexpr u32 TEXFLUSH = 0x3F;
inline constexpr u32 SCISSOR_1 = 0x40;
inline constexpr u32 SCISSOR_2 = 0x41;
inline constexpr u32 ALPHA_1 = 0x42;
inline constexpr u32 ALPHA_2 = 0x43;
inline constexpr u32 DIMX = 0x44;
inline constexpr u32 DTHE = 0x45;
inline constexpr u32 COLCLAMP = 0x46;
inline constexpr u32 TEST_1 = 0x47;
inline constexpr u32 TEST_2 = 0x48;
inline constexpr u32 PABE = 0x49;
inline constexpr u32 FBA_1 = 0x4A;
inline constexpr u32 FBA_2 = 0x4B;
inline constexpr u32 FRAME_1 = 0x4C;
inline constexpr u32 FRAME_2 = 0x4D;
inline constexpr u32 ZBUF_1 = 0x4E;
inline constexpr u32 ZBUF_2 = 0x4F;
inline constexpr u32 BITBLTBUF = 0x50;
inline constexpr u32 TRXPOS = 0x51;
inline constexpr u32 TRXREG = 0x52;
inline constexpr u32 TRXDIR = 0x53;
inline constexpr u32 HWREG = 0x54;
inline constexpr u32 SIGNAL = 0x60;
inline constexpr u32 FINISH = 0x61;
inline constexpr u32 LABEL = 0x62;
}  // namespace reg
}  // namespace gs

}  // namespace ps2::ee
