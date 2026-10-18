// I/O Processor (IOP) side register map, bit layouts and clock constants.
//
// The IOP is the PS2's R3000A-based subsystem CPU: it re-uses the PSX memory
// map and DMA/INTC/timer blocks and adds new channels, interrupt lines and
// peripherals (CDVD, SIO2, SPU2, DEV9, USB, iLink, SIF).
//
// Sources (clean room):
//   [tek]  ps2tek, https://psi-rockin.github.io/ps2tek/  (primary)
//   [wiki] psdevwiki, https://www.psdevwiki.com/ps2/Memory_Map and
//          https://www.psdevwiki.com/ps2/CDVD_Commands
//   [sdk]  ps2sdk (AFL 2.0) common/include/spu2_mmio_hwport.h,
//          iop/sound/libsd/include/spu2regs.h, iop/sio/mx4sio_bd/src/sio2regs.h,
//          iop/system/intrman/include/intrman.h, iop/system/dmacman/include/
//          dmacman.h, iop/cdvd/cdvdman/src/cdvdman.c; used only where
//          [tek]/[wiki] are silent (SPU2 register offsets, SIO2 bit fields).
//
// Conventions match src/ee/ee_regs.h: physical addresses (KSEG1 mirror is
// 0xBFxxxxxx), inclusive "bits hi..lo" ranges, FIELD_SHIFT + FIELD_MASK for
// multi-bit fields, pre-shifted masks for single bits, the project's
// unverified-guess marker on anything the sources do not pin down.
#pragma once

#include "common/types.h"

namespace ps2::iop {

/// Extract bits hi..lo (inclusive) of v.
constexpr u32 bits(u32 v, unsigned lo, unsigned hi) {
    const u32 width = hi - lo + 1u;
    const u32 mask = width >= 32u ? 0xFFFFFFFFu : ((1u << width) - 1u);
    return (v >> lo) & mask;
}

// ---------------------------------------------------------------------------
// Clocks                                                               [tek]
// ---------------------------------------------------------------------------

/// IOP clock, Hz. ps2tek: "IOP_CLOCK is ~36,864,000 Hz" (EE clock / 8).
inline constexpr u64 IOP_CLOCK_HZ = 36'864'000;
/// PSX-mode IOP clock, Hz. ps2tek: "the IOP is underclocked to 33.8688 MHz".
inline constexpr u64 IOP_PSX_CLOCK_HZ = 33'868'800;
/// Timer 0 external clock: pixel clock, 13.5 MHz regardless of video mode.
inline constexpr u64 PIXEL_CLOCK_HZ = 13'500'000;

/// CDVD read speed constants (bytes/s) used by ps2tek's block timing formula
///   block_timing (IOP cycles) = IOP_CLOCK * block_size / read_speed
namespace cdvd_speed {
inline constexpr u64 CD_BYTES_PER_SEC = 24 * 153'600;    ///< 24x CD
inline constexpr u64 DVD_BYTES_PER_SEC = 4 * 1'382'400;  ///< 4x DVD
/// Seek timing (ps2tek "CDVD Reads and Seeks").
inline constexpr u32 SPINUP_MS = 333;         ///< drive not spinning: spin + seek
inline constexpr u32 FAST_SEEK_MS = 30;       ///< delta < 4371 (CD) / 14764 (DVD) sectors
inline constexpr u32 FULL_SEEK_MS = 100;
inline constexpr u32 FAST_SEEK_CD_DELTA = 4371;
inline constexpr u32 FAST_SEEK_DVD_DELTA = 14764;
inline constexpr u32 STOP_DELAY_MS = 166;     ///< N command 03h Stop "seems to have a 166 ms delay"
}  // namespace cdvd_speed

// ---------------------------------------------------------------------------
// Memory map                                                     [tek][wiki]
// ---------------------------------------------------------------------------
namespace mem {
inline constexpr u32 KUSEG_BASE = 0x00000000;
inline constexpr u32 KSEG0_BASE = 0x80000000;  ///< cached mirror of physical
inline constexpr u32 KSEG1_BASE = 0xA0000000;  ///< uncached mirror of physical
inline constexpr u32 KSEG2_BASE = 0xC0000000;

inline constexpr u32 RAM_BASE = 0x00000000;            ///< 2 MB main RAM (PSX-compatible)
inline constexpr u32 RAM_SIZE = 2u * 1024u * 1024u;
inline constexpr u32 RAM_MASK = RAM_SIZE - 1u;          ///< ps2tek console hook masks with 0x1FFFFF
inline constexpr u32 SIF_BASE = 0x1D000000;            ///< SIF registers
inline constexpr u32 CDVD_BASE = 0x1F402000;           ///< CDVD (DEV5) registers
inline constexpr u32 IO_BASE = 0x1F800000;             ///< 64 KB I/O registers
inline constexpr u32 IO_SIZE = 0x10000;
inline constexpr u32 SIO2_BASE = 0x1F808000;           ///< SIO2 block (registers at +0x200..)
inline constexpr u32 SPU2_BASE = 0x1F900000;           ///< SPU2 registers (2 cores x 0x400 + misc)
inline constexpr u32 SPU2_SIZE = 0x800;                ///< ps2tek's SPU2 map repeats core 0 at 1F900400h and lists 1F900760h..76Ah; ps2sdk spu2regs.h SD_C_SPDIF_OUT..MEDIA are at 0xBF9007C0..C8
inline constexpr u32 BIOS_BASE = 0x1FC00000;           ///< 4 MB rom0, shared with the EE
inline constexpr u32 BIOS_SIZE = 4u * 1024u * 1024u;
inline constexpr u32 CACHE_CONTROL = 0xFFFE0000;       ///< KSEG2 cache control
inline constexpr u32 SPU2_RAM_SIZE = 2u * 1024u * 1024u;  ///< SPU2 work RAM (not CPU-addressable)
inline constexpr u32 SPU2_PSX_BASE = 0x1F801C00;       ///< PS1DRV remaps SPU2 here in PSX mode
}  // namespace mem

/// Exception vectors (R3000A). ps2tek: interrupts jump to 80000080h.
namespace vec {
inline constexpr u32 RESET = 0xBFC00000;
inline constexpr u32 GENERAL = 0x80000080;
inline constexpr u32 GENERAL_BEV = 0xBFC00180;   ///< R3000A BEV=1 "General" vector (psx-spx "Exception Vectors"; ps2tek does not state it)
}  // namespace vec

// ---------------------------------------------------------------------------
// INTC                                                                 [tek]
// ---------------------------------------------------------------------------
namespace intc {
/// I_STAT: read = pending (1 = raised); write: 0 clears a bit, 1 = no effect
/// (i.e. write (old & ~bit) to acknowledge, as on the PSX).
inline constexpr u32 I_STAT = 0x1F801070;
/// I_MASK: read/write, 1 = enabled.
inline constexpr u32 I_MASK = 0x1F801074;
/// I_CTRL: bit 0 = global interrupt enable. Reading returns bit 0 AND
/// clears it (disables interrupts); writing sets or clears it.
inline constexpr u32 I_CTRL = 0x1F801078;
inline constexpr u32 I_CTRL_ENABLE = 1u << 0;
/// If I_CTRL.0 && (I_STAT & I_MASK) then Cause.IP2 (bit 10) is set; taken
/// when Status.IM2 (bit 10) is set, ExcCode 0, vector 0x80000080.

/// Interrupt line numbers (bit index in I_STAT / I_MASK).
inline constexpr unsigned VBLANK = 0;     ///< VBLANK start
inline constexpr unsigned GPU = 1;        ///< ps2tek: "GPU (used in PSX mode)"; ps2sdk intrman calls it SBUS
inline constexpr unsigned SBUS = 1;
inline constexpr unsigned CDROM = 2;      ///< CDVD drive
inline constexpr unsigned CDVD = 2;
inline constexpr unsigned DMA = 3;        ///< DICR/DICR2 master flag
inline constexpr unsigned RTC0 = 4;       ///< Timer 0
inline constexpr unsigned RTC1 = 5;       ///< Timer 1
inline constexpr unsigned RTC2 = 6;       ///< Timer 2
inline constexpr unsigned SIO0 = 7;
inline constexpr unsigned SIO1 = 8;
inline constexpr unsigned SPU = 9;        ///< SPU2
inline constexpr unsigned PIO = 10;
inline constexpr unsigned EVBLANK = 11;   ///< VBLANK end
inline constexpr unsigned DVD = 12;       ///< "DVD? (unknown purpose)"
inline constexpr unsigned PCMCIA = 13;    ///< DEV9 expansion slot (ps2sdk: DEV9)
inline constexpr unsigned DEV9 = 13;
inline constexpr unsigned RTC3 = 14;      ///< Timer 3
inline constexpr unsigned RTC4 = 15;      ///< Timer 4
inline constexpr unsigned RTC5 = 16;      ///< Timer 5
inline constexpr unsigned SIO2 = 17;
inline constexpr unsigned HTR0 = 18;      ///< unknown purpose
inline constexpr unsigned HTR1 = 19;
inline constexpr unsigned HTR2 = 20;
inline constexpr unsigned HTR3 = 21;
inline constexpr unsigned USB = 22;
inline constexpr unsigned EXTR = 23;      ///< unknown purpose
inline constexpr unsigned FWRE = 24;      ///< FireWire / iLink (ps2sdk: ILINK)
inline constexpr unsigned ILINK = 24;
inline constexpr unsigned FDMA = 25;      ///< FireWire DMA?
inline constexpr u32 VALID_MASK = 0x03FFFFFF;  ///< bits 31..26 unused/garbage
constexpr u32 bit(unsigned line) { return 1u << line; }
constexpr unsigned timer_line(unsigned t) { return t < 3 ? RTC0 + t : RTC3 + (t - 3); }
}  // namespace intc

/// R3000A COP0 register numbers and the Status/Cause bits the IOP INTC path
/// uses (ps2tek names Cause:8 / Status:8 for the pending/enable bits; those
/// are the standard MIPS IP2/IM2 at bit 10, i.e. Cause "IP" field bit 2 and
/// Status "IM" field bit 2 counted from bit 8).
namespace cop0 {
inline constexpr unsigned BADVADDR = 8;
inline constexpr unsigned STATUS = 12;
inline constexpr unsigned CAUSE = 13;
inline constexpr unsigned EPC = 14;
inline constexpr unsigned PRID = 15;
namespace status {
inline constexpr u32 IEC = 1u << 0;   ///< current interrupt enable
inline constexpr u32 KUC = 1u << 1;   ///< current user mode
inline constexpr u32 IEP = 1u << 2;
inline constexpr u32 KUP = 1u << 3;
inline constexpr u32 IEO = 1u << 4;
inline constexpr u32 KUO = 1u << 5;
inline constexpr unsigned IM_SHIFT = 8;
inline constexpr u32 IM_MASK = 0xFFu << IM_SHIFT;
inline constexpr u32 IM2 = 1u << 10;  ///< hardware interrupt enable (INTC)
inline constexpr u32 ISC = 1u << 16;  ///< isolate cache
inline constexpr u32 BEV = 1u << 22;
inline constexpr unsigned CU_SHIFT = 28;
inline constexpr u32 CU0 = 1u << 28;
}  // namespace status
namespace cause {
inline constexpr unsigned EXCCODE_SHIFT = 2;
inline constexpr u32 EXCCODE_MASK = 0x1Fu << EXCCODE_SHIFT;
inline constexpr unsigned IP_SHIFT = 8;
inline constexpr u32 IP_MASK = 0xFFu << IP_SHIFT;
inline constexpr u32 IP0 = 1u << 8;   ///< software interrupt 0 (writable via MTC0)
inline constexpr u32 IP1 = 1u << 9;   ///< software interrupt 1 (writable via MTC0)
inline constexpr u32 IP2 = 1u << 10;  ///< hardware interrupt pending (INTC)
inline constexpr u32 BD = 1u << 31;
}  // namespace cause
/// R3000A/MIPS I exception codes (Cause.ExcCode, bits 6..2). Same numbering
/// as the EE's R5900 (ee_regs.h cop0::exc): both are MIPS-derived cores and
/// the low ExcCode values are architectural, not vendor-specific. The IOP
/// (MIPS I) never raises TLB or coprocessor-2/3 codes (no MMU, no COP2/3),
/// so only the rows lane I's interpreter can actually produce are listed.
namespace exc {
inline constexpr u32 INTERRUPT = 0x00;
inline constexpr u32 ADDRESS_ERROR_LOAD = 0x04;
inline constexpr u32 ADDRESS_ERROR_STORE = 0x05;
inline constexpr u32 BUS_ERROR_INSTRUCTION = 0x06;
inline constexpr u32 BUS_ERROR_DATA = 0x07;
inline constexpr u32 SYSCALL = 0x08;
inline constexpr u32 BREAKPOINT = 0x09;
inline constexpr u32 RESERVED_INSTRUCTION = 0x0A;
inline constexpr u32 COPROCESSOR_UNUSABLE = 0x0B;
inline constexpr u32 OVERFLOW = 0x0C;
}  // namespace exc
}  // namespace cop0

// ---------------------------------------------------------------------------
// DMA                                                            [tek][wiki]
// ---------------------------------------------------------------------------
namespace dma {
/// Channel numbers. 0..6 are the PSX channels (DPCR/DICR), 7..12 are the new
/// ones (DPCR2/DICR2).
inline constexpr unsigned CH_MDEC_IN = 0;
inline constexpr unsigned CH_MDEC_OUT = 1;
inline constexpr unsigned CH_SIF2 = 2;     ///< GPU in PSX mode
inline constexpr unsigned CH_CDVD = 3;     ///< CDROM in PSX mode
inline constexpr unsigned CH_SPU2_CORE0 = 4;  ///< "SPU1" on ps2tek: SPU2 core 0
inline constexpr unsigned CH_PIO = 5;
inline constexpr unsigned CH_OTC = 6;
inline constexpr unsigned CH_SPU2_CORE1 = 7;  ///< "SPU2" on ps2tek: SPU2 core 1
inline constexpr unsigned CH_DEV9 = 8;
inline constexpr unsigned CH_SIF0 = 9;     ///< IOP -> EE, uses TADR
inline constexpr unsigned CH_SIF1 = 10;    ///< EE -> IOP
inline constexpr unsigned CH_SIO2_IN = 11;
inline constexpr unsigned CH_SIO2_OUT = 12;
inline constexpr unsigned NUM_CHANNELS = 13;

/// Channel register block bases (each block is 0x10 bytes).
inline constexpr u32 MDEC_IN_BASE = 0x1F801080;
inline constexpr u32 MDEC_OUT_BASE = 0x1F801090;
inline constexpr u32 SIF2_BASE = 0x1F8010A0;
inline constexpr u32 CDVD_BASE = 0x1F8010B0;
inline constexpr u32 SPU2_CORE0_BASE = 0x1F8010C0;
inline constexpr u32 PIO_BASE = 0x1F8010D0;
inline constexpr u32 OTC_BASE = 0x1F8010E0;
inline constexpr u32 SPU2_CORE1_BASE = 0x1F801500;
inline constexpr u32 DEV9_BASE = 0x1F801510;
inline constexpr u32 SIF0_BASE = 0x1F801520;
inline constexpr u32 SIF1_BASE = 0x1F801530;
inline constexpr u32 SIO2_IN_BASE = 0x1F801540;
inline constexpr u32 SIO2_OUT_BASE = 0x1F801550;

inline constexpr u32 CHANNEL_BASES[NUM_CHANNELS] = {
    MDEC_IN_BASE, MDEC_OUT_BASE, SIF2_BASE, CDVD_BASE, SPU2_CORE0_BASE, PIO_BASE, OTC_BASE,
    SPU2_CORE1_BASE, DEV9_BASE, SIF0_BASE, SIF1_BASE, SIO2_IN_BASE, SIO2_OUT_BASE,
};
constexpr u32 channel_base(unsigned ch) { return CHANNEL_BASES[ch]; }

/// Register offsets within a channel block.
inline constexpr u32 MADR = 0x0;   ///< bits 23..0 RAM address, bits 31..24 zero
inline constexpr u32 BCR = 0x4;    ///< bits 15..0 block size in words (0 = 0x10000), bits 31..16 block count
inline constexpr u32 CHCR = 0x8;
inline constexpr u32 TADR = 0xC;   ///< bits 23..0 tag list address (chain mode; SIF0 only has one on the map)

inline constexpr u32 MADR_MASK = 0x00FFFFFF;
inline constexpr u32 TADR_MASK = 0x00FFFFFF;
namespace bcr {
inline constexpr unsigned SIZE_SHIFT = 0;
inline constexpr u32 SIZE_MASK = 0xFFFFu << SIZE_SHIFT;
inline constexpr unsigned COUNT_SHIFT = 16;
inline constexpr u32 COUNT_MASK = 0xFFFFu << COUNT_SHIFT;
constexpr u32 size_words(u32 v) { const u32 s = v & 0xFFFFu; return s == 0 ? 0x10000u : s; }
constexpr u32 count(u32 v) { return v >> 16; }
}  // namespace bcr

/// Dn_CHCR.
///   bit 0       DIR   0 = to RAM, 1 = from RAM
///   bit 1       STEP  MADR step: 0 = +4, 1 = -4
///   bit 8       CHOP  burst: enable chopping (CPU cycle stealing);
///                     slice: hangs; chain: transfer the 2 words after the tag first
///   bits 10..9  MODE  0 burst (only BCR bits 15..0 used), 1 slice (BCR blocks,
///                     arbitrated), 2 linked list, 3 chain (uses TADR)
///   bit 11      unknown, used by iLink DMA
///   bits 18..16 CDWS  chopping DMA window size (1 << N words)
///   bits 22..20 CCWS  chopping CPU window size (1 << N cycles)
///   bit 24      START 1 = start / busy, 0 = stopped / complete
///   bit 28      FORCE start without waiting for DREQ
///   bit 29      PAUSE in forced-burst mode, pauses while set
namespace chcr {
inline constexpr u32 DIR = 1u << 0;
inline constexpr u32 DIR_TO_RAM = 0;
inline constexpr u32 DIR_FROM_RAM = 1u << 0;
inline constexpr u32 STEP = 1u << 1;
inline constexpr u32 CHOP = 1u << 8;       ///< in chain mode: transfer tag payload (ps2sdk DMAC_CHCR_08)
inline constexpr unsigned MODE_SHIFT = 9;
inline constexpr u32 MODE_MASK = 3u << MODE_SHIFT;
inline constexpr u32 MODE_BURST = 0u << MODE_SHIFT;
inline constexpr u32 MODE_SLICE = 1u << MODE_SHIFT;
inline constexpr u32 MODE_LINKED_LIST = 2u << MODE_SHIFT;
inline constexpr u32 MODE_CHAIN = 3u << MODE_SHIFT;
inline constexpr u32 ILINK_UNK11 = 1u << 11;
inline constexpr unsigned CDWS_SHIFT = 16;
inline constexpr u32 CDWS_MASK = 7u << CDWS_SHIFT;
inline constexpr unsigned CCWS_SHIFT = 20;
inline constexpr u32 CCWS_MASK = 7u << CCWS_SHIFT;
inline constexpr u32 START = 1u << 24;
inline constexpr u32 FORCE = 1u << 28;
inline constexpr u32 PAUSE = 1u << 29;
}  // namespace chcr
constexpr u32 chcr_mode(u32 v) { return (v & chcr::MODE_MASK) >> chcr::MODE_SHIFT; }

/// Chain-mode tag (2 words, read from TADR; TADR advances by 8 or 16 bytes).
///   word 0: bits 23..0 ADDR  RAM address of the data
///           bit 30     IRQ   raise the DICR2 tag interrupt when this tag completes
///           bit 31     END   end of transfer, raise the completion interrupt
///   word 1: bits 23..0 SIZE  words to transfer
///   words 2..3: transferred BEFORE the data when CHCR.8 is set (SIF0 uses
///           this to send an EE DMAtag).
/// Only SIF0, SIF1 and SPU2 core 0 can use chain mode.
namespace tag {
inline constexpr u32 ADDR_MASK = 0x00FFFFFF;
inline constexpr u32 IRQ = 1u << 30;
inline constexpr u32 END = 1u << 31;
inline constexpr u32 SIZE_MASK = 0x00FFFFFF;   ///< in word 1
inline constexpr u32 SIZE_BYTES = 8;
inline constexpr u32 SIZE_BYTES_WITH_PAYLOAD = 16;
}  // namespace tag

/// DPCR (channels 0..6) / DPCR2 (channels 7..12): 4 bits per channel.
///   bits 2..0 of each nibble: priority, 0 = highest, 7 = lowest (ties: higher channel number wins)
///   bit 3 of each nibble:     enable
///   DPCR  nibble 7 (bits 31..28): 'C' CPU priority (bit 31 has no effect)
///   DPCR2 nibble 6 (bits 27..24): 'U' USB DMA; nibble 7 unknown
///   Reset value: DPCR = 0x07777777 (PS2), 0x07654321 (PSX).
inline constexpr u32 DPCR = 0x1F8010F0;
inline constexpr u32 DPCR2 = 0x1F801570;
inline constexpr u32 DPCR_RESET_PS2 = 0x07777777;
inline constexpr u32 DPCR_RESET_PSX = 0x07654321;
/// Nibble shift of channel ch in DPCR (ch 0..6) or DPCR2 (ch 7..12).
constexpr unsigned dpcr_shift(unsigned ch) { return 4u * (ch < 7 ? ch : ch - 7); }
constexpr u32 dpcr_enable_bit(unsigned ch) { return 8u << dpcr_shift(ch); }
constexpr bool uses_dpcr2(unsigned ch) { return ch >= 7; }

/// DICR (channels 0..6).
///   bits 6..0   SLICE_IRQ  per channel: 0 = interrupt on whole-transfer completion only,
///                          1 = also per slice / linked-list block (ignored if masked)
///   bit 15      BUS_ERROR  transfer touched an address outside RAM; forces bit 31
///   bits 22..16 MASK       channel 0..6 interrupt enable
///   bit 23      MASTER_EN  master channel interrupt enable
///   bits 30..24 FLAG       channel 0..6 interrupt flags, write 1 to clear.
///                          A flag is only raised when its MASK bit is set (INTRMAN relies on this)
///   bit 31      MASTER     master flag; when set, INTC line 3 (DMA) is raised.
///                          MASTER = BUS_ERROR | (MASTER_EN && (DICR.FLAG || DICR2.FLAG))
inline constexpr u32 DICR = 0x1F8010F4;
/// DICR2 (channels 7..12).
///   bits 12..0  TAG_IRQ    interrupt on tag IRQ bit for channel n; only bits 4, 9, 10
///                          (SPU2 core 0, SIF0, SIF1) can be set. Independent of MASK.
///   bits 21..16 MASK       channel 7..12 interrupt enable
///   bits 29..24 FLAG       channel 7..12 interrupt flags (write 1 to clear; gated by DICR.23)
inline constexpr u32 DICR2 = 0x1F801574;
/// DMACEN: bit 0 = 1 all transfers enabled.
inline constexpr u32 DMACEN = 0x1F801578;
/// DMACINTEN: bit 0 = 0 disables all channel interrupts (master flag stays 0
/// except for bus errors); bit 1 = 1 suppresses INTC line 3 without touching
/// the master flag.
inline constexpr u32 DMACINTEN = 0x1F80157C;

namespace dicr {
inline constexpr u32 SLICE_IRQ_MASK = 0x7Fu;               ///< bits 6..0
inline constexpr u32 BUS_ERROR = 1u << 15;
inline constexpr unsigned MASK_SHIFT = 16;
inline constexpr u32 MASK_MASK = 0x7Fu << MASK_SHIFT;      ///< bits 22..16
inline constexpr u32 MASTER_ENABLE = 1u << 23;
inline constexpr unsigned FLAG_SHIFT = 24;
inline constexpr u32 FLAG_MASK = 0x7Fu << FLAG_SHIFT;      ///< bits 30..24, W1C
inline constexpr u32 MASTER_FLAG = 1u << 31;
constexpr u32 mask_bit(unsigned ch) { return 1u << (MASK_SHIFT + ch); }   ///< ch 0..6
constexpr u32 flag_bit(unsigned ch) { return 1u << (FLAG_SHIFT + ch); }   ///< ch 0..6
}  // namespace dicr
namespace dicr2 {
inline constexpr u32 TAG_IRQ_MASK = 0x1FFFu;               ///< bits 12..0
inline constexpr u32 TAG_IRQ_SETTABLE = (1u << 4) | (1u << 9) | (1u << 10);
inline constexpr unsigned MASK_SHIFT = 16;
inline constexpr u32 MASK_MASK = 0x3Fu << MASK_SHIFT;      ///< bits 21..16
inline constexpr unsigned FLAG_SHIFT = 24;
inline constexpr u32 FLAG_MASK = 0x3Fu << FLAG_SHIFT;      ///< bits 29..24, W1C
constexpr u32 mask_bit(unsigned ch) { return 1u << (MASK_SHIFT + (ch - 7)); }  ///< ch 7..12
constexpr u32 flag_bit(unsigned ch) { return 1u << (FLAG_SHIFT + (ch - 7)); }  ///< ch 7..12
constexpr u32 tag_irq_bit(unsigned ch) { return 1u << ch; }
}  // namespace dicr2
namespace dmacen {
inline constexpr u32 ENABLE = 1u << 0;
}
namespace dmacinten {
inline constexpr u32 CHANNEL_IRQ_ENABLE = 1u << 0;
inline constexpr u32 SUPPRESS_INTC = 1u << 1;
}
}  // namespace dma

// ---------------------------------------------------------------------------
// Timers 0..5                                                    [tek][wiki]
// ---------------------------------------------------------------------------
/// Timers 0..2 are 16-bit (0x1F801100 + N*0x10), 3..5 are 32-bit
/// (0x1F801480 + (N-3)*0x10). Each block: COUNT +0, MODE +4, TARGET +8.
namespace timer {
inline constexpr u32 BASE_16BIT = 0x1F801100;
inline constexpr u32 BASE_32BIT = 0x1F801480;
inline constexpr u32 STRIDE = 0x10;
inline constexpr u32 COUNT = 0x0;
inline constexpr u32 MODE = 0x4;
inline constexpr u32 TARGET = 0x8;
inline constexpr unsigned NUM_TIMERS = 6;
constexpr u32 base(unsigned n) { return n < 3 ? BASE_16BIT + n * STRIDE : BASE_32BIT + (n - 3) * STRIDE; }

inline constexpr u32 T0_COUNT = 0x1F801100;
inline constexpr u32 T0_MODE = 0x1F801104;
inline constexpr u32 T0_TARGET = 0x1F801108;
inline constexpr u32 T1_COUNT = 0x1F801110;
inline constexpr u32 T1_MODE = 0x1F801114;
inline constexpr u32 T1_TARGET = 0x1F801118;
inline constexpr u32 T2_COUNT = 0x1F801120;
inline constexpr u32 T2_MODE = 0x1F801124;
inline constexpr u32 T2_TARGET = 0x1F801128;
inline constexpr u32 T3_COUNT = 0x1F801480;
inline constexpr u32 T3_MODE = 0x1F801484;
inline constexpr u32 T3_TARGET = 0x1F801488;
inline constexpr u32 T4_COUNT = 0x1F801490;
inline constexpr u32 T4_MODE = 0x1F801494;
inline constexpr u32 T4_TARGET = 0x1F801498;
inline constexpr u32 T5_COUNT = 0x1F8014A0;
inline constexpr u32 T5_MODE = 0x1F8014A4;
inline constexpr u32 T5_TARGET = 0x1F8014A8;

/// Tn_MODE.
///   bit 0       GATE     gate enable
///   bits 2..1   GATM     gate mode (ps2tek gives no encoding; PSX semantics assumed. TODO(verify))
///   bit 3       ZRET     reset counter to 0 when the target interrupt fires
///   bit 4       CMPE     compare (target) interrupt enable
///   bit 5       OVFE     overflow interrupt enable
///   bit 6       REPEAT   repeat interrupts; if clear, bit 10 is cleared after one IRQ
///   bit 7       LEVL     toggle bit 10 on each IRQ when REPEAT is set (level mode)
///   bit 8       EXT      use external clock: T0 pixel clock (13.5 MHz), T1/T3 HBLANK, others sysclock
///   bit 9       PRE2     timer 2 prescaler (1/8)
///   bit 10      IRQEN    interrupt enable/armed (R); set to 1 by a MODE write
///   bit 11      CMPF     target reached (R); cleared by reading MODE
///   bit 12      OVFF     overflow occurred (R); cleared by reading MODE
///   bits 14..13 PRE45    timer 4/5 prescaler: 0 = 1/1, 1 = 1/8, 2 = 1/16, 3 = 1/256
/// Writing MODE resets COUNT to 0 and sets bit 10. A TARGET write sets bit 10
/// unless LEVL is set. A compare IRQ reaches I_STAT when bits 4 and 10 are set.
namespace mode {
inline constexpr u32 GATE = 1u << 0;
inline constexpr unsigned GATM_SHIFT = 1;
inline constexpr u32 GATM_MASK = 3u << GATM_SHIFT;
inline constexpr u32 ZRET = 1u << 3;
inline constexpr u32 CMPE = 1u << 4;
inline constexpr u32 OVFE = 1u << 5;
inline constexpr u32 REPEAT = 1u << 6;
inline constexpr u32 LEVL = 1u << 7;
inline constexpr u32 EXT = 1u << 8;
inline constexpr u32 PRE2 = 1u << 9;
inline constexpr u32 IRQEN = 1u << 10;
inline constexpr u32 CMPF = 1u << 11;
inline constexpr u32 OVFF = 1u << 12;
inline constexpr unsigned PRE45_SHIFT = 13;
inline constexpr u32 PRE45_MASK = 3u << PRE45_SHIFT;
inline constexpr u32 READ_CLEAR_FLAGS = CMPF | OVFF;
/// Prescaler divisors indexed by the PRE45 field value.
inline constexpr u32 PRESCALE_DIV[4] = {1, 8, 16, 256};
}  // namespace mode
}  // namespace timer

// ---------------------------------------------------------------------------
// CDVD                                                            [tek][wiki]
// ---------------------------------------------------------------------------
namespace cdvd {
inline constexpr u32 BASE = 0x1F402000;
/// Registers 0x1F402004..0x1F40201F (8-bit). [tek] documents 04..0B, 0F, 16..18;
/// [wiki] adds 09, 0C..0E, 13, 14, 38.
inline constexpr u32 N_COMMAND = 0x1F402004;        ///< R: current N command, W: send N command
inline constexpr u32 N_STATUS = 0x1F402005;         ///< R: N command status
inline constexpr u32 N_PARAM = 0x1F402005;          ///< W: push an N command parameter byte (before N_COMMAND)
inline constexpr u32 ERROR = 0x1F402006;            ///< R: non-zero = error (values unknown)
inline constexpr u32 BREAK = 0x1F402007;            ///< W: any value aborts the current N command
inline constexpr u32 I_STAT = 0x1F402008;           ///< R: IRQ reason, W: 1 clears
inline constexpr u32 MSF_MODE = 0x1F402009;         ///< [wiki] "MSF mode". TODO(verify)
inline constexpr u32 DRIVE_STATUS = 0x1F40200A;     ///< R
inline constexpr u32 STICKY_STATUS = 0x1F40200B;    ///< R: OR of all DRIVE_STATUS values since S 05h
inline constexpr u32 MINUTE = 0x1F40200C;           ///< [wiki] MSF position. TODO(verify)
inline constexpr u32 SECOND = 0x1F40200D;           ///< [wiki]
inline constexpr u32 FRAME = 0x1F40200E;            ///< [wiki]
inline constexpr u32 DISC_TYPE = 0x1F40200F;        ///< R
inline constexpr u32 SPINDLE_CTRL = 0x1F402013;     ///< [wiki] "Spindle control". TODO(verify)
inline constexpr u32 MECHACON_COMPAT = 0x1F402014;  ///< [wiki] "Mechacon compatibility commands (PS1 mode?)". TODO(verify)
inline constexpr u32 S_COMMAND = 0x1F402016;        ///< R: current S command, W: send S command
inline constexpr u32 S_STATUS = 0x1F402017;         ///< R
inline constexpr u32 S_PARAM = 0x1F402017;          ///< W: push an S command parameter byte (before S_COMMAND)
inline constexpr u32 S_RESULT = 0x1F402018;         ///< R: pop one result byte
inline constexpr u32 KEY_VALID = 0x1F402038;        ///< [wiki] "Cdvd key is valid". TODO(verify)

/// N_STATUS (0x1F402005 read).
///   bit 0 ERROR, bit 2 DEV9 connected, bit 4 TEST mode, bit 5 POWER_OFF_READY,
///   bit 6 DRIVE_READY, bit 7 BUSY (N command executing)
/// CDVDMAN waits for bit 6 set and bit 7 clear before sending a command.
namespace n_status {
inline constexpr u32 ERROR = 1u << 0;
inline constexpr u32 DEV9_CONNECTED = 1u << 2;
inline constexpr u32 TEST_MODE = 1u << 4;
inline constexpr u32 POWER_OFF_READY = 1u << 5;
inline constexpr u32 DRIVE_READY = 1u << 6;
inline constexpr u32 BUSY = 1u << 7;
}  // namespace n_status

/// CDVD I_STAT (0x1F402008): bit 0 DATA_READY (read completed?), bit 1
/// COMMAND_COMPLETE (N command done; all N commands raise this), bit 2
/// POWER_OFF pressed, bit 3 DISC_EJECTED, bit 4 BS_POWER_DET?.
/// Successful reads seem to raise bits 0 and 1 together.
namespace istat {
inline constexpr u32 DATA_READY = 1u << 0;
inline constexpr u32 COMMAND_COMPLETE = 1u << 1;
inline constexpr u32 POWER_OFF = 1u << 2;
inline constexpr u32 DISC_EJECTED = 1u << 3;
inline constexpr u32 BS_POWER_DET = 1u << 4;
}  // namespace istat

/// DRIVE_STATUS (0x1F40200A): bit 0 TRAY_OPEN, bit 1 SPINNING, bit 2 READING,
/// bit 3 PAUSED, bit 4 SEEKING, bit 5 ERROR.
namespace drive_status {
inline constexpr u32 TRAY_OPEN = 1u << 0;
inline constexpr u32 SPINNING = 1u << 1;
inline constexpr u32 READING = 1u << 2;
inline constexpr u32 PAUSED = 1u << 3;
inline constexpr u32 SEEKING = 1u << 4;
inline constexpr u32 ERROR = 1u << 5;
}  // namespace drive_status

/// DISC_TYPE (0x1F40200F) values.
namespace disc_type {
inline constexpr u32 NO_DISC = 0x00;
inline constexpr u32 DETECTING = 0x01;
inline constexpr u32 DETECTING_CD = 0x02;
inline constexpr u32 DETECTING_DVD = 0x03;
inline constexpr u32 DETECTING_DVD_DUAL = 0x04;
inline constexpr u32 UNKNOWN = 0x05;
inline constexpr u32 PSX_CD = 0x10;
inline constexpr u32 PSX_CDDA = 0x11;
inline constexpr u32 PS2_CD = 0x12;
inline constexpr u32 PS2_CDDA = 0x13;
inline constexpr u32 PS2_DVD = 0x14;
inline constexpr u32 CDDA = 0xFD;
inline constexpr u32 DVD_VIDEO = 0xFE;
inline constexpr u32 ILLEGAL = 0xFF;
}  // namespace disc_type

/// S_STATUS (0x1F402017 read): bit 6 NO_RESULT (0 = result data available,
/// 1 = none), bit 7 BUSY.
namespace s_status {
inline constexpr u32 NO_RESULT = 1u << 6;
inline constexpr u32 BUSY = 1u << 7;
}  // namespace s_status

/// N commands (written to 0x1F402004). Parameters are little-endian bytes
/// pushed via N_PARAM first. 00h..09h from [tek]; 0Bh..0Fh are the numbers
/// CDVDMAN in ps2sdk sends, purpose per the sending function name.
namespace ncmd {
inline constexpr u8 NOP = 0x00;
inline constexpr u8 NOP_SYNC = 0x01;
inline constexpr u8 STANDBY = 0x02;     ///< seek to sector 0, status PAUSED (spins up)
inline constexpr u8 STOP = 0x03;        ///< seek to sector 0, stop spinning (~166 ms)
inline constexpr u8 PAUSE = 0x04;
inline constexpr u8 SEEK = 0x05;        ///< params: bytes 3..0 sector
inline constexpr u8 READ_CD = 0x06;     ///< params: 3..0 sector, 7..4 count, 10 block size (1 = 2328, 2 = 2340, else 2048)
inline constexpr u8 READ_DVD = 0x08;    ///< params: 3..0 sector, 7..4 count; 2064-byte blocks
inline constexpr u8 GET_TOC = 0x09;     ///< 2064-byte block
inline constexpr u8 READ_KEY = 0x0B;    ///< TODO(verify): ps2sdk cdvdman.c sends 0Bh only from cdvdman_ncmd_sender_0B, which nothing calls; its purpose (and this name) is unsourced
inline constexpr u8 UNIQUE_KEY = 0x0C;  ///< ps2sdk cdvdman.c sends 0Ch from sceCdDoesUniqueKeyExist, sceCdDeobfuscateUsingUniqueKey and sceCdReadKey (cdvdman_ncmd_sender_0C)
inline constexpr u8 DISK_READY = 0x0E;  ///< ps2sdk cdvdman.c cdvdman_readfull sends 0Eh instead of 07h when its flag is set (sceCdReadFull, mechacon >= 2.08); the name is historical
inline constexpr u8 SPINDLE_CTRL = 0x0F;///< ps2sdk cdvdman.c sceCdChgSpdlCtrl sends 0Fh
/// READ_CD block size parameter values (param byte 10).
inline constexpr u8 READ_CD_BLOCK_2328 = 1;
inline constexpr u8 READ_CD_BLOCK_2340 = 2;
inline constexpr u32 READ_CD_BLOCK_DEFAULT_BYTES = 2048;
inline constexpr u32 READ_DVD_BLOCK_BYTES = 2064;
/// ReadDvd 2064-byte block layout: byte 0 = volume number + 0x20,
/// bytes 3..1 = (sector - volume start + 0x30000) big-endian, bytes 11..4 zero,
/// bytes 2059..12 = 2048 bytes of sector data, bytes 2063..2060 zero.
inline constexpr u32 READ_DVD_DATA_OFFSET = 12;
inline constexpr u32 READ_DVD_SECTOR_BIAS = 0x30000;
}  // namespace ncmd

/// S commands (written to 0x1F402016). [tek] documents 03h:00h, 05h, 08h,
/// 09h, 15h, 40h, 41h, 43h. The remaining names are from [wiki] CDVD_Commands
/// (MechaCon S-command table); parameter/result layouts for those are not
/// documented there. Every [wiki] number is also the one ps2sdk cdvdman.c
/// sends (set_prev_command) from the function named after it: 06h
/// sceCdTrayReq, 0Ah/0Bh sceCdReadNVM/WriteNVM, 0Ch sceCdSetHDMode, 0Fh
/// sceCdPowerOff, 12h/13h sceCdRI/WI, 14h sceCdCtrlADout, 16h
/// sceCdAutoAdjustCtrl, 17h/18h sceCdRM/WM, 19h sceCdForbidRead, 1Ah
/// sceCdBootCertify, 1Bh sceCdCancelPOffRdy, 1Ch sceCdBlueLEDCtl, 24h
/// sceCdRcBypassCtl, 36h sceCdReadRegionParams, 42h write_config_process;
/// 03h subcommands 44h/45h sceCdWriteConsoleID/ReadConsoleID, FDh
/// cdvdman_get_renewal_date. DSP_VERSION alone has no ps2sdk sender.
namespace scmd {
inline constexpr u8 SUBCOMMAND = 0x03;        ///< [tek] prefix byte; param 0 selects the subcommand
inline constexpr u8 UPDATE_STICKY_FLAGS = 0x05;  ///< [tek] copies DRIVE_STATUS into STICKY_STATUS; result 0 = ok, 1 = busy ([wiki]: cdvdman_mediactl)
inline constexpr u8 TRAY_REQ = 0x06;          ///< [wiki] sceCdTrayReq
inline constexpr u8 READ_RTC = 0x08;          ///< [tek] result: 0, sec, min, hour, 0, day, month, year (BCD)
inline constexpr u8 WRITE_RTC = 0x09;         ///< [tek] params: same layout as READ_RTC
inline constexpr u8 READ_NVM = 0x0A;          ///< [wiki]
inline constexpr u8 WRITE_NVM = 0x0B;         ///< [wiki]
inline constexpr u8 SET_HD_MODE = 0x0C;       ///< [wiki]
inline constexpr u8 POWER_OFF = 0x0F;         ///< [wiki]
inline constexpr u8 READ_ILINK_ID = 0x12;     ///< [wiki] sceCdRI
inline constexpr u8 WRITE_ILINK_ID = 0x13;    ///< [wiki] sceCdWI
inline constexpr u8 CTRL_AD_OUT = 0x14;       ///< [wiki]
inline constexpr u8 FORBID_DVDP = 0x15;       ///< [tek] "ForbidDVD": blocks DVD access; result byte 5 observed
inline constexpr u8 AUTO_ADJUST_CTRL = 0x16;  ///< [wiki]
inline constexpr u8 READ_MODEL_NAME = 0x17;   ///< [wiki] sceCdRM
inline constexpr u8 WRITE_MODEL_NAME = 0x18;  ///< [wiki] sceCdWM
inline constexpr u8 FORBID_READ = 0x19;       ///< [wiki]
inline constexpr u8 BOOT_CERTIFY = 0x1A;      ///< [wiki]
inline constexpr u8 CANCEL_POWER_OFF_READY = 0x1B;  ///< [wiki]
inline constexpr u8 BLUE_LED_CTL = 0x1C;      ///< [wiki]
inline constexpr u8 RC_BYPASS_CTL = 0x24;     ///< [wiki]
inline constexpr u8 READ_REGION_PARAMS = 0x36;  ///< [wiki] sceCdReadRegionParams (5.06.mexico+)
inline constexpr u8 OPEN_CONFIG = 0x40;       ///< [tek]
inline constexpr u8 READ_CONFIG = 0x41;       ///< [tek] result: four 32-bit words
inline constexpr u8 WRITE_CONFIG = 0x42;      ///< [wiki]
inline constexpr u8 CLOSE_CONFIG = 0x43;      ///< [tek]
/// 03h subcommands (S command 03h, param byte 0).
namespace sub {
inline constexpr u8 MECHACON_VERSION = 0x00;  ///< [tek] result bytes 3..0 = version (meaning unknown)
inline constexpr u8 DSP_VERSION = 0x01;       ///< [wiki] TODO(verify): no ps2sdk sender
inline constexpr u8 WRITE_CONSOLE_ID = 0x44;  ///< [wiki]
inline constexpr u8 READ_CONSOLE_ID = 0x45;   ///< [wiki]
inline constexpr u8 GET_RENEWAL_DATE = 0xFD;  ///< [wiki]
}  // namespace sub
}  // namespace scmd
}  // namespace cdvd

// ---------------------------------------------------------------------------
// SIO2 (controllers, memory cards, multitap, infrared)             [tek][sdk]
// ---------------------------------------------------------------------------
namespace sio2 {
inline constexpr u32 BASE = 0x1F808200;
/// SEND3: 16 x 32-bit command descriptors (one per queued command).
///   bits 1..0    PORT       port number
///   bits 16..8   TX_SIZE    "fake" command length (ps2tek: not used by SIO2)
///   bits 26..18  RX_SIZE    real command length incl. the peripheral byte
/// ps2sdk sio2regs.h names the same word TR_CTRL: bit 2 PAUSE, bits 5..4
/// TX/RX DMA mode, bit 6 NORMAL, bit 7 SPECIAL, bits 16..8 TX_DATA_SZ,
/// bits 26..18 RX_DATA_SZ, bit 30 BAUD_DIV select, bit 31 WAIT_ACK_FOREVER.
inline constexpr u32 SEND3 = 0x1F808200;
inline constexpr u32 SEND3_COUNT = 16;
/// SEND1/SEND2: 4 ports x (CTRL1 at +0, CTRL2 at +4), 0x1F808240..0x1F80825F.
/// Address bit 2 clear = SEND1 (port ctrl 1), set = SEND2 (port ctrl 2).
/// ps2sdk PCTRL0: bits 7..0 ATT_LOW_PER, bits 15..8 ATT_MIN_HIGH_PER,
/// bits 23..16 BAUD0_DIV, bits 31..24 BAUD1_DIV.
/// ps2sdk PCTRL1: bits 15..0 ACK_TIMEOUT_PER, bits 23..16 INTER_BYTE_PER,
/// bit 24 unknown, bit 25 IF_MODE_SPI_DIFF.
inline constexpr u32 SEND1 = 0x1F808240;
inline constexpr u32 SEND2 = 0x1F808244;
inline constexpr u32 PORT_CTRL_STRIDE = 8;
inline constexpr u32 NUM_PORTS = 4;
constexpr u32 send1(unsigned port) { return SEND1 + port * PORT_CTRL_STRIDE; }
constexpr u32 send2(unsigned port) { return SEND2 + port * PORT_CTRL_STRIDE; }
/// FIFOIN (8-bit write): command bytes; SIO2in DMA (ch 11) also writes here.
inline constexpr u32 FIFO_IN = 0x1F808260;
/// FIFOOUT (8-bit read): reply bytes; SIO2out DMA (ch 12) reads here.
inline constexpr u32 FIFO_OUT = 0x1F808264;
/// CTRL. bit 0 START transfer (raises the SIO2 IRQ on completion), bits 3..2
/// RESET (state / FIFOs). SIO2MAN writes 0x3BC on reset, then CTRL|0x0C
/// before a transfer and CTRL|0x01 to start it.
/// ps2sdk: bit 1 RESUME_PAUSED, bit 4 USE_ACK_WAIT_TIMEOUT, bit 5
/// NO_MISSING_ACK_ERR, bit 7 usually 1, bit 8 ERROR_INTR_EN, bit 9
/// TR_COMP_INTR_EN, bit 30 PS1_MODE_EN, bit 31 SLAVE_MODE_EN.
inline constexpr u32 CTRL = 0x1F808268;
/// RECV1 (R): connection status. (RECV1 & 0xF000) == 0x1000 after a memcard
/// command = card present; (RECV1 & 0x2000) == 0 after a pad command = pad
/// present. Observed: 0x1D100 disconnected, 0x1100 connected.
/// ps2sdk STAT: bit 4/5 NEED_DMA_DATA_TX/RX, bits 11..8 next queue slot,
/// bit 12 TR_IDLE, bit 13/14 FIFO under/overflow, bit 15 ACK_MISSING,
/// bits 31..16 per-slot error flags.
inline constexpr u32 RECV1 = 0x1F80826C;
/// RECV2 (R): read by PADMAN, "always 0xF?". ps2sdk CONN_STAT: bits 3..0
/// CDC0..3, bits 7..4 SAS0..3.
inline constexpr u32 RECV2 = 0x1F808270;
/// RECV3 (R): unknown. ps2sdk FIFO status: bits 8..0 TX size, bit 10 TX
/// overflow, bit 11 TX underflow, bits 24..16 RX size, bit 26/27 RX over/underflow.
inline constexpr u32 RECV3 = 0x1F808274;
inline constexpr u32 TX_FIFO_PTR = 0x1F808278;   ///< [sdk] TX FIFO pointers (unknown layout)
inline constexpr u32 RX_FIFO_PTR = 0x1F80827C;   ///< [sdk] RX FIFO pointers (unknown layout)
/// ISTAT: SIO2MAN's handler reads it and writes the value back (write 1
/// clears). ps2sdk: bit 0 TR_COMP transfer complete, bit 1 TR_ERR any error.
inline constexpr u32 ISTAT = 0x1F808280;

inline constexpr u32 CTRL_RESET_VALUE = 0x3BC;
namespace ctrl {
inline constexpr u32 START = 1u << 0;
inline constexpr u32 RESUME = 1u << 1;
inline constexpr u32 RESET_STATE = 1u << 2;
inline constexpr u32 RESET_FIFOS = 1u << 3;
inline constexpr u32 RESET = RESET_STATE | RESET_FIFOS;   ///< the 0x0C SIO2MAN writes
inline constexpr u32 USE_ACK_WAIT_TIMEOUT = 1u << 4;
inline constexpr u32 NO_MISSING_ACK_ERR = 1u << 5;
inline constexpr u32 ERROR_INTR_EN = 1u << 8;
inline constexpr u32 TR_COMP_INTR_EN = 1u << 9;
inline constexpr u32 PS1_MODE_EN = 1u << 30;
inline constexpr u32 SLAVE_MODE_EN = 1u << 31;
}  // namespace ctrl
namespace send3 {
inline constexpr unsigned PORT_SHIFT = 0;
inline constexpr u32 PORT_MASK = 3u << PORT_SHIFT;
inline constexpr u32 PAUSE = 1u << 2;
inline constexpr u32 TX_DMA = 1u << 4;
inline constexpr u32 RX_DMA = 1u << 5;
inline constexpr u32 NORMAL_TR = 1u << 6;
inline constexpr u32 SPECIAL_TR = 1u << 7;
inline constexpr unsigned TX_SIZE_SHIFT = 8;
inline constexpr u32 TX_SIZE_MASK = 0x1FFu << TX_SIZE_SHIFT;
inline constexpr unsigned RX_SIZE_SHIFT = 18;
inline constexpr u32 RX_SIZE_MASK = 0x1FFu << RX_SIZE_SHIFT;
inline constexpr u32 BAUD_DIV_SEL = 1u << 30;
inline constexpr u32 WAIT_ACK_FOREVER = 1u << 31;
constexpr u32 port(u32 v) { return v & 3u; }
constexpr u32 tx_size(u32 v) { return (v >> TX_SIZE_SHIFT) & 0x1FFu; }
constexpr u32 rx_size(u32 v) { return (v >> RX_SIZE_SHIFT) & 0x1FFu; }
}  // namespace send3
namespace recv1 {
inline constexpr u32 MEMCARD_PRESENT_MASK = 0xF000;
inline constexpr u32 MEMCARD_PRESENT_VALUE = 0x1000;
inline constexpr u32 PAD_ABSENT_BIT = 0x2000;
inline constexpr u32 VALUE_CONNECTED = 0x1100;
inline constexpr u32 VALUE_DISCONNECTED = 0x1D100;
/// ps2sdk padman (padData.c readSio2OutBuffer) treats bit 13 or bit
/// (16 + queue index) as "no answer" for that queued command; mcman checks
/// (RECV1 & 0xF000) == 0x1000 after every card transfer.
constexpr u32 slot_error(unsigned index) { return 0x10000u << index; }
/// Set with the per-slot error bits when any command went unanswered (the
/// 0xC000 of the observed 0x1D100). Sony's ds2o 2.02 (Kingdom Hearts disc,
/// .text+0x12E8) treats a transfer as failed iff `(stat6c >> 14) & 3`,
/// stat6c being RECV1 as sio2man's sio2_transfer2 returns it, so either bit
/// alone is enough. TODO(verify): which of bits 14/15 hardware sets for a
/// missing ACK (ds2o cannot tell); bit 13 must stay clear or padman drops
/// the other port's reply of the same transfer.
inline constexpr u32 ERROR_BITS = 0xC000;
}  // namespace recv1
/// RECV2 value: ps2tek "always 0xF?". ps2sdk padman reads bits 4/5 (SAS0/1)
/// as the per-port "stat70bit" that selects its alternate port timing; 0 here.
inline constexpr u32 RECV2_VALUE = 0xF;
namespace istat {
inline constexpr u32 TR_COMP = 1u << 0;
inline constexpr u32 TR_ERR = 1u << 1;
}  // namespace istat

/// Peripheral (first) byte of every SIO2 command.
namespace device {
inline constexpr u8 CONTROLLER = 0x01;
inline constexpr u8 MULTITAP = 0x21;
inline constexpr u8 INFRARED = 0x61;
inline constexpr u8 MEMORY_CARD = 0x81;
}  // namespace device

/// DualShock / DualShock 2 command bytes (byte 1 of the packet; byte 0 is
/// 0x01, byte 2 is 0x00). Reply header: FF, mode byte (42h/43h) or F3, 5A.
namespace pad {
inline constexpr u8 HEADER_DEVICE = 0x01;
inline constexpr u8 HEADER_PAD = 0x00;
inline constexpr u8 REPLY_FF = 0xFF;
inline constexpr u8 REPLY_ACK = 0x5A;
inline constexpr u8 REPLY_CONFIG_MODE = 0xF3;

/// Config-mode commands are 9-byte packets (ps2sdk padman sio2Cmds.c
/// "Config" table: 01 cmd 00 + 6 argument bytes); padman accepts a reply
/// only when byte 1 is F3.
/// 40h: ps2sdk sio2CmdSetSetVrefParam: byte 3 index, byte 4 value (02h from
/// every Sony driver seen); Sony's ds2o requires reply byte 8 = 5Ah.
inline constexpr u8 CMD_SET_VREF_PARAM = 0x40;
/// 41h: config mode only. nocash psx-spx: reports the enabled input
/// capabilities, response mode dependent (no bytes given); ps2sdk padman and
/// ds2o take bytes 3..6 as the mask only when byte 8 is 5Ah.
inline constexpr u8 CMD_QUERY_MASKED_MODE = 0x41;
inline constexpr u8 CMD_READ_DATA = 0x42;          ///< poll buttons / sticks / pressures
inline constexpr u8 CMD_CONFIG_MODE = 0x43;        ///< byte 3: 1 = enter, 0 = exit
/// Set main mode (ps2sdk padman sio2Cmds.c ConfigSetMainMode: 01 44 00 mode
/// lock 00 00 00 00): byte 3 = 0 digital / 1 analog, byte 4 = lock (libpad
/// PAD_MMODE_LOCK = 3 locks the analog button). Config mode only.
inline constexpr u8 CMD_SET_MAIN_MODE = 0x44;
inline constexpr u8 MAIN_MODE_LOCK = 3;
inline constexpr u8 CMD_QUERY_MODEL = 0x45;        ///< reply: model, 02, analog, 02, 01, 00
inline constexpr u8 CMD_QUERY_ACT = 0x46;          ///< index 0: 00 00 01 02 00 0A; index 1: 00 00 01 01 01 14
inline constexpr u8 CMD_QUERY_COMB = 0x47;         ///< reply: 00 00 02 00 01 00
inline constexpr u8 CMD_QUERY_MODE = 0x4C;         ///< index 0 -> 4, index 1 -> 7 in byte 6
inline constexpr u8 CMD_VIBRATION_TOGGLE = 0x4D;   ///< 6 bytes configure rumble; reset value FFh each
/// Set button info / pressure mask. ps2sdk padman SetButtonInfo sends its
/// 4 buttonInfo bytes in bytes 3..6. TODO(verify): the pad switching to
/// mode 79h once a non-zero mask is set is assumed, not documented.
inline constexpr u8 CMD_SET_BUTTON_INFO = 0x4F;

/// Mode byte (byte 1 of the reply to 42h/43h): high nibble = mode
/// (4 digital, 7 analog, F config), low nibble = 16-bit words after the header.
inline constexpr u8 MODE_MOUSE = 0x12;
inline constexpr u8 MODE_NEGCON = 0x23;
inline constexpr u8 MODE_DIGITAL = 0x41;
inline constexpr u8 MODE_ANALOG = 0x73;
inline constexpr u8 MODE_DUALSHOCK2 = 0x79;   ///< analog + pressure
inline constexpr u8 MODE_CONFIG = 0xF3;
constexpr u32 mode_words(u8 mode) { return mode & 0xFu; }

inline constexpr u8 MODEL_DUALSHOCK = 0x01;    ///< QUERY_MODEL reply byte 3
inline constexpr u8 MODEL_DUALSHOCK2 = 0x03;

/// READ_DATA reply after the 3-byte header: buttons lo, buttons hi (0 =
/// pressed), then RX, RY, LX, LY (00 up/left, 80 centre, FF down/right), then
/// 12 pressure bytes in the order: right, left, up, down, triangle, circle,
/// cross, square, L1, R1, L2, R2.
/// Axis order per psx-spx "Controllers - Analog" (halfword 2 RightJoyX,
/// RightJoyY; halfword 3 LeftJoyX, LeftJoyY). ps2tek's own listing differs
/// (right y, right x, left y, "right x" again).
inline constexpr u32 REPLY_LEN_DIGITAL = 5;    ///< header 3 + 2 button bytes
inline constexpr u32 REPLY_LEN_ANALOG = 9;
inline constexpr u32 REPLY_LEN_DS2 = 21;
inline constexpr u32 PRESSURE_BYTES = 12;

/// Button bits in the 16-bit button word (0 = pressed, 1 = released).
namespace button {
inline constexpr u16 SELECT = 1u << 0;
inline constexpr u16 L3 = 1u << 1;
inline constexpr u16 R3 = 1u << 2;
inline constexpr u16 START = 1u << 3;
inline constexpr u16 UP = 1u << 4;
inline constexpr u16 RIGHT = 1u << 5;
inline constexpr u16 DOWN = 1u << 6;
inline constexpr u16 LEFT = 1u << 7;
inline constexpr u16 L2 = 1u << 8;
inline constexpr u16 R2 = 1u << 9;
inline constexpr u16 L1 = 1u << 10;
inline constexpr u16 R1 = 1u << 11;
inline constexpr u16 TRIANGLE = 1u << 12;
inline constexpr u16 CIRCLE = 1u << 13;
inline constexpr u16 CROSS = 1u << 14;
inline constexpr u16 SQUARE = 1u << 15;
}  // namespace button
}  // namespace pad
}  // namespace sio2

// ---------------------------------------------------------------------------
// SPU2                                                            [tek][sdk]
// ---------------------------------------------------------------------------
/// Two cores, 0x400 bytes apart at 0x1F900000 / 0x1F900400; all registers are
/// 16-bit. 32-bit quantities (addresses, voice bitmasks) are HI/LO halfword
/// pairs, HI at the lower address. ps2tek's map gives the block layout;
/// per-register offsets are from ps2sdk spu2_mmio_hwport.h / spu2regs.h.
/// CORE_ATTR's bits are ps2sdk libsd-common.h "SD_CORE_ATTR Macros" (bit 0
/// EX_INPUT is marked "Not sure" there) and STATX bit 10 its
/// SD_IO_IN_PROCESS; the ADSR1/2 and VOLL/VOLR layouts are in no allowed PS2
/// source (psx-spx gives the PS1 SPU's). TODO(verify).
namespace spu2 {
inline constexpr u32 BASE = 0x1F900000;
inline constexpr u32 CORE0_BASE = 0x1F900000;
inline constexpr u32 CORE1_BASE = 0x1F900400;
inline constexpr u32 CORE_STRIDE = 0x400;
inline constexpr unsigned NUM_CORES = 2;
inline constexpr unsigned NUM_VOICES = 24;
constexpr u32 core_base(unsigned core) { return BASE + core * CORE_STRIDE; }

/// Voice parameter block: 24 voices x 16 bytes at core + 0x000.
namespace voice {
inline constexpr u32 BLOCK_OFFSET = 0x000;
inline constexpr u32 STRIDE = 0x10;
inline constexpr u32 VOLL = 0x0;    ///< left volume
inline constexpr u32 VOLR = 0x2;    ///< right volume
inline constexpr u32 PITCH = 0x4;
inline constexpr u32 ADSR1 = 0x6;
inline constexpr u32 ADSR2 = 0x8;
inline constexpr u32 ENVX = 0xA;    ///< current envelope (R)
inline constexpr u32 VOLXL = 0xC;   ///< current left volume (R)
inline constexpr u32 VOLXR = 0xE;   ///< current right volume (R)
constexpr u32 reg(unsigned core, unsigned v, u32 r) { return core_base(core) + BLOCK_OFFSET + v * STRIDE + r; }
/// Voice address block: 24 voices x 12 bytes at core + 0x1C0.
inline constexpr u32 ADDR_BLOCK_OFFSET = 0x1C0;
inline constexpr u32 ADDR_STRIDE = 0xC;
inline constexpr u32 SSA_HI = 0x0;   ///< start address (HI/LO)
inline constexpr u32 SSA_LO = 0x2;
inline constexpr u32 LSAX_HI = 0x4;  ///< loop start address
inline constexpr u32 LSAX_LO = 0x6;
inline constexpr u32 NAX_HI = 0x8;   ///< next address (R)
inline constexpr u32 NAX_LO = 0xA;
constexpr u32 addr_reg(unsigned core, unsigned v, u32 r) {
    return core_base(core) + ADDR_BLOCK_OFFSET + v * ADDR_STRIDE + r;
}
}  // namespace voice

/// Core registers, offsets from the core base. 24-bit voice masks (PMON, NON,
/// VMIX*, KON, KOFF, ENDX): the "_HI" register (lower address) holds voices
/// 0..15 and "_LO" (address + 2) holds voices 16..23 in bits 7..0 - ps2sdk
/// freesd.c ("HIgh is voices 0-15, LOw is 16-23"; InitVoices writes KON_HI
/// 0xFFFF, KON_LO 0xFF) and libspu2 s_sk.c (0x1A0 = bits 15..0 of the voice
/// mask). Addresses (TSA, IRQA, SSA, LSAX, NAX, ESA) are SPU RAM *halfword*
/// addresses, HI = bits 19..16, LO = bits 15..0 (freesd writes TSA_LO =
/// 0x5000 >> 1 for byte 0x5000; libspu2 _spu_FsetRXX: HI = byte >> 17, LO =
/// byte >> 1). EEA holds only the upper bits: end = (EEA << 16) | 0xFFFF
/// halfwords (freesd GetEEA). The reverb offsets (FB_SRC_A..MIX_DEST_B1) are
/// halfword offsets from the work-area pointer (freesd SetEffectRegister:
/// PSX 8-byte units << 2).
namespace core {
inline constexpr u32 PMON_HI = 0x180;    ///< pitch modulation on
inline constexpr u32 PMON_LO = 0x182;
inline constexpr u32 NON_HI = 0x184;     ///< noise on
inline constexpr u32 NON_LO = 0x186;
inline constexpr u32 VMIXL_HI = 0x188;   ///< voice -> dry left
inline constexpr u32 VMIXL_LO = 0x18A;
inline constexpr u32 VMIXEL_HI = 0x18C;  ///< voice -> effect left
inline constexpr u32 VMIXEL_LO = 0x18E;
inline constexpr u32 VMIXR_HI = 0x190;   ///< voice -> dry right
inline constexpr u32 VMIXR_LO = 0x192;
inline constexpr u32 VMIXER_HI = 0x194;  ///< voice -> effect right
inline constexpr u32 VMIXER_LO = 0x196;
inline constexpr u32 MMIX = 0x198;       ///< master mix enables
inline constexpr u32 ATTR = 0x19A;       ///< core attributes (ps2tek "Core attributes")
inline constexpr u32 IRQA_HI = 0x19C;    ///< IRQ address (ps2tek "Interrupt address H/L")
inline constexpr u32 IRQA_LO = 0x19E;
inline constexpr u32 KON_HI = 0x1A0;     ///< key on. CONTRADICTION: ps2tek/psdevwiki list "Key ON" at 0x190 and "Key OFF" at 0x194, ps2sdk (both headers) puts VMIXR/VMIXER there and KON/KOFF at 0x1A0/0x1A4; the ps2sdk layout is used because it is what the IOP sound drivers actually write. TODO(verify)
inline constexpr u32 KON_LO = 0x1A2;
inline constexpr u32 KOFF_HI = 0x1A4;    ///< key off
inline constexpr u32 KOFF_LO = 0x1A6;
inline constexpr u32 TSA_HI = 0x1A8;     ///< transfer start address (ps2tek "DMA transfer address H/L")
inline constexpr u32 TSA_LO = 0x1AA;
inline constexpr u32 DATA = 0x1AC;       ///< transfer FIFO (ps2tek "Internal transfer FIFO")
inline constexpr u32 UNK_1AE = 0x1AE;
inline constexpr u32 ADMAS = 0x1B0;      ///< AutoDMA status/control (ps2tek SPU_ADMA_CTRL)
inline constexpr u32 ESA_HI = 0x2E0;     ///< effect (reverb) start address
inline constexpr u32 ESA_LO = 0x2E2;
inline constexpr u32 REVERB_FIRST = 0x2E4;   ///< reverb work-area registers 0x2E4..0x33B (HI/LO pairs)
inline constexpr u32 EEA = 0x33C;        ///< effect end address (upper bits only)
inline constexpr u32 ENDX_HI = 0x340;    ///< voice reached end flag (ps2tek "ENDX 0/1")
inline constexpr u32 ENDX_LO = 0x342;
inline constexpr u32 STATX = 0x344;      ///< status (ps2tek "Status register")
constexpr u32 reg(unsigned c, u32 r) { return core_base(c) + r; }
}  // namespace core

/// Reverb work-area address registers (HI/LO pairs, offsets from core base),
/// names per ps2sdk spu2regs.h SD_R_*.
namespace reverb {
inline constexpr u32 FB_SRC_A = 0x2E4;
inline constexpr u32 FB_SRC_B = 0x2E8;
inline constexpr u32 IIR_DEST_A0 = 0x2EC;
inline constexpr u32 IIR_DEST_A1 = 0x2F0;
inline constexpr u32 ACC_SRC_A0 = 0x2F4;
inline constexpr u32 ACC_SRC_A1 = 0x2F8;
inline constexpr u32 ACC_SRC_B0 = 0x2FC;
inline constexpr u32 ACC_SRC_B1 = 0x300;
inline constexpr u32 IIR_SRC_A0 = 0x304;
inline constexpr u32 IIR_SRC_A1 = 0x308;
inline constexpr u32 IIR_DEST_B0 = 0x30C;
inline constexpr u32 IIR_DEST_B1 = 0x310;
inline constexpr u32 ACC_SRC_C0 = 0x314;
inline constexpr u32 ACC_SRC_C1 = 0x318;
inline constexpr u32 ACC_SRC_D0 = 0x31C;
inline constexpr u32 ACC_SRC_D1 = 0x320;
inline constexpr u32 IIR_SRC_B1 = 0x324;
inline constexpr u32 IIR_SRC_B0 = 0x328;
inline constexpr u32 MIX_DEST_A0 = 0x32C;
inline constexpr u32 MIX_DEST_A1 = 0x330;
inline constexpr u32 MIX_DEST_B0 = 0x334;
inline constexpr u32 MIX_DEST_B1 = 0x338;
}  // namespace reverb

/// Per-core volume block: core 0 at 0x1F900760, core 1 at 0x1F900788
/// (40 bytes apart), halfwords. ps2tek lists 0x760..0x76B; the rest is [sdk].
namespace vol {
inline constexpr u32 CORE0_BASE = 0x1F900760;
inline constexpr u32 CORE_STRIDE = 0x28;
constexpr u32 base(unsigned core) { return CORE0_BASE + core * CORE_STRIDE; }
inline constexpr u32 MVOLL = 0x00;    ///< master volume left
inline constexpr u32 MVOLR = 0x02;
inline constexpr u32 EVOLL = 0x04;    ///< effect volume left
inline constexpr u32 EVOLR = 0x06;
inline constexpr u32 AVOLL = 0x08;    ///< external input volume left (ps2tek: "Core1 External Input Volume")
inline constexpr u32 AVOLR = 0x0A;
inline constexpr u32 BVOLL = 0x0C;    ///< sound-data-input volume left
inline constexpr u32 BVOLR = 0x0E;
inline constexpr u32 MVOLXL = 0x10;   ///< current master volume left (R)
inline constexpr u32 MVOLXR = 0x12;
inline constexpr u32 IIR_ALPHA = 0x14;   ///< reverb coefficients 0x14..0x22
inline constexpr u32 ACC_COEF_A = 0x16;
inline constexpr u32 ACC_COEF_B = 0x18;
inline constexpr u32 ACC_COEF_C = 0x1A;
inline constexpr u32 ACC_COEF_D = 0x1C;
inline constexpr u32 IIR_COEF = 0x1E;
inline constexpr u32 FB_ALPHA = 0x20;
inline constexpr u32 FB_X = 0x22;
inline constexpr u32 IN_COEF_L = 0x24;
inline constexpr u32 IN_COEF_R = 0x26;
}  // namespace vol

/// S/PDIF block (halfwords), [sdk].
namespace spdif {
inline constexpr u32 OUT = 0x1F9007C0;
inline constexpr u32 IRQINFO = 0x1F9007C2;   ///< which core raised the SPU2 IRQ
inline constexpr u32 MODE = 0x1F9007C6;
inline constexpr u32 MEDIA = 0x1F9007C8;
inline constexpr u32 PROTECT = 0x1F9007CC;
}  // namespace spdif

/// ADMAS (core + 0x1B0), ps2tek "SPU_ADMA_CTRL":
///   bit 0  core 0: start ADMA write / busy (no effect on core 1)
///   bit 1  core 1: start ADMA write / busy
///   bit 2  start ADMA read on this core (unknown behaviour)
/// ADMA streams signed 16-bit stereo PCM into MEMIN (SPU2 RAM, halfword
/// addresses like every other SPU2 address):
///   core 0: L0 2000h-20FFh, L1 2100h-21FFh, R0 2200h-22FFh, R1 2300h-23FFh
///   core 1: L0 2400h-24FFh, L1 2500h-25FFh, R0 2600h-26FFh, R1 2700h-27FFh
/// A full block is 1024 bytes: 512 bytes (256 samples) left then 512 bytes
/// right, double-buffered; one block lasts 256 samples at 48 kHz.
namespace adma {
inline constexpr u32 START_CORE0 = 1u << 0;
inline constexpr u32 START_CORE1 = 1u << 1;
inline constexpr u32 READ = 1u << 2;
inline constexpr u32 MEMIN_CORE0 = 0x2000;   ///< halfword address in SPU2 RAM
inline constexpr u32 MEMIN_CORE1 = 0x2400;
inline constexpr u32 MEMIN_RIGHT = 0x200;    ///< right buffers, halfwords after the left ones
inline constexpr u32 HALF_SAMPLES = 0x100;   ///< one buffer of one channel (256 samples, 0x200 bytes)
inline constexpr u32 BLOCK_BYTES = 1024;
constexpr u32 memin(unsigned core) { return core == 0 ? MEMIN_CORE0 : MEMIN_CORE1; }
}  // namespace adma

/// Output capture areas below MEMIN (halfword addresses 0000h-1FFFh are
/// reserved; the PS1 SPU's are four 200h-sample rings at 0000h-07FFh,
/// psx-spx "SPU Memory layout"). Each core gets eight 200h-halfword areas
/// (core 0 at 0000h, core 1 at 1000h); the mixer writes its output L/R into
/// areas 4 and 5 at (sample counter & 1FFh), two samples at a time (the even
/// one is held and written with the odd one).
/// TODO(verify) all three guesses: which area holds which signal, the area
/// size and the pair write. GTA Vice City's SAMPMAN2 (getsyncoffset) polls
/// core 1 area 4 (byte 3000h) for a noise voice panned left, and detects the
/// ring wrap by a change of its first 32-bit word; with one-halfword writes
/// that word changes twice per wrap whenever the IOP polls faster than a
/// sample, and the calibration never passes.
/// Areas 2 and 3 hold voice 1 and voice 3, one halfword a sample, as on
/// the PS1 (psx-spx: CD L/R, voice 1, voice 3; a write there is an IRQA
/// access). TODO(verify) on a PS2: Max Payne 2's RenderWare audio driver
/// (RWA.IRX) sets core 0 IRQA to byte 800h, then A00h, alternately, and
/// wakes its transfer threads from that "clock access IRQ".
namespace capture {
inline constexpr u32 CORE_STRIDE = 0x1000;
inline constexpr u32 VOICE1 = 0x400;
inline constexpr u32 VOICE3 = 0x600;
inline constexpr u32 OUT_L = 0x800;
inline constexpr u32 OUT_R = 0xA00;
inline constexpr u32 RING = 0x200;  ///< samples per area
}  // namespace capture

/// MMIX (core + 0x198) bits. Which pair of bits feeds which source is from
/// the drivers: libspu2 AutoDMA sets 0xC0 when it starts sound-data input and
/// clears 0xF0 on stop; freesd sets core 1 = 0xFFC (external input = core
/// 0's output on) and core 0 = 0xFF0. Bit order within a pair (odd = left)
/// is TODO(verify).
namespace mmix {
inline constexpr u32 EXT_WET_R = 1u << 0;   ///< external input (core 1: core 0 output) -> effect
inline constexpr u32 EXT_WET_L = 1u << 1;
inline constexpr u32 EXT_DRY_R = 1u << 2;   ///< external input -> dry output
inline constexpr u32 EXT_DRY_L = 1u << 3;
inline constexpr u32 IN_WET_R = 1u << 4;    ///< sound data input (MEMIN/ADMA) -> effect
inline constexpr u32 IN_WET_L = 1u << 5;
inline constexpr u32 IN_DRY_R = 1u << 6;    ///< sound data input -> dry output
inline constexpr u32 IN_DRY_L = 1u << 7;
inline constexpr u32 VOICE_WET_R = 1u << 8; ///< voices (VMIXEL/R) -> effect
inline constexpr u32 VOICE_WET_L = 1u << 9;
inline constexpr u32 VOICE_DRY_R = 1u << 10; ///< voices (VMIXL/R) -> dry output
inline constexpr u32 VOICE_DRY_L = 1u << 11;
}  // namespace mmix

/// ATTR (core + 0x19A) bits, ps2sdk libsd-common.h SD_* names.
namespace attr {
inline constexpr u32 EX_INPUT = 1u << 0;
inline constexpr u32 DMA_MASK = 3u << 4;     ///< 1 = PIO, 2 = DMA write, 3 = DMA read
inline constexpr u32 IRQ_ENABLE = 1u << 6;
inline constexpr u32 EFFECTS = 1u << 7;
inline constexpr unsigned NOISE_SHIFT = 8;   ///< bits 13..8 noise clock
inline constexpr u32 NOISE_MASK = 0x3Fu << NOISE_SHIFT;
inline constexpr u32 MUTE = 1u << 14;
inline constexpr u32 SPU2_ON = 1u << 15;
}  // namespace attr

/// IOP DMA channels feeding the cores: core 0 = channel 4 (0x1F8010C0),
/// core 1 = channel 7 (0x1F801500); 1088 bytes apart. ps2sdk marks CHCR bit 9
/// "continuous stream" and bit 24 START for these transfers.
inline constexpr u32 DMA_CORE0_BASE = 0x1F8010C0;
inline constexpr u32 DMA_CORE1_BASE = 0x1F801500;
inline constexpr u32 DMA_STRIDE = 0x440;
constexpr u32 dma_base(unsigned core) { return DMA_CORE0_BASE + core * DMA_STRIDE; }
}  // namespace spu2

// ---------------------------------------------------------------------------
// USB (OHCI host controller)                                    [tek][ohci]
// ---------------------------------------------------------------------------
/// ps2tek only gives the base address (0x1F801600) and NDP=2; the register
/// layout is the generic OHCI 1.0a operational register block (Open Host
/// Controller Interface spec, a public USB-IF/Compaq/Microsoft/National
/// Semiconductor standard, not any emulator's code) - every USB host
/// controller with an OHCI core exposes this same 32-bit register file.
/// Lane I stubs it register-honest: HcRevision fixed, HCR self-clears,
/// two root-hub ports permanently "not connected", everything else plain
/// store/readback (STUB-counted once).
namespace usb {
inline constexpr u32 BASE = 0x1F801600;
inline constexpr u32 SIZE = 0x100;  ///< operational registers through HcRhPortStatus[2]
namespace ohci {
inline constexpr u32 HC_REVISION = 0x00;
inline constexpr u32 HC_CONTROL = 0x04;
inline constexpr u32 HC_COMMAND_STATUS = 0x08;
inline constexpr u32 HC_INTERRUPT_STATUS = 0x0C;
inline constexpr u32 HC_INTERRUPT_ENABLE = 0x10;
inline constexpr u32 HC_INTERRUPT_DISABLE = 0x14;
inline constexpr u32 HC_HCCA = 0x18;
inline constexpr u32 HC_PERIOD_CURRENT_ED = 0x1C;
inline constexpr u32 HC_CONTROL_HEAD_ED = 0x20;
inline constexpr u32 HC_CONTROL_CURRENT_ED = 0x24;
inline constexpr u32 HC_BULK_HEAD_ED = 0x28;
inline constexpr u32 HC_BULK_CURRENT_ED = 0x2C;
inline constexpr u32 HC_DONE_HEAD = 0x30;
inline constexpr u32 HC_FM_INTERVAL = 0x34;
inline constexpr u32 HC_FM_REMAINING = 0x38;
inline constexpr u32 HC_FM_NUMBER = 0x3C;
inline constexpr u32 HC_PERIODIC_START = 0x40;
inline constexpr u32 HC_LS_THRESHOLD = 0x44;
inline constexpr u32 HC_RH_DESCRIPTOR_A = 0x48;
inline constexpr u32 HC_RH_DESCRIPTOR_B = 0x4C;
inline constexpr u32 HC_RH_STATUS = 0x50;
inline constexpr u32 HC_RH_PORT_STATUS1 = 0x54;
inline constexpr u32 HC_RH_PORT_STATUS2 = 0x58;

inline constexpr u32 REVISION_1_0 = 0x10;
/// HcCommandStatus bit 0: HostControllerReset, self-clears once the (instant,
/// in emulation) reset completes.
inline constexpr u32 COMMAND_STATUS_HCR = 1u << 0;
/// HcRhDescriptorA bits 7..0: NDP (number of downstream ports). ps2tek: 2.
inline constexpr u32 RH_DESCRIPTOR_A_NDP = 2u;
/// HcRhPortStatus: bit 0 CCS (CurrentConnectStatus) stays 0 - nothing
/// plugged in - so every other change/status bit derived from it is also 0.
}  // namespace ohci
}  // namespace usb

// ---------------------------------------------------------------------------
// SIF (IOP side)                                                       [tek]
// ---------------------------------------------------------------------------
/// Same registers as EE 0x1000F2xx, at 0x1D0000xx. See ee_regs.h sif:: for
/// the semantics.
namespace sif {
inline constexpr u32 BASE = 0x1D000000;
inline constexpr u32 MSCOM = 0x1D000000;   ///< EE -> IOP mailbox (read-only here)
inline constexpr u32 SMCOM = 0x1D000010;   ///< IOP -> EE mailbox (IOP writes)
inline constexpr u32 MSFLG = 0x1D000020;   ///< EE -> IOP flags; IOP clears bits by writing them
inline constexpr u32 SMFLG = 0x1D000030;   ///< IOP -> EE flags; IOP sets bits
inline constexpr u32 CTRL = 0x1D000040;    ///< bit 8 reads 0 on the IOP (1 on the EE). TODO(verify)
inline constexpr u32 BD6 = 0x1D000060;     ///< unknown. TODO(verify)
inline constexpr u32 FLAG_SIF_INIT = 0x10000;
inline constexpr u32 FLAG_SIFCMD_INIT = 0x20000;
inline constexpr u32 FLAG_IOP_BOOTED = 0x40000;
}  // namespace sif

// ---------------------------------------------------------------------------
// Console output hook                                                  [tek]
// ---------------------------------------------------------------------------
/// The IOP kernel's Kprintf has no MMIO port; ps2tek hooks the ROM routine by
/// PC. At these PCs $a1 (gpr 5) is the string pointer and $a2 (gpr 6) the
/// length, and the pointer is masked with 0x1FFFFF. These addresses are for
/// the retail ROM the document was written against; an HLE kernel prints
/// directly instead. TODO(verify) per ROM version.
namespace console {
inline constexpr u32 KPRINTF_PC[3] = {0x12C48, 0x1420C, 0x1430C};
inline constexpr unsigned STRING_GPR = 5;
inline constexpr unsigned LENGTH_GPR = 6;
}  // namespace console

// ---------------------------------------------------------------------------
// Emulator-only debug ports (not hardware)                             [emu]
// ---------------------------------------------------------------------------
/// IOP twin of ee::debug::EXIT_PORT: a 32-bit store stops the machine with
/// that exit code. Unused address inside the IOP scratchpad page's unmapped
/// tail (real SPR is only 1 KB). Used from M3 on.
namespace debug {
inline constexpr u32 EXIT_PORT = 0x1F80FFF0;
}  // namespace debug

}  // namespace ps2::iop
