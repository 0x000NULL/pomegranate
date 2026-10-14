// IPU (lane I): registers, FIFOs, bit reader, every command's bitstream
// consumption (M5) and its output data (M6: dequantisation, IDCT, colour
// conversion, PACK/VQ - the arithmetic lives in ipu_decode.cpp).
//
// Sources: ps2tek "Image Processing Unit (IPU)"; ITU-T H.262 | ISO/IEC
// 13818-2 (2000) 6.2.5-6.2.6, 7.2 (intra DC predictors and their reset
// points, escape coding, table selection), annex B (every VLC table below
// was compared entry by entry with the 2000 edition); ps2sdk ee/mpeg
// (libmpeg_core.c / libmpeg.c / libmpeg_op.s) for how real software drives
// the IPU. No emulator source was read.
//
// Output layouts (ps2sdk libmpeg):
//   * BDEC: 384 s16 = 48 quadwords in the RAW8 macroblock layout widened to
//     16 bits: Y 16x16 raster, then Cb 8x8, then Cr 8x8 (_MPEG_put_block_fr
//     clamps and packs it 1:1 into a _MPEGMacroBlock8). With DT = 1 (field
//     DCT; libmpeg passes dct_type there and still uses the frame put for
//     intra blocks) luma blocks 0/1 fill the even rows and 2/3 the odd rows,
//     so the output is always in frame order. Intra samples are the IDCT
//     output (the DC predictor carries the +128 offset); non-intra samples
//     are the residual libmpeg adds to its prediction.
//   * IDEC / CSC: 16x16 raster of RGBA32 (1 KB per macroblock, libmpeg's
//     RGBA32_BLOCK_SIZE) or RGB16. CSC input = RAW8 (384 bytes = 24 qw).
//   * VDEC macroblock_address_increment: escape returns 0x23 and MPEG-1
//     stuffing 0x22 (libmpeg _MPEG_GetMBAI adds 0x21 for 0x23 and skips
//     0x22).
//
// Choices none of the sources document (all TODO(verify)):
//   * Bit order: the bitstream is the FIFO's bytes in address order, each
//     byte MSB first (MPEG byte order); IPU_BP.BP counts bits from the start
//     of the first internal-buffer quadword. The internal buffer (FP, <= 2
//     quadwords) refills eagerly from the input FIFO, even with no command.
//   * FDEC: skips FB bits, returns the next 32 bits in IPU_CMD and does NOT
//     advance past them (the next command's FB skips the field).
//   * VDEC: skips FB bits, decodes one code of table TBL (MBT picks I/P/B/D
//     by CTRL.PCT; PCT 0 or > 4 = ECD) and advances past it. Result =
//     (code length << 16) | (value & 0xFFFF): MBAI 1..33 (escape/stuffing
//     above); MBT = flags quant 0x10, forward 0x08, backward
//     0x04, pattern 0x02, intra 0x01; motion code -16..16 and DMV -1..1
//     sign-extended to 16 bits. When the next 23 bits are all zero (a start
//     code follows) VDEC sets SCD, returns 0 and consumes nothing. No code
//     matching = ECD, result 0, nothing consumed.
//   * BDEC: after FB, MBI=1 decodes 6 intra blocks (CBP 0x3F); MBI=0 first
//     decodes coded_block_pattern (table B.9) itself (no VDEC table exists
//     for it) and writes CTRL.CBP; then the coded blocks: intra = DC size +
//     differential + AC codes (B.15 when CTRL.IVF and not MP1, else B.14),
//     non-intra = B.14 with the "1s" first-coefficient rule; escape = 6-bit
//     run + 12-bit level (MPEG-2) or 8/16-bit level (MPEG-1, CTRL.MP1).
//     Output: 6 x 64 RAW16 samples = 48 quadwords per macroblock, always.
//     SCD is set afterwards if the next 23 bits are zero (and available).
//     QSC (option bits 16-20) is the quantiser_scale_code; DCR resets the
//     three DC predictors before the macroblock; nothing else resets them
//     (libmpeg sets DCR at slice starts, after skipped macroblocks and after
//     non-intra macroblocks - H.262 7.2.1's reset points).
//   * Dequantisation uses the SETIQ intra matrix for intra macroblocks and
//     the non-intra one otherwise (both sent in zigzag order, H.262 7.3.1),
//     quantiser_scale per CTRL.QST (linear when MP1), intra_dc_mult per
//     CTRL.IDP (8 when MP1), scan per CTRL.AS (zigzag when MP1).
//   * IDEC resets the DC predictors at its start (a slice) and whenever
//     macroblock_address_increment > 1 or an escape occurs; its QSC option
//     is the slice's quantiser_scale_code until a macroblock carries one.
//     Pixels are the IDCT output clamped to 0..255, converted with
//     ycbcr_to_rgb; SGN subtracts 128 from R, G and B (8-bit wrap) after the
//     alpha thresholds; DTE dithers RGB16.
//   * PACK: RGB32 -> RGB16 (DTE dither, A bit = alpha != 0) or INDX4 via the
//     SETVQ CLUT (16 little-endian RGB16 entries), pixel 2i in the low
//     nibble of byte i.
//   * IDEC: after FB, repeats { macroblock_type (I table: quant flag), 5-bit
//     quantiser_scale_code if quant, 1-bit dct_type if option DTD, 6 intra
//     blocks, output RGB32 64 qw / RGB16 32 qw (OFM); then, unless the next
//     23 bits are zero (a start code: SCD, the command ends),
//     macroblock_address_increment (escapes looped) }. The host is assumed
//     to have consumed the slice header and the first macroblock's address
//     increment (C2): Kingdom Hearts' still images (header, CTRL word, then
//     the IPU stream; FDEC, then IDEC with FB 0 and QSC 1) start with
//     macroblock_type 01, quantiser_scale_code 00001 and the first block,
//     and the following macroblocks each start with increment 1. The bit
//     pointer is left where the macroblock data ended (no byte alignment).
//   * SETIQ: after FB, 64 bytes (8 bits each) into the intra (IQM 0) or
//     non-intra (IQM 1) matrix. SETVQ: 32 bytes (16 RGB16 entries, stored as
//     memory bytes). CSC: per macroblock 24 input quadwords (RAW8 384 bytes)
//     -> RGB32 64 / RGB16 32 output quadwords. PACK: 64 input quadwords
//     (RGB32) -> INDX4 8 / RGB16 32 output quadwords. MBC 0 = nothing to do.
//     These consume 128-bit units from the bit pointer.
//   * Output: a macroblock's output is queued as a whole; the command parses
//     the next macroblock only once it is all in the output FIFO, and BUSY
//     clears when the last output quadword entered the FIFO.
//   * Every command end raises INTC IPU (line 8). CTRL.RST resets the
//     registers, FIFOs and the command (the IQ/VQ tables and thresholds are
//     kept); it raises INTC IPU if a command was running (ps2tek). A command
//     written while BUSY aborts the running one (counted STUB).
//   * IPU_CMD reads the first 32 bits of the bitstream until the first
//     command after reset (ps2tek's quirk), afterwards the last FDEC/VDEC
//     result. IPU_TOP bit 63 = BUSY or fewer than 32 bits available.
//   * CTRL: IDP/AS/IVF/QST/MP1/PCT are writable; CBP/ECD/SCD read only.
//   * A malformed bitstream (no VLC matches, a run past coefficient 63) sets
//     ECD and ends the command; the current macroblock's output is still
//     produced (from what was parsed) so a waiting fromIPU transfer
//     completes. Counted under Cat::progress "ipu: bitstream error (ECD)".
#include "ipu/ipu.h"

#include <cstring>
#include <memory>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_dmac.h"
#include "ee/ee_intc.h"
#include "ee/ee_regs.h"
#include "ipu/ipu_decode.h"

namespace ps2::ipu {

namespace c = ::ps2::ee::ipu::ctrl;

// --- VLC tables -------------------------------------------------------------------
//
// Compared entry by entry with ITU-T H.262 (2000) annex B tables B.1-B.4 and
// B.9-B.15 (M6, lane I). Not in H.262 and still TODO(verify): the MPEG-1
// macroblock_stuffing code in kMbAddrInc and the D-picture kMbTypeD (both
// ISO/IEC 11172-2 only). The unit tests also check that each is a prefix
// code with the expected Kraft sum.
namespace vlc {
namespace {

constexpr int rl(int run, int level) { return run | (level << 8); }

constexpr Code kMbAddrInc[] = {
    {"1", 1},           {"011", 2},         {"010", 3},         {"0011", 4},        {"0010", 5},
    {"00011", 6},       {"00010", 7},       {"0000111", 8},     {"0000110", 9},     {"00001011", 10},
    {"00001010", 11},   {"00001001", 12},   {"00001000", 13},   {"00000111", 14},   {"00000110", 15},
    {"0000010111", 16}, {"0000010110", 17}, {"0000010101", 18}, {"0000010100", 19}, {"0000010011", 20},
    {"0000010010", 21}, {"00000100011", 22}, {"00000100010", 23}, {"00000100001", 24}, {"00000100000", 25},
    {"00000011111", 26}, {"00000011110", 27}, {"00000011101", 28}, {"00000011100", 29}, {"00000011011", 30},
    {"00000011010", 31}, {"00000011001", 32}, {"00000011000", 33}, {"00000001000", kEscape},
    {"00000001111", kStuffing},
};

constexpr Code kMbTypeI[] = {{"1", 0x01}, {"01", 0x11}};
constexpr Code kMbTypeP[] = {{"1", 0x0A},     {"01", 0x02},     {"001", 0x08},   {"00011", 0x01},
                             {"00010", 0x1A}, {"00001", 0x12}, {"000001", 0x11}};
constexpr Code kMbTypeB[] = {{"10", 0x0C},    {"11", 0x0E},     {"010", 0x04},    {"011", 0x06},
                             {"0010", 0x08},  {"0011", 0x0A},   {"00011", 0x01},  {"00010", 0x1E},
                             {"000011", 0x1A}, {"000010", 0x16}, {"000001", 0x11}};
constexpr Code kMbTypeD[] = {{"1", 0x01}};

constexpr Code kMotionCode[] = {
    {"1", 0},
    {"010", 1},          {"011", -1},
    {"0010", 2},         {"0011", -2},
    {"00010", 3},        {"00011", -3},
    {"0000110", 4},      {"0000111", -4},
    {"00001010", 5},     {"00001011", -5},
    {"00001000", 6},     {"00001001", -6},
    {"00000110", 7},     {"00000111", -7},
    {"0000010110", 8},   {"0000010111", -8},
    {"0000010100", 9},   {"0000010101", -9},
    {"0000010010", 10},  {"0000010011", -10},
    {"00000100010", 11}, {"00000100011", -11},
    {"00000100000", 12}, {"00000100001", -12},
    {"00000011110", 13}, {"00000011111", -13},
    {"00000011100", 14}, {"00000011101", -14},
    {"00000011010", 15}, {"00000011011", -15},
    {"00000011000", 16}, {"00000011001", -16},
};

constexpr Code kDmVector[] = {{"0", 0}, {"10", 1}, {"11", -1}};

constexpr Code kCbp[] = {
    {"111", 60},       {"1101", 4},       {"1100", 8},       {"1011", 16},      {"1010", 32},
    {"10011", 12},     {"10010", 48},     {"10001", 20},     {"10000", 40},     {"01111", 28},
    {"01110", 44},     {"01101", 52},     {"01100", 56},     {"01011", 1},      {"01010", 61},
    {"01001", 2},      {"01000", 62},     {"001111", 24},    {"001110", 36},    {"001101", 3},
    {"001100", 63},    {"0010111", 5},    {"0010110", 9},    {"0010101", 17},   {"0010100", 33},
    {"0010011", 6},    {"0010010", 10},   {"0010001", 18},   {"0010000", 34},   {"00011111", 7},
    {"00011110", 11},  {"00011101", 19},  {"00011100", 35},  {"00011011", 13},  {"00011010", 49},
    {"00011001", 21},  {"00011000", 41},  {"00010111", 14},  {"00010110", 50},  {"00010101", 22},
    {"00010100", 42},  {"00010011", 15},  {"00010010", 51},  {"00010001", 23},  {"00010000", 43},
    {"00001111", 25},  {"00001110", 37},  {"00001101", 26},  {"00001100", 38},  {"00001011", 29},
    {"00001010", 45},  {"00001001", 53},  {"00001000", 57},  {"00000111", 30},  {"00000110", 46},
    {"00000101", 54},  {"00000100", 58},  {"000000111", 31}, {"000000110", 47}, {"000000101", 55},
    {"000000100", 59}, {"000000011", 27}, {"000000010", 39}, {"000000001", 0},
};

constexpr Code kDcLum[] = {{"100", 0},      {"00", 1},        {"01", 2},         {"101", 3},
                           {"110", 4},      {"1110", 5},      {"11110", 6},      {"111110", 7},
                           {"1111110", 8},  {"11111110", 9},  {"111111110", 10}, {"111111111", 11}};
constexpr Code kDcChrom[] = {{"00", 0},        {"01", 1},        {"10", 2},          {"110", 3},
                             {"1110", 4},      {"11110", 5},     {"111110", 6},      {"1111110", 7},
                             {"11111110", 8},  {"111111110", 9}, {"1111111110", 10}, {"1111111111", 11}};

// B.14 (sign bit excluded). The first-coefficient "1s" rule is in the parser.
constexpr Code kDct0[] = {
    {"10", kEob},
    {"11", rl(0, 1)},
    {"011", rl(1, 1)},
    {"0100", rl(0, 2)},
    {"0101", rl(2, 1)},
    {"00101", rl(0, 3)},
    {"00111", rl(3, 1)},
    {"00110", rl(4, 1)},
    {"000110", rl(1, 2)},
    {"000111", rl(5, 1)},
    {"000101", rl(6, 1)},
    {"000100", rl(7, 1)},
    {"0000110", rl(0, 4)},
    {"0000100", rl(2, 2)},
    {"0000111", rl(8, 1)},
    {"0000101", rl(9, 1)},
    {"000001", kEscape},
    {"00100110", rl(0, 5)},
    {"00100001", rl(0, 6)},
    {"00100101", rl(1, 3)},
    {"00100100", rl(3, 2)},
    {"00100111", rl(10, 1)},
    {"00100011", rl(11, 1)},
    {"00100010", rl(12, 1)},
    {"00100000", rl(13, 1)},
    {"0000001010", rl(0, 7)},
    {"0000001100", rl(1, 4)},
    {"0000001011", rl(2, 3)},
    {"0000001111", rl(4, 2)},
    {"0000001001", rl(5, 2)},
    {"0000001110", rl(14, 1)},
    {"0000001101", rl(15, 1)},
    {"0000001000", rl(16, 1)},
    {"000000011101", rl(0, 8)},
    {"000000011000", rl(0, 9)},
    {"000000010011", rl(0, 10)},
    {"000000010000", rl(0, 11)},
    {"000000011011", rl(1, 5)},
    {"000000010100", rl(2, 4)},
    {"000000011100", rl(3, 3)},
    {"000000010010", rl(4, 3)},
    {"000000011110", rl(6, 2)},
    {"000000010101", rl(7, 2)},
    {"000000010001", rl(8, 2)},
    {"000000011111", rl(17, 1)},
    {"000000011010", rl(18, 1)},
    {"000000011001", rl(19, 1)},
    {"000000010111", rl(20, 1)},
    {"000000010110", rl(21, 1)},
    {"0000000011010", rl(0, 12)},
    {"0000000011001", rl(0, 13)},
    {"0000000011000", rl(0, 14)},
    {"0000000010111", rl(0, 15)},
    {"0000000010110", rl(1, 6)},
    {"0000000010101", rl(1, 7)},
    {"0000000010100", rl(2, 5)},
    {"0000000010011", rl(3, 4)},
    {"0000000010010", rl(5, 3)},
    {"0000000010001", rl(9, 2)},
    {"0000000010000", rl(10, 2)},
    {"0000000011111", rl(22, 1)},
    {"0000000011110", rl(23, 1)},
    {"0000000011101", rl(24, 1)},
    {"0000000011100", rl(25, 1)},
    {"0000000011011", rl(26, 1)},
    {"00000000011111", rl(0, 16)},
    {"00000000011110", rl(0, 17)},
    {"00000000011101", rl(0, 18)},
    {"00000000011100", rl(0, 19)},
    {"00000000011011", rl(0, 20)},
    {"00000000011010", rl(0, 21)},
    {"00000000011001", rl(0, 22)},
    {"00000000011000", rl(0, 23)},
    {"00000000010111", rl(0, 24)},
    {"00000000010110", rl(0, 25)},
    {"00000000010101", rl(0, 26)},
    {"00000000010100", rl(0, 27)},
    {"00000000010011", rl(0, 28)},
    {"00000000010010", rl(0, 29)},
    {"00000000010001", rl(0, 30)},
    {"00000000010000", rl(0, 31)},
    {"000000000011000", rl(0, 32)},
    {"000000000010111", rl(0, 33)},
    {"000000000010110", rl(0, 34)},
    {"000000000010101", rl(0, 35)},
    {"000000000010100", rl(0, 36)},
    {"000000000010011", rl(0, 37)},
    {"000000000010010", rl(0, 38)},
    {"000000000010001", rl(0, 39)},
    {"000000000010000", rl(0, 40)},
    {"000000000011111", rl(1, 8)},
    {"000000000011110", rl(1, 9)},
    {"000000000011101", rl(1, 10)},
    {"000000000011100", rl(1, 11)},
    {"000000000011011", rl(1, 12)},
    {"000000000011010", rl(1, 13)},
    {"000000000011001", rl(1, 14)},
    {"0000000000010011", rl(1, 15)},
    {"0000000000010010", rl(1, 16)},
    {"0000000000010001", rl(1, 17)},
    {"0000000000010000", rl(1, 18)},
    {"0000000000010100", rl(6, 3)},
    {"0000000000011010", rl(11, 2)},
    {"0000000000011001", rl(12, 2)},
    {"0000000000011000", rl(13, 2)},
    {"0000000000010111", rl(14, 2)},
    {"0000000000010110", rl(15, 2)},
    {"0000000000010101", rl(16, 2)},
    {"0000000000011111", rl(27, 1)},
    {"0000000000011110", rl(28, 1)},
    {"0000000000011101", rl(29, 1)},
    {"0000000000011100", rl(30, 1)},
    {"0000000000011011", rl(31, 1)},
};

// B.15 (sign bit excluded).
constexpr Code kDct1[] = {
    {"0110", kEob},
    {"10", rl(0, 1)},
    {"010", rl(1, 1)},
    {"110", rl(0, 2)},
    {"00101", rl(2, 1)},
    {"0111", rl(0, 3)},
    {"00111", rl(3, 1)},
    {"000110", rl(4, 1)},
    {"00110", rl(1, 2)},
    {"000111", rl(5, 1)},
    {"0000110", rl(6, 1)},
    {"0000100", rl(7, 1)},
    {"11100", rl(0, 4)},
    {"0000111", rl(2, 2)},
    {"0000101", rl(8, 1)},
    {"1111000", rl(9, 1)},
    {"000001", kEscape},
    {"11101", rl(0, 5)},
    {"000101", rl(0, 6)},
    {"1111001", rl(1, 3)},
    {"00100110", rl(3, 2)},
    {"1111010", rl(10, 1)},
    {"00100001", rl(11, 1)},
    {"00100101", rl(12, 1)},
    {"00100100", rl(13, 1)},
    {"000100", rl(0, 7)},
    {"00100111", rl(1, 4)},
    {"11111100", rl(2, 3)},
    {"11111101", rl(4, 2)},
    {"000000100", rl(5, 2)},
    {"000000101", rl(14, 1)},
    {"000000111", rl(15, 1)},
    {"0000001101", rl(16, 1)},
    {"1111011", rl(0, 8)},
    {"1111100", rl(0, 9)},
    {"00100011", rl(0, 10)},
    {"00100010", rl(0, 11)},
    {"00100000", rl(1, 5)},
    {"0000001100", rl(2, 4)},
    {"000000011100", rl(3, 3)},
    {"000000010010", rl(4, 3)},
    {"000000011110", rl(6, 2)},
    {"000000010101", rl(7, 2)},
    {"000000010001", rl(8, 2)},
    {"000000011111", rl(17, 1)},
    {"000000011010", rl(18, 1)},
    {"000000011001", rl(19, 1)},
    {"000000010111", rl(20, 1)},
    {"000000010110", rl(21, 1)},
    {"11111010", rl(0, 12)},
    {"11111011", rl(0, 13)},
    {"11111110", rl(0, 14)},
    {"11111111", rl(0, 15)},
    {"0000000010110", rl(1, 6)},
    {"0000000010101", rl(1, 7)},
    {"0000000010100", rl(2, 5)},
    {"0000000010011", rl(3, 4)},
    {"0000000010010", rl(5, 3)},
    {"0000000010001", rl(9, 2)},
    {"0000000010000", rl(10, 2)},
    {"0000000011111", rl(22, 1)},
    {"0000000011110", rl(23, 1)},
    {"0000000011101", rl(24, 1)},
    {"0000000011100", rl(25, 1)},
    {"0000000011011", rl(26, 1)},
    {"00000000011111", rl(0, 16)},
    {"00000000011110", rl(0, 17)},
    {"00000000011101", rl(0, 18)},
    {"00000000011100", rl(0, 19)},
    {"00000000011011", rl(0, 20)},
    {"00000000011010", rl(0, 21)},
    {"00000000011001", rl(0, 22)},
    {"00000000011000", rl(0, 23)},
    {"00000000010111", rl(0, 24)},
    {"00000000010110", rl(0, 25)},
    {"00000000010101", rl(0, 26)},
    {"00000000010100", rl(0, 27)},
    {"00000000010011", rl(0, 28)},
    {"00000000010010", rl(0, 29)},
    {"00000000010001", rl(0, 30)},
    {"00000000010000", rl(0, 31)},
    {"000000000011000", rl(0, 32)},
    {"000000000010111", rl(0, 33)},
    {"000000000010110", rl(0, 34)},
    {"000000000010101", rl(0, 35)},
    {"000000000010100", rl(0, 36)},
    {"000000000010011", rl(0, 37)},
    {"000000000010010", rl(0, 38)},
    {"000000000010001", rl(0, 39)},
    {"000000000010000", rl(0, 40)},
    {"000000000011111", rl(1, 8)},
    {"000000000011110", rl(1, 9)},
    {"000000000011101", rl(1, 10)},
    {"000000000011100", rl(1, 11)},
    {"000000000011011", rl(1, 12)},
    {"000000000011010", rl(1, 13)},
    {"000000000011001", rl(1, 14)},
    {"0000000000010011", rl(1, 15)},
    {"0000000000010010", rl(1, 16)},
    {"0000000000010001", rl(1, 17)},
    {"0000000000010000", rl(1, 18)},
    {"0000000000010100", rl(6, 3)},
    {"0000000000011010", rl(11, 2)},
    {"0000000000011001", rl(12, 2)},
    {"0000000000011000", rl(13, 2)},
    {"0000000000010111", rl(14, 2)},
    {"0000000000010110", rl(15, 2)},
    {"0000000000010101", rl(16, 2)},
    {"0000000000011111", rl(27, 1)},
    {"0000000000011110", rl(28, 1)},
    {"0000000000011101", rl(29, 1)},
    {"0000000000011100", rl(30, 1)},
    {"0000000000011011", rl(31, 1)},
};

/// 16-bit lookup: entry = (length << 16) | (u16)value, 0 = no code.
struct Lut {
    std::array<u32, 65536> e{};
    unsigned maxlen = 0;
};

struct Luts {
    std::array<Lut, static_cast<size_t>(Id::Count)> t;
    Luts() {
        for (size_t i = 0; i < t.size(); ++i) {
            Lut& l = t[i];
            for (const Code& cd : table(static_cast<Id>(i))) {
                u32 bits = 0;
                unsigned len = 0;
                for (const char* p = cd.bits; *p; ++p) {
                    if (*p != '0' && *p != '1') continue;
                    bits = (bits << 1) | static_cast<u32>(*p - '0');
                    ++len;
                }
                if (len == 0 || len > 16) continue;  // cannot happen for the tables above
                if (len > l.maxlen) l.maxlen = len;
                const u32 first = bits << (16 - len);
                const u32 n = 1u << (16 - len);
                const u32 entry = (static_cast<u32>(len) << 16) | static_cast<u16>(cd.value);
                for (u32 k = 0; k < n; ++k) l.e[first + k] = entry;
            }
        }
    }
};

const Lut& lut(Id id) {
    static const std::unique_ptr<Luts> luts = std::make_unique<Luts>();
    return luts->t[static_cast<size_t>(id)];
}

}  // namespace

std::span<const Code> table(Id id) {
    switch (id) {
        case Id::MbAddrInc: return kMbAddrInc;
        case Id::MbTypeI: return kMbTypeI;
        case Id::MbTypeP: return kMbTypeP;
        case Id::MbTypeB: return kMbTypeB;
        case Id::MbTypeD: return kMbTypeD;
        case Id::MotionCode: return kMotionCode;
        case Id::DmVector: return kDmVector;
        case Id::Cbp: return kCbp;
        case Id::DcLum: return kDcLum;
        case Id::DcChrom: return kDcChrom;
        case Id::Dct0: return kDct0;
        case Id::Dct1: return kDct1;
        case Id::Count: break;
    }
    return {};
}

}  // namespace vlc

// --- device -------------------------------------------------------------------------

namespace {

constexpr u32 kRegBlock = 0x10002000u;
constexpr u32 kFifoBlock = 0x10007000u;
constexpr u32 kWritableCtrl = c::IDP_MASK | c::AS | c::IVF | c::QST | c::MP1 | c::PCT_MASK;

/// Command phases (phase_).
enum : u32 { kSkip = 0, kMain, kCbp, kBlock, kMbAddr, kMbType, kQsc, kDct, kEnd };
constexpr u32 kNewBlock = 0xFFu;  ///< pos_ before a block's first element

constexpr u32 kBdecOutQw = 48;  ///< 6 blocks x 64 RAW16 samples

bool ofm16(u32 opt) { return ((opt >> 27) & 1u) != 0; }  // IDEC/CSC/PACK OFM
bool dte(u32 opt) { return ((opt >> 26) & 1u) != 0; }    // IDEC/CSC/PACK DTE

/// Colour component of block 0..5 (H.262 table 7-1, 4:2:0).
u32 cc_of(u32 block) { return block < 4 ? 0u : block - 3u; }

}  // namespace

Ipu::Ipu(ee::Intc& intc) : intc_(intc) {}

void Ipu::reset() {
    ctrl_ = 0;
    result_ = 0;
    busy_ = false;
    cmd_seen_ = false;
    in_ = {};
    in_head_ = in_n_ = 0;
    buf_ = {};
    fp_ = 0;
    bp_ = 0;
    out_ = {};
    out_head_ = out_n_ = 0;
    obuf_ = {};
    obuf_pos_ = obuf_n_ = 0;
    code_ = opt_ = phase_ = count_ = mbc_ = block_ = cbp_ = pos_ = 0;
    intra_ = first_ = dct_type_ = false;
    qsc_ = 0;
    coef_.fill(0);
    dc_pred_.fill(dec::dc_reset_value(0));  // TODO(verify): predictor state after reset
    stage_ = {};
    for (auto& m : iq_) m.fill(0);
    vq_.fill(0);
    th0_ = th1_ = 0;
    cmds_.fill(0);
    mbs_ = 0;
    in_run_ = false;
}

// --- bit reader -----------------------------------------------------------------------

u8 Ipu::byte_at(u32 index) const {
    const u32 q = index >> 4, b = index & 15u;
    if (q < fp_) return buf_[q].b[b];
    if (q < fp_ + in_n_) return in_[(in_head_ + (q - fp_)) % kFifoQw].b[b];
    return 0;
}

u32 Ipu::avail_bits() const {
    const u32 total = (fp_ + in_n_) * 128u;
    return total > bp_ ? total - bp_ : 0;
}

u32 Ipu::peek(unsigned n) const {
    if (n == 0) return 0;
    const u32 first = bp_ >> 3;
    u64 v = 0;
    for (u32 i = 0; i < 5; ++i) v = (v << 8) | byte_at(first + i);
    const unsigned shift = 40u - (bp_ & 7u) - n;
    return static_cast<u32>((v >> shift) & ((1ull << n) - 1u));
}

void Ipu::refill() {
    while (fp_ < 2 && in_n_ > 0) {
        buf_[fp_++] = in_[in_head_];
        in_head_ = (in_head_ + 1) % kFifoQw;
        --in_n_;
    }
}

void Ipu::consume(u32 n) {
    bp_ += n;
    while (bp_ >= 128 && fp_ > 0) {
        buf_[0] = buf_[1];
        --fp_;
        bp_ -= 128;
        refill();
    }
}

bool Ipu::next_is_start_code() const { return avail_bits() >= 23 && peek(23) == 0; }

Ipu::Step Ipu::vlc(vlc::Id t, int& value, unsigned& len, bool& err) const {
    const vlc::Lut& l = vlc::lut(t);
    const u32 a = avail_bits();
    const u32 e = l.e[peek(16)];
    err = false;
    if (e == 0) {
        if (a < l.maxlen) return Step::Wait;  // the zero padding may hide a longer code
        err = true;
        return Step::Done;
    }
    len = e >> 16;
    if (len > a) return Step::Wait;
    value = static_cast<s16>(static_cast<u16>(e & 0xFFFFu));
    return Step::Progress;
}

// --- commands ---------------------------------------------------------------------------

void Ipu::start(u32 cmd) {
    if (busy_) {
        STUB("ipu", "command written while BUSY: running command aborted");
        obuf_pos_ = obuf_n_ = 0;
    }
    code_ = cmd >> 28;
    opt_ = cmd & 0x0FFFFFFFu;
    ctrl_ &= ~(c::ECD | c::SCD);
    ++cmds_[code_];
    cmd_seen_ = true;
    phase_ = kSkip;
    count_ = mbc_ = block_ = 0;
    pos_ = kNewBlock;
    intra_ = first_ = false;
    busy_ = true;
    LOG(ipu, "cmd %x opt %07x (IFC %u FP %u BP %u)", code_, opt_, in_n_, fp_, bp_);
    switch (code_) {
        case code::BCLR:
            in_head_ = in_n_ = 0;
            fp_ = 0;
            bp_ = opt_ & 0x7Fu;
            finish();
            return;
        case code::SETTH:
            th0_ = opt_ & 0x1FFu;
            th1_ = (opt_ >> 16) & 0x1FFu;
            finish();
            return;
        case code::SETVQ: phase_ = kMain; break;
        case code::CSC:
        case code::PACK:
            mbc_ = opt_ & 0x7FFu;
            phase_ = mbc_ ? kMain : kEnd;
            break;
        case code::IDEC:
        case code::BDEC:
        case code::VDEC:
        case code::FDEC:
        case code::SETIQ: break;
        default:
            STUB("ipu", "undefined command code (10-15): ignored");
            finish();
            return;
    }
    run();
}

void Ipu::finish() {
    busy_ = false;
    LOG(ipu, "cmd %x done: result %08x CTRL %08x BP %u IFC %u FP %u", code_, result_, ctrl(), bp_, in_n_, fp_);
    intc_.raise(ee::intc::IPU);
}

void Ipu::error(const char* what) {
    LOG_ONCE(ipu, "ipu: bitstream error (first: %s, cmd %x)", what, code_);
    g_counters.bump(Cat::progress, fnv1a32("ipu: bitstream error (ECD)"), "ipu: bitstream error (ECD)");
    ctrl_ |= c::ECD;
    if ((code_ == code::BDEC || code_ == code::IDEC) && phase_ == kBlock) emit_macroblock();
    phase_ = kEnd;
}

void Ipu::flush_output() {
    while (obuf_pos_ < obuf_n_ && out_n_ < kFifoQw) {
        out_[(out_head_ + out_n_) % kFifoQw] = obuf_[obuf_pos_++];
        ++out_n_;
    }
    if (obuf_pos_ >= obuf_n_) obuf_pos_ = obuf_n_ = 0;
}

void Ipu::emit_macroblock() {
    const bool mp1 = (ctrl_ & c::MP1) != 0;
    // SETIQ matrices arrive in zigzag order (H.262 7.3.1): W[scan0[n]] = W'[n].
    std::array<u8, 64> w{};
    const auto& raw = iq_[intra_ ? 0 : 1];
    for (unsigned n = 0; n < 64; ++n) w[dec::kZigzag[n]] = raw[n];
    dec::QuantParams qp;
    qp.matrix = w.data();
    qp.quantiser_scale = dec::quantiser_scale(qsc_, !mp1 && (ctrl_ & c::QST) != 0);
    qp.intra_dc_precision = mp1 ? 0u : (ctrl_ & c::IDP_MASK) >> c::IDP_SHIFT;
    qp.intra = intra_;
    qp.mpeg1 = mp1;

    // Reconstructed samples in the RAW8 layout (Y 16x16, Cb 8x8, Cr 8x8).
    std::array<s16, 384> pix{};
    for (u32 b = 0; b < 6; ++b) {
        if (!(cbp_ & (0x20u >> b))) continue;  // not coded: all zero (H.262 7.5.1)
        dec::Block blk;
        std::memcpy(blk.data(), &coef_[b * 64], sizeof(blk));
        dec::dequantise(blk, qp);
        dec::idct(blk);
        for (u32 r = 0; r < 8; ++r) {
            s16* dst;
            if (b < 4) {
                const u32 row = dct_type_ ? (b >> 1) + 2 * r : (b >> 1) * 8 + r;
                dst = &pix[row * 16 + (b & 1u) * 8];
            } else {
                dst = &pix[256 + (b - 4) * 64 + r * 8];
            }
            std::memcpy(dst, &blk[r * 8], 8 * sizeof(s16));
        }
    }
    ++mbs_;

    if (code_ == code::BDEC) {
        std::memcpy(obuf_.data(), pix.data(), sizeof(pix));
        obuf_pos_ = 0;
        obuf_n_ = kBdecOutQw;
        return;
    }

    // IDEC: saturate to 8 bits (H.262 7.6.8), colour-convert.
    dec::Macroblock8 mb;
    for (u32 i = 0; i < 384; ++i) {
        const s16 v = pix[i];
        const u8 p = static_cast<u8>(v < 0 ? 0 : (v > 255 ? 255 : v));
        if (i < 256)
            mb.y[i] = p;
        else if (i < 320)
            mb.cb[i - 256] = p;
        else
            mb.cr[i - 320] = p;
    }
    std::array<u32, 256> rgba{};
    dec::csc_rgb32(mb, th0_, th1_, rgba.data());
    if ((opt_ >> 25) & 1u) {  // SGN: R, G, B minus 128, wrapping
        for (u32& p : rgba) p = (p & 0xFF000000u) | ((p ^ 0x00808080u) & 0x00FFFFFFu);
    }
    if (ofm16(opt_)) {
        std::array<u16, 256> o{};
        for (u32 i = 0; i < 256; ++i) o[i] = dec::rgb32_to_rgb16(rgba[i], dte(opt_), i & 15u, i >> 4);
        std::memcpy(obuf_.data(), o.data(), sizeof(o));
        obuf_n_ = 32;
    } else {
        std::memcpy(obuf_.data(), rgba.data(), sizeof(rgba));
        obuf_n_ = 64;
    }
    obuf_pos_ = 0;
}

void Ipu::emit_converted() {
    const bool ofm = ofm16(opt_);
    if (code_ == code::CSC) {
        dec::Macroblock8 mb;
        const u8* in = stage_[0].b;
        std::memcpy(mb.y.data(), in, 256);
        std::memcpy(mb.cb.data(), in + 256, 64);
        std::memcpy(mb.cr.data(), in + 320, 64);
        if (ofm) {
            std::array<u16, 256> o{};
            dec::csc_rgb16(mb, th0_, th1_, dte(opt_), o.data());
            std::memcpy(obuf_.data(), o.data(), sizeof(o));
            obuf_n_ = 32;
        } else {
            std::array<u32, 256> o{};
            dec::csc_rgb32(mb, th0_, th1_, o.data());
            std::memcpy(obuf_.data(), o.data(), sizeof(o));
            obuf_n_ = 64;
        }
    } else {  // PACK: 256 RGBA32 pixels in
        std::array<u32, 256> px{};
        std::memcpy(px.data(), stage_.data(), sizeof(px));
        if (ofm) {
            std::array<u16, 256> o{};
            for (u32 i = 0; i < 256; ++i) o[i] = dec::rgb32_to_rgb16(px[i], dte(opt_), i & 15u, i >> 4);
            std::memcpy(obuf_.data(), o.data(), sizeof(o));
            obuf_n_ = 32;
        } else {
            std::array<u16, 16> clut{};
            for (u32 i = 0; i < 16; ++i) clut[i] = static_cast<u16>(vq_[2 * i] | (vq_[2 * i + 1] << 8));
            std::array<u8, 128> o{};
            for (u32 i = 0; i < 256; ++i)
                o[i >> 1] = static_cast<u8>(o[i >> 1] | (dec::vq_index(px[i], clut.data()) << ((i & 1u) * 4)));
            std::memcpy(obuf_.data(), o.data(), sizeof(o));
            obuf_n_ = 8;
        }
    }
    obuf_pos_ = 0;
}

void Ipu::run() {
    if (in_run_) return;
    in_run_ = true;
    // Bounded: every Progress consumes bits or moves the state forward, and
    // the input side holds at most 10 quadwords.
    for (u32 guard = 0; guard < (1u << 20); ++guard) {
        flush_output();
        if (!busy_) break;
        const Step s = step();
        if (s == Step::Wait) break;
        if (s == Step::Done) finish();
    }
    in_run_ = false;
}

Ipu::Step Ipu::step() {
    if (obuf_n_ > 0) return Step::Wait;  // a macroblock's output must drain first
    if (phase_ == kEnd) {
        if ((code_ == code::BDEC) && next_is_start_code()) ctrl_ |= c::SCD;
        return Step::Done;
    }
    if (phase_ == kSkip) {
        const u32 fb = opt_ & 0x3Fu;
        if (avail_bits() < fb) return Step::Wait;
        consume(fb);
        switch (code_) {
            case code::BDEC:
                intra_ = ((opt_ >> 27) & 1u) != 0;
                qsc_ = (opt_ >> 16) & 0x1Fu;
                dct_type_ = ((opt_ >> 25) & 1u) != 0;
                if ((opt_ >> 26) & 1u) {  // DCR
                    const s32 r = dec::dc_reset_value((ctrl_ & c::MP1) ? 0u : (ctrl_ & c::IDP_MASK) >> c::IDP_SHIFT);
                    dc_pred_.fill(r);
                }
                coef_.fill(0);
                if (intra_) {
                    cbp_ = 0x3F;
                    ctrl_ = (ctrl_ & ~c::CBP_MASK) | (cbp_ << c::CBP_SHIFT);
                    block_ = 0;
                    pos_ = kNewBlock;
                    phase_ = kBlock;
                } else {
                    phase_ = kCbp;
                }
                break;
            case code::IDEC: {
                intra_ = true;
                qsc_ = (opt_ >> 16) & 0x1Fu;
                const s32 r = dec::dc_reset_value((ctrl_ & c::MP1) ? 0u : (ctrl_ & c::IDP_MASK) >> c::IDP_SHIFT);
                dc_pred_.fill(r);  // start of a slice
                phase_ = kMbType;  // C2: the first macroblock has no address increment (file comment)
                break;
            }
            default: phase_ = kMain; break;
        }
        return Step::Progress;
    }

    int value = 0;
    unsigned len = 0;
    bool err = false;
    switch (code_) {
        case code::FDEC:
            if (avail_bits() < 32) return Step::Wait;
            result_ = peek(32);
            return Step::Done;

        case code::VDEC: {
            if (next_is_start_code()) {
                ctrl_ |= c::SCD;
                result_ = 0;
                return Step::Done;
            }
            vlc::Id t = vlc::Id::MbAddrInc;
            switch ((opt_ >> 26) & 3u) {
                case 0: t = vlc::Id::MbAddrInc; break;
                case 1: {
                    const u32 pct = (ctrl_ & c::PCT_MASK) >> c::PCT_SHIFT;
                    if (pct == 1) t = vlc::Id::MbTypeI;
                    else if (pct == 2) t = vlc::Id::MbTypeP;
                    else if (pct == 3) t = vlc::Id::MbTypeB;
                    else if (pct == 4) t = vlc::Id::MbTypeD;
                    else {
                        result_ = 0;
                        error("VDEC macroblock_type with CTRL.PCT not 1-4");
                        return Step::Done;
                    }
                    break;
                }
                case 2: t = vlc::Id::MotionCode; break;
                default: t = vlc::Id::DmVector; break;
            }
            const Step s = vlc(t, value, len, err);
            if (s == Step::Wait) return s;
            if (err) {
                result_ = 0;
                error("VDEC: no code matches");
                return Step::Done;
            }
            consume(len);
            if (value == vlc::kEscape) value = 0x23;
            else if (value == vlc::kStuffing) value = 0x22;
            result_ = (static_cast<u32>(len) << 16) | static_cast<u16>(value);
            return Step::Done;
        }

        case code::SETIQ:
        case code::SETVQ: {
            const u32 n = code_ == code::SETIQ ? 64u : 32u;
            if (count_ >= n) return Step::Done;
            if (avail_bits() < 8) return Step::Wait;
            const u8 b = static_cast<u8>(peek(8));
            consume(8);
            if (code_ == code::SETIQ)
                iq_[(opt_ >> 27) & 1u][count_] = b;
            else
                vq_[count_] = b;
            ++count_;
            return count_ >= n ? Step::Done : Step::Progress;
        }

        case code::CSC:
        case code::PACK: {
            const bool csc = code_ == code::CSC;
            const u32 in_qw = csc ? 24u : 64u;
            if (avail_bits() < 128) return Step::Wait;
            u128& q = stage_[count_];
            for (u32 i = 0; i < 16; ++i) {
                q.b[i] = static_cast<u8>(peek(8));
                consume(8);
            }
            if (++count_ < in_qw) return Step::Progress;
            count_ = 0;
            emit_converted();
            if (--mbc_ == 0) phase_ = kEnd;
            return Step::Progress;
        }

        case code::BDEC:
            if (phase_ == kCbp) {
                const Step s = vlc(vlc::Id::Cbp, value, len, err);
                if (s == Step::Wait) return s;
                if (err) {
                    error("BDEC coded_block_pattern: no code matches");
                    return Step::Progress;
                }
                consume(len);
                cbp_ = static_cast<u32>(value) & 0x3Fu;
                ctrl_ = (ctrl_ & ~c::CBP_MASK) | (cbp_ << c::CBP_SHIFT);
                block_ = 0;
                pos_ = kNewBlock;
                phase_ = kBlock;
                return Step::Progress;
            }
            {
                const Step s = step_block();
                if (s != Step::Progress || phase_ != kBlock) return s;
                if (block_ >= 6) {
                    emit_macroblock();
                    phase_ = kEnd;
                }
                return Step::Progress;
            }

        case code::IDEC:
            switch (phase_) {
                case kMbAddr: {
                    if (avail_bits() < 23) return Step::Wait;
                    if (peek(23) == 0) {
                        ctrl_ |= c::SCD;  // end of slice
                        return Step::Done;
                    }
                    const Step s = vlc(vlc::Id::MbAddrInc, value, len, err);
                    if (s == Step::Wait) return s;
                    if (err) {
                        error("IDEC macroblock_address_increment: no code matches");
                        return Step::Progress;
                    }
                    consume(len);
                    if (value == vlc::kStuffing) return Step::Progress;
                    if (value != 1) {  // escape or increment > 1: skipped macroblocks (H.262 7.2.1)
                        const s32 r =
                            dec::dc_reset_value((ctrl_ & c::MP1) ? 0u : (ctrl_ & c::IDP_MASK) >> c::IDP_SHIFT);
                        dc_pred_.fill(r);
                    }
                    if (value != vlc::kEscape) phase_ = kMbType;
                    return Step::Progress;
                }
                case kMbType: {
                    const Step s = vlc(vlc::Id::MbTypeI, value, len, err);
                    if (s == Step::Wait) return s;
                    if (err) {
                        error("IDEC macroblock_type: no code matches");
                        return Step::Progress;
                    }
                    consume(len);
                    if (value & 0x10)
                        phase_ = kQsc;
                    else
                        phase_ = kDct;
                    return Step::Progress;
                }
                case kQsc:
                    if (avail_bits() < 5) return Step::Wait;
                    qsc_ = peek(5);
                    consume(5);
                    phase_ = kDct;
                    return Step::Progress;
                case kDct:
                    dct_type_ = false;
                    if ((opt_ >> 24) & 1u) {  // DTD
                        if (avail_bits() < 1) return Step::Wait;
                        dct_type_ = peek(1) != 0;
                        consume(1);
                    }
                    cbp_ = 0x3F;
                    ctrl_ = (ctrl_ & ~c::CBP_MASK) | (cbp_ << c::CBP_SHIFT);
                    coef_.fill(0);
                    block_ = 0;
                    pos_ = kNewBlock;
                    phase_ = kBlock;
                    return Step::Progress;
                default: {
                    const Step s = step_block();
                    if (s != Step::Progress || phase_ != kBlock) return s;
                    if (block_ >= 6) {
                        emit_macroblock();
                        phase_ = kMbAddr;
                    }
                    return Step::Progress;
                }
            }

        default: return Step::Done;
    }
}

// Stores one coefficient (natural order via the scan in force) and advances.
void Ipu::put_level(s32 level, u32 run) {
    const bool alt = (ctrl_ & c::AS) != 0 && (ctrl_ & c::MP1) == 0;
    const u32 n = pos_ + run;
    coef_[block_ * 64 + (alt ? dec::kAlternate[n] : dec::kZigzag[n])] = static_cast<s16>(level);
    pos_ = n + 1;
}

// One element of the current block: the DC term, one AC coefficient, or the
// end of block. Sets block_ = 6 after the last block.
Ipu::Step Ipu::step_block() {
    if (block_ >= 6) return Step::Progress;
    const bool mp1 = (ctrl_ & c::MP1) != 0;
    int value = 0;
    unsigned len = 0;
    bool err = false;
    if (pos_ == kNewBlock) {
        if (!(cbp_ & (0x20u >> block_))) {
            ++block_;
            return Step::Progress;
        }
        if (intra_) {
            const Step s = vlc(block_ < 4 ? vlc::Id::DcLum : vlc::Id::DcChrom, value, len, err);
            if (s == Step::Wait) return s;
            if (err) {
                error("dct_dc_size: no code matches");
                return Step::Progress;
            }
            const u32 size = static_cast<u32>(value);
            const u32 total = len + size;  // + dct_dc_differential
            if (avail_bits() < total) return Step::Wait;
            // H.262 7.2.1: differential -> dct_diff, added to the predictor.
            s32 diff = 0;
            if (size > 0) {
                const s32 d = static_cast<s32>(peek(total) & ((1u << size) - 1u));
                const s32 half = 1 << (size - 1);
                diff = d >= half ? d : d + 1 - 2 * half;
            }
            consume(total);
            s32& pred = dc_pred_[cc_of(block_)];
            pred += diff;
            coef_[block_ * 64] = static_cast<s16>(pred);
            pos_ = 1;
            first_ = false;
        } else {
            pos_ = 0;
            first_ = true;
        }
        return Step::Progress;
    }

    u32 run = 0;
    s32 level = 0;
    if (first_ && avail_bits() >= 1 && peek(1) == 1) {
        // Non-intra first coefficient: "1s" = run 0, level +-1.
        if (avail_bits() < 2) return Step::Wait;
        level = (peek(2) & 1u) ? -1 : 1;
        consume(2);
    } else {
        if (first_ && avail_bits() < 1) return Step::Wait;
        const bool b15 = intra_ && (ctrl_ & c::IVF) && !mp1;
        const Step s = vlc(b15 ? vlc::Id::Dct1 : vlc::Id::Dct0, value, len, err);
        if (s == Step::Wait) return s;
        if (err) {
            error("DCT coefficient: no code matches");
            return Step::Progress;
        }
        if (value == vlc::kEob) {
            consume(len);
            ++block_;
            pos_ = kNewBlock;
            return Step::Progress;
        }
        if (value == vlc::kEscape) {
            u32 total = 0;
            if (mp1) {
                // ISO/IEC 11172-2 escape (TODO(verify), not an allowed
                // source): 6-bit run, 8-bit level; 0x00 / 0x80 announce a
                // second byte (+128..+255 / -256..-129).
                total = len + 14u;
                if (avail_bits() < total) return Step::Wait;
                const u32 bits = peek(total);
                const u32 lev8 = bits & 0xFFu;
                run = (bits >> 8) & 0x3Fu;
                if (lev8 == 0 || lev8 == 0x80) {
                    total += 8;
                    if (avail_bits() < total) return Step::Wait;
                    const s32 next = static_cast<s32>(peek(total) & 0xFFu);
                    level = lev8 == 0 ? next : next - 256;
                } else {
                    level = static_cast<s8>(static_cast<u8>(lev8));
                }
            } else {
                total = len + 18u;  // 6-bit run + 12-bit signed_level (B.16)
                if (avail_bits() < total) return Step::Wait;
                const u32 bits = peek(total);
                run = (bits >> 12) & 0x3Fu;
                const u32 l12 = bits & 0xFFFu;
                level = static_cast<s32>(l12 & 0x800u ? l12 | 0xFFFFF000u : l12);
            }
            consume(total);
        } else {
            run = static_cast<u32>(value) & 0xFFu;
            const u32 total = len + 1u;  // + sign
            if (avail_bits() < total) return Step::Wait;
            const s32 mag = (value >> 8) & 0xFF;
            level = (peek(total) & 1u) ? -mag : mag;
            consume(total);
        }
    }
    first_ = false;
    if (pos_ + run > 63) {
        error("DCT run past coefficient 63");
        return Step::Progress;
    }
    put_level(level, run);
    return Step::Progress;
}

// --- data ports ------------------------------------------------------------------------

void Ipu::kick_dmac(bool in_space_before) {
    if (!dmac_) return;
    if (!in_space_before && in_n_ < kFifoQw) dmac_->kick(ee::dmac::CH_TO_IPU);
    if (out_n_ > 0) dmac_->kick(ee::dmac::CH_FROM_IPU);
}

size_t Ipu::push(std::span<const u128> qw) {
    size_t n = 0;
    while (n < qw.size()) {
        if (in_n_ >= kFifoQw) {
            refill();
            run();
            if (in_n_ >= kFifoQw) break;
        }
        in_[(in_head_ + in_n_) % kFifoQw] = qw[n++];
        ++in_n_;
        refill();
    }
    run();
    // Only the output side may need a kick here: the caller is channel 4
    // itself (or the FIFO port) and learns about input space from the count.
    if (dmac_ && out_n_ > 0) dmac_->kick(ee::dmac::CH_FROM_IPU);
    return n;
}

size_t Ipu::pull(std::span<u128> out) {
    const bool had_space = in_n_ < kFifoQw;
    size_t n = 0;
    while (n < out.size()) {
        if (out_n_ == 0) {
            run();
            if (out_n_ == 0) break;
        }
        out[n++] = out_[out_head_];
        out_head_ = (out_head_ + 1) % kFifoQw;
        --out_n_;
    }
    run();
    // The caller is channel 3: kick only the input side.
    if (dmac_ && !had_space && in_n_ < kFifoQw) dmac_->kick(ee::dmac::CH_TO_IPU);
    return n;
}

// --- registers --------------------------------------------------------------------------

u32 Ipu::ctrl() const {
    return (ctrl_ & ~(c::IFC_MASK | c::OFC_MASK | c::BUSY)) | (in_n_ << c::IFC_SHIFT) | (out_n_ << c::OFC_SHIFT) |
           (busy_ ? c::BUSY : 0u);
}

u32 Ipu::bp_reg() const { return (bp_ & 0x7Fu) | (in_n_ << 8) | (fp_ << 16); }

u64 Ipu::cmd_reg() const {
    const u32 lo = (!cmd_seen_ && avail_bits() >= 32) ? peek(32) : result_;
    return static_cast<u64>(lo) | (busy_ ? (1ull << 63) : 0ull);
}

u64 Ipu::top_reg() const {
    const bool short_ = avail_bits() < 32;
    return static_cast<u64>(peek(32)) | ((busy_ || short_) ? (1ull << 63) : 0ull);
}

u32 Ipu::read32(u32 addr) {
    if ((addr & ~0xFFu) == kRegBlock) {
        switch (addr & 0xFFu) {
            case 0x00: return static_cast<u32>(cmd_reg());
            case 0x04: return static_cast<u32>(cmd_reg() >> 32);
            case 0x10: return ctrl();
            case 0x20: return bp_reg();
            case 0x30: return static_cast<u32>(top_reg());
            case 0x34: return static_cast<u32>(top_reg() >> 32);
            default: return (addr & 0xFFu) < 0x40u ? 0u : IoDevice::unimpl_read(addr);
        }
    }
    if ((addr & ~0xFu) == kFifoBlock) {
        STUB("ipu", "32-bit read of the output FIFO: head word, not popped");
        return out_n_ ? out_[out_head_].w[(addr >> 2) & 3u] : 0u;
    }
    return IoDevice::unimpl_read(addr);
}

void Ipu::write32(u32 addr, u32 value) {
    if ((addr & ~0xFFu) == kRegBlock) {
        switch (addr & 0xFFu) {
            case 0x00: {
                const bool had_space = in_n_ < kFifoQw;
                start(value);
                kick_dmac(had_space);
                return;
            }
            case 0x10: {
                if (value & c::RST) {
                    const bool was_busy = busy_;
                    const auto iq = iq_;
                    const auto vq = vq_;
                    const u32 t0 = th0_, t1 = th1_;
                    const auto cmds = cmds_;
                    const u64 mbs = mbs_;
                    reset();
                    iq_ = iq;
                    vq_ = vq;
                    th0_ = t0;
                    th1_ = t1;
                    cmds_ = cmds;
                    mbs_ = mbs;
                    ctrl_ = value & kWritableCtrl;
                    LOG(ipu, "reset (CTRL.RST)%s", was_busy ? ", command aborted" : "");
                    if (was_busy) intc_.raise(ee::intc::IPU);
                    if (dmac_) dmac_->kick(ee::dmac::CH_TO_IPU);
                    return;
                }
                ctrl_ = (ctrl_ & ~kWritableCtrl) | (value & kWritableCtrl);
                return;
            }
            default:
                // CMD high word (64-bit store), BP/TOP (read only), padding.
                if ((addr & 0xFFu) >= 0x40u) IoDevice::unimpl_write(addr, value);
                return;
        }
    }
    if ((addr & ~0xFu) == kFifoBlock + 0x10u) {
        STUB("ipu", "32-bit write to the input FIFO: dropped");
        return;
    }
    IoDevice::unimpl_write(addr, value);
}

void Ipu::read128(u32 addr, u128& out) {
    if ((addr & ~0xFu) != kFifoBlock) {
        IoDevice::read128(addr, out);
        return;
    }
    const bool had_space = in_n_ < kFifoQw;
    if (pull(std::span<u128>(&out, 1)) == 0) {
        STUB("ipu", "output FIFO read while empty: zero");
        out = u128{};
    }
    kick_dmac(had_space);
}

void Ipu::write128(u32 addr, const u128& v) {
    if ((addr & ~0xFu) != kFifoBlock + 0x10u) {
        IoDevice::write128(addr, v);
        return;
    }
    if (push(std::span<const u128>(&v, 1)) == 0) STUB("ipu", "input FIFO write while full: dropped");
}

// --- save state -------------------------------------------------------------------------

void Ipu::serialize(Stream& s) {
    if (!s.section_begin("IPU ", 2)) return;
    s.value(ctrl_);
    s.value(result_);
    u8 f = static_cast<u8>((busy_ ? 1 : 0) | (cmd_seen_ ? 2 : 0) | (intra_ ? 4 : 0) | (first_ ? 8 : 0) |
                           (dct_type_ ? 16 : 0));
    s.value(f);
    for (u128& q : in_) s.quad(q);
    s.value(in_head_);
    s.value(in_n_);
    for (u128& q : buf_) s.quad(q);
    s.value(fp_);
    s.value(bp_);
    for (u128& q : out_) s.quad(q);
    s.value(out_head_);
    s.value(out_n_);
    for (u128& q : obuf_) s.quad(q);
    s.value(obuf_pos_);
    s.value(obuf_n_);
    s.value(code_);
    s.value(opt_);
    s.value(phase_);
    s.value(count_);
    s.value(mbc_);
    s.value(block_);
    s.value(cbp_);
    s.value(pos_);
    s.value(qsc_);
    for (s16& v : coef_) s.value(v);
    for (s32& v : dc_pred_) s.value(v);
    for (u128& q : stage_) s.quad(q);
    for (auto& m : iq_) s.bytes(m.data(), m.size());
    s.bytes(vq_.data(), vq_.size());
    s.value(th0_);
    s.value(th1_);
    for (u64& n : cmds_) s.value(n);
    s.value(mbs_);
    s.section_end();
    if (s.loading()) {
        busy_ = (f & 1) != 0;
        cmd_seen_ = (f & 2) != 0;
        intra_ = (f & 4) != 0;
        first_ = (f & 8) != 0;
        dct_type_ = (f & 16) != 0;
        // Corrupt values never index out of range.
        in_head_ %= kFifoQw;
        out_head_ %= kFifoQw;
        if (in_n_ > kFifoQw) in_n_ = kFifoQw;
        if (out_n_ > kFifoQw) out_n_ = kFifoQw;
        if (fp_ > 2) fp_ = 2;
        if (bp_ > 255) bp_ = 0;
        code_ &= 0xFu;
        if (block_ > 6) block_ = 6;
        if (count_ >= 64) count_ = 0;
        if (obuf_n_ > obuf_.size()) obuf_n_ = 0;
        if (obuf_pos_ > obuf_n_) obuf_pos_ = obuf_n_;
        if (pos_ > 63 && pos_ != kNewBlock) pos_ = kNewBlock;
        qsc_ &= 0x1Fu;
        in_run_ = false;
    }
}

}  // namespace ps2::ipu
