// IPU - the EE's MPEG-1/MPEG-2 macroblock decoder (lane I, M5).
//
// Source: ps2tek "Image Processing Unit (IPU)" (registers IPU_CMD/CTRL/BP/
// TOP, commands BCLR/IDEC/BDEC/VDEC/FDEC/SETIQ/SETVQ/CSC/PACK/SETTH) plus
// general knowledge of the public MPEG-2 video syntax (ISO/IEC 13818-2 annex
// B VLC tables) for the bits the IPU must consume. Everything ps2tek does not
// state is a TODO(verify) choice, listed in ipu.cpp's file comment.
//
// M5 scope (PS2EMU_PROMPT.md 4.8): protocol-honest. Every command consumes
// exactly the bits the MPEG syntax says it does (so IPU_BP/IPU_TOP and the
// next command see the right bit position), produces correctly sized output
// in the output FIFO, sets BUSY while it runs and raises INTC IPU when it
// ends. Pixel reconstruction (dequantisation, IDCT, colour conversion) is M6:
// every output quadword is zero (black), counted as STUB("ipu", ...).
//
// Data paths:
//   input  = 8-quadword FIFO fed by toIPU DMA (channel 4, this is its
//            DmaSink: push() accepts only what fits, so the DMAC stalls and
//            is kicked when space frees) and by 128-bit stores to 0x10007010;
//            behind it a 2-quadword internal buffer (IPU_BP.FP) that the bit
//            reader works on (IPU_BP.BP = bit position in its first quadword).
//   output = 8-quadword FIFO drained by fromIPU DMA (channel 3, this is its
//            DmaSource) and by 128-bit loads from 0x10007000.
// Commands run synchronously whenever they can make progress (a command
// write, input arriving, output drained); a command waiting for input bits
// or output space stays BUSY, deterministically, until the data moves.
#pragma once
#include <array>
#include <span>

#include "common/dma.h"
#include "common/types.h"
#include "ee/io_device.h"

namespace ps2 {
class Stream;
}

namespace ps2::ee {
class Intc;
class EeDmac;
}  // namespace ps2::ee

namespace ps2::ipu {

/// IPU command codes (IPU_CMD bits 31..28, ps2tek).
namespace code {
inline constexpr u32 BCLR = 0;
inline constexpr u32 IDEC = 1;
inline constexpr u32 BDEC = 2;
inline constexpr u32 VDEC = 3;
inline constexpr u32 FDEC = 4;
inline constexpr u32 SETIQ = 5;
inline constexpr u32 SETVQ = 6;
inline constexpr u32 CSC = 7;
inline constexpr u32 PACK = 8;
inline constexpr u32 SETTH = 9;
}  // namespace code

/// The MPEG VLC tables the IPU decodes (exposed for the unit tests'
/// prefix-code checks). Every table is TODO(verify) (typed from general
/// knowledge of ISO/IEC 13818-2 annex B, no reference implementation read).
namespace vlc {
struct Code {
    const char* bits;  ///< '0'/'1', spaces ignored; DCT tables exclude the sign bit
    int value;
};
enum class Id : u8 {
    MbAddrInc,   ///< B.1 (value 1..33; macroblock_escape = kEscape)
    MbTypeI,     ///< B.2
    MbTypeP,     ///< B.3
    MbTypeB,     ///< B.4
    MbTypeD,     ///< MPEG-1 D-picture
    MotionCode,  ///< B.10 (sign bit included in the codes)
    DmVector,    ///< B.11
    Cbp,         ///< B.9 (4:2:0 coded_block_pattern)
    DcLum,       ///< B.12 dct_dc_size_luminance
    DcChrom,     ///< B.13 dct_dc_size_chrominance
    Dct0,        ///< B.14 (value = run | level << 8; kEob / kEsc)
    Dct1,        ///< B.15
    Count
};
inline constexpr int kEscape = 0x7FFF;  ///< macroblock_escape / DCT escape
inline constexpr int kEob = 0x7FFE;     ///< end_of_block
inline constexpr int kStuffing = 0x7FFD;  ///< MPEG-1 macroblock_stuffing
std::span<const Code> table(Id id);
}  // namespace vlc

class Ipu final : public ee::IoDevice, public DmaSink, public DmaSource {
public:
    static constexpr u32 kFifoQw = 8;  ///< input and output FIFO depth (quadwords)

    explicit Ipu(ee::Intc& intc);

    void reset();
    /// Construction-time wiring (not saved): the DMAC to kick channel 4 when
    /// input space frees and channel 3 when output appears. Null = no kicks.
    void set_dmac(ee::EeDmac* dmac) { dmac_ = dmac; }

    // DmaSink: toIPU (channel 4) and the input FIFO port.
    size_t push(std::span<const u128> qw) override;
    // DmaSource: fromIPU (channel 3) and the output FIFO port.
    size_t pull(std::span<u128> out) override;

    // IoDevice: 0x10002000 block (CMD/CTRL/BP/TOP) and 0x10007000 block
    // (0x10007000 output FIFO read, 0x10007010 input FIFO write).
    u32 read32(u32 addr) override;
    void write32(u32 addr, u32 value) override;
    void read128(u32 addr, u128& out) override;
    void write128(u32 addr, const u128& v) override;
    const char* name() const override { return "ipu"; }

    // --- inspection (tests, summary) ----------------------------------------------
    bool busy() const { return busy_; }
    u32 ctrl() const;
    u32 bp_reg() const;
    u64 cmd_reg() const;
    u64 top_reg() const;
    u32 in_count() const { return in_n_; }
    u32 out_count() const { return out_n_; }
    /// Bits available to the bit reader (internal buffer + input FIFO - BP).
    u32 avail_bits() const;
    const std::array<u8, 64>& iq(unsigned nonintra) const { return iq_[nonintra & 1u]; }
    u32 th0() const { return th0_; }
    u32 th1() const { return th1_; }
    /// Commands started per code (0..15), macroblocks decoded by IDEC/BDEC.
    u64 commands(unsigned c) const { return c < 16 ? cmds_[c] : 0; }
    u64 macroblocks() const { return mbs_; }

    void serialize(Stream& s);  ///< "IPU " v1

private:
    enum class Step : u8 { Wait, Progress, Done };

    // Bit reader over buf_[0..fp_) then the input FIFO.
    u8 byte_at(u32 index) const;
    u32 peek(unsigned n) const;  ///< n <= 32; bits beyond avail read as 0
    void consume(u32 n);
    void refill();
    bool next_is_start_code() const;  ///< >= 23 bits available and all zero
    /// Decodes one code of `t`; returns Wait (not enough bits), Progress
    /// (value/len set), or Done with `err` (no code matches: ECD).
    Step vlc(vlc::Id t, int& value, unsigned& len, bool& err) const;

    void start(u32 cmd);
    void run();
    Step step();
    Step step_block();  ///< the shared IDEC/BDEC block parser
    void finish();
    void error(const char* what);
    void flush_output();
    void kick_dmac(bool in_space_before);

    ee::Intc& intc_;
    ee::EeDmac* dmac_ = nullptr;

    // Registers.
    u32 ctrl_ = 0;  ///< stored CTRL bits (CBP/ECD/SCD/IDP/AS/IVF/QST/MP1/PCT)
    u32 result_ = 0;
    bool busy_ = false;
    bool cmd_seen_ = false;  ///< a command was written since reset (IPU_CMD quirk)

    // Input side.
    std::array<u128, kFifoQw> in_{};
    u32 in_head_ = 0, in_n_ = 0;
    std::array<u128, 2> buf_{};
    u32 fp_ = 0;
    u32 bp_ = 0;

    // Output side: FIFO + zero quadwords the current command still owes.
    std::array<u128, kFifoQw> out_{};
    u32 out_head_ = 0, out_n_ = 0;
    u32 out_pending_ = 0;

    // Command in progress.
    u32 code_ = 0, opt_ = 0;
    u32 phase_ = 0;
    u32 count_ = 0;   ///< SETIQ/SETVQ bytes, CSC/PACK quadwords of the current macroblock
    u32 mbc_ = 0;     ///< CSC/PACK macroblocks left
    u32 block_ = 0;   ///< IDEC/BDEC block 0..5
    u32 cbp_ = 0;
    u32 pos_ = 0;     ///< coefficient index inside the block
    bool intra_ = false;
    bool first_ = false;  ///< non-intra: the next coefficient is the block's first

    // Tables (M6 uses them; stored now so the state is complete).
    std::array<std::array<u8, 64>, 2> iq_{};
    std::array<u8, 32> vq_{};
    u32 th0_ = 0, th1_ = 0;

    // Statistics (serialized: they feed the summary).
    std::array<u64, 16> cmds_{};
    u64 mbs_ = 0;

    bool in_run_ = false;  ///< re-entrancy guard (transient)
};

}  // namespace ps2::ipu
