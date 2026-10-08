// DMA sink/source interfaces and the shared SIF ring buffer.
//
// This is the plumbing every DMA-capable endpoint (GIF, VIF, SPR, a SIF
// channel, ...) is built from, not the DMAC itself - the EE/IOP DMA
// controllers (10 EE channels, chain-tag walking, MFIFO, stall control) live
// in src/ee and src/iop and are driven through these interfaces plus the
// Scheduler (scheduler.h).
//
// Stepping protocol every DMAC implementation follows: move at most
// kDmaChunkQw quadwords per DmaStep event. If the sink/source accepted
// everything offered, schedule the next step at
// `now + bus_cycles(accepted)` (the transfer proceeds at the bus clock).
// If it accepted fewer quadwords than offered (a stall - the consumer is
// backed up), schedule the next step at `now + kDmaStallPoll` instead and
// retry with the same remaining data. This gives every transfer a
// QWC-proportional duration without the DMAC needing to know anything about
// what's on the other end of the pipe.
#pragma once
#include <array>
#include <cstddef>
#include <span>

#include "common/types.h"

namespace ps2 {

class Stream;  // common/savestate.h

/// A quadword-count-bounded step: the DMAC hands over at most this many
/// quadwords per DmaStep event.
constexpr size_t kDmaChunkQw = 64;

/// Retry interval (in EE cycles) after a stalled step (the sink/source
/// accepted fewer quadwords than offered).
constexpr Cycles kDmaStallPoll = 128;
// M12 S4 (DECISIONS #125): a stall whose sink always kicks the channel when it
// can take data again (VIF0/VIF1 via Vif::resume / FBRST.STC / ERR / RST, the
// GIF via its path-free notification, an empty MFIFO ring via the fill) waits
// for that kick; this backstop retry only catches a lost one, which logs
// "STUB ee.dmac lost wake" and counts in --vu-sync-stats.
constexpr Cycles kDmaStallBackstop = Cycles{1} << 16;

/// The receiving end of a DMA transfer (e.g. GIF path 3, VIF0/1, SPR write).
/// `push()` returns how many leading quadwords of `qw` it accepted;
/// returning fewer than `qw.size()` means "stalled - try the remainder
/// later" (see the stepping protocol above), never an error.
class DmaSink {
public:
    virtual ~DmaSink();
    virtual size_t push(std::span<const u128> qw) = 0;
    virtual const char* name() const = 0;
};

/// The sending end of a DMA transfer (e.g. SPR read, a SIF FIFO being
/// drained toward the other CPU). `pull()` returns how many leading
/// quadwords of `out` it filled; fewer than `out.size()` means "nothing
/// more available right now", never an error.
class DmaSource {
public:
    virtual ~DmaSource();
    virtual size_t pull(std::span<u128> out) = 0;
    virtual const char* name() const = 0;
};

/// A sink for a channel with no real device behind it yet: accepts and
/// discards everything, so the DMAC still sees its transfers complete
/// (PS2EMU_PROMPT.md rule 5 - a stub must still complete the handshake).
/// STUB() itself needs literal `dev`/`what` string arguments (it string-
/// concatenates them at compile time), which a runtime device name can't
/// satisfy, so this logs/counts the stub hit by hand instead of using the
/// macro.
class NullSink final : public DmaSink {
public:
    explicit NullSink(const char* owner_name) : name_(owner_name) {}
    size_t push(std::span<const u128> qw) override;
    const char* name() const override { return name_; }

private:
    const char* name_;
};

/// A source with nothing behind it: always reports zero quadwords
/// available. This is a legitimate steady state (an empty FIFO), not an
/// unimplemented-feature stub, so it does not count anything.
class NullSource final : public DmaSource {
public:
    explicit NullSource(const char* owner_name) : name_(owner_name) {}
    size_t pull(std::span<u128> out) override;
    const char* name() const override { return name_; }

private:
    const char* name_;
};

/// Fixed-capacity quadword ring shared by the two SIF DMA directions
/// (IOP->EE and EE->IOP): both a DmaSink (the sending side pushes into it)
/// and a DmaSource (the receiving side pulls from it).
class SifFifo final : public DmaSink, public DmaSource {
public:
    static constexpr size_t kSifFifoQw = 64;

    size_t push(std::span<const u128> qw) override;
    size_t pull(std::span<u128> out) override;
    const char* name() const override { return "sif.fifo"; }

    size_t used() const { return count_; }
    size_t free() const { return kSifFifoQw - count_; }
    void clear() {
        head_ = 0;
        count_ = 0;
    }

    /// "SIFF" v1.
    void serialize(Stream& s);

private:
    std::array<u128, kSifFifoQw> buf_{};
    size_t head_ = 0;
    size_t count_ = 0;
};

}  // namespace ps2
