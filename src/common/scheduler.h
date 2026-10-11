// Master event scheduler: the single source of time for the whole machine.
// Every timer, blank interval, DMA step and sample clock is an event on
// this queue, expressed in EE cycles (294.912 MHz) - nothing ever reads the
// host clock (PS2EMU_PROMPT.md rule 6, determinism).
#pragma once
#include <array>
#include <vector>

#include "common/types.h"

namespace ps2 {

class Stream;  // common/savestate.h

/// EE clock: 294.912 MHz.
constexpr s64 kEeHz = 294'912'000;

/// The bus/GS clock is half the EE clock (147.456 MHz): one bus cycle is
/// two EE cycles.
constexpr Cycles bus_cycles(s64 n) { return n * 2; }

/// The IOP clock is EE/8 (36.864 MHz): one IOP cycle is eight EE cycles.
constexpr Cycles iop_cycles(s64 n) { return n * 8; }

/// EE cycles per SPU2 sample at 48 kHz: 294912000 / 48000 = 6144 exactly.
constexpr Cycles kSpu2SamplePeriod = 6144;

/// An exact `num/den` cycles-per-unit rate, used to compute the Nth
/// occurrence of a periodic event directly from the epoch rather than by
/// repeatedly adding a rounded per-period cycle count - the latter drifts;
/// `nth()` never accumulates rounding error because each call re-derives
/// its answer from n, not from the previous answer.
struct Rational {
    s64 num, den;
    /// Same value as `n * num / den`, computed as
    /// `(n / den) * num + ((n % den) * num) / den` so the product never
    /// exceeds den * num (n * num alone overflows s64 after ~23 emulated
    /// days of NTSC lines).
    constexpr Cycles nth(s64 n) const { return (n / den) * num + ((n % den) * num) / den; }
};

/// NTSC: 59.94 Hz fields (the familiar "60 * 1000/1001"), 525 lines/frame,
/// 262.5 lines/field -> 15750 "lines" per second of field-rate accounting.
/// EE cycles/field = 294912000 * 1001 / 1000 / 60 = 295206912000 / 60000,
/// reduced to 295206912 / 60.
inline constexpr Rational kNtscField{295'206'912, 60};
/// EE cycles/line = 294912000 * 1001 / 1000 / 15750, reduced to
/// 295206912 / 15750 (matches kNtscField's numerator: same 1.001 factor).
inline constexpr Rational kNtscLine{295'206'912, 15'750};

/// PAL: exactly 50 Hz, no 1.001 pulldown factor. 625 lines/frame (2
/// fields/frame -> 25 frames/s).
/// EE cycles/field = 294912000 / 50 = 5898240 exactly (den = 1).
inline constexpr Rational kPalField{5'898'240, 1};
/// EE cycles/line = (294912000 / 25) / 625 = 11796480 / 625.
inline constexpr Rational kPalLine{11'796'480, 625};

/// Every schedulable event source. Timer channels are per-CPU because each
/// CPU's timers are independent hardware blocks with their own IRQ lines.
enum class EventKind : u16 {
    VblankStart,
    VblankEnd,
    Hblank,
    EeTimer0,
    EeTimer1,
    EeTimer2,
    EeTimer3,
    IopTimer0,
    IopTimer1,
    IopTimer2,
    IopTimer3,
    IopTimer4,
    IopTimer5,
    DmaStep,
    DmaComplete,
    IopDmaStep,
    Spu2Sample,
    IpuStep,
    Cdvd,
    SifPoll,
    Alarm,
    IopKernel,  ///< IOP HLE kernel timed work (alarms, DelayThread, reboot) - M3
    IntcRaise,  ///< M12 S4: an EE INTC line raised by VU1 ahead of the EE, at VU1's clock
    Test,
    Count,
};

/// A handle to a scheduled event. `cancel()` is a safe no-op if `gen`
/// doesn't match the slot's current generation (the slot was already
/// dispatched, cancelled, or reused for a different event since this id was
/// issued). `gen` is 32 bits (H1, DECISIONS #144): a 16-bit one came round
/// again after 65536 reuses of a slot, and a stale id then cancelled an
/// unrelated event. `spare` keeps the struct free of padding (it is part of
/// raw-byte state such as the IOP kernel's).
struct EventId {
    u16 slot = 0xFFFFu;
    u16 spare = 0;
    u32 gen = 0;
};

/// `self` is whatever bind() was called with; `param` is whatever schedule()
/// was called with; `now` is the event's own `at` (M12 S4, DECISIONS #125;
/// before that it was the `t` of the advance_to() that dispatched it).
using EventFn = void (*)(void* self, u64 param, Cycles now);

/// Single master event queue for the whole machine. Fixed capacity (256
/// simultaneously-live events - overflow asserts in the check build and is
/// dropped, counted, in release), so it never allocates on the hot path.
///
/// Dispatch order for events with the same `at` is by scheduling order (a
/// monotonic sequence number), making advance_to() a pure function of
/// (current state, t): replaying the same schedule from the same state
/// always produces the same dispatch trace, host to host.
class Scheduler {
public:
    static constexpr size_t kMaxEvents = 256;
    /// next_deadline() never reports more than this many cycles out, so a
    /// CPU core's run-a-slice loop always has a bounded step even with an
    /// empty queue.
    static constexpr Cycles kMaxSlice = 2048;

    Scheduler();

    /// Binds the callback for `kind`. Construction-time only (not part of
    /// save state - rebuilding a Machine re-binds every kind before any
    /// events can fire).
    void bind(EventKind kind, void* self, EventFn fn);

    EventId schedule(EventKind kind, Cycles at, u64 param = 0);
    EventId schedule_in(EventKind kind, Cycles delta, u64 param = 0);
    /// No-op (returns false) if `id` no longer refers to a live event.
    bool cancel(EventId id);
    void cancel_all(EventKind kind);

    /// The time of whoever is running: inside a unit's run (set_clock), that
    /// unit's own clock when it is ahead of the last dispatch; otherwise the
    /// time of the event being dispatched, or the last advance_to() target.
    /// M12 S4: what a producer stamps its effects with (DMA kicks, IOP DMA,
    /// SIF, a VU start), instead of the slice start (DECISIONS #125).
    Cycles now() const { return clk_ && *clk_ > now_ ? *clk_ : now_; }
    /// The running unit's clock for now() (nullptr: none). Machine sets it
    /// around each unit's run; never set during advance_to().
    void set_clock(const Cycles* clk) { clk_ = clk; }
    /// While the EE runs a slice up to `horizon`: an event scheduled before
    /// it calls `fn(self)` (the EE stops after its current instruction, so
    /// the slice ends at the event). kNoHorizon turns it off.
    static constexpr Cycles kNoHorizon = static_cast<Cycles>(~0ull >> 1);
    void set_horizon(Cycles horizon, void (*fn)(void*) = nullptr, void* self = nullptr) {
        horizon_ = horizon;
        horizon_fn_ = fn;
        horizon_self_ = self;
    }
    /// min(earliest live event's `at`, now() + kMaxSlice).
    Cycles next_deadline() const;
    /// The kind of the event that sets next_deadline(), or EventKind::Count
    /// when it is the kMaxSlice cap. Diagnostics only (bench).
    EventKind next_kind() const {
        if (heap_size_ == 0 || evs_[heap_[0]].at >= now_ + kMaxSlice) return EventKind::Count;
        return evs_[heap_[0]].kind;
    }

    /// Dispatches every live event with `at <= t`, in (at, sequence) order,
    /// each with now() = its own `at` (never earlier than the previous
    /// dispatch), then sets now() to `t`. A callback may itself schedule new
    /// events; if one lands at or before `t` it is dispatched within this
    /// same call, so advance_to() only returns once nothing more is due.
    void advance_to(Cycles t);

    bool pending(EventKind kind) const;
    size_t live_count() const { return kMaxEvents - free_slots_.size(); }

    /// "SCHD" v2: now, the sequence counter, every live event (kind, at,
    /// param, slot, sequence - the last so a reload reproduces the exact
    /// same (at, sequence) dispatch order), every slot's generation and the
    /// free-slot stack as it is. With the last two, the EventIds handed out
    /// after a load are the ones a straight run hands out (v1 restarted
    /// dead slots at generation 0 in slot order, so ids - which devices
    /// save - and every later state hash differed, #144). Values that
    /// index the queue are checked: a bad one fails the load.
    /// Bindings are not touched; they stay whatever the live Scheduler had.
    void serialize(Stream& s);

private:
    struct Ev {
        Cycles at = 0;
        u64 param = 0;
        u64 seq = 0;
        EventKind kind = EventKind::Test;
        u32 gen = 0;
        bool live = false;
    };
    struct Binding {
        void* self = nullptr;
        EventFn fn = nullptr;
    };

    bool heap_less(u16 a, u16 b) const;
    void heap_push(u16 slot);
    void heap_pop_root();
    void heap_remove_slot(u16 slot);
    void free_slot(u16 slot);

    std::array<Ev, kMaxEvents> evs_{};
    std::array<u16, kMaxEvents> heap_{};
    size_t heap_size_ = 0;
    std::vector<u16> free_slots_;
    std::array<Binding, static_cast<unsigned>(EventKind::Count)> bindings_{};
    Cycles now_ = 0;
    u64 next_seq_ = 0;
    const Cycles* clk_ = nullptr;  ///< set_clock (transient, never saved)
    Cycles horizon_ = kNoHorizon;  ///< set_horizon (transient)
    void (*horizon_fn_)(void*) = nullptr;
    void* horizon_self_ = nullptr;
};

}  // namespace ps2
