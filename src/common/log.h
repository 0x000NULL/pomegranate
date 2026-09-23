// Log channels. Every subsystem logs on its own channel; channels are enabled
// from the command line (`--trace ee.syscall,dma,gif` or `all`). Timestamps
// are master-clock cycles, never wall time (rule: determinism).
//
// A disabled channel costs one branch. Output goes to stdout unless a log
// file is set. STUB() logs once per call site and bumps the stub counter so
// "what is stubbed" is answered by the ranked counter summary.
#pragma once
#include <cstdarg>
#include <cstdio>
#include <string_view>

#include "common/types.h"

namespace ps2 {

enum class LogCh : u8 {
    bus,
    sched,
    ee_cpu,
    ee_stdout,
    ee_syscall,
    ee_kernel,
    ee_exc,
    dma,
    intc,
    timer,
    gif,
    gs,
    gs_prim,
    vif,
    vu,
    iop_cpu,
    iop_stdout,
    iop_kernel,
    iop_dma,
    iop_irx,
    sif,
    cdvd,
    spu2,
    ipu,
    sio2,
    disc,
    stub,
    Count
};

/// Canonical channel name as used on the command line ("ee.syscall").
const char* log_channel_name(LogCh ch);

class Log {
public:
    /// Parse "a,b,c" or "all". Unknown names are reported and rejected.
    bool parse_trace_list(std::string_view csv, FILE* err = stderr);
    void enable(LogCh ch) { mask_ |= (1ull << static_cast<unsigned>(ch)); }
    void disable(LogCh ch) { mask_ &= ~(1ull << static_cast<unsigned>(ch)); }
    bool enabled(LogCh ch) const { return (mask_ >> static_cast<unsigned>(ch)) & 1u; }
    u64 mask() const { return mask_; }

    /// Redirect output (default stdout). Ownership stays with the caller.
    void set_sink(FILE* f) { sink_ = f; }
    FILE* sink() const { return sink_; }

    /// The clock source for timestamps; set once by the machine.
    void set_clock(const Cycles* now) { now_ = now; }

#ifdef __MINGW32__
    // mingw's `printf` archetype is msvcrt's (no %zu/%llu); the Windows build
    // uses the C99 stdio (__USE_MINGW_ANSI_STDIO), which is gnu_printf.
    __attribute__((format(gnu_printf, 3, 4))) void printf(LogCh ch, const char* fmt, ...);
#else
    __attribute__((format(printf, 3, 4))) void printf(LogCh ch, const char* fmt, ...);
#endif
    void vprintf(LogCh ch, const char* fmt, va_list ap);

private:
    u64 mask_ = 0;
    FILE* sink_ = stdout;
    const Cycles* now_ = nullptr;
};

extern Log g_log;

}  // namespace ps2

#define LOG(ch, ...)                                                             \
    do {                                                                         \
        if (::ps2::g_log.enabled(::ps2::LogCh::ch)) ::ps2::g_log.printf(::ps2::LogCh::ch, __VA_ARGS__); \
    } while (0)

/// Logs regardless of the channel mask, but only the first time this call
/// site is reached. For one-shot diagnostics (stubs, first unmapped access).
#define LOG_ONCE(ch, ...)                                        \
    do {                                                         \
        static bool ps2_once_ = false;                           \
        if (!ps2_once_) {                                        \
            ps2_once_ = true;                                    \
            ::ps2::g_log.printf(::ps2::LogCh::ch, __VA_ARGS__);  \
        }                                                        \
    } while (0)
