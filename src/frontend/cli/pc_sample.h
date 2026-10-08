// `bench --pc-sample FILE` (M9 Linux, M12 S5 Windows): a program-counter sampler for
// the emulation thread alone. A POSIX timer on the calling thread's CPU
// clock (CLOCK_THREAD_CPUTIME_ID, every 100 us of its CPU time) signals
// that thread, and the handler records its PC as an offset from the
// executable's start; stop() writes one hex offset per line (addr2line's
// input), or "jit" for PCs outside the executable (generated code, libc),
// followed by the thread's phase (common/phase.h) at that moment. On
// Windows a sampler thread suspends the emulation thread every ~100 us of
// wall time instead (pc_sample.cpp; offsets are RVAs). Host
// diagnostics only: the emulated machine never sees it.
#pragma once

namespace ps2::cli {

/// Starts sampling the calling thread; false where unsupported.
bool pc_sample_start();
/// Stops and writes the samples to `path`; returns how many.
unsigned pc_sample_stop(const char* path);

}  // namespace ps2::cli
