// A SIGPROF program-counter sampler for the skipped speed benchmarks (M9):
// with PC_SAMPLE=<file> set, a PcSampler samples the process every 50 us
// of CPU time (the kernel's tick in practice) while it lives and then
// writes one hex offset from the executable's start per sample, for
// addr2line (gprof -l cannot read this binary). Linux only; elsewhere, or
// without the variable, it does nothing.
#pragma once
#include <cstdio>
#include <cstdlib>

#if defined(__linux__)
#include <signal.h>
#include <sys/time.h>
#include <ucontext.h>
#endif

namespace ps2::test {

#if defined(__linux__)
extern "C" char __executable_start;
inline constexpr unsigned kPcSamples = 1u << 22;
inline unsigned long g_pc[kPcSamples];
inline volatile unsigned g_npc = 0;
inline void on_prof(int, siginfo_t*, void* uc) {
    const unsigned i = g_npc;
    if (i < kPcSamples) {
        g_pc[i] = static_cast<unsigned long>(static_cast<ucontext_t*>(uc)->uc_mcontext.gregs[REG_RIP]) -
                  reinterpret_cast<unsigned long>(&__executable_start);
        g_npc = i + 1;
    }
}
struct PcSampler {
    const char* out = std::getenv("PC_SAMPLE");
    PcSampler() {
        if (!out) return;
        struct sigaction sa {};
        sa.sa_sigaction = on_prof;
        sa.sa_flags = SA_SIGINFO | SA_RESTART;
        sigaction(SIGPROF, &sa, nullptr);
        const itimerval it{{0, 50}, {0, 50}};
        setitimer(ITIMER_PROF, &it, nullptr);
    }
    ~PcSampler() {
        if (!out) return;
        const itimerval off{};
        setitimer(ITIMER_PROF, &off, nullptr);
        if (FILE* f = std::fopen(out, "w")) {
            for (unsigned i = 0; i < g_npc; ++i) std::fprintf(f, "%lx\n", g_pc[i]);
            std::fclose(f);
        }
    }
    PcSampler(const PcSampler&) = delete;
    PcSampler& operator=(const PcSampler&) = delete;
};
#else
struct PcSampler {};
#endif

}  // namespace ps2::test
