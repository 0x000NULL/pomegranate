#include "pc_sample.h"

#include "common/phase.h"

#include <cstdio>

#if defined(__linux__)
#include <signal.h>
#include <sys/syscall.h>
#include <time.h>
#include <ucontext.h>
#include <unistd.h>

extern "C" char __executable_start;
extern "C" char etext;
#endif

namespace ps2::cli {

#if defined(__linux__)

namespace {

constexpr unsigned kSamples = 1u << 22;
unsigned long g_pc[kSamples];
unsigned char g_ph[kSamples];
volatile unsigned g_n = 0;
timer_t g_timer{};
bool g_on = false;

void on_sample(int, siginfo_t*, void* uc) {
    const unsigned i = g_n;
    if (i < kSamples) {
        g_pc[i] = static_cast<unsigned long>(static_cast<ucontext_t*>(uc)->uc_mcontext.gregs[REG_RIP]);
        g_ph[i] = phase::g_current.load(std::memory_order_relaxed);
        g_n = i + 1;
    }
}

}  // namespace

bool pc_sample_start() {
    struct sigaction sa {};
    sa.sa_sigaction = on_sample;
    sa.sa_flags = SA_SIGINFO | SA_RESTART;
    if (sigaction(SIGPROF, &sa, nullptr) != 0) return false;
    sigevent ev{};
    ev.sigev_notify = SIGEV_THREAD_ID;
    ev.sigev_signo = SIGPROF;
    ev._sigev_un._tid = static_cast<pid_t>(syscall(SYS_gettid));
    if (timer_create(CLOCK_THREAD_CPUTIME_ID, &ev, &g_timer) != 0) return false;
    const itimerspec it{{0, 100000}, {0, 100000}};
    if (timer_settime(g_timer, 0, &it, nullptr) != 0) return false;
    g_on = true;
    return true;
}

unsigned pc_sample_stop(const char* path) {
    if (!g_on) return 0;
    timer_delete(g_timer);
    g_on = false;
    const unsigned long lo = reinterpret_cast<unsigned long>(&__executable_start);
    const unsigned long hi = reinterpret_cast<unsigned long>(&etext);
    if (FILE* f = std::fopen(path, "w")) {
        for (unsigned i = 0; i < g_n; ++i) {
            const char* ph = g_ph[i] < phase::Count ? phase::kNames[g_ph[i]] : "?";
            if (g_pc[i] >= lo && g_pc[i] < hi)
                std::fprintf(f, "%lx %s\n", g_pc[i] - lo, ph);
            else
                std::fprintf(f, "jit %s\n", ph);
        }
        std::fclose(f);
    }
    return g_n;
}

#else

bool pc_sample_start() { return false; }
unsigned pc_sample_stop(const char*) { return 0; }

#endif

}  // namespace ps2::cli
