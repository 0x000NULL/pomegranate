#include "common/log.h"

#include <cstring>

namespace ps2 {

Log g_log;

static constexpr const char* kNames[static_cast<unsigned>(LogCh::Count)] = {
    "bus",     "sched",      "ee.cpu",     "ee.stdout", "ee.syscall", "ee.kernel", "ee.exc",
    "dma",     "intc",       "timer",      "gif",       "gs",         "gs.prim",   "vif",
    "vu",      "iop.cpu",    "iop.stdout", "iop.kernel", "iop.dma",   "iop.irx",   "sif",
    "cdvd",    "spu2",       "ipu",        "sio2",      "disc",       "stub",
};
static_assert(sizeof(kNames) / sizeof(kNames[0]) == static_cast<unsigned>(LogCh::Count));

const char* log_channel_name(LogCh ch) {
    return kNames[static_cast<unsigned>(ch)];
}

bool Log::parse_trace_list(std::string_view csv, FILE* err) {
    while (!csv.empty()) {
        size_t comma = csv.find(',');
        std::string_view item = csv.substr(0, comma);
        csv = (comma == std::string_view::npos) ? std::string_view{} : csv.substr(comma + 1);
        if (item.empty()) continue;
        if (item == "all") {
            for (unsigned i = 0; i < static_cast<unsigned>(LogCh::Count); ++i) enable(static_cast<LogCh>(i));
            continue;
        }
        bool found = false;
        for (unsigned i = 0; i < static_cast<unsigned>(LogCh::Count); ++i) {
            if (item == kNames[i]) {
                enable(static_cast<LogCh>(i));
                found = true;
                break;
            }
        }
        if (!found) {
            if (err) {
                std::fprintf(err, "unknown trace channel '%.*s'; known:", static_cast<int>(item.size()), item.data());
                for (unsigned i = 0; i < static_cast<unsigned>(LogCh::Count); ++i) std::fprintf(err, " %s", kNames[i]);
                std::fputc('\n', err);
            }
            return false;
        }
    }
    return true;
}

void Log::printf(LogCh ch, const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vprintf(ch, fmt, ap);
    va_end(ap);
}

void Log::vprintf(LogCh ch, const char* fmt, va_list ap) {
    if (!sink_) return;
    if (now_)
        std::fprintf(sink_, "[%12lld] %-10s ", static_cast<long long>(*now_), kNames[static_cast<unsigned>(ch)]);
    else
        std::fprintf(sink_, "[            ] %-10s ", kNames[static_cast<unsigned>(ch)]);
    std::vfprintf(sink_, fmt, ap);
    std::fputc('\n', sink_);
}

}  // namespace ps2
