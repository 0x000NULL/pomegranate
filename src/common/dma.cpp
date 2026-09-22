#include "common/dma.h"

#include <algorithm>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"

namespace ps2 {

DmaSink::~DmaSink() = default;
DmaSource::~DmaSource() = default;

size_t NullSink::push(std::span<const u128> qw) {
    LOG_ONCE(stub, "STUB %s push (discarded, no device attached)", name_);
    g_counters.bump(Cat::stub, fnv1a32(name_), name_);
    return qw.size();
}

size_t NullSource::pull(std::span<u128>) {
    return 0;
}

size_t SifFifo::push(std::span<const u128> qw) {
    const size_t n = std::min(qw.size(), free());
    for (size_t i = 0; i < n; ++i) {
        buf_[(head_ + count_) % kSifFifoQw] = qw[i];
        ++count_;
    }
    return n;
}

size_t SifFifo::pull(std::span<u128> out) {
    const size_t n = std::min(out.size(), used());
    for (size_t i = 0; i < n; ++i) {
        out[i] = buf_[(head_ + i) % kSifFifoQw];
    }
    head_ = (head_ + n) % kSifFifoQw;
    count_ -= n;
    return n;
}

void SifFifo::serialize(Stream& s) {
    if (!s.section_begin("SIFF", 1)) return;
    u32 h = static_cast<u32>(head_);
    u32 c = static_cast<u32>(count_);
    s.value(h);
    s.value(c);
    for (auto& q : buf_) s.quad(q);
    if (s.loading()) {
        head_ = h;
        count_ = c;
    }
    s.section_end();
}

}  // namespace ps2
