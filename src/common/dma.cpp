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

}  // namespace ps2
