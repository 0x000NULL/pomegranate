#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <algorithm>
#include <span>
#include <vector>

#include "common/dma.h"
#include "common/savestate.h"

using namespace ps2;

namespace {

/// Accepts only the first `k` quadwords offered, however many are offered -
/// a stalled DMA sink.
class LimitedSink final : public DmaSink {
public:
    explicit LimitedSink(size_t k) : k_(k) {}
    size_t push(std::span<const u128> qw) override {
        const size_t n = std::min(k_, qw.size());
        for (size_t i = 0; i < n; ++i) received.push_back(qw[i]);
        return n;
    }
    const char* name() const override { return "test.limited"; }
    std::vector<u128> received;

private:
    size_t k_;
};

u128 mk(u64 v) {
    u128 q{};
    q.d[0] = v;
    q.d[1] = 0;
    return q;
}

}  // namespace

TEST_CASE("DmaSink: a stalled push leaves the remainder for the caller") {
    LimitedSink sink(3);
    std::vector<u128> data;
    for (u64 i = 0; i < 10; ++i) data.push_back(mk(i));

    const size_t accepted = sink.push(data);
    CHECK(accepted == 3);
    REQUIRE(sink.received.size() == 3);
    CHECK(sink.received[0].d[0] == 0);
    CHECK(sink.received[1].d[0] == 1);
    CHECK(sink.received[2].d[0] == 2);

    // The caller (the DMAC) is responsible for retrying with whatever
    // wasn't accepted - see dma.h's stepping protocol comment.
    std::span<const u128> remainder(data.data() + accepted, data.size() - accepted);
    CHECK(remainder.size() == 7);
    CHECK(remainder[0].d[0] == 3);
}

TEST_CASE("SifFifo: fills to capacity, refuses more, and drains FIFO-order") {
    SifFifo fifo;
    CHECK(fifo.free() == SifFifo::kSifFifoQw);
    CHECK(fifo.used() == 0);

    std::vector<u128> data;
    for (u64 i = 0; i < SifFifo::kSifFifoQw; ++i) data.push_back(mk(i));
    CHECK(fifo.push(data) == SifFifo::kSifFifoQw);
    CHECK(fifo.used() == SifFifo::kSifFifoQw);
    CHECK(fifo.free() == 0);

    // Refuses more once full.
    std::vector<u128> overflow{mk(999), mk(998)};
    CHECK(fifo.push(overflow) == 0);

    std::vector<u128> out(SifFifo::kSifFifoQw);
    CHECK(fifo.pull(out) == SifFifo::kSifFifoQw);
    for (u64 i = 0; i < SifFifo::kSifFifoQw; ++i) CHECK(out[i].d[0] == i);
    CHECK(fifo.used() == 0);
    CHECK(fifo.free() == SifFifo::kSifFifoQw);

    // Partial pull respects FIFO order and leaves the rest.
    std::vector<u128> few{mk(1), mk(2), mk(3)};
    fifo.push(few);
    std::vector<u128> partial(2);
    CHECK(fifo.pull(partial) == 2);
    CHECK(partial[0].d[0] == 1);
    CHECK(partial[1].d[0] == 2);
    CHECK(fifo.used() == 1);
}

TEST_CASE("SifFifo: round-trips through serialize") {
    SifFifo a;
    std::vector<u128> data{mk(10), mk(20), mk(30)};
    a.push(data);
    // Drop the first entry so head_ isn't 0 - exercises the wraparound math.
    std::vector<u128> one(1);
    a.pull(one);
    a.push(std::vector<u128>{mk(40)});

    MemoryStream save_stream;
    a.serialize(save_stream);
    REQUIRE(save_stream.ok());

    SifFifo b;
    MemoryStream load_stream(save_stream.data());
    b.serialize(load_stream);
    REQUIRE(load_stream.ok());

    CHECK(b.used() == a.used());
    CHECK(b.free() == a.free());

    std::vector<u128> out_a(b.used()), out_b(b.used());
    a.pull(out_a);
    b.pull(out_b);
    REQUIRE(out_a.size() == out_b.size());
    for (size_t i = 0; i < out_a.size(); ++i) CHECK(out_a[i].d[0] == out_b[i].d[0]);
}

TEST_CASE("NullSink/NullSource: protocol-honest stub behaviour") {
    NullSink sink("test.null.sink");
    std::vector<u128> data{mk(1), mk(2), mk(3)};
    CHECK(sink.push(data) == data.size());  // accepts everything

    NullSource source("test.null.source");
    std::vector<u128> out(4);
    CHECK(source.pull(out) == 0);  // nothing ever available
}
