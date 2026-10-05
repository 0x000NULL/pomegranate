// The null GS backend (M12 G0, DECISIONS #111): every draw, transfer, copy
// and CLUT load is dropped, and each capture comes back at once as an empty
// frame. GS memory never changes after the backend is attached, so anything
// the guest reads back from the GS (downloads) is wrong and the game may
// take another path than it would. It exists only to measure what the
// emulation thread costs with the GS free (`bench --gs=null`): a diagnostic,
// never a renderer, never in the ledger or regress.
#pragma once
#include <deque>

#include "gs/gs_backend.h"

namespace ps2::gs {

class GsNull final : public GsBackend {
public:
    void draw(const Prim&, const GsRegs&, bool) override { ++drops_; }
    void clut_load(u64, u64) override {}
    void copy_local(u64, u64, u64) override { ++drops_; }
    void image(const GsMemory::Trx&, const GsMemory::Trx&, std::span<const u8>) override { ++drops_; }
    void capture(const GsPriv&, bool, u64 index) override { caps_.push_back(index); }
    void sync(u8 = phase::GsWaitSync) override {}

    bool take_capture(Frame& out, u64& index) override {
        if (caps_.empty()) return false;
        out = Frame{};
        index = caps_.front();
        caps_.pop_front();
        return true;
    }
    u64 captures_in_flight() const override { return caps_.size(); }
    void wait_capture() override {}

    /// Draws, copies and image chunks dropped (diagnostic).
    u64 drops() const { return drops_; }

private:
    std::deque<u64> caps_;
    u64 drops_ = 0;
};

}  // namespace ps2::gs
