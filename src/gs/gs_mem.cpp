// GS local memory (lane M). Step 0: storage, reset and save state; the
// swizzles, transfers and CLUT are lane M's.
#include "gs/gs_mem.h"

#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"

namespace ps2::gs {

GsMemory::GsMemory() : words_(new u32[kWords]()) {}

GsMemory::~GsMemory() { delete[] words_; }

void GsMemory::reset() {
    std::memset(words_, 0, kBytes);
    std::memset(clut_, 0, sizeof clut_);
    cbp0_ = cbp1_ = 0;
}

GsMemory::Loc GsMemory::locate(u32, u32, u32, u32, u32) { return {}; }

u32 GsMemory::read(u32, u32, u32, u32, u32) const { return 0; }

void GsMemory::write(u32, u32, u32, u32, u32, u32) { STUB("gs.mem", "pixel write (lane M)"); }

bool GsMemory::trx_begin(Trx& t, u32, u64, u64, u64) {
    t = Trx{};
    return false;
}

size_t GsMemory::trx_write(Trx& t, std::span<const u8> data) {
    t.active = false;
    return data.size();
}

size_t GsMemory::trx_read(Trx& t, std::span<u8>) const {
    t.active = false;
    return 0;
}

void GsMemory::copy_local(u64, u64, u64) { STUB("gs.mem", "local->local copy (lane M)"); }

bool GsMemory::clut_maybe_load(u64, u64) { return false; }

u32 GsMemory::clut_entry(u32, u32, u32) const { return 0; }

void GsMemory::Trx::serialize(Stream& s) {
    if (!s.section_begin("GSTX", 1)) return;
    u8 a = active ? 1 : 0;
    s.value(a);
    s.value(dir);
    s.value(psm);
    s.value(bp);
    s.value(bw);
    s.value(x0);
    s.value(y0);
    s.value(w);
    s.value(h);
    s.value(x);
    s.value(y);
    s.bytes(carry, sizeof carry);
    s.value(carry_n);
    if (s.loading()) {
        active = a != 0;
        if (carry_n > sizeof carry) carry_n = 0;
    }
    s.section_end();
}

void GsMemory::serialize(Stream& s) {
    if (!s.section_begin("GSMM", 1)) return;
    s.blob(words_, kBytes);
    s.bytes(clut_, sizeof clut_);
    s.value(cbp0_);
    s.value(cbp1_);
    s.section_end();
}

}  // namespace ps2::gs
