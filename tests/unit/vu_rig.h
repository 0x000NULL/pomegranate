// Shared by the VU pair-cache and JIT lockstep tests (M9): two VU units
// with their memories, GIF/GS and INTC, random VU0/VU1 programs and the
// micro-memory rewrites VIF MPG and EE stores make between slices.
#pragma once
#include <cstring>
#include <memory>
#include <vector>

#include "common/savestate.h"
#include "ee/ee_intc.h"
#include "gs/gif.h"
#include "gs/gs.h"
#include "gs/gs_mem.h"
#include "gs/gs_raster.h"
#include "vu/vu.h"
#include "vu/vu_regs.h"

namespace ps2::vu::test {

struct Rng {
    u64 s;
    u32 next() {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        return static_cast<u32>(s >> 33);
    }
    u32 below(u32 n) { return next() % n; }
    bool chance(u32 pct) { return below(100) < pct; }
};

struct RecRaster final : public gs::Rasterizer {
    unsigned prims = 0;
    void draw(const gs::Prim&, const gs::GsRegs&, gs::GsMemory&) override { ++prims; }
};

struct Mem {
    alignas(16) u8 micro0[0x1000]{};
    alignas(16) u8 data0[0x1000]{};
    alignas(16) u8 micro1[0x4000]{};
    alignas(16) u8 data1[0x4000]{};
};

struct Rig {
    std::unique_ptr<Mem> m = std::make_unique<Mem>();
    std::unique_ptr<gs::GsMemory> gmem = std::make_unique<gs::GsMemory>();
    RecRaster rast;
    ee::Intc intc{ee::IrqLine{}};
    gs::Gs gs{*gmem, rast, intc};
    gs::Gif gif{gs};
    VuRegs r0, r1;
    Vu vu0{0, r0, m->micro0, m->data0, intc, nullptr};
    Vu vu1{1, r1, m->micro1, m->data1, intc, &gif};
    unsigned ends[2]{};

    explicit Rig(bool cache, bool fast = true, bool jit = false) {
        gs.reset();
        gif.reset();
        intc.reset();
        vu0.reset();
        vu1.reset();
        vu0.set_peer(&vu1);
        vu0.set_pair_cache(cache);
        vu1.set_pair_cache(cache);
        vu0.set_fast_pairs(fast);
        vu1.set_fast_pairs(fast);
        vu1.set_jit(jit);
        auto hook = [](void* self, unsigned n) { ++static_cast<Rig*>(self)->ends[n & 1]; };
        vu0.set_end_hook(this, hook);
        vu1.set_end_hook(this, hook);
        gif.set_path_free_hook(this, [](void* self, unsigned path) {
            if (path == 1) static_cast<Rig*>(self)->vu1.gif_path_free();
        });
        vu0.set_clock(100);
        vu1.set_clock(100);
    }
    Vu& vu(unsigned n) { return n ? vu1 : vu0; }
    u8* micro(unsigned n) { return n ? m->micro1 : m->micro0; }
    u8* data(unsigned n) { return n ? m->data1 : m->data0; }
};

inline std::vector<u8> state_of(Rig& g, unsigned n) {
    MemoryStream s;
    g.vu(n).serialize(s);
    (n ? g.r1 : g.r0).serialize(s, n ? "VU1R" : "VU0R");
    return s.data();
}

/// A random lower word: mostly real encodings (op7 from the table, random
/// fields), sometimes the special group, sometimes anything.
inline u32 random_lower(Rng& r, unsigned n) {
    static constexpr u32 kOp7[] = {0x00, 0x01, 0x04, 0x05, 0x08, 0x09, 0x10, 0x11, 0x12, 0x13, 0x14, 0x15,
                                   0x16, 0x17, 0x18, 0x1A, 0x1B, 0x1C, 0x20, 0x21, 0x24, 0x25, 0x28, 0x29,
                                   0x2C, 0x2D, 0x2E, 0x2F};
    static constexpr u32 kOp11[] = {0x33C, 0x33D, 0x37C, 0x37D, 0x37E, 0x37F, 0x3BC, 0x3BD, 0x3BE, 0x3BF,
                                    0x3FC, 0x3FD, 0x3FE, 0x3FF, 0x43C, 0x43D, 0x43E, 0x43F, 0x67C, 0x6BC,
                                    0x6BD, 0x6FC, 0x73C, 0x73D, 0x73E, 0x73F, 0x77C, 0x77D, 0x77E, 0x7BC,
                                    0x7BD, 0x7BE, 0x7BF, 0x7FC, 0x7FD, 0x7FE};
    const u32 k = r.below(100);
    if (k < 30) return 0x8000033Cu;  // NOP
    const u32 fields = r.next() & 0x01FFF800u;  // dest / ft / fs
    if (k < 60) {
        u32 op = kOp11[r.below(sizeof kOp11 / sizeof kOp11[0])];
        if (op == 0x6FC && (n == 0 || r.chance(70))) op = 0x33C;  // XGKICK: rare, VU1 only
        return 0x80000000u | fields | op;
    }
    if (k < 70) return 0x80000000u | fields | (r.below(6) << 6) | (0x30u + r.below(6));  // IADD .. IOR
    if (k < 95) {
        const u32 op7 = kOp7[r.below(sizeof kOp7 / sizeof kOp7[0])];
        // Branch offsets stay short so programs loop instead of flying off.
        const u32 imm = (op7 >= 0x20) ? (r.below(16) - 8u) & 0x7FFu : r.next() & 0x7FFu;
        return (op7 << 25) | fields | imm;
    }
    return r.next();
}

inline u32 random_upper(Rng& r) {
    u32 w = r.chance(25) ? 0x2FFu : (r.next() & 0x07FFFFFFu);  // NOP or a random op, flag bits clear
    if (r.chance(4)) w |= 1u << 30;   // E
    if (r.chance(10)) w |= 1u << 31;  // I
    if (r.chance(5)) w |= 1u << 29;   // M
    return w;
}

inline void put_pair(Rig& g, unsigned n, u32 pc, u32 upper, u32 lower) {
    std::memcpy(g.micro(n) + pc * 8, &lower, 4);
    std::memcpy(g.micro(n) + pc * 8 + 4, &upper, 4);
    (n ? g.vu1 : g.vu0).micro_written();  // M12 S6
}

inline void rewrite(Rng& r, Rig& a, Rig& b, unsigned n, u32 pcs) {
    const u32 k = r.below(100);
    const u32 count = k < 60 ? 1u : (k < 95 ? 1u + r.below(32) : pcs);
    const u32 at = count == pcs ? 0u : r.below(pcs);
    for (u32 i = 0; i < count; ++i) {
        const u32 pc = (at + i) % pcs;
        const u32 up = random_upper(r), lo = random_lower(r, n);
        put_pair(a, n, pc, up, lo);
        put_pair(b, n, pc, up, lo);
    }
}

}  // namespace ps2::vu::test
