// GS local memory on the GPU (M12, DECISIONS #111): the 4 MB as 2^20
// words, the layout class of each 8 KB page, and the in-page swizzle tables
// of gs/gs_mem.h. Every function here is GsMemory::Swz's, integer for
// integer (uint arithmetic wraps mod 2^32 exactly as u32 does).
//
// Bindings 0..2 are the same in every kernel that includes this file.

// GS_MEM_QUAL: `coherent` in a kernel whose invocations read each other's
// stores across a barrier (draw_wave.comp); empty otherwise.
#ifndef GS_MEM_QUAL
#define GS_MEM_QUAL
#endif
layout(std430, set = 0, binding = 0) GS_MEM_QUAL buffer Vram { uint vram[]; };
layout(std430, set = 0, binding = 1) GS_MEM_QUAL buffer Classes { uint page_class[]; };
layout(std430, set = 0, binding = 2) readonly buffer Lut { uint lut[]; };

const uint kWordMask = 0xFFFFFu;  // GsMemory::kWords - 1

// GsMemory::Swz, with `lut` an offset into the shared table buffer (each
// entry: word in page | shift << 11).
struct Swz {
    uint lut_off, pw_log, ph_log, ppr, base, mask, xshift, cls;
};

// Swz::at(x, y): (word, shift).
uvec2 swz_at(Swz s, uint x, uint y) {
    const uint rbase = s.base + (((y >> s.ph_log) * s.ppr) << 11);
    const uint rlut = (y & ((1u << s.ph_log) - 1u)) << s.pw_log;
    const uint coff = (x >> s.pw_log) << 11;
    const uint clut = x & ((1u << s.pw_log) - 1u);
    const uint e = lut[s.lut_off + (rlut | clut)];
    return uvec2((rbase + coff + (e & 0x7FFu)) & kWordMask, (e >> 11) + s.xshift);
}

// GsMemory::get.
uint swz_get(Swz s, uvec2 w) { return (vram[w.x] >> w.y) & s.mask; }

// GsMemory::put: the page's class, then the pixel's bits. Callers only run
// in parallel invocations that write disjoint bits, so the two atomics on a
// shared word (sub-word formats) compose to the same result in any order.
// Parallel writers of one page all store the same class (draw.comp's batch
// rule, copy/upload's one destination), so the class is stored only when
// it differs: the same result without every invocation storing to the
// same few words.
void swz_put(Swz s, uvec2 w, uint v) {
    if (page_class[w.x >> 11] != s.cls) page_class[w.x >> 11] = s.cls;
    const uint m = s.mask << w.y;
    if (m == 0xFFFFFFFFu) {
        vram[w.x] = v;
    } else {
        atomicAnd(vram[w.x], ~m);
        atomicOr(vram[w.x], (v << w.y) & m);
    }
}
