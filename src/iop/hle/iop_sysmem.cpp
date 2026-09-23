// sysmem + heaplib (lane K, M3).
//
// sysmem: a deterministic block allocator over [kHeapBase, kRamSize) in
// 256-byte units (ps2sdk sysmem: size rounds up with (size + 255) >> 8 in
// unsigned arithmetic, so a "negative" size wraps to a huge request and
// fails, and size 0 allocates nothing). AllocSysMemory modes (ps2sdk
// sysmem.h): 0 ALLOC_FIRST = the lowest free block that fits, allocated from
// its bottom; 1 ALLOC_LAST = the highest free block that fits, allocated from
// its top; 2 ALLOC_ADDRESS = exactly at the (256-aligned) address. Blocks
// are kept sorted and coalesced on free. Kprintf prints to the IOP stdout.
//
// heaplib: a port of ps2sdk's heaplib (based on Sony's SDK 1.3.4 module)
// over guest memory, byte-for-byte the same layout: the hardware rows
// kernel/iop/vpool/{create,pallocate} print its arithmetic (a 4 KB pool
// reports 4056 bytes, an allocation costs round8(n) + 8, sizes wrap as u32).
//   heap  +0 key (heap+1), +4 size2free_flags, +8 ll {next, prev}, +16 chunk
//   chunk +0 key (chunk-1), +4 free_size, +8 used_size (8-byte units),
//         +12 fragment_prev, +16 first fragment {next, size_blks}
#include <cstring>

#include "common/counters.h"
#include "common/log.h"
#include "iop/hle/iop_hle.h"
#include "iop/hle/iop_hle_kpriv.h"

namespace ps2::iop::hle {

using namespace kint;

namespace {

constexpr u32 kUnit = 256;

void blocks_insert(KState& k, u32 at, const MemBlock& b) {
    for (u32 i = k.nblocks; i > at; --i) k.blocks[i] = k.blocks[i - 1];
    k.blocks[at] = b;
    ++k.nblocks;
}

void blocks_erase(KState& k, u32 at) {
    for (u32 i = at; i + 1 < k.nblocks; ++i) k.blocks[i] = k.blocks[i + 1];
    --k.nblocks;
    kzero(k.blocks[k.nblocks]);
}

MemBlock make_block(u32 addr, u32 size, bool used) {
    MemBlock b;
    kzero(b);
    b.addr = addr;
    b.size = size;
    b.used = used ? 1 : 0;
    return b;
}

/// Carve [addr, addr+bytes) out of free block `i` (which contains it).
u32 carve(KState& k, u32 i, u32 addr, u32 bytes) {
    const MemBlock f = k.blocks[i];
    const u32 before = addr - f.addr;
    const u32 after = (f.addr + f.size) - (addr + bytes);
    const u32 extra = (before ? 1u : 0u) + (after ? 1u : 0u);
    if (k.nblocks + extra > kcfg::kMemBlocks) return 0;
    k.blocks[i] = make_block(addr, bytes, true);
    if (before) {
        blocks_insert(k, i, make_block(f.addr, before, false));
        ++i;
    }
    if (after) blocks_insert(k, i + 1, make_block(addr + bytes, after, false));
    return addr;
}

s32 find_block(const KState& k, u32 addr) {
    const u32 a = addr & 0x1FFFFFu;
    for (u32 i = 0; i < k.nblocks; ++i)
        if (a >= k.blocks[i].addr && a < k.blocks[i].addr + k.blocks[i].size) return static_cast<s32>(i);
    return -1;
}

// --- heaplib port ------------------------------------------------------------------------------------------

u32 R(IopHle& h, u32 a) { return h.rd32(a); }
void W(IopHle& h, u32 a, u32 v) { h.wr32(a, v); }

// chunk fields
constexpr u32 C_KEY = 0, C_FREE = 4, C_USED = 8, C_PREV = 12, C_FRAG = 16;
// fragment fields
constexpr u32 F_NEXT = 0, F_SIZE = 4;
constexpr unsigned kGuard = 1u << 16;

void heap_prepare(IopHle& h, u32 chunk, s32 size) {
    if (!chunk || static_cast<u32>(size) < 0x29u) return;
    W(h, chunk + C_KEY, chunk - 1);
    const u32 calc = (static_cast<u32>(size) - 16u) >> 3;
    const u32 item = chunk + 8u + 8u * calc;
    W(h, chunk + C_FREE, static_cast<u32>(size));
    W(h, chunk + C_PREV, chunk + C_FRAG);
    W(h, chunk + C_USED, 0);
    W(h, chunk + C_FRAG + F_SIZE, calc - 1u);
    W(h, chunk + C_FRAG + F_NEXT, item);
    W(h, item + F_SIZE, 0);
    W(h, item + F_NEXT, chunk + C_FRAG);
}

u32 chunk_alloc(IopHle& h, u32 chunk, u32 nbytes) {
    if (!chunk || R(h, chunk + C_KEY) != chunk - 1) return 0;
    u32 calc1 = nbytes + 7u;
    if (nbytes < 8) calc1 = 15;
    const u32 need = (calc1 >> 3) + 1u;
    const u32 prev1 = R(h, chunk + C_PREV);
    u32 prev2 = prev1;
    u32 f1 = R(h, prev2 + F_NEXT);
    u32 blks = 0;
    for (unsigned g = 0;; ++g) {
        if (g >= kGuard) return 0;
        blks = R(h, f1 + F_SIZE);
        if (static_cast<s32>(blks) >= static_cast<s32>(need)) break;
        prev2 = f1;
        if (f1 == prev1) return 0;
        f1 = R(h, f1 + F_NEXT);
    }
    const u32 sub = blks - need;
    if (blks == need) {
        W(h, prev2 + F_NEXT, R(h, f1 + F_NEXT));
    } else {
        W(h, f1 + F_SIZE, sub);
        f1 += 8u * sub;
        W(h, f1 + F_SIZE, need);
    }
    W(h, chunk + C_PREV, prev2);
    W(h, f1 + F_NEXT, chunk);
    W(h, chunk + C_USED, R(h, chunk + C_USED) + R(h, f1 + F_SIZE));
    return f1 + 8u;
}

s32 chunk_free(IopHle& h, u32 chunk, u32 ptr) {
    if (!chunk || R(h, chunk + C_KEY) != chunk - 1) return -4;
    if (!ptr) return -1;
    const u32 hdr = ptr - 8u;
    if (R(h, ptr - 8u) != chunk || static_cast<s32>(R(h, hdr + F_SIZE)) <= 0) return -1;
    if (hdr < chunk + C_FRAG || hdr >= chunk + R(h, chunk + C_FREE)) return -2;
    auto next = [&](u32 f) { return R(h, f + F_NEXT); };
    auto size = [&](u32 f) { return R(h, f + F_SIZE); };
    u32 f1 = R(h, chunk + C_PREV);
    int target = 20;
    if (f1 >= hdr || hdr >= next(f1)) {
        target = 0;
        for (unsigned g = 0; g < kGuard; ++g) {
            if (hdr == f1) return -3;
            const u32 f2 = next(f1);
            bool follow = false;
            if (f1 < next(f1))
                follow = true;
            else if (hdr < next(f1)) {
                target = 20;
                break;
            } else if (f1 >= hdr)
                follow = true;
            if (follow) {
                f1 = next(f1);
                if (f2 >= hdr || hdr >= next(f2)) continue;
            }
            target = hdr >= next(f1) ? 21 : 20;
            break;
        }
        if (target == 0) return -3;
    }
    if (target == 20 && next(f1) < hdr + 8u * size(hdr)) return -3;
    if (f1 < hdr && hdr < f1 + 8u * size(f1)) return -3;
    W(h, chunk + C_USED, R(h, chunk + C_USED) - size(hdr));
    const u32 nc = hdr + 8u * size(hdr);
    u32 s2 = 0;
    if (nc != next(f1) || (s2 = size(nc), static_cast<s32>(s2) <= 0)) {
        W(h, hdr + F_NEXT, next(f1));
    } else {
        W(h, hdr + F_SIZE, size(hdr) + s2);
        W(h, hdr + F_NEXT, next(next(f1)));
    }
    if (hdr == f1 + 8u * size(f1)) {
        W(h, f1 + F_SIZE, size(f1) + size(hdr));
        W(h, f1 + F_NEXT, next(hdr));
    } else {
        W(h, f1 + F_NEXT, hdr);
    }
    W(h, chunk + C_PREV, f1);
    return 0;
}

bool chunk_is_valid(IopHle& h, u32 chunk) {
    return chunk && R(h, chunk + C_KEY) == chunk - 1 && R(h, chunk + C_USED) == 0;
}

s32 chunk_size(IopHle& h, u32 chunk) {
    return static_cast<s32>(8u * (((R(h, chunk + C_FREE) - 16u) >> 3) - R(h, chunk + C_USED) - 1u));
}

}  // namespace

// --- kint ------------------------------------------------------------------------------------------------------

namespace kint {

void mem_boot(IopHle& h) {
    h.k.nblocks = 1;
    h.k.blocks[0] = make_block(IopHle::kHeapBase, IopHle::kRamSize - IopHle::kHeapBase, false);
}

u32 mem_block_size(const IopHle& h, u32 addr) {
    const s32 i = find_block(h.k, addr);
    return i < 0 ? 0u : h.k.blocks[i].size;
}

u32 heap_create(IopHle& h, s32 size, u32 flag) {
    const s32 calc = 4 * ((size + 3) >> 2);
    const u32 heap = h.mem_alloc(static_cast<u32>(calc), (flag & 2) ? 1u : 0u, 0);
    if (!heap) return 0;
    W(h, heap + 0, heap + 1);
    u32 s2f = (flag & 1) ? static_cast<u32>(calc) : 0u;
    s2f |= (flag >> 1) & 1u;
    W(h, heap + 4, s2f);
    W(h, heap + 8, heap + 8);
    W(h, heap + 12, heap + 8);
    heap_prepare(h, heap + 16, calc - 16);
    return heap;
}

void heap_delete(IopHle& h, u32 heap) {
    if (R(h, heap) != heap + 1) return;
    const u32 head = heap + 8;
    u32 item = R(h, head);
    W(h, heap, 0);
    for (unsigned g = 0; item != head && g < kGuard; ++g) {
        const u32 nx = R(h, item);
        W(h, item + 8, 0);
        h.mem_free(item);
        item = nx;
    }
    W(h, heap + 16, 0);
    h.mem_free(heap);
}

u32 heap_alloc(IopHle& h, u32 heap, u32 nbytes) {
    if (!heap || R(h, heap) != heap + 1) return 0;
    const u32 head = heap + 8;
    u32 item = R(h, head);
    for (unsigned g = 0; g < kGuard; ++g) {
        if (const u32 r = chunk_alloc(h, item + 8, nbytes)) return r;
        if (item == head) {
            const s32 s2f = static_cast<s32>(R(h, heap + 4));
            if (s2f >= 4) {
                u32 rounded = 2u * (static_cast<u32>(s2f) >> 1);
                if (static_cast<s32>(rounded - 40u) < static_cast<s32>(nbytes)) rounded = nbytes + 40u;
                const u32 nb = h.mem_alloc(rounded, static_cast<u32>(s2f) & 1u, 0);
                if (nb) {
                    const u32 bs = mem_block_size(h, nb);
                    // linked_list_add_after(l.next, nb): nb goes before l.next.
                    const u32 first = R(h, head);
                    W(h, nb, first);
                    W(h, nb + 4, R(h, first + 4));
                    W(h, first + 4, nb);
                    W(h, R(h, nb + 4), nb);
                    heap_prepare(h, nb + 8, static_cast<s32>(bs - 8u));
                    return chunk_alloc(h, nb + 8, nbytes);
                }
            }
            return 0;
        }
        item = R(h, item);
    }
    return 0;
}

s32 heap_free(IopHle& h, u32 heap, u32 ptr) {
    if (!heap || R(h, heap) != heap + 1) return -4;
    const u32 head = heap + 8;
    u32 item = R(h, head);
    for (unsigned g = 0;; ++g) {
        if (g >= kGuard) return -1;
        if (chunk_free(h, item + 8, ptr) == 0) break;
        if (item == head) return -1;
        item = R(h, item);
    }
    if (item != head && chunk_is_valid(h, item + 8)) {
        // Unlink the extension block and give it back.
        const u32 nx = R(h, item), pv = R(h, item + 4);
        W(h, nx + 4, pv);
        W(h, pv, nx);
        W(h, item + 8, 0);
        h.mem_free(item);
    }
    return 0;
}

s32 heap_total_free(IopHle& h, u32 heap) {
    if (!heap || R(h, heap) != heap + 1) return -4;
    const u32 head = heap + 8;
    s32 total = 0;
    u32 item = R(h, head);
    for (unsigned g = 0; g < kGuard; ++g) {
        total += chunk_size(h, item + 8);
        if (item == head) break;
        item = R(h, item);
    }
    return total;
}

}  // namespace kint

// --- seams ------------------------------------------------------------------------------------------------------

u32 IopHle::mem_alloc(u32 size, u32 mode, u32 addr) {
    const u32 units = (size + (kUnit - 1)) >> 8;  // u32 wrap, as ps2sdk sysmem
    if (units == 0 || mode >= 3) return 0;
    const u32 bytes = units * kUnit;
    if (units > (kRamSize >> 8)) return 0;
    if (mode == 0) {
        for (u32 i = 0; i < k.nblocks; ++i)
            if (!k.blocks[i].used && k.blocks[i].size >= bytes) return carve(k, i, k.blocks[i].addr, bytes);
        return 0;
    }
    if (mode == 1) {
        for (u32 i = k.nblocks; i-- > 0;)
            if (!k.blocks[i].used && k.blocks[i].size >= bytes)
                return carve(k, i, k.blocks[i].addr + k.blocks[i].size - bytes, bytes);
        return 0;
    }
    const u32 a = addr & 0x1FFFFFu;
    if (a & (kUnit - 1)) return 0;
    const s32 i = find_block(k, a);
    if (i < 0 || k.blocks[i].used) return 0;
    if (static_cast<u64>(a) + bytes > static_cast<u64>(k.blocks[i].addr) + k.blocks[i].size) return 0;
    return carve(k, static_cast<u32>(i), a, bytes);
}

s32 IopHle::mem_free(u32 addr) {
    const u32 a = addr & 0x1FFFFFu;
    for (u32 i = 0; i < k.nblocks; ++i) {
        if (k.blocks[i].addr != a || !k.blocks[i].used) continue;
        k.blocks[i].used = 0;
        if (i + 1 < k.nblocks && !k.blocks[i + 1].used) {
            k.blocks[i].size += k.blocks[i + 1].size;
            blocks_erase(k, i + 1);
        }
        if (i > 0 && !k.blocks[i - 1].used) {
            k.blocks[i - 1].size += k.blocks[i].size;
            blocks_erase(k, i);
        }
        return 0;
    }
    return -1;
}

bool IopHle::call_sysmem(Lib lib, u16 ordn, Site) {
    const u32 a0 = arg(0), a1 = arg(1);
    if (lib == Lib::heaplib) {
        namespace o = ord::heaplib;
        switch (ordn) {
            case o::CreateHeap: ret(static_cast<s32>(heap_create(*this, static_cast<s32>(a0), a1))); return true;
            case o::DeleteHeap:
                heap_delete(*this, a0);
                ret(0);
                return true;
            case o::AllocHeapMemory: ret(static_cast<s32>(heap_alloc(*this, a0, a1))); return true;
            case o::FreeHeapMemory: ret(heap_free(*this, a0, a1)); return true;
            case o::HeapTotalFreeSize: ret(heap_total_free(*this, a0)); return true;
            case o::HeapPrepare:
                heap_prepare(*this, a0, static_cast<s32>(a1));
                ret(0);
                return true;
            case o::heaplib_12_chunk_is_valid: ret(chunk_is_valid(*this, a0) ? 1 : 0); return true;
            case o::heaplib_13_chunk_do_allocate: ret(static_cast<s32>(chunk_alloc(*this, a0, a1))); return true;
            case o::heaplib_14_chunk_do_iterate: ret(chunk_free(*this, a0, a1)); return true;
            case o::HeapChunkSize: ret(chunk_size(*this, a0)); return true;
            default: return false;
        }
    }
    namespace o = ord::sysmem;
    switch (ordn) {
        case o::AllocSysMemory: {
            const u32 p = mem_alloc(a1, a0, arg(2));
            LOG(iop_kernel, "AllocSysMemory(mode %u, size %x, addr %08x) -> %08x", a0, a1, arg(2), p);
            ret(static_cast<s32>(p));
            return true;
        }
        case o::FreeSysMemory: ret(mem_free(a0)); return true;
        case o::QueryMemSize: ret(static_cast<s32>(kRamSize)); return true;
        case o::QueryMaxFreeMemSize: {
            u32 m = 0;
            for (u32 i = 0; i < k.nblocks; ++i)
                if (!k.blocks[i].used && k.blocks[i].size > m) m = k.blocks[i].size;
            ret(static_cast<s32>(m));
            return true;
        }
        case o::QueryTotalFreeMemSize: {
            u32 t = 0;
            for (u32 i = 0; i < k.nblocks; ++i)
                if (!k.blocks[i].used) t += k.blocks[i].size;
            ret(static_cast<s32>(t));
            return true;
        }
        case o::QueryBlockTopAddress:
        case o::QueryBlockSize: {
            const s32 i = find_block(k, a0);
            if (i < 0) return ret(-1), true;
            const MemBlock& b = k.blocks[i];
            const u32 v = ordn == o::QueryBlockSize ? b.size : b.addr;
            ret(static_cast<s32>(b.used ? v : (v | 0x80000000u)));
            return true;
        }
        case o::Kprintf: {
            VaSource va{this, 1, 0};
            const std::string text = guest_format(*this, a0, va);
            print(text);
            ret(static_cast<s32>(text.size()));
            return true;
        }
        default: return false;  // reinit, internal data, GetSysMemoryInfo, KprintfSet
    }
}

}  // namespace ps2::iop::hle
