#include "gpu/smoke.h"

#include <cstdio>
#include <cstring>
#include <vector>

#include "shaders/smoke.spv.h"

namespace ps2::gpu {

bool smoke(Context& vk, u32 n, std::string* err) {
    struct Push {
        u32 k, n;
    };
    std::vector<u32> in(n);
    u32 s = 0x9E3779B9u;
    for (u32& x : in) {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        x = s;
    }
    const u64 bytes = u64{n} * 4u;
    const VkBufferUsageFlags dev_use = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
                                       VK_BUFFER_USAGE_TRANSFER_DST_BIT;
    Buffer up, src, dst, down;
    Kernel k;
    bool ok = vk.create_buffer(bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, up, err) &&
              vk.create_buffer(bytes, dev_use, false, src, err) && vk.create_buffer(bytes, dev_use, false, dst, err) &&
              vk.create_buffer(bytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true, down, err) &&
              vk.create_kernel(std::span<const u32>(smoke_spv, sizeof smoke_spv / sizeof smoke_spv[0]), 2,
                               sizeof(Push), k, err);
    if (ok) {
        std::memcpy(up.map, in.data(), bytes);
        const Buffer* bufs[2] = {&src, &dst};
        vk.bind(k, bufs);
        const Push p{0xDEADBEEFu, n};
        VkCommandBuffer cb = vk.begin();
        const VkBufferCopy whole{0, 0, bytes};
        vk.fn().CmdCopyBuffer(cb, up.buf, src.buf, 1, &whole);
        vk.barrier_all();
        vk.dispatch(k, std::span<const u8>(reinterpret_cast<const u8*>(&p), sizeof p), (n + 63u) / 64u);
        vk.barrier_all();
        vk.fn().CmdCopyBuffer(cb, dst.buf, down.buf, 1, &whole);
        vk.barrier_all();
        ok = vk.submit_wait(err);
    }
    if (ok) {
        const u32* out = static_cast<const u32*>(down.map);
        u32 bad = 0, first = 0;
        for (u32 i = 0; i < n; ++i)
            if (out[i] != in[i] * 3u + 0xDEADBEEFu && bad++ == 0) first = i;
        if (bad) {
            if (err) {
                char buf[128];
                std::snprintf(buf, sizeof buf, "%u of %u words differ, the first at %u: %08x, expected %08x", bad, n,
                              first, out[first], in[first] * 3u + 0xDEADBEEFu);
                *err = buf;
            }
            ok = false;
        }
    }
    vk.destroy(k);
    for (Buffer* b : {&up, &src, &dst, &down}) vk.destroy(*b);
    return ok;
}

}  // namespace ps2::gpu
