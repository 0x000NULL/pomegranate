// Vulkan plumbing (M12 G1, gpu/vk.h): the loader opens, a compute device is
// chosen, and an integer kernel's results equal the host's bit for bit -
// through host-visible buffers and through a device-local one with copies.
// The `vulkan` ctest runs these (lavapipe in the build container); `unit`
// excludes them, so a host without Vulkan still passes the fast tests.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "gpu/smoke.h"
#include "gpu/vk.h"
#include "shaders/smoke.spv.h"

using namespace ps2;

namespace {

struct Push {
    u32 k, n;
};

std::span<const u32> smoke_code() { return {smoke_spv, sizeof smoke_spv / sizeof smoke_spv[0]}; }

std::vector<u32> input(u32 n) {
    std::vector<u32> v(n);
    u32 s = 0x9E3779B9u;
    for (u32& x : v) {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        x = s;
    }
    return v;
}

}  // namespace

TEST_CASE("GPU vk: a compute device opens") {
    std::string err;
    std::unique_ptr<gpu::Context> vk = gpu::Context::create(&err);
    INFO(err);
    REQUIRE(vk);
    MESSAGE("device: " << vk->device_name());
}

TEST_CASE("GPU vk: an integer kernel over host-visible buffers equals the host") {
    std::string err;
    std::unique_ptr<gpu::Context> vk = gpu::Context::create(&err);
    INFO(err);
    REQUIRE(vk);
    const u32 n = 100'003;  // not a multiple of the group size
    const std::vector<u32> in = input(n);
    gpu::Buffer a, b;
    REQUIRE(vk->create_buffer(n * 4u, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, a, &err));
    REQUIRE(vk->create_buffer(n * 4u, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, b, &err));
    std::memcpy(a.map, in.data(), n * 4u);
    std::memset(b.map, 0, n * 4u);
    gpu::Kernel k;
    REQUIRE(vk->create_kernel(smoke_code(), 2, sizeof(Push), k, &err));
    const gpu::Buffer* bufs[2] = {&a, &b};
    vk->bind(k, bufs);
    const Push p{0xDEADBEEFu, n};
    vk->begin();
    vk->dispatch(k, std::span<const u8>(reinterpret_cast<const u8*>(&p), sizeof p), (n + 63u) / 64u);
    vk->barrier_all();
    REQUIRE(vk->submit_wait(&err));
    const u32* out = static_cast<const u32*>(b.map);
    u32 bad = 0;
    for (u32 i = 0; i < n; ++i)
        if (out[i] != in[i] * 3u + 0xDEADBEEFu) ++bad;
    CHECK(bad == 0);
    vk->destroy(k);
    vk->destroy(a);
    vk->destroy(b);
}

TEST_CASE("GPU vk: the smoke check (4 MB through a device-local buffer) passes") {
    std::string err;
    std::unique_ptr<gpu::Context> vk = gpu::Context::create(&err);
    INFO(err);
    REQUIRE(vk);
    const bool ok = gpu::smoke(*vk, 1u << 20, &err);
    INFO(err);
    CHECK(ok);
}
