// The GPU smoke check (M12 G1): runs gpu/shaders/smoke.comp over `n` words,
// uploaded to a device-local buffer and read back, and compares every result
// with the host's. `ps2emu gpu` and the vulkan tests use it.
#pragma once
#include <string>

#include "common/types.h"
#include "gpu/vk.h"

namespace ps2::gpu {

/// True if all `n` results match; else false with `err` saying why (a
/// Vulkan failure, or how many words differed and the first one).
bool smoke(Context& vk, u32 n, std::string* err);

}  // namespace ps2::gpu
