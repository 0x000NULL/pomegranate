// Vulkan for the GPU GS (M12 G1, DECISIONS #111): the loader, one compute
// device and the few objects the GPU backend needs. Nothing links against
// Vulkan: the loader library (libvulkan.so.1 / vulkan-1.dll) is opened at
// run time and every entry point comes through vkGetInstanceProcAddr /
// vkGetDeviceProcAddr, so a host without Vulkan still runs the software
// renderer and `--gs=gpu` reports why it cannot start.
//
// Compute only: no window system integration, no graphics pipeline. The
// frontends keep presenting through SDL_Renderer; the GPU GS hands back CRTC
// frames like the software one (gs_backend.h).
//
// Device choice: PS2EMU_VK_DEVICE=<index> or a substring of the device name
// picks one; otherwise the first discrete GPU, else integrated, else virtual,
// else CPU (Mesa's lavapipe, what the Docker tests use).
//
// Errors: every create function returns false / an invalid object and fills
// `err`; nothing throws (the project builds without exceptions).
#pragma once
#define VK_NO_PROTOTYPES
#include <vulkan/vulkan.h>

#include <memory>
#include <span>
#include <string>

#include "common/types.h"

namespace ps2::gpu {

// Entry points, by level. X(name) expands to PFN_vk##name name.
#define PS2EMU_VK_GLOBAL(X) \
    X(CreateInstance)       \
    X(EnumerateInstanceVersion)
#define PS2EMU_VK_INSTANCE(X)               \
    X(DestroyInstance)                      \
    X(EnumeratePhysicalDevices)             \
    X(GetPhysicalDeviceProperties)          \
    X(GetPhysicalDeviceQueueFamilyProperties) \
    X(GetPhysicalDeviceMemoryProperties)    \
    X(GetPhysicalDeviceFeatures)            \
    X(CreateDevice)                         \
    X(GetDeviceProcAddr)
#define PS2EMU_VK_DEVICE(X)        \
    X(DestroyDevice)               \
    X(GetDeviceQueue)              \
    X(QueueSubmit)                 \
    X(QueueWaitIdle)               \
    X(DeviceWaitIdle)              \
    X(CreateBuffer)                \
    X(DestroyBuffer)               \
    X(GetBufferMemoryRequirements) \
    X(AllocateMemory)              \
    X(FreeMemory)                  \
    X(BindBufferMemory)            \
    X(MapMemory)                   \
    X(UnmapMemory)                 \
    X(CreateShaderModule)          \
    X(DestroyShaderModule)         \
    X(CreateDescriptorSetLayout)   \
    X(DestroyDescriptorSetLayout)  \
    X(CreatePipelineLayout)        \
    X(DestroyPipelineLayout)       \
    X(CreateComputePipelines)      \
    X(DestroyPipeline)             \
    X(CreateDescriptorPool)        \
    X(DestroyDescriptorPool)       \
    X(AllocateDescriptorSets)      \
    X(UpdateDescriptorSets)        \
    X(CreateCommandPool)           \
    X(DestroyCommandPool)          \
    X(AllocateCommandBuffers)      \
    X(ResetCommandBuffer)          \
    X(BeginCommandBuffer)          \
    X(EndCommandBuffer)            \
    X(CmdBindPipeline)             \
    X(CmdBindDescriptorSets)       \
    X(CmdPushConstants)            \
    X(CmdDispatch)                 \
    X(CmdPipelineBarrier)          \
    X(CmdCopyBuffer)               \
    X(CmdFillBuffer)               \
    X(CreateFence)                 \
    X(DestroyFence)                \
    X(ResetFences)                 \
    X(WaitForFences)               \
    X(GetFenceStatus)

struct VkFns {
    PFN_vkGetInstanceProcAddr GetInstanceProcAddr = nullptr;
#define PS2EMU_VK_MEMBER(name) PFN_vk##name name = nullptr;
    PS2EMU_VK_GLOBAL(PS2EMU_VK_MEMBER)
    PS2EMU_VK_INSTANCE(PS2EMU_VK_MEMBER)
    PS2EMU_VK_DEVICE(PS2EMU_VK_MEMBER)
#undef PS2EMU_VK_MEMBER
};

/// A buffer with its own memory. Host-visible buffers stay mapped (`map`).
struct Buffer {
    VkBuffer buf = VK_NULL_HANDLE;
    VkDeviceMemory mem = VK_NULL_HANDLE;
    u64 size = 0;
    void* map = nullptr;
    bool valid() const { return buf != VK_NULL_HANDLE; }
};

/// A compute pipeline over `bindings` storage buffers (set 0, bindings
/// 0..n-1) with `push_bytes` of push constants, plus one descriptor set.
struct Kernel {
    VkShaderModule module = VK_NULL_HANDLE;
    VkDescriptorSetLayout set_layout = VK_NULL_HANDLE;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    VkPipeline pipeline = VK_NULL_HANDLE;
    VkDescriptorPool pool = VK_NULL_HANDLE;
    VkDescriptorSet set = VK_NULL_HANDLE;
    u32 bindings = 0;
    u32 push_bytes = 0;
    bool valid() const { return pipeline != VK_NULL_HANDLE; }
};

class Context {
public:
    /// Opens the loader, makes an instance and a device with one compute
    /// queue. nullptr and `err` set if any step fails.
    static std::unique_ptr<Context> create(std::string* err);
    ~Context();
    Context(const Context&) = delete;
    Context& operator=(const Context&) = delete;

    const VkFns& fn() const { return fn_; }
    VkDevice device() const { return device_; }
    /// "<name> (<type>, Vulkan a.b.c)" of the device in use.
    const std::string& device_name() const { return name_; }
    bool is_cpu() const { return cpu_; }
    /// M12 G3: the device runs 64-bit integer shader arithmetic
    /// (shaderInt64, enabled when present); the draw kernels need it.
    bool int64() const { return int64_; }

    /// `host` = host-visible and coherent, mapped for its whole life;
    /// otherwise device-local (falls back to any type the buffer allows).
    bool create_buffer(u64 size, VkBufferUsageFlags usage, bool host, Buffer& out, std::string* err);
    void destroy(Buffer& b);

    /// A kernel from SPIR-V words (entry point "main").
    bool create_kernel(std::span<const u32> spirv, u32 bindings, u32 push_bytes, Kernel& out, std::string* err);
    void destroy(Kernel& k);
    /// Points binding i of `k`'s set at buffers[i] (whole size).
    void bind(Kernel& k, std::span<const Buffer* const> buffers);

    /// One primary command buffer recorded and submitted at a time:
    /// begin(), record through cmd(), then submit_wait() (fence, blocking).
    VkCommandBuffer begin();
    VkCommandBuffer cmd() const { return cmd_; }
    bool submit_wait(std::string* err);
    /// Records a dispatch of `k` with `push` as its push constants.
    void dispatch(const Kernel& k, std::span<const u8> push, u32 gx, u32 gy = 1, u32 gz = 1);
    /// Every earlier shader write visible to later shader reads and
    /// transfers, and every earlier transfer to later shaders.
    void barrier_all();

private:
    Context() = default;
    bool init(std::string* err);
    int memory_type(u32 type_bits, VkMemoryPropertyFlags want) const;

    void* lib_ = nullptr;
    VkFns fn_;
    VkInstance instance_ = VK_NULL_HANDLE;
    VkPhysicalDevice phys_ = VK_NULL_HANDLE;
    VkDevice device_ = VK_NULL_HANDLE;
    VkQueue queue_ = VK_NULL_HANDLE;
    u32 queue_family_ = 0;
    VkPhysicalDeviceMemoryProperties mem_props_{};
    VkCommandPool pool_ = VK_NULL_HANDLE;
    VkCommandBuffer cmd_ = VK_NULL_HANDLE;
    VkFence fence_ = VK_NULL_HANDLE;
    std::string name_;
    bool cpu_ = false;
    bool int64_ = false;
};

}  // namespace ps2::gpu
