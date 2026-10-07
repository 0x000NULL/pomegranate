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
    X(EnumerateDeviceExtensionProperties)   \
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
    X(GetFenceStatus)              \
    X(CreateQueryPool)             \
    X(DestroyQueryPool)            \
    X(CmdResetQueryPool)           \
    X(CmdWriteTimestamp)           \
    X(GetQueryPoolResults)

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
    /// maxComputeWorkGroupInvocations (Vulkan guarantees 128).
    u32 max_group() const { return max_group_; }

    /// `host` = host-visible and coherent, mapped for its whole life;
    /// otherwise device-local (falls back to any type the buffer allows).
    /// `local` (with `host`): device-local too when the device has such a
    /// type (the BAR window, or all of VRAM with Resizable BAR), for data
    /// the CPU writes and kernels read per pixel - host-visible memory is
    /// otherwise system RAM, every load a PCIe round trip (#120).
    /// `cached` (with `host`, not `local`): host-cached memory when the
    /// device has it, for data the GPU writes and the CPU reads back
    /// (uncached reads are slow, #123).
    bool create_buffer(u64 size, VkBufferUsageFlags usage, bool host, Buffer& out, std::string* err,
                       bool local = false, bool cached = false);
    void destroy(Buffer& b);

    /// A kernel from SPIR-V words (entry point "main").
    bool create_kernel(std::span<const u32> spirv, u32 bindings, u32 push_bytes, Kernel& out, std::string* err);
    void destroy(Kernel& k);
    /// Points binding i of `k`'s set at buffers[i] (whole size).
    void bind(Kernel& k, std::span<const Buffer* const> buffers);

    /// M12 G5: a ring of kSlots primary command buffers, each with a fence.
    /// begin() records into slot(), opening with a barrier so its commands
    /// follow everything submitted before (one queue, submission order);
    /// submit() queues it without waiting and moves to the next slot, first
    /// waiting until that slot's previous submission is done - so when
    /// submit() returns, whatever the caller keeps per slot() (host-visible
    /// regions the GPU reads) is free to refill. wait_all() blocks until
    /// every submission is done; submit_wait() is submit() then wait_all().
    static constexpr u32 kSlots = 6;
    VkCommandBuffer begin();
    VkCommandBuffer cmd() const { return cmd_[cur_]; }
    u32 slot() const { return cur_; }
    bool submit(std::string* err);
    bool wait_all(std::string* err);
    bool submit_wait(std::string* err);
    /// Slot s's last submission: whether it is done, without blocking
    /// (#123), and waiting for it.
    bool slot_done(u32 s, std::string* err);
    bool wait_slot(u32 s, std::string* err);

    /// G5 diagnostics: GPU time by tag. With timers on, mark(tag) records a
    /// timestamp once everything recorded before it is done, and the time
    /// since the previous mark of the same command buffer (or its start)
    /// is added to gpu_ns(tag) when the submission is waited for. Off by
    /// default; false if the queue has no timestamps.
    static constexpr u32 kTimerTags = 16;
    static constexpr u32 kMaxMarks = 4096;  ///< per command buffer; later marks are dropped
    bool enable_timers();
    void mark(u32 tag);
    double gpu_ns(u32 tag) const { return gpu_ns_[tag]; }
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
    VkCommandBuffer cmd_[kSlots]{};
    VkFence fence_[kSlots]{};
    bool pending_[kSlots]{};  ///< submitted, not yet waited for
    u32 cur_ = 0;
    // Timers (enable_timers).
    bool timers_ = false;
    double ts_ns_ = 1.0;  ///< nanoseconds per timestamp tick
    u32 ts_bits_ = 0;
    VkQueryPool qpool_[kSlots]{};
    u32 marks_[kSlots]{};
    u8 mark_tag_[kSlots][kMaxMarks]{};
    double gpu_ns_[kTimerTags]{};
    void read_timers(u32 s);
    std::string name_;
    bool cpu_ = false;
    bool int64_ = false;
    u32 max_group_ = 128;
    // PS2EMU_VK_STATS=1 (diagnostics): the driver's statistics of every
    // kernel (registers, spills...) to stderr, via
    // VK_KHR_pipeline_executable_properties when the device has it.
    bool stats_ = false;
    PFN_vkGetPipelineExecutablePropertiesKHR exec_props_ = nullptr;
    PFN_vkGetPipelineExecutableStatisticsKHR exec_stats_ = nullptr;
};

}  // namespace ps2::gpu
