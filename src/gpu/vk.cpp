#include "gpu/vk.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <dlfcn.h>
#endif

namespace ps2::gpu {

namespace {

bool fail(std::string* err, const char* what, VkResult r = VK_SUCCESS) {
    if (err) {
        char buf[160];
        if (r != VK_SUCCESS)
            std::snprintf(buf, sizeof buf, "%s (VkResult %d)", what, static_cast<int>(r));
        else
            std::snprintf(buf, sizeof buf, "%s", what);
        *err = buf;
    }
    return false;
}

void* open_loader() {
#ifdef _WIN32
    return reinterpret_cast<void*>(LoadLibraryA("vulkan-1.dll"));
#else
    void* h = dlopen("libvulkan.so.1", RTLD_NOW | RTLD_LOCAL);
    return h ? h : dlopen("libvulkan.so", RTLD_NOW | RTLD_LOCAL);
#endif
}

void close_loader(void* h) {
    if (!h) return;
#ifdef _WIN32
    FreeLibrary(reinterpret_cast<HMODULE>(h));
#else
    dlclose(h);
#endif
}

PFN_vkGetInstanceProcAddr loader_entry(void* h) {
#ifdef _WIN32
    // void (*)(void) converts to and from any function pointer type.
    auto any = reinterpret_cast<void (*)(void)>(GetProcAddress(reinterpret_cast<HMODULE>(h), "vkGetInstanceProcAddr"));
    return reinterpret_cast<PFN_vkGetInstanceProcAddr>(any);
#else
    return reinterpret_cast<PFN_vkGetInstanceProcAddr>(dlsym(h, "vkGetInstanceProcAddr"));
#endif
}

const char* type_name(VkPhysicalDeviceType t) {
    switch (t) {
        case VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU: return "discrete";
        case VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU: return "integrated";
        case VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU: return "virtual";
        case VK_PHYSICAL_DEVICE_TYPE_CPU: return "cpu";
        default: return "other";
    }
}

int type_rank(VkPhysicalDeviceType t) {
    switch (t) {
        case VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU: return 0;
        case VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU: return 1;
        case VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU: return 2;
        case VK_PHYSICAL_DEVICE_TYPE_CPU: return 3;
        default: return 4;
    }
}

}  // namespace

std::unique_ptr<Context> Context::create(std::string* err) {
    std::unique_ptr<Context> c(new Context());
    if (!c->init(err)) return nullptr;
    return c;
}

bool Context::init(std::string* err) {
    lib_ = open_loader();
    if (!lib_) return fail(err, "no Vulkan loader (libvulkan.so.1 / vulkan-1.dll)");
    fn_.GetInstanceProcAddr = loader_entry(lib_);
    if (!fn_.GetInstanceProcAddr) return fail(err, "the Vulkan loader has no vkGetInstanceProcAddr");
#define PS2EMU_VK_LOAD(name) \
    fn_.name = reinterpret_cast<PFN_vk##name>(fn_.GetInstanceProcAddr(instance_, "vk" #name));
    PS2EMU_VK_GLOBAL(PS2EMU_VK_LOAD)
    if (!fn_.CreateInstance) return fail(err, "vkCreateInstance not found");
    u32 api = VK_API_VERSION_1_0;
    if (fn_.EnumerateInstanceVersion) fn_.EnumerateInstanceVersion(&api);
    if (api < VK_API_VERSION_1_2) return fail(err, "the Vulkan loader is older than 1.2");

    VkApplicationInfo app{};
    app.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
    app.pApplicationName = "ps2emu";
    app.pEngineName = "ps2emu";
    app.apiVersion = VK_API_VERSION_1_2;
    VkInstanceCreateInfo ici{};
    ici.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
    ici.pApplicationInfo = &app;
    if (VkResult r = fn_.CreateInstance(&ici, nullptr, &instance_); r != VK_SUCCESS)
        return fail(err, "vkCreateInstance failed", r);
    PS2EMU_VK_INSTANCE(PS2EMU_VK_LOAD)
#undef PS2EMU_VK_LOAD
    if (!fn_.EnumeratePhysicalDevices || !fn_.CreateDevice || !fn_.GetDeviceProcAddr)
        return fail(err, "missing Vulkan instance entry points");

    u32 n = 0;
    fn_.EnumeratePhysicalDevices(instance_, &n, nullptr);
    if (n == 0) return fail(err, "no Vulkan device");
    std::vector<VkPhysicalDevice> devs(n);
    fn_.EnumeratePhysicalDevices(instance_, &n, devs.data());
    // A device with a compute queue and Vulkan 1.2, by PS2EMU_VK_DEVICE or rank.
    const char* want = std::getenv("PS2EMU_VK_DEVICE");
    int best = -1, best_rank = 99;
    u32 best_family = 0;
    for (u32 i = 0; i < n; ++i) {
        VkPhysicalDeviceProperties p{};
        fn_.GetPhysicalDeviceProperties(devs[i], &p);
        if (p.apiVersion < VK_API_VERSION_1_2) continue;
        u32 nq = 0;
        fn_.GetPhysicalDeviceQueueFamilyProperties(devs[i], &nq, nullptr);
        std::vector<VkQueueFamilyProperties> qf(nq);
        fn_.GetPhysicalDeviceQueueFamilyProperties(devs[i], &nq, qf.data());
        int fam = -1;
        for (u32 q = 0; q < nq && fam < 0; ++q)
            if (qf[q].queueFlags & VK_QUEUE_COMPUTE_BIT) fam = static_cast<int>(q);
        if (fam < 0) continue;
        int rank = type_rank(p.deviceType);
        if (want && *want) {
            char* end = nullptr;
            const long idx = std::strtol(want, &end, 10);
            const bool by_index = end && *end == '\0';
            rank = (by_index ? idx == static_cast<long>(i) : std::strstr(p.deviceName, want) != nullptr) ? 0 : 99;
        }
        if (rank < best_rank) {
            best = static_cast<int>(i);
            best_rank = rank;
            best_family = static_cast<u32>(fam);
        }
    }
    if (best < 0 || best_rank == 99)
        return fail(err, want && *want ? "PS2EMU_VK_DEVICE matches no Vulkan 1.2 compute device"
                                       : "no Vulkan 1.2 device with a compute queue");
    phys_ = devs[static_cast<size_t>(best)];
    queue_family_ = best_family;
    {
        u32 nq = 0;
        fn_.GetPhysicalDeviceQueueFamilyProperties(phys_, &nq, nullptr);
        std::vector<VkQueueFamilyProperties> qf(nq);
        fn_.GetPhysicalDeviceQueueFamilyProperties(phys_, &nq, qf.data());
        ts_bits_ = qf[queue_family_].timestampValidBits;
    }
    {
        VkPhysicalDeviceProperties p{};
        fn_.GetPhysicalDeviceProperties(phys_, &p);
        ts_ns_ = p.limits.timestampPeriod;
        max_group_ = p.limits.maxComputeWorkGroupInvocations;
        char buf[VK_MAX_PHYSICAL_DEVICE_NAME_SIZE + 64];
        std::snprintf(buf, sizeof buf, "%s (%s, Vulkan %u.%u.%u)", p.deviceName, type_name(p.deviceType),
                      VK_API_VERSION_MAJOR(p.apiVersion), VK_API_VERSION_MINOR(p.apiVersion),
                      VK_API_VERSION_PATCH(p.apiVersion));
        name_ = buf;
        cpu_ = p.deviceType == VK_PHYSICAL_DEVICE_TYPE_CPU;
    }
    fn_.GetPhysicalDeviceMemoryProperties(phys_, &mem_props_);

    const float prio = 1.0f;
    VkDeviceQueueCreateInfo qci{};
    qci.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
    qci.queueFamilyIndex = queue_family_;
    qci.queueCount = 1;
    qci.pQueuePriorities = &prio;
    VkPhysicalDeviceFeatures have{};
    fn_.GetPhysicalDeviceFeatures(phys_, &have);
    VkPhysicalDeviceFeatures use{};
    use.shaderInt64 = have.shaderInt64;
    int64_ = have.shaderInt64 == VK_TRUE;
    VkDeviceCreateInfo dci{};
    dci.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
    dci.queueCreateInfoCount = 1;
    dci.pQueueCreateInfos = &qci;
    dci.pEnabledFeatures = &use;
    VkPhysicalDevicePipelineExecutablePropertiesFeaturesKHR pef{};
    const char* ext = VK_KHR_PIPELINE_EXECUTABLE_PROPERTIES_EXTENSION_NAME;
    if (const char* st = std::getenv("PS2EMU_VK_STATS"); st && *st == '1') {
        u32 ne = 0;
        fn_.EnumerateDeviceExtensionProperties(phys_, nullptr, &ne, nullptr);
        std::vector<VkExtensionProperties> exts(ne);
        fn_.EnumerateDeviceExtensionProperties(phys_, nullptr, &ne, exts.data());
        for (const VkExtensionProperties& e : exts)
            if (std::strcmp(e.extensionName, ext) == 0) stats_ = true;
        if (stats_) {
            pef.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PIPELINE_EXECUTABLE_PROPERTIES_FEATURES_KHR;
            pef.pipelineExecutableInfo = VK_TRUE;
            dci.pNext = &pef;
            dci.enabledExtensionCount = 1;
            dci.ppEnabledExtensionNames = &ext;
        } else {
            std::fprintf(stderr, "ps2emu: PS2EMU_VK_STATS: the device lacks %s\n", ext);
        }
    }
    if (VkResult r = fn_.CreateDevice(phys_, &dci, nullptr, &device_); r != VK_SUCCESS)
        return fail(err, "vkCreateDevice failed", r);
#define PS2EMU_VK_LOAD(name) \
    fn_.name = reinterpret_cast<PFN_vk##name>(fn_.GetDeviceProcAddr(device_, "vk" #name));
    PS2EMU_VK_DEVICE(PS2EMU_VK_LOAD)
#undef PS2EMU_VK_LOAD
    if (stats_) {
        exec_props_ = reinterpret_cast<PFN_vkGetPipelineExecutablePropertiesKHR>(
            fn_.GetDeviceProcAddr(device_, "vkGetPipelineExecutablePropertiesKHR"));
        exec_stats_ = reinterpret_cast<PFN_vkGetPipelineExecutableStatisticsKHR>(
            fn_.GetDeviceProcAddr(device_, "vkGetPipelineExecutableStatisticsKHR"));
        stats_ = exec_props_ && exec_stats_;
    }
#define PS2EMU_VK_CHECK(name) \
    if (!fn_.name) return fail(err, "missing Vulkan device entry point vk" #name);
    PS2EMU_VK_DEVICE(PS2EMU_VK_CHECK)
#undef PS2EMU_VK_CHECK
    fn_.GetDeviceQueue(device_, queue_family_, 0, &queue_);

    VkCommandPoolCreateInfo pci{};
    pci.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
    pci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    pci.queueFamilyIndex = queue_family_;
    if (VkResult r = fn_.CreateCommandPool(device_, &pci, nullptr, &pool_); r != VK_SUCCESS)
        return fail(err, "vkCreateCommandPool failed", r);
    VkCommandBufferAllocateInfo cai{};
    cai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    cai.commandPool = pool_;
    cai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cai.commandBufferCount = kSlots;
    if (VkResult r = fn_.AllocateCommandBuffers(device_, &cai, cmd_); r != VK_SUCCESS)
        return fail(err, "vkAllocateCommandBuffers failed", r);
    VkFenceCreateInfo fci{};
    fci.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
    for (u32 s = 0; s < kSlots; ++s)
        if (VkResult r = fn_.CreateFence(device_, &fci, nullptr, &fence_[s]); r != VK_SUCCESS)
            return fail(err, "vkCreateFence failed", r);
    return true;
}

Context::~Context() {
    if (device_) {
        fn_.DeviceWaitIdle(device_);
        for (VkFence f : fence_)
            if (f) fn_.DestroyFence(device_, f, nullptr);
        for (VkQueryPool q : qpool_)
            if (q) fn_.DestroyQueryPool(device_, q, nullptr);
        if (pool_) fn_.DestroyCommandPool(device_, pool_, nullptr);
        fn_.DestroyDevice(device_, nullptr);
    }
    if (instance_ && fn_.DestroyInstance) fn_.DestroyInstance(instance_, nullptr);
    close_loader(lib_);
}

int Context::memory_type(u32 type_bits, VkMemoryPropertyFlags want) const {
    for (u32 i = 0; i < mem_props_.memoryTypeCount; ++i)
        if ((type_bits & (1u << i)) && (mem_props_.memoryTypes[i].propertyFlags & want) == want)
            return static_cast<int>(i);
    return -1;
}

bool Context::create_buffer(u64 size, VkBufferUsageFlags usage, bool host, Buffer& out, std::string* err,
                            bool local, bool cached) {
    out = Buffer{};
    VkBufferCreateInfo bci{};
    bci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    bci.size = size;
    bci.usage = usage;
    bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (VkResult r = fn_.CreateBuffer(device_, &bci, nullptr, &out.buf); r != VK_SUCCESS)
        return fail(err, "vkCreateBuffer failed", r);
    VkMemoryRequirements req{};
    fn_.GetBufferMemoryRequirements(device_, out.buf, &req);
    const VkMemoryPropertyFlags want = host
                                           ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
                                           : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
    int type = -1;
    if (host && local) type = memory_type(req.memoryTypeBits, want | VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (type >= 0) {
        // The BAR window can be small (256 MB without Resizable BAR):
        // fall back to system memory when it is full.
        VkMemoryAllocateInfo probe{};
        probe.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        probe.allocationSize = req.size;
        probe.memoryTypeIndex = static_cast<u32>(type);
        if (fn_.AllocateMemory(device_, &probe, nullptr, &out.mem) != VK_SUCCESS) {
            out.mem = VK_NULL_HANDLE;
            type = -1;
        }
    }
    if (type < 0 && host && cached) type = memory_type(req.memoryTypeBits, want | VK_MEMORY_PROPERTY_HOST_CACHED_BIT);
    if (type < 0) type = memory_type(req.memoryTypeBits, want);
    if (type < 0 && !host) type = memory_type(req.memoryTypeBits, 0);
    if (type < 0) {
        destroy(out);
        return fail(err, "no Vulkan memory type for the buffer");
    }
    if (!out.mem) {
        VkMemoryAllocateInfo mai{};
        mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        mai.allocationSize = req.size;
        mai.memoryTypeIndex = static_cast<u32>(type);
        if (VkResult r = fn_.AllocateMemory(device_, &mai, nullptr, &out.mem); r != VK_SUCCESS) {
            destroy(out);
            return fail(err, "vkAllocateMemory failed", r);
        }
    }
    fn_.BindBufferMemory(device_, out.buf, out.mem, 0);
    out.size = size;
    if (host) {
        if (VkResult r = fn_.MapMemory(device_, out.mem, 0, VK_WHOLE_SIZE, 0, &out.map); r != VK_SUCCESS) {
            destroy(out);
            return fail(err, "vkMapMemory failed", r);
        }
    }
    return true;
}

void Context::destroy(Buffer& b) {
    if (b.map) fn_.UnmapMemory(device_, b.mem);
    if (b.buf) fn_.DestroyBuffer(device_, b.buf, nullptr);
    if (b.mem) fn_.FreeMemory(device_, b.mem, nullptr);
    b = Buffer{};
}

bool Context::create_kernel(std::span<const u32> spirv, u32 bindings, u32 push_bytes, Kernel& out,
                            std::string* err) {
    out = Kernel{};
    out.bindings = bindings;
    out.push_bytes = push_bytes;
    VkShaderModuleCreateInfo smi{};
    smi.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    smi.codeSize = spirv.size_bytes();
    smi.pCode = spirv.data();
    if (VkResult r = fn_.CreateShaderModule(device_, &smi, nullptr, &out.module); r != VK_SUCCESS)
        return fail(err, "vkCreateShaderModule failed", r);
    std::vector<VkDescriptorSetLayoutBinding> b(bindings);
    for (u32 i = 0; i < bindings; ++i) {
        b[i].binding = i;
        b[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        b[i].descriptorCount = 1;
        b[i].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    }
    VkDescriptorSetLayoutCreateInfo dli{};
    dli.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    dli.bindingCount = bindings;
    dli.pBindings = b.data();
    if (VkResult r = fn_.CreateDescriptorSetLayout(device_, &dli, nullptr, &out.set_layout); r != VK_SUCCESS) {
        destroy(out);
        return fail(err, "vkCreateDescriptorSetLayout failed", r);
    }
    VkPushConstantRange pcr{};
    pcr.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    pcr.size = push_bytes;
    VkPipelineLayoutCreateInfo pli{};
    pli.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pli.setLayoutCount = 1;
    pli.pSetLayouts = &out.set_layout;
    pli.pushConstantRangeCount = push_bytes ? 1u : 0u;
    pli.pPushConstantRanges = push_bytes ? &pcr : nullptr;
    if (VkResult r = fn_.CreatePipelineLayout(device_, &pli, nullptr, &out.layout); r != VK_SUCCESS) {
        destroy(out);
        return fail(err, "vkCreatePipelineLayout failed", r);
    }
    VkComputePipelineCreateInfo cpi{};
    cpi.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    cpi.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    cpi.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    cpi.stage.module = out.module;
    cpi.stage.pName = "main";
    cpi.layout = out.layout;
    if (stats_) cpi.flags |= VK_PIPELINE_CREATE_CAPTURE_STATISTICS_BIT_KHR;
    if (VkResult r = fn_.CreateComputePipelines(device_, VK_NULL_HANDLE, 1, &cpi, nullptr, &out.pipeline);
        r != VK_SUCCESS) {
        destroy(out);
        return fail(err, "vkCreateComputePipelines failed", r);
    }
    if (stats_) {
        VkPipelineInfoKHR pi{};
        pi.sType = VK_STRUCTURE_TYPE_PIPELINE_INFO_KHR;
        pi.pipeline = out.pipeline;
        u32 nx = 0;
        exec_props_(device_, &pi, &nx, nullptr);
        for (u32 x = 0; x < nx; ++x) {
            VkPipelineExecutableInfoKHR ei{};
            ei.sType = VK_STRUCTURE_TYPE_PIPELINE_EXECUTABLE_INFO_KHR;
            ei.pipeline = out.pipeline;
            ei.executableIndex = x;
            u32 ns = 0;
            exec_stats_(device_, &ei, &ns, nullptr);
            std::vector<VkPipelineExecutableStatisticKHR> st(ns);
            for (VkPipelineExecutableStatisticKHR& v : st) v.sType = VK_STRUCTURE_TYPE_PIPELINE_EXECUTABLE_STATISTIC_KHR;
            exec_stats_(device_, &ei, &ns, st.data());
            std::fprintf(stderr, "vk stats: kernel of %u bindings, %u push bytes:", bindings, push_bytes);
            for (const VkPipelineExecutableStatisticKHR& v : st) {
                switch (v.format) {
                    case VK_PIPELINE_EXECUTABLE_STATISTIC_FORMAT_BOOL32_KHR:
                        std::fprintf(stderr, " %s=%u", v.name, v.value.b32);
                        break;
                    case VK_PIPELINE_EXECUTABLE_STATISTIC_FORMAT_INT64_KHR:
                        std::fprintf(stderr, " %s=%lld", v.name, static_cast<long long>(v.value.i64));
                        break;
                    case VK_PIPELINE_EXECUTABLE_STATISTIC_FORMAT_UINT64_KHR:
                        std::fprintf(stderr, " %s=%llu", v.name, static_cast<unsigned long long>(v.value.u64));
                        break;
                    default:
                        std::fprintf(stderr, " %s=%g", v.name, v.value.f64);
                        break;
                }
            }
            std::fprintf(stderr, "\n");
        }
    }
    VkDescriptorPoolSize ps{};
    ps.type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    ps.descriptorCount = bindings ? bindings : 1u;
    VkDescriptorPoolCreateInfo dpi{};
    dpi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    dpi.maxSets = 1;
    dpi.poolSizeCount = 1;
    dpi.pPoolSizes = &ps;
    if (VkResult r = fn_.CreateDescriptorPool(device_, &dpi, nullptr, &out.pool); r != VK_SUCCESS) {
        destroy(out);
        return fail(err, "vkCreateDescriptorPool failed", r);
    }
    VkDescriptorSetAllocateInfo dai{};
    dai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    dai.descriptorPool = out.pool;
    dai.descriptorSetCount = 1;
    dai.pSetLayouts = &out.set_layout;
    if (VkResult r = fn_.AllocateDescriptorSets(device_, &dai, &out.set); r != VK_SUCCESS) {
        destroy(out);
        return fail(err, "vkAllocateDescriptorSets failed", r);
    }
    return true;
}

void Context::destroy(Kernel& k) {
    if (k.pool) fn_.DestroyDescriptorPool(device_, k.pool, nullptr);
    if (k.pipeline) fn_.DestroyPipeline(device_, k.pipeline, nullptr);
    if (k.layout) fn_.DestroyPipelineLayout(device_, k.layout, nullptr);
    if (k.set_layout) fn_.DestroyDescriptorSetLayout(device_, k.set_layout, nullptr);
    if (k.module) fn_.DestroyShaderModule(device_, k.module, nullptr);
    k = Kernel{};
}

void Context::bind(Kernel& k, std::span<const Buffer* const> buffers) {
    std::vector<VkDescriptorBufferInfo> info(buffers.size());
    std::vector<VkWriteDescriptorSet> w(buffers.size());
    for (size_t i = 0; i < buffers.size(); ++i) {
        info[i].buffer = buffers[i]->buf;
        info[i].offset = 0;
        info[i].range = VK_WHOLE_SIZE;
        w[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        w[i].dstSet = k.set;
        w[i].dstBinding = static_cast<u32>(i);
        w[i].descriptorCount = 1;
        w[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        w[i].pBufferInfo = &info[i];
    }
    fn_.UpdateDescriptorSets(device_, static_cast<u32>(w.size()), w.data(), 0, nullptr);
}

VkCommandBuffer Context::begin() {
    VkCommandBuffer c = cmd_[cur_];
    fn_.ResetCommandBuffer(c, 0);
    VkCommandBufferBeginInfo bi{};
    bi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    fn_.BeginCommandBuffer(c, &bi);
    barrier_all();  // after every earlier submission's writes
    if (timers_) {
        fn_.CmdResetQueryPool(c, qpool_[cur_], 0, kMaxMarks + 1);
        fn_.CmdWriteTimestamp(c, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, qpool_[cur_], 0);
        marks_[cur_] = 0;
    }
    return c;
}

bool Context::enable_timers() {
    if (timers_) return true;
    if (ts_bits_ == 0) return false;
    for (u32 s = 0; s < kSlots; ++s) {
        VkQueryPoolCreateInfo qi{};
        qi.sType = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO;
        qi.queryType = VK_QUERY_TYPE_TIMESTAMP;
        qi.queryCount = kMaxMarks + 1;
        if (fn_.CreateQueryPool(device_, &qi, nullptr, &qpool_[s]) != VK_SUCCESS) return false;
    }
    timers_ = true;
    return true;
}

void Context::mark(u32 tag) {
    if (!timers_ || marks_[cur_] == kMaxMarks) return;
    mark_tag_[cur_][marks_[cur_]] = static_cast<u8>(tag);
    ++marks_[cur_];
    fn_.CmdWriteTimestamp(cmd_[cur_], VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, qpool_[cur_], marks_[cur_]);
}

void Context::read_timers(u32 s) {
    if (!timers_ || marks_[s] == 0) return;
    static u64 t[kMaxMarks + 1];
    if (fn_.GetQueryPoolResults(device_, qpool_[s], 0, marks_[s] + 1, sizeof(u64) * (marks_[s] + 1), t,
                                sizeof(u64), VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WAIT_BIT) != VK_SUCCESS)
        return;
    const u64 mask = ts_bits_ >= 64 ? ~u64{0} : (u64{1} << ts_bits_) - 1u;
    for (u32 k = 1; k <= marks_[s]; ++k) gpu_ns_[mark_tag_[s][k - 1]] += static_cast<double>((t[k] - t[k - 1]) & mask) * ts_ns_;
    marks_[s] = 0;
}

bool Context::wait_slot(u32 s, std::string* err) {
    if (!pending_[s]) return true;
    if (VkResult r = fn_.WaitForFences(device_, 1, &fence_[s], VK_TRUE, ~u64{0}); r != VK_SUCCESS)
        return fail(err, "vkWaitForFences failed", r);
    pending_[s] = false;
    read_timers(s);
    return true;
}

bool Context::slot_done(u32 s, std::string* err) {
    if (!pending_[s]) return true;
    const VkResult r = fn_.GetFenceStatus(device_, fence_[s]);
    if (r == VK_NOT_READY) return false;
    if (r != VK_SUCCESS) return fail(err, "vkGetFenceStatus failed", r);
    return wait_slot(s, err);  // done: collects its timers
}

bool Context::submit(std::string* err) {
    VkCommandBuffer c = cmd_[cur_];
    if (VkResult r = fn_.EndCommandBuffer(c); r != VK_SUCCESS) return fail(err, "vkEndCommandBuffer failed", r);
    VkSubmitInfo si{};
    si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    si.commandBufferCount = 1;
    si.pCommandBuffers = &c;
    fn_.ResetFences(device_, 1, &fence_[cur_]);
    if (VkResult r = fn_.QueueSubmit(queue_, 1, &si, fence_[cur_]); r != VK_SUCCESS)
        return fail(err, "vkQueueSubmit failed", r);
    pending_[cur_] = true;
    cur_ = (cur_ + 1) % kSlots;
    return wait_slot(cur_, err);
}

bool Context::wait_all(std::string* err) {
    for (u32 s = 0; s < kSlots; ++s)
        if (!wait_slot(s, err)) return false;
    return true;
}

bool Context::submit_wait(std::string* err) { return submit(err) && wait_all(err); }

void Context::dispatch(const Kernel& k, std::span<const u8> push, u32 gx, u32 gy, u32 gz) {
    VkCommandBuffer c = cmd_[cur_];
    fn_.CmdBindPipeline(c, VK_PIPELINE_BIND_POINT_COMPUTE, k.pipeline);
    fn_.CmdBindDescriptorSets(c, VK_PIPELINE_BIND_POINT_COMPUTE, k.layout, 0, 1, &k.set, 0, nullptr);
    if (!push.empty())
        fn_.CmdPushConstants(c, k.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, static_cast<u32>(push.size()), push.data());
    fn_.CmdDispatch(c, gx, gy, gz);
}

void Context::barrier_all() {
    VkMemoryBarrier mb{};
    mb.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
    mb.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_TRANSFER_WRITE_BIT;
    mb.dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_TRANSFER_READ_BIT |
                       VK_ACCESS_TRANSFER_WRITE_BIT | VK_ACCESS_HOST_READ_BIT;
    fn_.CmdPipelineBarrier(cmd_[cur_], VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT,
                           VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT |
                               VK_PIPELINE_STAGE_HOST_BIT,
                           0, 1, &mb, 0, nullptr, 0, nullptr);
}

}  // namespace ps2::gpu
