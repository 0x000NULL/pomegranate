// `ps2emu gpu`: the Vulkan device the GPU GS would use, and the smoke check
// (M12 G1, gpu/smoke.h) - a 4 MB integer kernel run on it and compared with
// the host bit for bit. Exit 0 when it passes, 1 when Vulkan is missing or
// a result differs. PS2EMU_VK_DEVICE picks a device (gpu/vk.h).
// `ps2emu gpu --replay FILE` (M12 G4): one draw --gs-verify dumped
// (PS2EMU_GS_VERIFY_DUMP, gs/gs_verify.h) on the software GS and on this
// device from the same state; exit 0 when they agree.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "commands.h"
#include "gpu/smoke.h"
#include "gpu/vk.h"
#include "gs/gs_verify.h"

using namespace ps2;

int cmd_gpu(int argc, char** argv) {
    if (argc == 2 && std::string(argv[0]) == "--replay") {
        gs::DrawDump d;
        if (!d.read(argv[1])) {
            std::fprintf(stderr, "ps2emu: gpu: cannot read %s\n", argv[1]);
            return 1;
        }
        std::string report, err;
        const u32 n = gs::replay_draw(d, 64, &report, &err);
        if (n == ~0u) {
            std::fprintf(stderr, "ps2emu: gpu: %s\n", err.c_str());
            return 1;
        }
        std::fputs(report.c_str(), stdout);
        return n ? 1 : 0;
    }
    if (argc != 0) {
        std::fputs("usage: ps2emu gpu [--replay FILE]\n", stderr);
        return 2;
    }
    std::string err;
    std::unique_ptr<gpu::Context> vk = gpu::Context::create(&err);
    if (!vk) {
        std::fprintf(stderr, "ps2emu: gpu: %s\n", err.c_str());
        return 1;
    }
    std::printf("gpu: %s\n", vk->device_name().c_str());
    if (!gpu::smoke(*vk, 1u << 20, &err)) {
        std::fprintf(stderr, "ps2emu: gpu: smoke check failed: %s\n", err.c_str());
        return 1;
    }
    std::printf("gpu: smoke check ok (1048576 words, bit-identical to the host)\n");
    // M12: what one submit-and-wait costs with nothing to run (the floor of
    // every --gs gpu flush), median of 200; host timing, frontend only.
    std::vector<double> us;
    for (int i = 0; i < 200; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        vk->begin();
        if (!vk->submit_wait(&err)) {
            std::fprintf(stderr, "ps2emu: gpu: %s\n", err.c_str());
            return 1;
        }
        us.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count());
    }
    std::sort(us.begin(), us.end());
    std::printf("gpu: empty submit+wait %.0f us median (%.0f-%.0f)\n", us[100], us[0], us[199]);
    return 0;
}
