// The GPU GS backend (M12, DECISIONS #111): `--gs gpu`. GS local memory
// lives in a Vulkan storage buffer and the work Gs hands over (gs_backend.h)
// runs as compute kernels, giving the same bits as the software GS - the
// ledger, regress and save states are unchanged by it.
//
// G2 (this stage): host->local transfers and local->local copies run on the
// GPU; draws, CLUT loads and CRTC captures still run on the CPU through the
// reference code (Rasterizer, GsMemory, Crtc) over the machine's GsMemory,
// which stays the mirror the rest of the emulator reads (downloads, save
// states, state_hash, the accessors).
//
// Page ownership. Every 8 KB page is current on the CPU, on the GPU, or on
// both. A GPU op first uploads the pages it touches that only the CPU holds
// (their words and layout class), then its writes leave those pages newer
// on the GPU. A CPU op first downloads every page newer on the GPU. After a
// CPU draw every page counts as newer on the CPU (draws are not yet tracked
// by page), and after sync() too: the emulator may change the mirror then
// (state load, reset). So whichever side runs an op sees memory as the one
// synchronous GS would - every result is the reference's.
//
// Exactness of the kernels. A transfer runs on the GPU only when its pixels
// map to distinct memory bits (no 2048 wrap, x inside the buffer width, page
// rows not wrapping the 4 MB: then pixel -> bits is one to one) and a copy
// also only when its source pages are not among its destination pages;
// anything else runs on the CPU (GsMemory's own loops, in their order).
//
// Synchronous: everything runs on the emulation thread (a GPU queue thread is
// G5's). Commands are recorded into one command buffer and submitted when the
// CPU needs memory or the staging buffer is full.
#pragma once
#include <deque>
#include <memory>
#include <string>

#include "gpu/vk.h"
#include "gs/gs_backend.h"
#include "gs/gs_crtc.h"
#include "gs/gs_mem.h"
#include "gs/gs_pages.h"
#include "gs/gs_raster.h"

namespace ps2::gs {

class GpuGs final : public GsBackend {
public:
    /// nullptr and `err` set when there is no usable Vulkan device.
    static std::unique_ptr<GpuGs> create(GsMemory& mem, Rasterizer& raster, std::string* err);
    ~GpuGs() override;
    GpuGs(const GpuGs&) = delete;
    GpuGs& operator=(const GpuGs&) = delete;

    void draw(const Prim& p, const GsRegs& regs, bool ok) override;
    void clut_load(u64 tex0, u64 texclut) override;
    void copy_local(u64 bitbltbuf, u64 trxpos, u64 trxreg) override;
    void image(const GsMemory::Trx& before, const GsMemory::Trx& after, std::span<const u8> bytes) override;
    void capture(const GsPriv& priv, bool odd_field, u64 index) override;
    void sync(u8 wait_tag = phase::GsWaitSync) override;
    bool take_capture(Frame& out, u64& index) override;
    u64 captures_in_flight() const override { return caps_.size(); }
    void wait_capture() override {}

    const std::string& device_name() const { return vk_->device_name(); }

    /// Host-side counters (bench --gs-stats).
    struct Diag {
        u64 gpu_images = 0, cpu_images = 0;  ///< transfer chunks by where they ran
        u64 gpu_copies = 0, cpu_copies = 0;
        u64 submits = 0;
        u64 pages_up = 0, pages_down = 0;
    };
    const Diag& diag() const { return diag_; }

private:
    GpuGs(GsMemory& mem, Rasterizer& raster) : mem_(mem), raster_(raster) {}
    bool init(std::string* err);

    /// The command buffer, begun if it is not.
    void record();
    /// Submits what is recorded and waits.
    void flush();
    /// Every page newer on the GPU into the mirror (words and classes).
    void to_cpu();
    /// Records uploads of the pages in `ps` the GPU does not hold.
    void to_gpu(const PageSet& ps);
    /// Room for `n` bytes in the staging buffer (flushing if it is full);
    /// returns the offset.
    u64 stage(u64 n);
    /// Records the open transfer's dispatch (chunks are coalesced until a
    /// different command, a different transfer or a full staging buffer).
    void flush_image();

    GsMemory& mem_;
    Rasterizer& raster_;
    Crtc crtc_;
    std::unique_ptr<gpu::Context> vk_;
    gpu::Buffer vram_, classes_, lut_, staging_, readback_;
    gpu::Kernel upload_k_, copy_k_;
    u32 lut_off_[8]{};  ///< per swizzle layout (swz::kLayouts), into lut_
    bool recording_ = false;
    u64 staged_ = 0;
    PageSet gpu_newer_;  ///< the GPU holds the newest data
    PageSet cpu_only_;   ///< the GPU's copy is stale
    // The open host->local transfer: its bytes staged at img_off_.
    bool img_open_ = false;
    GsMemory::Trx img_before_, img_after_;
    u64 img_off_ = 0, img_len_ = 0;
    PageSet img_dst_;
    struct Capture {
        Frame frame;
        u64 index = 0;
    };
    std::deque<Capture> caps_;
    Diag diag_;
};

}  // namespace ps2::gs
