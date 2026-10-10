// `--gs-verify` (M12 G4, DECISIONS #137): a backend under test checked
// against the software GS on every frame of a whole-machine run.
//
// VerifyGs wraps the backend under test (the GPU GS) and a reference: a
// GsThread over its own GsMemory and Rasterizer. Every command Gs hands over
// goes to both, in the same order. The machine sees only the backend under
// test - its memory is the machine's GsMemory, its captures are the frames
// shown - so a verified run behaves exactly as one without the check, apart
// from the waits the checks add.
//
// The check. Every `every` captures (each VblankStart), before handing the
// capture over, both sides sync and then must agree on the whole GS state a
// save state holds (GsMemory::serialize: the 4 MB, the CLUT, CBP0/1, the
// page classes, the cross-format tracking) and on the raster statistics.
// Every capture taken is compared with the reference's capture of the same
// frame, pixel for pixel. The first mismatch is kept as a one-line report;
// the reference is then re-seeded from the machine's state, so a later
// mismatch is a new one, not the first one again.
//
// PS2EMU_GS_VERIFY_FRAME=F (a diagnostic): in frame F both sides also sync
// and compare after every draw, and the first draw after which they differ
// is printed with its vertices, its context and global registers and, for
// the GPU GS, where it ran; PS2EMU_GS_VERIFY_DUMP=FILE (default
// gs-verify-draw.bin) receives that draw - the GS state before it, the prim
// and the registers - for the replay test in tests/unit/gs_thread_test.cpp
// ("GPU GS: replay a --gs-verify draw dump").
//
// Reset and state load change the machine's GsMemory behind the backends'
// backs (after a sync, gs_backend.h); Machine calls adopt() after them.
// Nothing here is saved: like every backend, it is derived state.
#pragma once
#include <memory>
#include <string>
#include <vector>

#include "gs/gs_backend.h"
#include "gs/gs_raster.h"

namespace ps2::gs {

class GsThread;
class GpuGs;

class VerifyGs final : public GsBackend {
public:
    /// `test` draws into `mem` / `raster` (the machine's); the reference
    /// runs `workers` raster workers (at least 1). Checks every `every`
    /// captures (>= 1).
    VerifyGs(std::unique_ptr<GsBackend> test, GsMemory& mem, Rasterizer& raster, unsigned workers, u64 every);
    ~VerifyGs() override;
    VerifyGs(const VerifyGs&) = delete;
    VerifyGs& operator=(const VerifyGs&) = delete;

    void draw(const Prim& p, const GsRegs& regs, bool ok) override;
    void clut_load(u64 tex0, u64 texclut) override;
    void copy_local(u64 bitbltbuf, u64 trxpos, u64 trxreg) override;
    void image(const GsMemory::Trx& before, const GsMemory::Trx& after, std::span<const u8> bytes) override;
    void capture(const GsPriv& priv, bool odd_field, u64 index) override;
    void sync(u8 wait_tag = phase::GsWaitSync) override;
    void sync_read(const PageSet& pages, u8 wait_tag) override;
    bool take_capture(Frame& out, u64& index) override;
    u64 captures_in_flight() const override;
    void wait_capture() override;

    /// The machine's GsMemory and raster statistics changed after a sync
    /// (reset, state load): the reference takes them over.
    void adopt();

    GsBackend& test() { return *test_; }
    /// State checks and frame comparisons made, and those that failed.
    u64 checks() const { return checks_; }
    u64 frames_compared() const { return frames_; }
    u64 mismatches() const { return mismatches_; }
    /// The first mismatch, one line; empty while there is none.
    const std::string& first() const { return first_; }
    /// Check build tests: flips one bit of the reference's memory at `byte`
    /// (after a sync), so the next check must report that page.
    void corrupt_reference(u32 byte);
    /// The GPU GS under test, for PS2EMU_GS_VERIFY_FRAME's report.
    void set_gpu(const GpuGs* g) { gpu_ = g; }

private:
    void check_state(u64 frame);
    void check_draw(const Prim& p, const GsRegs& regs);
    void fail(std::string what);

    std::unique_ptr<GsBackend> test_;
    GsMemory& mem_;
    Rasterizer& raster_;
    std::unique_ptr<GsMemory> ref_mem_;
    std::unique_ptr<Rasterizer> ref_raster_;
    std::unique_ptr<GsThread> ref_;
    u64 every_;
    u64 captures_ = 0;    ///< captures handed over
    u64 draws_ = 0;       ///< draws since the last state check
    u64 last_check_ = 0;  ///< frame of the last state check
    u64 checks_ = 0, frames_ = 0, mismatches_ = 0;
    std::string first_;
    const GpuGs* gpu_ = nullptr;
    u64 frame_ = 0;          ///< the frame being drawn (last capture index + 1)
    u64 draw_frame_ = 0;     ///< PS2EMU_GS_VERIFY_FRAME (0 = off)
    u64 frame_draws_ = 0;    ///< draws so far in draw_frame_
    bool draw_found_ = false;
    std::vector<u8> pre_;    ///< GsMemory state before the next draw of draw_frame_
};

/// A PS2EMU_GS_VERIFY_DUMP file: "GSVD", u32 version 1, Prim, GsRegs::r,
/// GsRegs::q, u64 length + the GsMemory stream before the draw.
struct DrawDump {
    Prim prim;
    GsRegs regs;
    std::vector<u8> mem;  ///< GsMemory::serialize stream
    bool write(const char* path) const;
    bool read(const char* path);
};

/// Runs a DrawDump's draw from its state on the synchronous GS and on the
/// GPU GS: the number of frame pixels that differ (inside the scissor), the
/// first `max_lines` of them in `report`; ~0u (and `err`) without a device.
/// `ps2emu gpu --replay FILE` and the replay test.
u32 replay_draw(const DrawDump& d, unsigned max_lines, std::string* report, std::string* err);

}  // namespace ps2::gs
