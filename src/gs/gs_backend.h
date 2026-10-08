// Where the GS front end (Gs) sends the work that touches GS local memory
// (M12 G0, DECISIONS #111). Gs keeps every register on the emulation thread
// and hands over, in program order, the draws, host->local transfer bytes,
// local->local copies, CLUT loads and CRTC captures; without a backend it
// does them itself, synchronously.
//
// Backends:
//   * GsThread (gs_thread.h): the software rasterizer on a front thread plus
//     raster workers - bit-identical to the synchronous path (ledger).
//   * GsNull (gs_null.h): drops everything. A diagnostic that measures the
//     emulation thread with no GS cost at all (`bench --gs=null`); never
//     deterministic against the others, refused by regress and the ledger.
//
// Contract every backend keeps:
//   * Commands take effect in the order they are issued.
//   * After sync() returns, GS memory, the CLUT, the page classes, the
//     cross-format counters and the raster statistics are final for every
//     command issued so far, and the backend touches none of them until the
//     next command.
//   * Captures come back from take_capture() in issue order with the index
//     they were issued with.
#pragma once
#include <span>

#include "common/phase.h"
#include "common/types.h"
#include "gs/gs_crtc.h"
#include "gs/gs_mem.h"
#include "gs/gs_pages.h"
#include "gs/gs_state.h"

namespace ps2::gs {

class GsBackend {
public:
    virtual ~GsBackend() = default;

    /// A drawing kick; `ok` = Rasterizer::precheck's verdict (false: only
    /// counted in stats.prims).
    virtual void draw(const Prim& p, const GsRegs& regs, bool ok) = 0;
    /// A TEX0/TEX2 write (GsMemory::clut_maybe_load).
    virtual void clut_load(u64 tex0, u64 texclut) = 0;
    /// TRXDIR 2 (GsMemory::copy_local).
    virtual void copy_local(u64 bitbltbuf, u64 trxpos, u64 trxreg) = 0;
    /// Host->local bytes: `before` is the transfer as it was before the
    /// caller advanced it over exactly `bytes`, `after` as it is now.
    virtual void image(const GsMemory::Trx& before, const GsMemory::Trx& after, std::span<const u8> bytes) = 0;
    /// A CRTC readback of the memory as of this point (Crtc::readback with
    /// `priv`); collected in order with take_capture().
    virtual void capture(const GsPriv& priv, bool odd_field, u64 index) = 0;
    /// Returns when every command so far is done (see the contract above).
    /// `wait_tag` is the bench phase tag (common/phase.h) shown while waiting.
    virtual void sync(u8 wait_tag = phase::GsWaitSync) = 0;
    /// A local->host transfer is about to read `pages` (GsMemory::trx_read):
    /// returns when those pages' words in GS memory are final for every
    /// command so far. Nothing else need be (the CLUT, the page classes and
    /// the counters wait for the next sync). M12 (DECISIONS #131): the GPU
    /// GS downloads only those pages.
    virtual void sync_read(const PageSet& pages, u8 wait_tag) {
        (void)pages;
        sync(wait_tag);
    }

    /// The oldest finished capture, if any.
    virtual bool take_capture(Frame& out, u64& index) = 0;
    /// Captures handed over and not yet taken.
    virtual u64 captures_in_flight() const = 0;
    /// Blocks until the oldest capture in flight is finished.
    virtual void wait_capture() = 0;
};

}  // namespace ps2::gs
