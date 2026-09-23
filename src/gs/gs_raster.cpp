// Software rasterizer (lane R). Step 0: counts prims only.
#include "gs/gs_raster.h"

#include "common/counters.h"
#include "common/log.h"
#include "gs/gs_mem.h"

namespace ps2::gs {

Rasterizer::~Rasterizer() = default;

void Rasterizer::draw(const Prim& p, const GsRegs&, GsMemory&) {
    if (p.type < 7) ++stats.prims[p.type];
    STUB("gs.raster", "draw (lane R)");
}

}  // namespace ps2::gs
