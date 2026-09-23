#include "gs/gs_state.h"

#include "common/savestate.h"
#include "ee/ee_regs.h"

namespace ps2::gs {

GsRegs::Ctx GsRegs::ctx(unsigned c) const {
    namespace R = ::ps2::ee::gs::reg;
    const u32 k = c ? 1u : 0u;
    return Ctx{r[R::XYOFFSET_1 + k], r[R::SCISSOR_1 + k], r[R::TEX0_1 + k],   r[R::TEX1_1 + k], r[R::TEX2_1 + k],
               r[R::CLAMP_1 + k],    r[R::MIPTBP1_1 + k], r[R::MIPTBP2_1 + k], r[R::ALPHA_1 + k], r[R::TEST_1 + k],
               r[R::FBA_1 + k],      r[R::FRAME_1 + k],   r[R::ZBUF_1 + k]};
}

void GsRegs::serialize(Stream& s) {
    if (!s.section_begin("GSRG", 1)) return;
    for (u64& v : r) s.value(v);
    s.value(q);
    s.section_end();
}

void GsPriv::serialize(Stream& s) {
    if (!s.section_begin("GSPR", 1)) return;
    s.value(pmode);
    s.value(smode1);
    s.value(smode2);
    s.value(srfsh);
    s.value(synch1);
    s.value(synch2);
    s.value(syncv);
    for (u64& v : dispfb) s.value(v);
    for (u64& v : display) s.value(v);
    s.value(extbuf);
    s.value(extdata);
    s.value(extwrite);
    s.value(bgcolor);
    s.value(csr);
    s.value(imr);
    s.value(busdir);
    s.value(siglblid);
    s.section_end();
}

}  // namespace ps2::gs
