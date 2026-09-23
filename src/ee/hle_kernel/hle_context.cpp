#include "ee/hle_kernel/hle_context.h"

#include "common/savestate.h"

namespace ps2::ee {

void ThreadContext::save(const EeState& s, Site site) {
    for (unsigned i = 0; i < 32; ++i) gpr[i] = s.gpr[i];
    hi = s.hi;
    lo = s.lo;
    sa = s.sa;
    pc = resume_pc(s, site);
    for (unsigned i = 0; i < 32; ++i) fpr[i] = s.cop1.fpr[i];
    acc = s.cop1.acc;
    fcr31 = s.cop1.fcr31;
}

void ThreadContext::restore(EeState& s, Site site) const {
    for (unsigned i = 0; i < 32; ++i) s.gpr[i] = gpr[i];
    s.gpr[0] = u128{};
    s.hi = hi;
    s.lo = lo;
    s.sa = sa;
    for (unsigned i = 0; i < 32; ++i) s.cop1.fpr[i] = fpr[i];
    s.cop1.acc = acc;
    s.cop1.fcr31 = fcr31;
    redirect(s, pc, site);
}

void ThreadContext::serialize(Stream& st) {
    for (auto& g : gpr) st.quad(g);
    st.quad(hi);
    st.quad(lo);
    st.value(sa);
    st.value(pc);
    st.array(fpr);
    st.value(acc);
    st.value(fcr31);
}

}  // namespace ps2::ee
