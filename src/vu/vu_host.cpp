#include "vu/vu_host.h"

namespace ps2::vu {

void VuHost::sync(Cycles now) {
    vu0_.run_to(now);
    vu1_.run_to(now);
}

void VuHost::vu0_wait() { vu0_.run_to_idle(); }

void VuHost::vu0_wait_mbit() { vu0_.run_to_mbit(); }

void VuHost::vu0_start(u32 pc) { vu0_.start(pc); }

void VuHost::vu1_start(u32 pc) {
    // CMSAR1 while VU1 runs: the hardware ignores the write until the
    // program ends (TODO(verify)); modelled as "wait, then start".
    if (vu1_.busy()) vu1_.run_to_idle();
    vu1_.start(pc);
}

void VuHost::write_fbrst(u32 v) {
    vu0_.write_fbrst(v & 0xFu);
    vu1_.write_fbrst((v >> 8) & 0xFu);
}

u32 VuHost::vpu_stat() const { return vu0_.vpu_stat() | (vu1_.vpu_stat() << 8); }

}  // namespace ps2::vu
