// VuHost: the EE COP2's view of both VU cores (ee/ee_cop2_host.h), owned by
// the Machine. Also the place the Machine's run loop calls to advance both
// units (`sync`).
#pragma once
#include "ee/ee_cop2_host.h"
#include "vu/vu.h"

namespace ps2::vu {

class VuHost final : public ee::Cop2Host {
public:
    VuHost(Vu& vu0, Vu& vu1) : vu0_(vu0), vu1_(vu1) {}

    void sync(Cycles now) override;
    bool vu0_busy() const override { return vu0_.busy(); }
    void vu0_wait() override;
    void vu0_wait_mbit() override;
    void vu0_start(u32 pc) override;
    void vu1_start(u32 pc) override;
    void write_fbrst(u32 v) override;
    u32 vpu_stat() const override;

private:
    Vu& vu0_;
    Vu& vu1_;
};

}  // namespace ps2::vu
