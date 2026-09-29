// The seam between the EE's COP2 (macro mode, ee_cop2.cpp) and the VU
// micro-mode cores (vu/vu.h, M5). The EE core holds an optional pointer;
// with none attached (unit tests of the bare core) COP2 behaves as at M1:
// VU0 never runs, VCALLMS is counted and skipped, VPU_STAT reads the stored
// value.
//
// Every call that exposes VU state to the EE first catches both units up to
// the EE clock (`sync`), so the EE never observes a VU that is behind it.
#pragma once
#include "common/types.h"

namespace ps2::ee {

class Cop2Host {
public:
    virtual ~Cop2Host() = default;
    /// Run VU0 and VU1 up to EE cycle `now`.
    virtual void sync(Cycles now) = 0;
    /// VU0 is executing a micro program (BC2 condition, interlock).
    virtual bool vu0_busy() const = 0;
    /// The COP2 interlock: run VU0 until its program ends (bounded, counted).
    virtual void vu0_wait() = 0;
    /// The QMTC2.I / CTC2.I interlock: run VU0 until it executes a pair with
    /// the M bit or its program ends (bounded, counted).
    virtual void vu0_wait_mbit() = 0;
    /// VCALLMS / VCALLMSR: start VU0 at instruction-pair index `pc`.
    virtual void vu0_start(u32 pc) = 0;
    /// CTC2 CMSAR1: start VU1 at instruction-pair index `pc`.
    virtual void vu1_start(u32 pc) = 0;
    /// CTC2 FBRST (bits 0..3 VU0, 8..11 VU1).
    virtual void write_fbrst(u32 v) = 0;
    /// CFC2 VPU_STAT (bits 0..5 VU0, 8..13 VU1).
    virtual u32 vpu_stat() const = 0;
};

}  // namespace ps2::ee
