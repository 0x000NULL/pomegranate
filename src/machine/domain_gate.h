// M9 wave 6: gates in front of the VU1 domain's EE-side registers and
// memory. Each wrapper forwards every access unchanged to the real device
// after calling `before(self, kind)`. Stage 0 only counts the touches
// (common/sync_probe.h); a VU1 host thread would catch the domain up there.
// Machine installs them in place of the plain devices only while the probe
// is on, so the normal path is untouched.
#pragma once
#include <cstring>

#include "common/bus.h"
#include "common/sync_probe.h"
#include "ee/io_device.h"

namespace ps2 {

using GateFn = void (*)(void* self, probe::Touch kind);

/// An EE register block (hub route) behind a gate.
class GateIo final : public ee::IoDevice {
public:
    GateIo(ee::IoDevice& dev, const char* name, probe::Touch kind, GateFn fn, void* self)
        : dev_(dev), name_(name), kind_(kind), fn_(fn), self_(self) {}
    u32 read32(u32 addr) override {
        fn_(self_, kind_);
        return dev_.read32(addr);
    }
    void write32(u32 addr, u32 value) override {
        fn_(self_, kind_);
        dev_.write32(addr, value);
    }
    void write_narrow(u32 addr, unsigned bytes, u32 value) override {
        fn_(self_, kind_);
        dev_.write_narrow(addr, bytes, value);
    }
    void write128(u32 addr, const u128& v) override {
        fn_(self_, kind_);
        dev_.write128(addr, v);
    }
    void read128(u32 addr, u128& out) override {
        fn_(self_, kind_);
        dev_.read128(addr, out);
    }
    const char* name() const override { return name_; }

private:
    ee::IoDevice& dev_;
    const char* name_;
    probe::Touch kind_;
    GateFn fn_;
    void* self_;
};

/// A bus MMIO handler (the GS privileged page) behind a gate.
class GateMmio final : public MmioHandler {
public:
    GateMmio(MmioHandler& dev, const char* name, probe::Touch kind, GateFn fn, void* self)
        : dev_(dev), name_(name), kind_(kind), fn_(fn), self_(self) {}
    u64 read(u32 phys, unsigned bytes) override {
        fn_(self_, kind_);
        return dev_.read(phys, bytes);
    }
    void write(u32 phys, unsigned bytes, u64 value) override {
        fn_(self_, kind_);
        dev_.write(phys, bytes, value);
    }
    void read128(u32 phys, u128& out) override {
        fn_(self_, kind_);
        dev_.read128(phys, out);
    }
    void write128(u32 phys, const u128& v) override {
        fn_(self_, kind_);
        dev_.write128(phys, v);
    }
    const char* name() const override { return name_; }

private:
    MmioHandler& dev_;
    const char* name_;
    probe::Touch kind_;
    GateFn fn_;
    void* self_;
};

/// VU1 micro or data memory as an MMIO range: plain loads and stores into
/// the same host buffer the fixed map would have pointed at, after the gate.
class GateVuMem final : public MmioHandler {
public:
    /// `written`: called after each store (M12 S6: VU1 micro memory's
    /// Vu::micro_written), or null.
    GateVuMem(u8* mem, u32 size, GateFn fn, void* self, void (*written)(void*) = nullptr)
        : mem_(mem), mask_(size - 1u), fn_(fn), self_(self), written_(written) {}
    u64 read(u32 phys, unsigned bytes) override {
        fn_(self_, probe::Touch::Vu1Mem);
        u64 v = 0;
        std::memcpy(&v, mem_ + (phys & mask_), bytes);
        return v;
    }
    void write(u32 phys, unsigned bytes, u64 value) override {
        fn_(self_, probe::Touch::Vu1Mem);
        std::memcpy(mem_ + (phys & mask_), &value, bytes);
        if (written_) written_(self_);
    }
    void read128(u32 phys, u128& out) override {
        fn_(self_, probe::Touch::Vu1Mem);
        std::memcpy(&out, mem_ + (phys & mask_ & ~15u), 16);
    }
    void write128(u32 phys, const u128& v) override {
        fn_(self_, probe::Touch::Vu1Mem);
        std::memcpy(mem_ + (phys & mask_ & ~15u), &v, 16);
        if (written_) written_(self_);
    }
    const char* name() const override { return "vu1.mem"; }

private:
    u8* mem_;
    u32 mask_;
    GateFn fn_;
    void* self_;
    void (*written_)(void*);
};

}  // namespace ps2
