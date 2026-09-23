#include "ee/ee_vblank.h"

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"
#include "ee/ee_intc.h"
#include "ee/ee_regs.h"
#include "ee/ee_timers.h"
#include "iop/iop_intc.h"
#include "iop/iop_regs.h"

namespace ps2::ee {

VblankSource::VblankSource(Scheduler& sched, Intc& intc, EeTimers& timers, const VideoTiming& vt)
    : sched_(&sched), intc_(intc), timers_(timers), vt_(vt) {}

void VblankSource::bind(Scheduler& sched) {
    sched_ = &sched;
    sched.bind(EventKind::VblankStart, this, &VblankSource::on_start);
    sched.bind(EventKind::VblankEnd, this, &VblankSource::on_end);
}

void VblankSource::reset() {
    sched_->cancel_all(EventKind::VblankStart);
    sched_->cancel_all(EventKind::VblankEnd);
    field_ = 0;
    frames_ = 0;
    in_vblank_ = false;
    sched_->schedule(EventKind::VblankStart, start_time(0), 0);
}

Cycles VblankSource::start_time(u64 field) const {
    return vt_.field.nth(static_cast<s64>(field)) + vt_.line.nth(static_cast<s64>(vt_.vblank_off_lines));
}

Cycles VblankSource::end_time(u64 field) const { return vt_.field.nth(static_cast<s64>(field) + 1); }

void VblankSource::on_start(void* self, u64 param, Cycles now) {
    (void)now;  // never used: every time derives from the field index
    VblankSource* v = static_cast<VblankSource*>(self);
    const u64 f = param;
    v->field_ = f;
    v->in_vblank_ = true;
    ++v->frames_;
    g_counters.bump(Cat::progress, fnv1a32("frame"), "frame");
    LOG(sched, "vblank start field %llu (frame %llu)", static_cast<unsigned long long>(f),
        static_cast<unsigned long long>(v->frames_));
    if (v->hooks_.start) v->hooks_.start(v->hooks_.self, f);
    v->intc_.raise(intc::VBLANK_START);
    if (v->iop_intc_) v->iop_intc_->raise(iop::intc::VBLANK);
    v->timers_.on_vblank(true, v->start_time(f));
    v->sched_->schedule(EventKind::VblankEnd, v->end_time(f), f);
}

void VblankSource::on_end(void* self, u64 param, Cycles now) {
    (void)now;
    VblankSource* v = static_cast<VblankSource*>(self);
    const u64 f = param;
    v->in_vblank_ = false;
    if (v->hooks_.end) v->hooks_.end(v->hooks_.self, f);
    v->intc_.raise(intc::VBLANK_END);
    if (v->iop_intc_) v->iop_intc_->raise(iop::intc::EVBLANK);
    v->timers_.on_vblank(false, v->end_time(f));
    v->field_ = f + 1;
    v->sched_->schedule(EventKind::VblankStart, v->start_time(f + 1), f + 1);
}

void VblankSource::serialize(Stream& s) {
    if (!s.section_begin("VBLK", 1)) return;
    s.value(field_);
    s.value(frames_);
    u8 in_vblank = in_vblank_ ? 1 : 0;
    s.value(in_vblank);
    if (s.loading()) in_vblank_ = in_vblank != 0;
    s.section_end();
}

}  // namespace ps2::ee
