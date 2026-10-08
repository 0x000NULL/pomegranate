#include "common/scheduler.h"

#include <algorithm>
#include <utility>

#include "common/counters.h"
#include "common/log.h"
#include "common/savestate.h"

namespace ps2 {

Scheduler::Scheduler() {
    free_slots_.reserve(kMaxEvents);
    for (u16 i = 0; i < static_cast<u16>(kMaxEvents); ++i) free_slots_.push_back(i);
}

void Scheduler::bind(EventKind kind, void* self, EventFn fn) {
    bindings_[static_cast<unsigned>(kind)] = Binding{self, fn};
}

bool Scheduler::heap_less(u16 a, u16 b) const {
    const Ev& ea = evs_[a];
    const Ev& eb = evs_[b];
    if (ea.at != eb.at) return ea.at < eb.at;
    return ea.seq < eb.seq;
}

void Scheduler::heap_push(u16 slot) {
    size_t i = heap_size_++;
    heap_[i] = slot;
    while (i > 0) {
        const size_t parent = (i - 1) / 2;
        if (!heap_less(heap_[i], heap_[parent])) break;
        std::swap(heap_[i], heap_[parent]);
        i = parent;
    }
}

void Scheduler::heap_pop_root() {
    --heap_size_;
    heap_[0] = heap_[heap_size_];
    size_t i = 0;
    for (;;) {
        const size_t l = 2 * i + 1, r = 2 * i + 2;
        size_t smallest = i;
        if (l < heap_size_ && heap_less(heap_[l], heap_[smallest])) smallest = l;
        if (r < heap_size_ && heap_less(heap_[r], heap_[smallest])) smallest = r;
        if (smallest == i) break;
        std::swap(heap_[i], heap_[smallest]);
        i = smallest;
    }
}

void Scheduler::heap_remove_slot(u16 slot) {
    size_t idx = heap_size_;
    for (size_t i = 0; i < heap_size_; ++i) {
        if (heap_[i] == slot) {
            idx = i;
            break;
        }
    }
    if (idx == heap_size_) return;  // not in the heap; nothing to do
    --heap_size_;
    heap_[idx] = heap_[heap_size_];
    if (idx == heap_size_) return;  // removed the last element outright
    size_t i = idx;
    for (;;) {
        const size_t l = 2 * i + 1, r = 2 * i + 2;
        size_t smallest = i;
        if (l < heap_size_ && heap_less(heap_[l], heap_[smallest])) smallest = l;
        if (r < heap_size_ && heap_less(heap_[r], heap_[smallest])) smallest = r;
        if (smallest == i) break;
        std::swap(heap_[i], heap_[smallest]);
        i = smallest;
    }
    while (i > 0) {
        const size_t parent = (i - 1) / 2;
        if (!heap_less(heap_[i], heap_[parent])) break;
        std::swap(heap_[i], heap_[parent]);
        i = parent;
    }
}

void Scheduler::free_slot(u16 slot) {
    evs_[slot].live = false;
    free_slots_.push_back(slot);
}

EventId Scheduler::schedule(EventKind kind, Cycles at, u64 param) {
    if (free_slots_.empty()) {
        PS2_ASSERT(false && "Scheduler: no free event slots (kMaxEvents exhausted)");
        g_counters.bump(Cat::progress, fnv1a32("scheduler overflow"), "scheduler overflow");
        return EventId{};
    }
    const u16 slot = free_slots_.back();
    free_slots_.pop_back();
    Ev& e = evs_[slot];
    e.at = at;
    e.param = param;
    e.seq = next_seq_++;
    e.kind = kind;
    e.gen = static_cast<u16>(e.gen + 1);
    e.live = true;
    heap_push(slot);
    if (at < horizon_) {
        horizon_ = at;
        if (horizon_fn_) horizon_fn_(horizon_self_);
    }
    return EventId{slot, e.gen};
}

EventId Scheduler::schedule_in(EventKind kind, Cycles delta, u64 param) {
    return schedule(kind, now() + delta, param);
}

bool Scheduler::cancel(EventId id) {
    if (id.slot >= kMaxEvents) return false;
    Ev& e = evs_[id.slot];
    if (!e.live || e.gen != id.gen) return false;
    heap_remove_slot(id.slot);
    free_slot(id.slot);
    return true;
}

void Scheduler::cancel_all(EventKind kind) {
    for (u16 slot = 0; slot < static_cast<u16>(kMaxEvents); ++slot) {
        if (evs_[slot].live && evs_[slot].kind == kind) {
            heap_remove_slot(slot);
            free_slot(slot);
        }
    }
}

Cycles Scheduler::next_deadline() const {
    const Cycles cap = now_ + kMaxSlice;
    if (heap_size_ == 0) return cap;
    const Cycles earliest = evs_[heap_[0]].at;
    return earliest < cap ? earliest : cap;
}

void Scheduler::advance_to(Cycles t) {
    for (;;) {
        if (heap_size_ == 0) break;
        const u16 slot = heap_[0];
        const Ev snapshot = evs_[slot];
        if (snapshot.at > t) break;
        heap_pop_root();
        free_slot(slot);
        if (snapshot.at > now_) now_ = snapshot.at;

        const Binding& b = bindings_[static_cast<unsigned>(snapshot.kind)];
        if (b.fn) {
            b.fn(b.self, snapshot.param, now_);
        } else {
            LOG_ONCE(sched, "unbound event kind fired and was dropped (first occurrence; further hits are silent)");
        }
    }
    if (t > now_) now_ = t;
}

bool Scheduler::pending(EventKind kind) const {
    for (const Ev& e : evs_) {
        if (e.live && e.kind == kind) return true;
    }
    return false;
}

void Scheduler::serialize(Stream& s) {
    if (!s.section_begin("SCHD", 1)) return;
    s.value(now_);
    s.value(next_seq_);
    u32 count = s.saving() ? static_cast<u32>(live_count()) : 0;
    s.value(count);

    if (s.saving()) {
        for (u16 slot = 0; slot < static_cast<u16>(kMaxEvents); ++slot) {
            if (!evs_[slot].live) continue;
            Ev& e = evs_[slot];
            u16 kindv = static_cast<u16>(e.kind);
            u16 slotv = slot;
            s.value(kindv);
            s.value(e.at);
            s.value(e.param);
            s.value(e.gen);
            s.value(slotv);
            s.value(e.seq);
        }
    } else {
        evs_ = {};
        heap_size_ = 0;
        free_slots_.clear();
        for (u32 i = 0; i < count; ++i) {
            u16 kindv = 0, gen = 0, slotv = 0;
            Cycles at = 0;
            u64 param = 0, seq = 0;
            s.value(kindv);
            s.value(at);
            s.value(param);
            s.value(gen);
            s.value(slotv);
            s.value(seq);
            if (!s.ok() || slotv >= kMaxEvents) continue;
            Ev& e = evs_[slotv];
            e.kind = static_cast<EventKind>(kindv);
            e.at = at;
            e.param = param;
            e.gen = gen;
            e.seq = seq;
            e.live = true;
            heap_push(slotv);
        }
        for (u16 slot = 0; slot < static_cast<u16>(kMaxEvents); ++slot) {
            if (!evs_[slot].live) free_slots_.push_back(slot);
        }
    }
    s.section_end();
}

}  // namespace ps2
