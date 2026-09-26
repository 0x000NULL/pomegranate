#include "common/counters.h"

#include <algorithm>

namespace ps2 {

Counters g_counters;

static constexpr const char* kCatNames[static_cast<unsigned>(Cat::Count)] = {
    "ee.op", "iop.op", "vu.op", "syscall", "iop.import", "stub", "gs.reg", "unmapped", "progress",
    "gs.undef",
};

const char* cat_name(Cat c) {
    return kCatNames[static_cast<unsigned>(c)];
}

void Counters::bump(Cat c, u32 id, const char* name, u64 n) {
    auto& m = cats_[static_cast<unsigned>(c)];
    auto it = m.find(id);
    if (it == m.end()) {
        Entry e{id, name ? std::string(name) : std::string(), n};
        m.emplace(id, std::move(e));
    } else {
        it->second.count += n;
        if (it->second.name.empty() && name) it->second.name = name;
    }
}

u64 Counters::get(Cat c, u32 id) const {
    const auto& m = cats_[static_cast<unsigned>(c)];
    auto it = m.find(id);
    return it == m.end() ? 0 : it->second.count;
}

u64 Counters::total(Cat c) const {
    u64 t = 0;
    for (const auto& kv : cats_[static_cast<unsigned>(c)]) t += kv.second.count;
    return t;
}

bool Counters::any_unimpl() const {
    for (unsigned i = 0; i < static_cast<unsigned>(Cat::Count); ++i) {
        if (cat_is_unimpl(static_cast<Cat>(i)) && !cats_[i].empty()) return true;
    }
    return false;
}

std::vector<Counters::Entry> Counters::ranked(Cat c) const {
    std::vector<Entry> v;
    for (const auto& kv : cats_[static_cast<unsigned>(c)]) v.push_back(kv.second);
    std::sort(v.begin(), v.end(), [](const Entry& a, const Entry& b) {
        if (a.count != b.count) return a.count > b.count;
        return a.id < b.id;
    });
    return v;
}

void Counters::print_ranked(FILE* out, size_t top_n) const {
    for (unsigned i = 0; i < static_cast<unsigned>(Cat::Count); ++i) {
        const auto c = static_cast<Cat>(i);
        if (cats_[i].empty()) continue;
        auto v = ranked(c);
        std::fprintf(out, "%s: %zu distinct, %llu total%s\n", kCatNames[i], v.size(),
                     static_cast<unsigned long long>(total(c)), cat_is_unimpl(c) ? "  [UNIMPLEMENTED]" : "");
        size_t shown = 0;
        for (const auto& e : v) {
            if (shown++ >= top_n) {
                std::fprintf(out, "  ... %zu more\n", v.size() - top_n);
                break;
            }
            std::fprintf(out, "  %10llu  %08x  %s\n", static_cast<unsigned long long>(e.count), e.id,
                         e.name.c_str());
        }
    }
}

void Counters::clear() {
    for (auto& m : cats_) m.clear();
}

}  // namespace ps2
