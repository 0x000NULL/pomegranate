// Counters: "what is the game hitting that I haven't implemented" as a
// one-command answer. Every unimplemented EE/IOP/VU opcode, syscall, IOP
// import, stubbed device call and unmapped access is counted by (category,
// id, name). print_ranked() is the ranked table; --stop-on-unimpl keys off
// any_unimpl().
#pragma once
#include <cstdio>
#include <string>
#include <unordered_map>
#include <vector>

#include "common/types.h"

namespace ps2 {

enum class Cat : u8 {
    ee_op,       // unimplemented R5900/COP0/COP1/COP2/MMI opcode
    iop_op,      // unimplemented R3000A opcode
    vu_op,       // unimplemented VU micro opcode
    syscall,     // unimplemented EE syscall number
    iop_import,  // IMPORT-MISSING module:ordinal
    stub,        // STUB dev what (protocol-honest stub reached)
    gs_reg,      // GS register written but ignored
    unmapped,    // access to an unmapped bus address
    progress,    // progress events (not "unimplemented", but summarised)
    gs_undef,    // GS write to an address with no register: a hardware no-op
    Count
};

const char* cat_name(Cat c);

/// Which categories mean "something is unimplemented". stub, progress and
/// gs_undef are informational: print_ranked() shows them, --stop-on-unimpl
/// ignores them.
constexpr bool cat_is_unimpl(Cat c) {
    return c != Cat::stub && c != Cat::progress && c != Cat::gs_undef;
}

/// Compile-time FNV-1a, used to derive stable ids from static strings.
constexpr u32 fnv1a32(const char* s) {
    u32 h = 0x811C9DC5u;
    while (*s) {
        h ^= static_cast<u8>(*s++);
        h *= 0x01000193u;
    }
    return h;
}

class Counters {
public:
    struct Entry {
        u32 id;
        std::string name;
        u64 count;
    };

    /// `name` is copied on first sight; pass nullptr for "just the id".
    void bump(Cat c, u32 id, const char* name, u64 n = 1);
    u64 get(Cat c, u32 id) const;
    u64 total(Cat c) const;
    bool any_unimpl() const;

    /// Entries of one category sorted by count desc, then id asc.
    std::vector<Entry> ranked(Cat c) const;
    /// Every non-empty category, ranked, top_n rows each.
    void print_ranked(FILE* out, size_t top_n = 20) const;
    void clear();

private:
    // Per category: id -> Entry
    std::unordered_map<u32, Entry> cats_[static_cast<unsigned>(Cat::Count)];
};

extern Counters g_counters;

}  // namespace ps2

/// A stubbed device operation. Logs once per call site (on the `stub`
/// channel, regardless of mask) and counts every hit. `dev` and `what` must
/// be string literals.
#define STUB(dev, what)                                                                     \
    do {                                                                                    \
        LOG_ONCE(stub, "STUB %s %s", dev, what);                                            \
        ::ps2::g_counters.bump(::ps2::Cat::stub, ::ps2::fnv1a32(dev ": " what), dev ": " what); \
    } while (0)
