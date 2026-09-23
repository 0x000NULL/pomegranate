// IOP HLE libraries (lane K, M3): sysmem's allocator, heaplib's arithmetic,
// the guest printf formatter, sysclib string functions, and a sweep of the
// ps2autotests IOP rows asserting that none of them reaches an
// IMPORT-MISSING / IMPORT-UNIMPL entry.
#define DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
#include <doctest.h>

#include <cstring>
#include <string>
#include <vector>

#include "common/counters.h"
#include "iop/hle/iop_hle.h"
#include "iop/hle/iop_hle_kpriv.h"
#include "machine/machine.h"
#include "support/mips_bin.h"

using namespace ps2;
using namespace ps2::iop;
using namespace ps2::iop::hle;

namespace {

struct LibFix {
    MachineConfig cfg;
    Machine m{cfg};
    IopHle& h;
    LibFix() : h(m.iop_hle()) {
        g_counters.clear();
        m.core().s.idle = true;
    }
    void wr(u32 a, u32 v) { std::memcpy(m.iop_mem().ram + a, &v, 4); }
    u32 rd(u32 a) {
        u32 v;
        std::memcpy(&v, m.iop_mem().ram + a, 4);
        return v;
    }
    void str(u32 a, const std::string& s) {
        std::memcpy(m.iop_mem().ram + a, s.c_str(), s.size() + 1);
    }
    std::string fmt(const std::string& f, std::initializer_list<u32> words) {
        constexpr u32 kFmt = 0x00150000u, kVa = 0x00150800u;
        str(kFmt, f);
        u32 a = kVa;
        for (u32 w : words) {
            wr(a, w);
            a += 4;
        }
        kint::VaSource va{&h, 0, kVa};
        return kint::guest_format(h, kFmt, va);
    }
    /// Call a sysclib export directly with $a0..$a3 = args; returns $v0.
    u32 sysclib(u16 ordn, u32 x0, u32 x1 = 0, u32 x2 = 0) {
        IopState& s = m.iop_core().s;
        s.gpr[4] = x0;
        s.gpr[5] = x1;
        s.gpr[6] = x2;
        s.gpr[31] = 0x00001000u;
        REQUIRE(h.call_sysclib(ordn, Site::InInstruction));
        return s.gpr[2];
    }
};

}  // namespace

TEST_CASE("IOP HLE sysmem: 256-byte units, low/high/address modes, coalescing free") {
    LibFix f;
    const u32 total0 = kint::mem_block_size(f.h, IopHle::kHeapBase);
    CHECK(total0 == IopHle::kRamSize - IopHle::kHeapBase);
    CHECK(f.h.mem_alloc(0, 0, 0) == 0u);              // nothing to allocate
    CHECK(f.h.mem_alloc(0xFFFFFFFFu, 0, 0) == 0u);    // (size + 255) >> 8 wraps to 0
    CHECK(f.h.mem_alloc(0x80000000u, 0, 0) == 0u);    // larger than RAM
    const u32 lo1 = f.h.mem_alloc(1, 0, 0);
    const u32 lo2 = f.h.mem_alloc(0x101, 0, 0);
    CHECK(lo1 == IopHle::kHeapBase);
    CHECK(lo2 == IopHle::kHeapBase + 0x100);
    CHECK(kint::mem_block_size(f.h, lo2) == 0x200u);
    const u32 hi1 = f.h.mem_alloc(0x100, 1, 0);
    CHECK(hi1 == IopHle::kRamSize - 0x100);
    CHECK(f.h.mem_alloc(0x100, 2, 0x00100080u) == 0u);  // ALLOC_ADDRESS must be 256-aligned
    const u32 at = f.h.mem_alloc(0x300, 2, 0x00100000u);
    CHECK(at == 0x00100000u);
    CHECK(f.h.mem_alloc(0x100, 2, 0x00100100u) == 0u);  // inside a used block
    CHECK(f.h.mem_alloc(0x100, 3, 0) == 0u);            // bad mode
    CHECK(f.h.mem_free(0x00100100u) == -1);             // not a block start
    for (u32 p : {lo1, lo2, hi1, at}) CHECK(f.h.mem_free(p) == 0);
    CHECK(f.h.k.nblocks == 1u);
    CHECK(kint::mem_block_size(f.h, IopHle::kHeapBase) == total0);
}

TEST_CASE("IOP HLE heaplib: the ps2autotests vpool arithmetic") {
    LibFix f;
    const u32 heap = kint::heap_create(f.h, 0x1000, 0);
    REQUIRE(heap != 0);
    CHECK(kint::heap_total_free(f.h, heap) == 4056);  // vpool/create: "size: 4056" for 0x1000
    const u32 p128 = kint::heap_alloc(f.h, heap, 128);
    CHECK(kint::heap_total_free(f.h, heap) == 3920);  // round8(128) + 8
    const u32 p129 = kint::heap_alloc(f.h, heap, 129);
    CHECK(kint::heap_total_free(f.h, heap) == 3920 - 144);
    const u32 pneg = kint::heap_alloc(f.h, heap, 0xFFFFFFFFu);  // -1: a header-only block
    CHECK(pneg != 0);
    CHECK(kint::heap_alloc(f.h, heap, 0xFFFFFFF8u) == 0u);      // -8: impossible
    CHECK(kint::heap_free(f.h, heap, p129) == 0);
    CHECK(kint::heap_free(f.h, heap, p129) < 0);                 // double free is refused
    CHECK(kint::heap_free(f.h, heap, p128) == 0);
    CHECK(kint::heap_free(f.h, heap, pneg) == 0);
    CHECK(kint::heap_total_free(f.h, heap) == 4056);
    CHECK(kint::heap_create(f.h, -0x2000, 0) == 0u);             // vpool/create "bad alloc"
    CHECK(kint::heap_total_free(f.h, 0) == -4);
    kint::heap_delete(f.h, heap);
    CHECK(kint::heap_total_free(f.h, heap) == -4);
    // Auto-extend (flag 1): a request larger than the first chunk grows the heap.
    const u32 ext = kint::heap_create(f.h, 0x100, 1);
    REQUIRE(ext != 0);
    const s32 before = kint::heap_total_free(f.h, ext);
    const u32 big = kint::heap_alloc(f.h, ext, 0x400);
    CHECK(big != 0);
    CHECK(kint::heap_total_free(f.h, ext) > before);
    CHECK(kint::heap_free(f.h, ext, big) == 0);
    CHECK(kint::heap_total_free(f.h, ext) == before);  // the extension block went back to sysmem
}

TEST_CASE("IOP HLE printf: conversions, flags, width/precision, varargs") {
    LibFix f;
    CHECK(f.fmt("%d|%5d|%-5d|%05d|%+d|% d", {42, 42, 42, 42, 42, 42}) == "42|   42|42   |00042|+42| 42");
    CHECK(f.fmt("%x|%#x|%X|%#o|%o|%p", {255, 255, 255, 8, 8, 0x01234567}) == "ff|0xff|FF|010|10|1234567");
    CHECK(f.fmt("%u|%i|%d", {0xFFFFFC4Cu, 0xFFFFFC4Cu, 0x80000000u}) == "4294966348|-948|-2147483648");
    CHECK(f.fmt("%3.3d|%.0d|%06d|%+06d", {87, 0, 0xFFFFFC4Cu, 948}) == "087||-00948|+00948");
    CHECK(f.fmt("%*d|%-*d|%.*d", {4, 7, 4, 7, 3, 7}) == "   7|7   |007");
    CHECK(f.fmt("%c%c%%", {'o', 'k'}) == "ok%");
    CHECK(f.fmt("%hd %hhu %ld", {0x12345, 0x1FF, 5}) == "9029 255 5");
    CHECK(f.fmt("%s", {0}) == "(null)");
    f.str(0x00151000u, "abc");
    CHECK(f.fmt("%s|%.2s|%5s|%-5s|", {0x00151000u, 0x00151000u, 0x00151000u, 0x00151000u}) == "abc|ab|  abc|abc  |");
    // 64-bit values are 8-byte aligned in a va_list.
    CHECK(f.fmt("%d %lld", {1, 0xDEAD, 0, 1}) == "1 4294967296");
}

TEST_CASE("IOP HLE sysclib: strtol/strtoul/strtok/memmove/strncpy/look_ctype_table") {
    LibFix f;
    constexpr u32 S = 0x00152000u, E = 0x00152100u;
    namespace o = ord::sysclib;
    f.str(S, "  -0x1Fz");
    CHECK(static_cast<s32>(f.sysclib(o::strtol, S, E, 0)) == -31);
    CHECK(f.rd(E) == S + 7);
    f.str(S, "4294967295");
    CHECK(f.sysclib(o::strtoul, S, 0, 10) == 0xFFFFFFFFu);
    f.str(S, "99999999999");
    CHECK(f.sysclib(o::strtol, S, 0, 10) == 0x7FFFFFFFu);  // ISO C clamp (TODO(verify))
    f.str(S, "0755");
    CHECK(f.sysclib(o::strtol, S, 0, 0) == 0755u);
    // strtok: the libc/strtok hardware row, NULL delimiters included.
    f.str(S, "a, b,,c");
    f.str(E, ", ");
    CHECK(f.sysclib(o::strtok, S, E) == S);
    CHECK(f.sysclib(o::strtok, 0, E) == S + 3);
    CHECK(f.sysclib(o::strtok, 0, E) == S + 6);
    CHECK(f.sysclib(o::strtok, 0, E) == 0u);
    f.str(S, "whole");
    CHECK(f.sysclib(o::strtok, S, 0) == S);
    CHECK(f.sysclib(o::strtok, 0, 0) == 0u);
    // memmove handles overlap both ways; memcpy/strncpy basics.
    f.str(S, "0123456789");
    CHECK(f.sysclib(o::memmove, S + 2, S, 5) == S + 2);
    CHECK(std::string(reinterpret_cast<const char*>(f.m.iop_mem().ram + S)) == "0101234789");
    f.str(S, "0123456789");
    f.sysclib(o::memmove, S, S + 3, 5);
    CHECK(std::string(reinterpret_cast<const char*>(f.m.iop_mem().ram + S)) == "3456756789");
    f.str(E, "xy");
    f.sysclib(o::strncpy, S, E, 5);
    CHECK(std::memcmp(f.m.iop_mem().ram + S, "xy\0\0\0" "56789", 10) == 0);
    CHECK(f.sysclib(o::strlen, E) == 2u);
    CHECK(f.sysclib(o::look_ctype_table, 'a') == 0x42u);  // _L | _X
    CHECK(f.sysclib(o::look_ctype_table, ' ') == 0x88u);  // _S | _B
    CHECK(f.sysclib(o::toupper_, 'q') == static_cast<u32>('Q'));
    // sprintf through the guest formatter, NUL-terminated.
    f.str(E, "[%04x]");
    CHECK(f.sysclib(o::sprintf, S, E, 0xBEEF) == 6u);
    CHECK(std::string(reinterpret_cast<const char*>(f.m.iop_mem().ram + S)) == "[beef]");
}

TEST_CASE("IOP HLE: no ps2autotests IOP row reaches IMPORT-MISSING or IMPORT-UNIMPL") {
    const auto list = ps2::test::find_repo_file("tests/autotests/ENABLED_IOP");
    const auto root = ps2::test::find_repo_file("third_party/ps2autotests/tests");
    if (list.empty() || root.empty()) {
        MESSAGE("ENABLED_IOP or the ps2autotests submodule not found; skipping");
        return;
    }
    std::string text;
    REQUIRE(ps2::test::read_file_text(list, text));
    for (const auto& row : ps2::test::parse_enabled_list(text)) {
        INFO("row: " << row.name);
        std::vector<u8> bytes;
        REQUIRE(ps2::test::read_file_bytes(root / (row.name + ".irx"), bytes));
        MachineConfig cfg;
        cfg.libc_fio_hook = false;
        Machine m(cfg);
        g_counters.clear();
        std::string err;
        REQUIRE_MESSAGE(m.load_irx(bytes, row.name, &err), err);
        RunBudget b;
        b.cycles = 1'000'000'000;
        const RunResult r = m.run(b);
        CHECK(r.reason == ps2::StopReason::GuestExit);
        CHECK(g_counters.total(Cat::iop_import) == 0);
        CHECK(m.iop_hle().event_log().find("import missing") == std::string::npos);
    }
}
